/*
 * GDEH0154E01 六色墨水屏驱动(v2 板,SCH_v2.0)。
 *
 * 面板:1.54" 240x240,E Ink Spectra 6(黑/白/黄/红/蓝/绿),4bpp 每字节两像素。
 * 接线:四线 SPI(BS1 板上接地)——PA37=SDA(SPI2_DIO) PA39=SCL PA40=CS(硬件NSS),
 *      PA38=DC PA41=RES PA42=BUSY(低=忙,UC81xx/JD79xxx 惯例)。
 * 升压(VGH/VGL/VSPH/VSNH/VCOM)由屏内控制器经 GDR 自举 MOS 完成,MCU 不参与。
 *
 * 初始化/刷新时序按面板示例(GDEH0154E01-ESP32.zip)实现:
 *  控制器为 JD7601 系,基础初始化使用 0xE9,0x01。
 *  可选的"水波纹"出厂调优块(0xFF,0xA5 测试模式进入,
 *    0xEB/0xDA/0xB4/0xB0/0xC0/0xEF/0xDC/0xDD/0xDE,0xFF,0xE3 退出)
 *    默认不启用,与 USE_WATER_RIPPLE_INIT=false 保持一致。
 *  刷新流程顺序:先 0x10 送帧(命令后等 BUSY 再发数据)→ 0x04 上电 →
 *    0x12,0x00 刷新 → 0x02,0x00 断电。完整波形通常 12-30s;
 *    驱动按阶段设置上限,防止 BUSY/供电异常把显示线程卡住数分钟。
 *
 * 显示线程通过 micband_sf32_epd_flush_fast_ui 提交六色底图和状态标记.
 * 底图整刷按 CRC 和最小间隔节流. 状态更新在已知且匹配的底图上
 * 按新旧标记差异生成驱动数据, 间隔由 EPD_FAST_GAP_MS 控制.
 * 仅更新状态时不会回退到整刷. 兼容入口 flush_rgb565_overlays_with_charge
 * 仍将标记合成到完整帧后刷新.
 * 休眠:power_off = 深睡命令(0x07,0xA5) + 六根引脚置模拟——LDO2 断电后
 * 任何仍配为数字态的引脚都可能经保护二极管反向漏电(SD NAND 同款注意事项)。
 */

#include "rtconfig.h" /* MICBAND_HW_V2 在此定义,必须先于下面的整文件门 */

#ifdef MICBAND_HW_V2

#include <rtthread.h>
#include <rthw.h>
#include <rtdevice.h>
#include <string.h>

#include "bf0_hal.h"
#include "mem_section.h"

#include "micband_sf32_platform.h"
#include "micband_epd_status_patch.h"
#include "micband_epd_charge_overlay.h"

#define LOG_TAG "mbepd"
#include "log.h"

#define MICBAND_EPD_WIDTH 240
#define MICBAND_EPD_HEIGHT 240
#define MICBAND_EPD_FRAME_BYTES (MICBAND_EPD_WIDTH * MICBAND_EPD_HEIGHT / 2)

#define MICBAND_EPD_SPI_BUS "spi2"
#define MICBAND_EPD_SPI_DEV "epd0"
/* 面板示例使用 2MHz;整帧 28.8KB 传输约 115ms,相对 20s 级整刷可忽略 */
#define MICBAND_EPD_SPI_HZ (2 * 1000 * 1000)

/* GPIO(hwp_gpio1 = PA 口) */
#define MICBAND_EPD_PIN_DC (38)
#define MICBAND_EPD_PIN_RES (41)
#define MICBAND_EPD_PIN_BUSY (42)

/* 两次整刷的最小间隔:整刷本身 12-30s,再压 20s 防止状态抖动连环闪刷 */
#define MICBAND_EPD_MIN_REFRESH_MS (20u * 1000u)

/* 方屏设备完整波形通常 12-30s。保留低温/低压余量，但不沿用 bring-up demo
 * 的 15/60/120/60s 超长等待：一次最坏刷新现在明确上限约 70s（含 reset），
 * 一次面板级恢复约 5s；每个超时日志都带阶段名，便于实际定位。 */
#define MICBAND_EPD_WAIT_RESET_MS (5u * 1000u)
#define MICBAND_EPD_WAIT_DTM_MS   (5u * 1000u)
#define MICBAND_EPD_WAIT_PON_MS   (10u * 1000u)
#define MICBAND_EPD_WAIT_DRF_MS   (40u * 1000u)
#define MICBAND_EPD_WAIT_POF_MS   (10u * 1000u)

/* 六色码(Spectra 6 数据格式,每像素 4bit) */
#define MICBAND_EPD_BLACK 0x0
#define MICBAND_EPD_WHITE 0x1
#define MICBAND_EPD_YELLOW 0x2
#define MICBAND_EPD_RED 0x3
#define MICBAND_EPD_BLUE 0x5
#define MICBAND_EPD_GREEN 0x6

/* 4bpp 帧缓冲(28.8KB)放 PSRAM 段,与显示影子帧同款安置 */
static uint8_t g_epd_frame[MICBAND_EPD_FRAME_BYTES] L2_RET_BSS_SECT(micband_epd_frame);
/* Last stock frame, excluding any separately tracked differential overlay. */
static uint8_t g_epd_presented[MICBAND_EPD_FRAME_BYTES] L2_RET_BSS_SECT(micband_epd_presented);
static MicbandEpdStatusState g_epd_status;

static struct rt_spi_device *g_epd_spi;
static rt_mutex_t g_epd_mutex;
static bool g_epd_ready = false;
static bool g_epd_asleep = false;
/* shutdown 一旦在同一运行周期内开始，任何晚到的 charge/repair 帧都只能
 * 留在上层 dirty 状态，不能重新初始化面板或抢在引脚释放期间送 SPI。 */
static bool g_epd_shutdown_latched = false;
static uint32_t g_epd_last_flush_ms = 0;
static uint32_t g_epd_retry_due_ms = 0;
static uint32_t g_epd_last_crc = 0;
static uint32_t g_epd_flush_count = 0;
/* CRC 只描述“最后一次成功提交的目标帧”。一次物理刷新失败可能已让面板
 * 停在半帧，此时即便后续目标 CRC 又等于 last_crc，也必须重新整刷，不能
 * 把旧成功记录当作当前物理内容。 */
static bool g_epd_panel_content_known = false;
typedef struct {
  uint8_t charge;
  bool warning;
  char id[5];
} EpdFastUi;
static EpdFastUi g_epd_fast_ui;
static bool g_epd_fast_base, g_epd_fast_config, g_epd_fast_fault;
static bool g_epd_wallpaper_has_fast_marks;
static uint32_t g_epd_fast_last_ms;
/* 本板原理图和已验证样机均为 BUSY 低=忙。不能根据某一时刻的静态电平自动
 * 翻转极性：BUSY 卡低时翻成 active-high 会把故障误判成 ready，等价于绕过
 * BUSY 继续跑高压波形。 */
static MicbandSf32EpdFlushResult g_epd_last_result = MICBAND_SF32_EPD_IO_FAILED;

extern rt_err_t rt_hw_spi_device_attach(const char *bus_name, const char *device_name);

/*
 * 初始化序列,流式编码:{cmd, n, data[n]}...,0xFE 结尾哨兵。
 * JD7601 基础初始化只有一条(官方 epd_init_jd7601)。哨兵不能用 0xFF——
 * 0xFF 是 JD7601 进出测试模式的真实命令。
 */
static const uint8_t k_epd_init_seq[] = {
    0xE9, 1, 0x01,
    0xFE /* 哨兵 */
};

static void epd_dc(int level) {
  HAL_GPIO_WritePin(hwp_gpio1, MICBAND_EPD_PIN_DC,
                    level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void epd_res(int level) {
  HAL_GPIO_WritePin(hwp_gpio1, MICBAND_EPD_PIN_RES,
                    level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static bool epd_busy_now(void) {
  GPIO_PinState s = HAL_GPIO_ReadPin(hwp_gpio1, MICBAND_EPD_PIN_BUSY);
  return s == GPIO_PIN_RESET;
}

/* 忙等(睡眠轮询,不占 CPU)。超时返回 false——面板未接/序列不对时不能吊死线程。 */
static bool epd_wait_ready(const char *stage, uint32_t timeout_ms) {
  const uint32_t start = rt_tick_get_millisecond();
  while (epd_busy_now()) {
    if (rt_tick_get_millisecond() - start > timeout_ms) {
      LOG_W("busy timeout stage=%s limit=%lums elapsed=%lums pin=%d activeLow=1",
            stage ? stage : "unknown",
            (unsigned long)timeout_ms,
            (unsigned long)(rt_tick_get_millisecond() - start),
            (int)HAL_GPIO_ReadPin(hwp_gpio1, MICBAND_EPD_PIN_BUSY));
      return false;
    }
    rt_thread_mdelay(20);
  }
  return true;
}

/* g_epd_mutex 的首次建立也要 lossless。启动期通常只有一个调用者，但故障
 * 恢复、FINSH 和关机路径可能同时首次碰到驱动；用短临界区发布唯一实例。 */
static bool epd_mutex_ensure(void) {
  if (g_epd_mutex) return true;
  rt_mutex_t created = rt_mutex_create("mbepd", RT_IPC_FLAG_PRIO);
  if (!created) return false;
  const rt_base_t level = rt_hw_interrupt_disable();
  if (!g_epd_mutex) {
    g_epd_mutex = created;
    created = RT_NULL;
  }
  rt_hw_interrupt_enable(level);
  if (created) rt_mutex_delete(created);
  return g_epd_mutex != RT_NULL;
}

static bool epd_write_cmd(uint8_t cmd) {
  epd_dc(0);
  return rt_spi_send(g_epd_spi, &cmd, 1) == 1;
}

static bool epd_write_data(const uint8_t *data, uint32_t len) {
  if (!len) return true;
  epd_dc(1);
  return rt_spi_send(g_epd_spi, data, len) == len;
}

static bool epd_cmd_data(uint8_t cmd, const uint8_t *data, uint32_t len) {
  if (!epd_write_cmd(cmd)) return false;
  return epd_write_data(data, len);
}

static bool epd_hw_reset(const char *reason) {
  /* 面板复位时序:RST 低 20ms → 高 20ms → 等就绪 → 10ms */
  epd_res(0);
  rt_thread_mdelay(20);
  epd_res(1);
  rt_thread_mdelay(20);
  if (!epd_wait_ready(reason ? reason : "reset", MICBAND_EPD_WAIT_RESET_MS)) {
    LOG_E("hardware reset failed reason=%s limit=%lums",
          reason ? reason : "unknown",
          (unsigned long)MICBAND_EPD_WAIT_RESET_MS);
    return false;
  }
  rt_thread_mdelay(10);
  return true;
}

static bool epd_send_init_seq(void) {
  const uint8_t *p = k_epd_init_seq;
  while (*p != 0xFE) {
    const uint8_t cmd = *p++;
    const uint8_t n = *p++;
    if (!epd_cmd_data(cmd, p, n)) {
      LOG_E("init cmd 0x%02x failed", cmd);
      return false;
    }
    p += n;
  }
  return true;
}

/* 调用方必须持有 g_epd_mutex。初始化、故障恢复、刷新和关机共用这一把
 * lifecycle mutex，禁止 GPIO/SPI/reset 与另一条物理波形交叉。 */
static bool epd_init_locked(void) {
  if (g_epd_ready) return true;
  if (g_epd_shutdown_latched) {
    LOG_W("epd init rejected after shutdown latch");
    return false;
  }
  g_epd_panel_content_known = false;

  /* DC/RES 输出,BUSY 输入(引脚复用已在板级 bsp_pinmux 设为 GPIO/SPI2) */
  GPIO_InitTypeDef init;
  init.Mode = GPIO_MODE_OUTPUT;
  init.Pull = GPIO_NOPULL;
  init.Pin = MICBAND_EPD_PIN_DC;
  HAL_GPIO_Init(hwp_gpio1, &init);
  init.Pin = MICBAND_EPD_PIN_RES;
  HAL_GPIO_Init(hwp_gpio1, &init);
  init.Mode = GPIO_MODE_INPUT;
  init.Pin = MICBAND_EPD_PIN_BUSY;
  HAL_GPIO_Init(hwp_gpio1, &init);
  epd_res(1);
  epd_dc(1);

  if (!g_epd_spi) {
    if (rt_hw_spi_device_attach(MICBAND_EPD_SPI_BUS, MICBAND_EPD_SPI_DEV) != RT_EOK) {
      LOG_E("spi attach failed (%s)", MICBAND_EPD_SPI_BUS);
      return false;
    }
    g_epd_spi = (struct rt_spi_device *)rt_device_find(MICBAND_EPD_SPI_DEV);
    if (!g_epd_spi) {
      LOG_E("spi device %s not found", MICBAND_EPD_SPI_DEV);
      return false;
    }
    struct rt_spi_configuration cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.mode = RT_SPI_MODE_0 | RT_SPI_MSB | RT_SPI_MASTER;
    cfg.data_width = 8;
    cfg.max_hz = MICBAND_EPD_SPI_HZ;
    if (rt_spi_configure(g_epd_spi, &cfg) != RT_EOK) {
      LOG_E("spi configure failed");
      return false;
    }
  }

  if (!epd_hw_reset("init")) {
    g_epd_ready = false;
    return false;
  }
  if (!epd_send_init_seq()) {
    g_epd_ready = false;
    return false;
  }

  g_epd_ready = true;
  g_epd_asleep = false;
  LOG_I("epd ready %ux%u (6-color jd7601, frame=%uB)",
        MICBAND_EPD_WIDTH, MICBAND_EPD_HEIGHT, (unsigned)MICBAND_EPD_FRAME_BYTES);
  return true;
}

bool micband_sf32_epd_init(void) {
  if (!epd_mutex_ensure()) return false;
  if (rt_mutex_take(g_epd_mutex, RT_WAITING_FOREVER) != RT_EOK) return false;
  const bool ok = epd_init_locked();
  rt_mutex_release(g_epd_mutex);
  return ok;
}

bool micband_sf32_epd_available(void) {
  return g_epd_ready && !g_epd_shutdown_latched;
}

MicbandSf32EpdFlushResult micband_sf32_epd_last_flush_result(void) {
  return g_epd_last_result;
}

/* Called with the display mutex held after THROTTLED; never take the EPD
 * mutex here (the rendering path acquires these locks in the opposite order). */
uint32_t micband_sf32_epd_retry_after_ms(void) {
  const int32_t remaining = (int32_t)(g_epd_retry_due_ms - rt_tick_get_millisecond());
  return remaining > 0 ? (uint32_t)remaining : 0u;
}

/*
 * RGB565 → 六色,Atkinson 误差扩散。
 * Atkinson 只扩散 6/8 误差:高光/阴影快速收敛到纯色,平坦区干净、轮廓扎实。
 * 色距使用平权 RGB:加权会让中性色区域混入彩色点。
 * 壁纸源数据自带 γ=1.25 压暗(与 JDI 屏校正配套),保留该曲线可让整体密度更好。
 * 纯色 UI 元素是调色板原色,量化零误差,字形无噪点。
 */
static const struct {
  uint8_t code;
  uint8_t r, g, b;
} k_epd_pal[6] = {
    {MICBAND_EPD_BLACK, 0, 0, 0},       {MICBAND_EPD_WHITE, 255, 255, 255},
    {MICBAND_EPD_YELLOW, 255, 255, 0},  {MICBAND_EPD_RED, 255, 0, 0},
    {MICBAND_EPD_BLUE, 0, 0, 255},      {MICBAND_EPD_GREEN, 0, 255, 0},
};

static int epd_pal_nearest(int r, int g, int b) {
  int best = 0;
  int best_d = 0x7fffffff;
  for (int i = 0; i < 6; ++i) {
    const int dr = r - k_epd_pal[i].r;
    const int dg = g - k_epd_pal[i].g;
    const int db = b - k_epd_pal[i].b;
    const int d = dr * dr + dg * dg + db * db;
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

/* Atkinson 误差覆盖当前行 x+1/x+2、下一行 x-1/x/x+1、下两行 x —— 需要三行
 * 滚动缓冲,左右各 pad 两列免边界判断。约 4.4KB。 */
#define MICBAND_EPD_ERR_STRIDE ((MICBAND_EPD_WIDTH + 4) * 3)
static int16_t g_epd_err[3][MICBAND_EPD_ERR_STRIDE];
/* 行内量化结果(按 x 序),行末统一打包 nibble,与蛇形扫描方向解耦 */
static uint8_t g_epd_row_codes[MICBAND_EPD_WIDTH];

static int epd_clamp255(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

/* 整帧抖动量化:src 为 RGB565 行主序,结果写入 g_epd_frame。
 * 确定性算法,同帧同结果,上层 CRC 节流不受影响。 */
static void epd_dither_frame(const uint16_t *src) {
  memset(g_epd_err, 0, sizeof(g_epd_err));
  for (uint32_t y = 0; y < MICBAND_EPD_HEIGHT; ++y) {
    int16_t *cur = g_epd_err[y % 3];
    int16_t *n1 = g_epd_err[(y + 1) % 3];
    int16_t *n2 = g_epd_err[(y + 2) % 3];
    const bool rtl = (y & 1) != 0; /* 蛇形:奇数行右→左 */
    /* 180° 旋转:v2 面板装配方向与渲染层假设相反;取源时整帧镜像
     * src[H-1-y][W-1-x],误差扩散/打包/刷新序列保持不变。不改面板扫描方向
     * 寄存器(初始化序列与 OTP waveform 耦合);软件翻转的寻址成本相对全刷可忽略。 */
    const uint16_t *row = src + (MICBAND_EPD_HEIGHT - 1u - y) * MICBAND_EPD_WIDTH;
    for (uint32_t i = 0; i < MICBAND_EPD_WIDTH; ++i) {
      const uint32_t x = rtl ? (MICBAND_EPD_WIDTH - 1 - i) : i;
      const int dir = rtl ? -1 : 1;
      const uint16_t c = row[MICBAND_EPD_WIDTH - 1u - x];
      const int16_t *e = &cur[(x + 2) * 3];
      const int r = epd_clamp255((((c >> 11) & 0x1F) << 3) + e[0]);
      const int g = epd_clamp255((((c >> 5) & 0x3F) << 2) + e[1]);
      const int b = epd_clamp255(((c & 0x1F) << 3) + e[2]);
      const int pi = epd_pal_nearest(r, g, b);
      g_epd_row_codes[x] = k_epd_pal[pi].code;
      /* Atkinson:误差 1/8 × 6 个邻居(总量 6/8,余下 2/8 自然丢弃) */
      const int er = (r - k_epd_pal[pi].r) / 8;
      const int eg = (g - k_epd_pal[pi].g) / 8;
      const int eb = (b - k_epd_pal[pi].b) / 8;
      int16_t *t;
      t = &cur[(x + 2 + dir) * 3];      /* 行内前方 +1 */
      t[0] += (int16_t)er; t[1] += (int16_t)eg; t[2] += (int16_t)eb;
      t = &cur[(x + 2 + 2 * dir) * 3];  /* 行内前方 +2 */
      t[0] += (int16_t)er; t[1] += (int16_t)eg; t[2] += (int16_t)eb;
      t = &n1[(x + 2 - dir) * 3];       /* 下行后方 */
      t[0] += (int16_t)er; t[1] += (int16_t)eg; t[2] += (int16_t)eb;
      t = &n1[(x + 2) * 3];             /* 下行正下 */
      t[0] += (int16_t)er; t[1] += (int16_t)eg; t[2] += (int16_t)eb;
      t = &n1[(x + 2 + dir) * 3];       /* 下行前方 */
      t[0] += (int16_t)er; t[1] += (int16_t)eg; t[2] += (int16_t)eb;
      t = &n2[(x + 2) * 3];             /* 下两行正下 */
      t[0] += (int16_t)er; t[1] += (int16_t)eg; t[2] += (int16_t)eb;
    }
    /* 本行误差已消费,清空供 y+3 复用(它届时是那一行的 n2) */
    memset(cur, 0, sizeof(g_epd_err[0]));
    /* 行打包:两像素/字节,偶数 x 在高半字节 */
    uint8_t *dst = g_epd_frame + y * (MICBAND_EPD_WIDTH / 2);
    for (uint32_t x = 0; x < MICBAND_EPD_WIDTH; x += 2) {
      dst[x / 2] = (uint8_t)((g_epd_row_codes[x] << 4) | g_epd_row_codes[x + 1]);
    }
  }
}

static uint32_t epd_crc32(const uint8_t *data, uint32_t len) {
  uint32_t crc = ~0u;
  for (uint32_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

/* 送帧→上电→刷新→断电的完整一轮(顺序按面板刷新流程)。调用方持有 g_epd_mutex。 */
static bool epd_refresh_locked(void) {
  if (g_epd_fast_fault) return false;
  const uint32_t t0 = rt_tick_get_millisecond();
  const uint8_t pof_arg = 0x00;
  bool high_voltage_started = false;
  bool refreshed = false;
  bool powered_off = true;

  if (g_epd_asleep || g_epd_fast_config) {
    /* Deep sleep or a custom LUT requires a clean return to stock OTP. */
    if (!epd_hw_reset("wake")) return false;
    if (!epd_send_init_seq()) return false;
    g_epd_asleep = false;
    g_epd_fast_config = false;
  }

  /* 1) DTM 送帧:命令后先等就绪再发数据(官方在 0x10 后 wait busy) */
  if (!epd_write_cmd(0x10)) return false;
  if (!epd_wait_ready("dtm", MICBAND_EPD_WAIT_DTM_MS)) return false;
  if (!epd_write_data(g_epd_frame, MICBAND_EPD_FRAME_BYTES)) return false;

  /* 2) 上电 */
  /* Once PON transmission starts, every exit path must attempt POF. Leaving
   * the high-voltage waveform powered after a command/BUSY failure can make
   * the next key-triggered refresh appear frozen or partially painted. */
  high_voltage_started = true;
  if (!epd_cmd_data(0x04, RT_NULL, 0)) goto power_off;
  if (!epd_wait_ready("pon", MICBAND_EPD_WAIT_PON_MS)) goto power_off;
  rt_thread_mdelay(10);

  /* 3) 刷新 */
  const uint8_t drf_arg = 0x00;
  if (!epd_cmd_data(0x12, &drf_arg, 1)) goto power_off;
  rt_thread_mdelay(10);
  refreshed = epd_wait_ready("drf", MICBAND_EPD_WAIT_DRF_MS);

  /* 4) 断电:无论刷没刷成都要断高压 */
power_off:
  if (high_voltage_started) {
    powered_off = epd_cmd_data(0x02, &pof_arg, 1);
    if (powered_off) {
      powered_off = epd_wait_ready("pof", MICBAND_EPD_WAIT_POF_MS);
    }
    rt_thread_mdelay(20);
  }

  const bool ok = refreshed && powered_off;
  LOG_I("refresh %s in %lums (#%lu, pof=%d)",
        ok ? "done" : "FAILED",
        (unsigned long)(rt_tick_get_millisecond() - t0),
        (unsigned long)(g_epd_flush_count + 1),
        powered_off ? 1 : 0);
  return ok;
}

static void epd_record_refresh_result(bool ok, uint32_t crc) {
  g_epd_fast_base = false;
  memset(&g_epd_fast_ui, 0, sizeof(g_epd_fast_ui));
  g_epd_fast_last_ms = 0;
  micband_epd_status_invalidate(&g_epd_status);
  if (ok) {
    g_epd_wallpaper_has_fast_marks = false;
    memcpy(g_epd_presented, g_epd_frame, sizeof(g_epd_presented));
    g_epd_last_crc = crc;
    g_epd_last_flush_ms = rt_tick_get_millisecond();
    g_epd_flush_count += 1;
    g_epd_panel_content_known = true;
  } else {
    /* DTM/上电/刷新任一阶段失败后，物理像素可能只更新了一部分。 */
    g_epd_panel_content_known = false;
    micband_epd_status_invalidate(&g_epd_status);
  }
}

/* A failed physical refresh may leave the controller powered or mid-state.
 * Recover only the display controller: reset, validate the board-fixed
 * active-low BUSY signal and replay init. BLE, recording, wallpaper state and
 * the MCU remain untouched.
 * The caller will submit the latest full frame again after a bounded delay. */
static bool epd_recover_controller_locked(void) {
  const uint32_t started_ms = rt_tick_get_millisecond();
  g_epd_ready = false;
  g_epd_asleep = false;
  g_epd_panel_content_known = false;
  if (!epd_hw_reset("recover") || !epd_send_init_seq()) {
    LOG_E("panel-only recovery failed in %lums; keep display parked",
          (unsigned long)(rt_tick_get_millisecond() - started_ms));
    return false;
  }
  g_epd_ready = true;
  LOG_W("panel-only recovery ready in %lums; latest full frame must be retried",
        (unsigned long)(rt_tick_get_millisecond() - started_ms));
  return true;
}

#include "micband_epd_fast_ui.inc"

/* Called only by the display worker. The foundation is already unmodified. */
bool micband_sf32_epd_clean_wallpaper(void) {
  if (!g_epd_mutex || rt_mutex_take(g_epd_mutex, 0) != RT_EOK) return false;
  bool ok = false;
  if (g_epd_wallpaper_has_fast_marks && g_epd_panel_content_known && g_epd_fast_base &&
      !g_epd_fast_fault && !g_epd_shutdown_latched &&
      !micband_sf32_power_orderly_shutdown_in_progress() &&
      g_epd_last_crc == g_epd_fast_source_crc && !g_epd_fast_ui.id[0]) {
    memcpy(g_epd_frame, g_epd_presented, sizeof(g_epd_frame));
    const uint32_t crc = g_epd_last_crc;
    ok = epd_init_locked() && epd_refresh_locked();
    epd_record_refresh_result(ok, crc);
    g_epd_fast_base = ok;
    LOG_I("EPDCLEAN wallpaper crc=%08lx ok=%u stock=%lu",
          (unsigned long)crc, (unsigned)ok, (unsigned long)g_epd_flush_count);
  }
  rt_mutex_release(g_epd_mutex);
  return ok;
}

bool micband_sf32_epd_flush_rgb565_overlays_with_charge(const uint16_t *fb, uint16_t width, uint16_t height,
                                          bool force, bool warning_visible,
                                          bool allow_partial, bool legacy_overlay,
                                          uint8_t charge_state) {
  /* Keep the existing caller contract, but no status may select a regional waveform. */
  (void)allow_partial;
  (void)legacy_overlay;
  if (!fb || charge_state > 2u) {
    g_epd_last_result = MICBAND_SF32_EPD_IO_FAILED;
    return false;
  }
  if (width != MICBAND_EPD_WIDTH || height != MICBAND_EPD_HEIGHT) {
    LOG_W("frame size %ux%u mismatch", width, height);
    g_epd_last_result = MICBAND_SF32_EPD_IO_FAILED;
    return false;
  }

  if (!epd_mutex_ensure()) {
    g_epd_last_result = MICBAND_SF32_EPD_IO_FAILED;
    return false;
  }
  if (rt_mutex_take(g_epd_mutex, rt_tick_from_millisecond(100)) != RT_EOK) {
    g_epd_last_result = MICBAND_SF32_EPD_LOCK_BUSY;
    return false; /* 正在刷(测试命令占用等),保持脏标下轮再来 */
  }
  if (g_epd_fast_fault) {
    g_epd_last_result = MICBAND_SF32_EPD_UNSUPPORTED;
    rt_mutex_release(g_epd_mutex);
    return false;
  }
  if (g_epd_shutdown_latched || !epd_init_locked()) {
    g_epd_last_result = MICBAND_SF32_EPD_IO_FAILED;
    rt_mutex_release(g_epd_mutex);
    return false;
  }

  /* 抖动量化整帧(≈57.6k 像素,十毫秒级;确定性算法,同帧同结果,CRC 节流不受影响) */
  epd_dither_frame(fb);
  if (!micband_epd_charge_overlay_apply(g_epd_frame, charge_state)) {
    g_epd_last_result = MICBAND_SF32_EPD_IO_FAILED;
    rt_mutex_release(g_epd_mutex);
    return false;
  }

  /* Compose palette glyphs over the clean wallpaper before the complete-frame refresh. */
  MicbandEpdStatusState next_status = g_epd_status;
  MicbandEpdStatusPatch patch;
  if (!micband_epd_status_seed_clean(&next_status, g_epd_frame) ||
      micband_epd_status_prepare(&next_status, warning_visible, &patch) >
          MB_EPD_STATUS_UNCHANGED ||
      !micband_epd_status_commit(&next_status, &patch)) {
    g_epd_last_result = MICBAND_SF32_EPD_IO_FAILED;
    rt_mutex_release(g_epd_mutex);
    return false;
  }
  micband_epd_status_apply_to_frame(g_epd_frame, &patch);

  const uint32_t crc = epd_crc32(g_epd_frame, MICBAND_EPD_FRAME_BYTES);
  const uint32_t now = rt_tick_get_millisecond();
  if (g_epd_panel_content_known && crc == g_epd_last_crc &&
      g_epd_flush_count > 0) {
    g_epd_status = next_status;
    g_epd_last_result = MICBAND_SF32_EPD_PRESENTED;
    rt_mutex_release(g_epd_mutex);
    return true; /* 内容没变:视为已呈现 */
  }
  if (!force && g_epd_last_flush_ms != 0 &&
      (now - g_epd_last_flush_ms) < MICBAND_EPD_MIN_REFRESH_MS) {
    g_epd_retry_due_ms = g_epd_last_flush_ms + MICBAND_EPD_MIN_REFRESH_MS;
    g_epd_last_result = MICBAND_SF32_EPD_THROTTLED;
    rt_mutex_release(g_epd_mutex);
    return false; /* 节流:内容变了但还不到刷新窗口 */
  }

  const bool ok = epd_refresh_locked();
  epd_record_refresh_result(ok, crc);
  if (ok) {
    g_epd_status = next_status;
    g_epd_last_result = MICBAND_SF32_EPD_PRESENTED;
  } else {
    g_epd_last_result = MICBAND_SF32_EPD_IO_FAILED;
    (void)epd_recover_controller_locked();
  }
  rt_mutex_release(g_epd_mutex);
  return ok;
}

bool micband_sf32_epd_flush_rgb565_overlays(const uint16_t *fb, uint16_t width,
                                          uint16_t height, bool force,
                                          bool warning_visible, bool allow_partial,
                                          bool legacy_overlay) {
  return micband_sf32_epd_flush_rgb565_overlays_with_charge(
      fb, width, height, force, warning_visible, allow_partial, legacy_overlay, 0u);
}

bool micband_sf32_epd_flush_rgb565_status(const uint16_t *fb, uint16_t width,
                                         uint16_t height, bool force, bool warning_visible) {
  return micband_sf32_epd_flush_rgb565_overlays(fb, width, height, force,
                                               warning_visible, false, false);
}

bool micband_sf32_epd_flush_rgb565(const uint16_t *fb, uint16_t width,
                                   uint16_t height, bool force) {
  return micband_sf32_epd_flush_rgb565_status(fb, width, height, force, false);
}

/* The display worker must rebuild the latest complete target, including all overlays. */
MicbandSf32EpdFlushResult micband_sf32_epd_flush_warning(bool visible) {
  (void)visible;
  return MICBAND_SF32_EPD_CONTENT_UNKNOWN;
}

/* 调用方持有 lifecycle mutex。ready 必须在引脚改模拟之前清零；否则一个
 * 晚到的 display flush 会把 asleep 面板重新 reset，同时关机线程正在释放引脚。 */
static bool epd_deep_sleep_and_release_pins_locked(void) {
  bool sleep_ok = true;
  if (g_epd_ready && !g_epd_asleep) {
    const uint8_t dslp = 0xA5;
    sleep_ok = epd_cmd_data(0x07, &dslp, 1);
  }
  g_epd_asleep = true;
  g_epd_ready = false;
  /* LDO2 即将断电:六根线全部置模拟,防经保护二极管反向供电(注意事项)。
   * 生命周期锁保持到最后一根脚释放完成。 */
  HAL_PIN_Set_Analog(PAD_PA37, 1);
  HAL_PIN_Set_Analog(PAD_PA38, 1);
  HAL_PIN_Set_Analog(PAD_PA39, 1);
  HAL_PIN_Set_Analog(PAD_PA40, 1);
  HAL_PIN_Set_Analog(PAD_PA41, 1);
  HAL_PIN_Set_Analog(PAD_PA42, 1);
  return sleep_ok;
}

/*
 * 关机清屏 + 深睡 + 释放引脚必须是一个不可插帧的事务。旧调用链先 clear_white
 * 再 power_off，两者之间 display worker 可以抢入一张 charge/repair 帧；因此
 * 兼容入口 clear_white 也直接委托本原子 API，随后旧 power_off 调用幂等返回。
 *
 * 墨水屏断电保像：首次关机把屏清成全白，空白=没电；已知物理屏已经全白则
 * 跳过波形。shutdown latch 在持锁期间发布，晚到请求不能复活面板。
 */
bool micband_sf32_epd_clear_white_and_power_off(void) {
  if (!epd_mutex_ensure()) return false;
  if (rt_mutex_take(g_epd_mutex, RT_WAITING_FOREVER) != RT_EOK) return false;
  if (g_epd_shutdown_latched) {
    rt_mutex_release(g_epd_mutex);
    return true;
  }
  if (g_epd_fast_fault) {
    g_epd_shutdown_latched = true;
    const bool sleep_ok = epd_deep_sleep_and_release_pins_locked();
    rt_mutex_release(g_epd_mutex);
    return sleep_ok;
  }

  /* init 也在同一把锁里完成；无论能否初始化，离开前都锁死本轮显示并释放引脚。 */
  const bool initialized = epd_init_locked();
  g_epd_shutdown_latched = true;
  const uint8_t white2 = (uint8_t)((MICBAND_EPD_WHITE << 4) | MICBAND_EPD_WHITE);
  /* A throttled frame may be pending. On a white base every active fast glyph has ink. */
  bool already_white = true;
  for (uint32_t i = 0; i < MICBAND_EPD_FRAME_BYTES; ++i) {
    if (g_epd_presented[i] != white2) { already_white = false; break; }
  }
  const bool skipped_white = initialized && g_epd_panel_content_known &&
                             already_white && g_epd_flush_count > 0 && !epd_fast_active(&g_epd_fast_ui);
  bool clear_ok = skipped_white;
  if (initialized && !clear_ok) {
    memset(g_epd_frame, white2, MICBAND_EPD_FRAME_BYTES);
    clear_ok = epd_refresh_locked();
    epd_record_refresh_result(clear_ok,
                              epd_crc32(g_epd_frame, MICBAND_EPD_FRAME_BYTES));
  }
  /* 关机阶段不再为失败白帧做controller recovery+整刷：低电时最多
   * 尝试一张有界白帧，然后 best-effort 深睡并释放引脚，避免关机耗时翻倍。 */
  const bool sleep_ok = epd_deep_sleep_and_release_pins_locked();
  rt_mutex_release(g_epd_mutex);
  LOG_I("epd atomic shutdown clear=%s sleep=%s ready=0 pins=analog",
        clear_ok ? (skipped_white ? "already-white" : "ok") : "FAILED",
        sleep_ok ? "ok" : "FAILED");
  return clear_ok && sleep_ok;
}

bool micband_sf32_epd_clear_white(void) {
  return micband_sf32_epd_clear_white_and_power_off();
}

void micband_sf32_epd_power_off(void) {
  if (!epd_mutex_ensure()) return;
  if (rt_mutex_take(g_epd_mutex, RT_WAITING_FOREVER) != RT_EOK) return;
  if (g_epd_shutdown_latched) {
    rt_mutex_release(g_epd_mutex);
    return;
  }
  g_epd_shutdown_latched = true;
  const bool sleep_ok = epd_deep_sleep_and_release_pins_locked();
  rt_mutex_release(g_epd_mutex);
  LOG_I("epd power off sleep=%s ready=0 pins=analog",
        sleep_ok ? "ok" : "FAILED");
}

#ifdef RT_USING_FINSH
#include <finsh.h>

static int epdfast(int argc, char **argv) {
  if (argc != 3 || strcmp(argv[1], "status") != 0 || strlen(argv[2]) != 8u ||
      strspn(argv[2], "0123456789abcdef") != 8u || !g_epd_mutex ||
      rt_mutex_take(g_epd_mutex, rt_tick_from_millisecond(100)) != RT_EOK) return -1;
  rt_kprintf("EPDFAST id=%s soft=1 base=%08lx known=%u eligible=%u profile=%u fault=%u stock=%lu charge=%u w=%u idshown=%u dirty=%u\n",
             argv[2], (unsigned long)g_epd_last_crc, (unsigned)g_epd_panel_content_known,
             (unsigned)g_epd_fast_base, (unsigned)epd_fast_load_locked(), (unsigned)g_epd_fast_fault,
             (unsigned long)g_epd_flush_count,
             (unsigned)g_epd_fast_ui.charge, (unsigned)g_epd_fast_ui.warning,
             (unsigned)epd_fast_id_ink_available(&g_epd_fast_ui),
             (unsigned)g_epd_wallpaper_has_fast_marks);
  rt_mutex_release(g_epd_mutex);
  return 0;
}
MSH_CMD_EXPORT(epdfast, Read workflow display state);


/* 板级调试命令:epd white|black|bars|stats。bars = 六色横条,用于验证
 * 色序/方向/初始化序列是否正确。绕过节流(force)。 */
static int epd_cmd_shell(int argc, char **argv) {
  if (argc < 2) {
    rt_kprintf("usage: epd <white|black|bars|stats>\n");
    return -1;
  }
  if (!micband_sf32_epd_init()) {
    rt_kprintf("epd init failed\n");
    return -1;
  }
  if (strcmp(argv[1], "stats") == 0) {
    rt_kprintf("epd ready=%d asleep=%d flushes=%lu last_ms=%lu\n",
               g_epd_ready, g_epd_asleep,
               (unsigned long)g_epd_flush_count,
               (unsigned long)g_epd_last_flush_ms);
    return 0;
  }
  if (strcmp(argv[1], "dump") == 0) {
    /* Export the latest target buffer, not a physical-screen capture. Failed
     * or throttled frames can differ from the last successfully presented CRC. */
    if (rt_mutex_take(g_epd_mutex, rt_tick_from_millisecond(1000)) != RT_EOK) {
      rt_kprintf("epd busy\n");
      return -1;
    }
    if (g_epd_shutdown_latched || !g_epd_ready) {
      rt_mutex_release(g_epd_mutex);
      rt_kprintf("epd shutting down\n");
      return -1;
    }
    rt_kprintf("EPD-DUMP begin %ux%u 4bpp flushes=%lu source=target-buffer "
               "panel_known=%u last_result=%u target_crc=%08lx presented_crc=%08lx\n",
               MICBAND_EPD_WIDTH, MICBAND_EPD_HEIGHT,
               (unsigned long)g_epd_flush_count,
               g_epd_panel_content_known ? 1u : 0u,
               (unsigned)g_epd_last_result,
               (unsigned long)epd_crc32(g_epd_frame, MICBAND_EPD_FRAME_BYTES),
               (unsigned long)g_epd_last_crc);
    for (uint32_t off = 0; off < MICBAND_EPD_FRAME_BYTES; off += 48) {
      char line[48 * 2 + 1];
      uint32_t n = MICBAND_EPD_FRAME_BYTES - off;
      if (n > 48) n = 48;
      for (uint32_t i = 0; i < n; ++i) {
        static const char hexc[] = "0123456789abcdef";
        line[i * 2] = hexc[g_epd_frame[off + i] >> 4];
        line[i * 2 + 1] = hexc[g_epd_frame[off + i] & 0xf];
      }
      line[n * 2] = '\0';
      rt_kprintf("EPD:%05lx:%s\n", (unsigned long)off, line);
    }
    rt_kprintf("EPD-DUMP end crc32=%08lx\n",
               (unsigned long)epd_crc32(g_epd_frame, MICBAND_EPD_FRAME_BYTES));
    rt_mutex_release(g_epd_mutex);
    return 0;
  }
  if (rt_mutex_take(g_epd_mutex, rt_tick_from_millisecond(1000)) != RT_EOK) {
    rt_kprintf("epd busy\n");
    return -1;
  }
  if (g_epd_shutdown_latched || !g_epd_ready || g_epd_fast_fault) {
    rt_mutex_release(g_epd_mutex);
    rt_kprintf("epd shutting down\n");
    return -1;
  }
  if (strcmp(argv[1], "white") == 0) {
    memset(g_epd_frame, (MICBAND_EPD_WHITE << 4) | MICBAND_EPD_WHITE,
           MICBAND_EPD_FRAME_BYTES);
  } else if (strcmp(argv[1], "black") == 0) {
    memset(g_epd_frame, (MICBAND_EPD_BLACK << 4) | MICBAND_EPD_BLACK,
           MICBAND_EPD_FRAME_BYTES);
  } else if (strcmp(argv[1], "bars") == 0) {
    static const uint8_t bars[6] = {MICBAND_EPD_BLACK, MICBAND_EPD_WHITE,
                                    MICBAND_EPD_YELLOW, MICBAND_EPD_RED,
                                    MICBAND_EPD_BLUE, MICBAND_EPD_GREEN};
    for (uint32_t y = 0; y < MICBAND_EPD_HEIGHT; ++y) {
      const uint8_t c = bars[y / (MICBAND_EPD_HEIGHT / 6)];
      memset(g_epd_frame + y * (MICBAND_EPD_WIDTH / 2), (uint8_t)((c << 4) | c),
             MICBAND_EPD_WIDTH / 2);
    }
  } else {
    rt_mutex_release(g_epd_mutex);
    rt_kprintf("unknown pattern %s\n", argv[1]);
    return -1;
  }
  const bool ok = epd_refresh_locked();
  epd_record_refresh_result(ok, epd_crc32(g_epd_frame, MICBAND_EPD_FRAME_BYTES));
  rt_mutex_release(g_epd_mutex);
  rt_kprintf("epd %s: %s\n", argv[1], ok ? "ok" : "FAILED");
  return ok ? 0 : -1;
}
MSH_CMD_EXPORT_ALIAS(epd_cmd_shell, epd, epd bring-up test);
#endif /* RT_USING_FINSH */

#endif /* MICBAND_HW_V2 */
