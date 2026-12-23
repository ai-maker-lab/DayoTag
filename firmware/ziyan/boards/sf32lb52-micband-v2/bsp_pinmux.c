/*
 * SPDX-FileCopyrightText: 2019-2022 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * sf32lb52-micband-v2 引脚分配(SCH_v2.0 墨水屏版)。
 * 与 v1 的差异:
 *  屏: JDI 并口(PA02-08/39-43 + ATIM1 VCOM) → 6色墨水屏 SPI2
 *        (PA37=SDA/DIO, PA38=DC, PA39=SCL, PA40=CS, PA41=RES, PA42=BUSY)
 *  麦: 模拟麦(MIC_BIAS/AUDADC) → 双 PDM 麦共线(PA07=CLK, PA08=DATA;
 *        主麦=左声道 L/R 接地,降噪麦=右声道 L/R 接 VDD)
 *  充电: 片内 PMU 充电器(VBUS 引脚在 v2 悬空!) → 外部 LGS4056HDA,
 *        状态脚 PA05=BATT_CHRG / PA06=BATT_DONE(开漏低有效,板上 10k 上拉)
 *  I2C: LSM6DS3TR-C 整体挪一位 → PA30=SDA, PA31=SCL, PA32=INT
 *  蜂鸣器: PA33=BUZZER_CTL → NMOS → 4kHz 蜂鸣器(GPTIM2 PWM,板上 100k 下拉)
 *  USB: Type-C 的 D+/D- 直接接 UART1 调试串口,PA35/36 USB PHY 悬空
 *  PA20: 预留振动马达 PWM,本版未贴,置模拟
 */

#include "bsp_board.h"

#ifdef BSP_USING_PSRAM1
/* APS 128p*/
static void board_pinmux_psram_func0()
{
    HAL_PIN_Set(PAD_SA01, MPI1_DIO0, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA02, MPI1_DIO1, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA03, MPI1_DIO2, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA04, MPI1_DIO3, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA05, MPI1_DIO4, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA06, MPI1_DIO5, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA07, MPI1_DIO6, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA08, MPI1_DIO7, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA09, MPI1_DQSDM, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA10, MPI1_CLK,  PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_SA11, MPI1_CS,   PIN_NOPULL, 1);

    HAL_PIN_Set_Analog(PAD_SA00, 1);
    HAL_PIN_Set_Analog(PAD_SA12, 1);
}

/* APS 1:64p 2:32P, 4:Winbond 32/64/128p*/
static void board_pinmux_psram_func1_2_4(int func)
{
    HAL_PIN_Set(PAD_SA01, MPI1_DIO0, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA02, MPI1_DIO1, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA03, MPI1_DIO2, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA04, MPI1_DIO3, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA08, MPI1_DIO4, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA09, MPI1_DIO5, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA10, MPI1_DIO6, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA11, MPI1_DIO7, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA07, MPI1_CLK,  PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_SA05, MPI1_CS,   PIN_NOPULL, 1);

#ifdef FPGA
    HAL_PIN_Set(PAD_SA00, MPI1_DM, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA06, MPI1_CLKB, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_SA12, MPI1_DQSDM, PIN_PULLDOWN, 1);
#else
    switch (func)
    {
    case 1:             // APS 64P XCELLA
        HAL_PIN_Set(PAD_SA12, MPI1_DQSDM, PIN_PULLDOWN, 1);
        HAL_PIN_Set_Analog(PAD_SA00, 1);
        HAL_PIN_Set_Analog(PAD_SA06, 1);
        break;
    case 2:             // APS 32P LEGACY
        HAL_PIN_Set(PAD_SA00, MPI1_DM, PIN_PULLDOWN, 1);
        HAL_PIN_Set(PAD_SA12, MPI1_DQS, PIN_PULLDOWN, 1);
        HAL_PIN_Set(PAD_SA06, MPI1_CLKB, PIN_NOPULL, 1);
        break;
    case 4:             // Winbond 32/64/128p
        //HAL_PIN_Set(PAD_SA06, MPI1_CLKB, PIN_NOPULL, 1);
        HAL_PIN_Set(PAD_SA12, MPI1_DQSDM, PIN_NOPULL, 1);
        HAL_PIN_Set_Analog(PAD_SA00, 1);
        HAL_PIN_Set_Analog(PAD_SA06, 1);
        break;
    }
#endif
}

/* APS 16p*/
static void board_pinmux_psram_func3()
{
    HAL_PIN_Set(PAD_SA09, MPI1_CLK, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_SA08, MPI1_CS,  PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_SA05, MPI1_DIO0, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA07, MPI1_DIO1, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_SA06, MPI1_DIO2, PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_SA10, MPI1_DIO3, PIN_PULLUP, 1);

    HAL_PIN_Set_Analog(PAD_SA00, 1);
    HAL_PIN_Set_Analog(PAD_SA01, 1);
    HAL_PIN_Set_Analog(PAD_SA02, 1);
    HAL_PIN_Set_Analog(PAD_SA03, 1);
    HAL_PIN_Set_Analog(PAD_SA04, 1);
    HAL_PIN_Set_Analog(PAD_SA11, 1);
    HAL_PIN_Set_Analog(PAD_SA12, 1);
}

static void board_pinmux_mpi1_none(void)
{
    uint32_t i;

    for (i = 0; i <= 12; i++)
    {
        HAL_PIN_Set_Analog(PAD_SA00 + i, 1);
    }
}
#endif

static void BSP_PIN_Common(void)
{
#ifdef SOC_BF0_HCPU
    // HCPU pins

    uint32_t pid = (hwp_hpsys_cfg->IDR & HPSYS_CFG_IDR_PID_Msk) >> HPSYS_CFG_IDR_PID_Pos;

    pid &= 7;

#ifdef BSP_USING_PSRAM1
    switch (pid)
    {
    case 5: //BOOT_PSRAM_APS_16P:
        board_pinmux_psram_func3();         // 16Mb APM QSPI PSRAM
        break;
    case 4: //BOOT_PSRAM_APS_32P:
        board_pinmux_psram_func1_2_4(2);    // 32Mb APM LEGACY PSRAM
        break;
    case 6: //BOOT_PSRAM_WINBOND: // Winbond HYPERBUS PSRAM
        board_pinmux_psram_func1_2_4(4);
        break;
    case 3: // BOOT_PSRAM_APS_64P:
        board_pinmux_psram_func1_2_4(1);    // 64Mb APM XCELLA PSRAM
        break;
    case 2: //BOOT_PSRAM_APS_128P:
        board_pinmux_psram_func0();         // 128Mb APM XCELLA PSRAM
        break;
    default:
        board_pinmux_mpi1_none();
        break;
    }
#endif /* BSP_USING_PSRAM1 */

#ifdef BSP_ENABLE_MPI2
    // MPI2: 片外 NOR PY25Q128(引脚与 v1 相同;PA13/PA17 兼作启动介质选择)
    HAL_PIN_Set(PAD_PA16, MPI2_CLK,  PIN_NOPULL,   1);
    HAL_PIN_Set(PAD_PA12, MPI2_CS,   PIN_NOPULL,   1);
    HAL_PIN_Set(PAD_PA15, MPI2_DIO0, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_PA13, MPI2_DIO1, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_PA14, MPI2_DIO2, PIN_PULLUP,   1);
    HAL_PIN_Set(PAD_PA17, MPI2_DIO3, PIN_PULLUP, 1);
#elif BSP_USING_SDIO
    HAL_PIN_Set(PAD_PA15, SD1_CMD, PIN_PULLUP, 1);
    HAL_Delay_us(20);
    HAL_PIN_Set(PAD_PA12, SD1_DIO2,  PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA13, SD1_DIO3, PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA14, SD1_CLK, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_PA16, SD1_DIO0, PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA17, SD1_DIO1, PIN_PULLUP, 1);
#endif

    // 充电状态输入(LGS4056HDA 开漏,板上 R12/R13 10k 上拉到 VDD33_VOUT1):
    // PA05=BATT_CHRG 低=充电中, PA06=BATT_DONE 低=充满。NOPULL,靠外部上拉。
    HAL_PIN_Set(PAD_PA05, GPIO_A5, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_PA06, GPIO_A6, PIN_NOPULL, 1);

    // 双 PDM 麦共线(LMD4737T261-OAC02):标准模式时钟 1.0-4.8MHz(典型 2.4M)。
    // DATA 下拉:两麦轮流驱动半周期,空闲相位防浮空。
    HAL_PIN_Set(PAD_PA07, PDM1_CLK,  PIN_NOPULL,   1);
    HAL_PIN_Set(PAD_PA08, PDM1_DATA, PIN_PULLDOWN, 1);

    // UART1 - debug(v2 走 Type-C 的 D+/D- 出板,亦有 U9 三针调试座)
    HAL_PIN_Set(PAD_PA18, USART1_RXD, PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA19, USART1_TXD, PIN_PULLUP, 1);

    // Key1 - Power key(PA34,与 v1 相同)
    /* Keep default pull-down unchanged. Uart download driver would use this function,
     * if pulldown is disabled, download driver would not work on the board without external pull-down
     */
    // HAL_PIN_Set(PAD_PA34, GPIO_A34, PIN_NOPULL, 1);

    // PA22 #XTAL32K_XI
    // PA23 #XTAL32K_XO

    // v2 的 USB PHY 悬空(Type-C 数据脚已改接 UART1),置模拟省漏电
    HAL_PIN_Set_Analog(PAD_PA35, 1);                    // USB_DP (NC)
    HAL_PIN_Set_Analog(PAD_PA36, 1);                    // USB_DM (NC)

    // SPI1 storage: MKDV1GCL SD NAND wired in SPI mode.(与 v1 相同)
    HAL_PIN_Set(PAD_PA24, SPI1_DIO, PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA25, SPI1_DI,  PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA28, SPI1_CLK, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_PA29, SPI1_CS,  PIN_PULLUP, 1);

#ifdef BSP_USING_I2C1
    // LSM6DS3TR-C IMU(0x6a)。v2 挪位:SDA=PA30, SCL=PA31, INT1=PA32。
    HAL_PIN_Set(PAD_PA30, I2C1_SDA, PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA31, I2C1_SCL, PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA32, GPIO_A32, PIN_NOPULL, 1);
#endif

    // 蜂鸣器 PA33 → GPTIM2_CH1(52x 任意脚定时器路由;rt 设备 "pwmt2" 通道 1)。
    // 下拉与板上 R18 100k 同向,PWM 未使能时 NMOS 栅极确定为低,蜂鸣器静音。
    HAL_PIN_Set(PAD_PA33, GPTIM2_CH1, PIN_PULLDOWN, 1);

    // 墨水屏 GDEH0154E01(SPI2 四线,BS1 板上接地):
    // PA37=SDA(MOSI), PA39=SCL, PA40=CS 走硬件 SPI2;DC/RES/BUSY 为 GPIO,
    // 方向与初值由 EPD 驱动(micband_sf32_epd.c)负责。
    HAL_PIN_Set(PAD_PA37, SPI2_DIO, PIN_PULLDOWN, 1);   // EPD_SDA
    HAL_PIN_Set(PAD_PA38, GPIO_A38, PIN_NOPULL,  1);    // EPD_DC
    HAL_PIN_Set(PAD_PA39, SPI2_CLK, PIN_PULLDOWN, 1);   // EPD_SCL
    HAL_PIN_Set(PAD_PA40, SPI2_CS,  PIN_PULLUP,  1);    // EPD_CS
    HAL_PIN_Set(PAD_PA41, GPIO_A41, PIN_NOPULL,  1);    // EPD_RES
    HAL_PIN_Set(PAD_PA42, GPIO_A42, PIN_NOPULL,  1);    // EPD_BUSY (input)

    // 本版未使用/未贴装的引脚一律置模拟态省漏电:
    // PA00-PA04(v1 JDI 残留,v2 悬空)、PA09/PA10/PA11、PA20(预留振动马达)、
    // PA43/PA44(v1 的 VBUS 检测在 v2 不存在——充电状态由 PA05/06 提供)
    HAL_PIN_Set_Analog(PAD_PA00, 1);
    HAL_PIN_Set_Analog(PAD_PA01, 1);
    HAL_PIN_Set_Analog(PAD_PA02, 1);
    HAL_PIN_Set_Analog(PAD_PA03, 1);
    HAL_PIN_Set_Analog(PAD_PA04, 1);
    HAL_PIN_Set_Analog(PAD_PA09, 1);
    HAL_PIN_Set_Analog(PAD_PA10, 1);
    HAL_PIN_Set_Analog(PAD_PA11, 1);
    HAL_PIN_Set_Analog(PAD_PA20, 1);
    HAL_PIN_Set_Analog(PAD_PA43, 1);
    HAL_PIN_Set_Analog(PAD_PA44, 1);
#endif

}

void BSP_PIN_Touch(void)
{
    // No touch controller on the recorder board.
}

void BSP_PIN_LCD(void)
{
    // v2 无 LCDC 面板;墨水屏引脚在 BSP_PIN_Common 里统一配置。
}

void BSP_PIN_Init(void)
{
    BSP_PIN_Common();
}
