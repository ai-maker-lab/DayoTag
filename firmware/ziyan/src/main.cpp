#include <rtthread.h>

#include <stddef.h>
#include <stdint.h>

extern "C" bool micband_sf32_app_init(void);
extern "C" void micband_sf32_app_tick(void);

int main(void) {
  const bool init_ok = micband_sf32_app_init();
  rt_kprintf("[micband] app init %s\n", init_ok ? "ok" : "failed");

  while (true) {
    // 节拍由 app_tick 末尾的 micband_sf32_power_enter_idle 自适应决定:
    // 空闲态为 100~200ms,连接/传输时为 20ms。
    // 不要在这里新增固定延时,否则会与 enter_idle 叠加成双重休眠。
    micband_sf32_app_tick();
  }
}
