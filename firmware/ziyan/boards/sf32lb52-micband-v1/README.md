# Micband SF32LB52 custom board v1

Board package for the Micband recorder prototype built around SF32LB525UC6.

## Board configuration

- External SPI NOR on MPI2, matching the SF32LB52 boot flash wiring.
- Soldered MKDV1GCL storage on SPI1 using PA24/PA25/PA28/PA29.
- No TF card-detect GPIO. The recorder project must use
  `CONFIG_MSD_SPI_TF_INSERT_DETE_PIN=-1`.
- `VDD33_SDCARD` is powered from `VDD33_VOUT2`, which is enabled through
  PMU LDO3 on the tested SF32LB52 A3 board.
- On-chip audio codec and AUDPRC are enabled for the analog microphone path.
- LS012B7DD06A/JDI-compatible 240x240 reflective LCD is enabled through the
  SF32LB52 JDI parallel LCDC pins.
- LS012 VA/VCOM_VB are generated on PA00/PA01 with ATIM1 CH1/CH1N as a
  complementary 16 ms, 50% duty common-electrode waveform.
- The first bring-up omitted the reference board's touch, charger, external PA
  and LED settings. The [V1 charger driver](../../src/micband_sf32_charger.c)
  configures the on-chip PMU for 30 mA precharge, 300 mA constant current and
  a 4.2 V target. A VBUS insertion can wake the board from hibernation.
- Scheduled shutdown uses a single RTC wake even when plugged in. Plugging in
  after shutdown can wake V1 early. The matching schedule stays suspended
  until that window ends.

The schematic labels the LCD storage-conflicting PA24/PA25 pins as SD storage,
so this package does not map those pins to JDI FRP/XFRP.
