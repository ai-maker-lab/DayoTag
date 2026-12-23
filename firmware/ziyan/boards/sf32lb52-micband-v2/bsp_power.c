#include "bsp_board.h"

void BSP_GPIO_Set(int pin, int val, int is_porta)
{
    GPIO_TypeDef *gpio = (is_porta) ? hwp_gpio1 : hwp_gpio2;
    GPIO_InitTypeDef GPIO_InitStruct;

    // set sensor pin to output mode
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT;
    GPIO_InitStruct.Pin = pin;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(gpio, &GPIO_InitStruct);

    // set sensor pin to high == power on sensor board
    HAL_GPIO_WritePin(gpio, pin, (GPIO_PinState)val);
}

static void BSP_MicbandSdPower(bool enabled)
{
#ifdef MICBAND_SDCARD_POWER_FROM_VOUT2
    if (enabled)
    {
        // VDD33_SDCARD/VOUT2 is driven by the SF32LB52 LDO3 rail on this board.
        HAL_PMU_ConfigPeriLdo(PMU_PERI_LDO3_3V3, true, true);
    }
#else
    (void)enabled;
#endif
}

int BSP_MicbandSdRecoveryPowerCycle(void)
{
#ifdef MICBAND_SDCARD_POWER_FROM_VOUT2
    /*
     * 仅供 "sd0 未注册、文件系统尚未挂载" 的恢复路径调用。
     *
     * 存储是焊接的 MKDV1GCL，长按重启只复位 MCU，不会让 VOUT2/LDO3 掉电。
     * CMD55/ACMD41 偶发超时后，若不把卡本身真正断电，它会一直留在坏状态。
     * 断电前先把四根 SPI 线改为模拟态，避免 IO 通过保护二极管反向供电；
     * 上电稳定后再恢复 SPI1 pinmux，随后由 rt_spi_msd_init 重新建块设备。
     */
    HAL_PIN_Set_Analog(PAD_PA24, 1);
    HAL_PIN_Set_Analog(PAD_PA25, 1);
    HAL_PIN_Set_Analog(PAD_PA28, 1);
    HAL_PIN_Set_Analog(PAD_PA29, 1);

    if (HAL_PMU_ConfigPeriLdo(PMU_PERI_LDO3_3V3, false, true) != HAL_OK)
    {
        return -1;
    }
    HAL_Delay_us(100000);
    if (HAL_PMU_ConfigPeriLdo(PMU_PERI_LDO3_3V3, true, true) != HAL_OK)
    {
        return -1;
    }
    HAL_Delay_us(20000);

    HAL_PIN_Set(PAD_PA24, SPI1_DIO, PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA25, SPI1_DI,  PIN_PULLUP, 1);
    HAL_PIN_Set(PAD_PA28, SPI1_CLK, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_PA29, SPI1_CS,  PIN_PULLUP, 1);
    return 0;
#else
    return -1;
#endif
}

static void BSP_MicbandVout1Power(bool enabled)
{
    /*
     * v2 的 VDD33_VOUT1(LDO2 3V3)同时喂片外 NOR(MPI2)与墨水屏。
     * v1 在这里以 BSP_USING_LCD 为门槛开 LDO2——v2 没有 LCDC 面板,该宏不存在,
     * 若照抄会把 NOR/墨水屏的供电一起丢掉,所以无条件开。
     * hibernate 由 HAL 统一关断此轨:墨水屏断电保像,NOR 断电无害(XIP 已停)。
     */
    if (enabled)
    {
        HAL_PMU_ConfigPeriLdo(PMU_PERI_LDO2_3V3, true, true);
    }
}

__WEAK void BSP_PowerDownCustom(int coreid, bool is_deep_sleep)
{
    (void)coreid;
    if (!is_deep_sleep)
    {
        BSP_MicbandSdPower(false);
    }
}

__WEAK void BSP_PowerUpCustom(bool is_deep_sleep)
{
    (void)is_deep_sleep;
    BSP_MicbandVout1Power(true);
    BSP_MicbandSdPower(true);
}


void BSP_Power_Up(bool is_deep_sleep)
{
    BSP_PowerUpCustom(is_deep_sleep);
}



void BSP_IO_Power_Down(int coreid, bool is_deep_sleep)
{
    BSP_PowerDownCustom(coreid, is_deep_sleep);
}

void BSP_SDIO_Power_Up(void)
{
    BSP_MicbandSdPower(true);
}
void BSP_SDIO_Power_Down(void)
{
    // Storage is soldered down and used through SPI_MSD, so keep VOUT2 on.
}
