#include "bsp_board.h"

#ifdef BSP_USING_LCD
#if defined(RT_USING_PWM) && defined(RT_USING_DEVICE)
#define MICBAND_USING_LCD_COMMON_PWM
#endif

#ifdef MICBAND_USING_LCD_COMMON_PWM
#include <drivers/rt_drv_pwm.h>
#endif

extern void BSP_PIN_LCD(void);

static void BSP_LCD_CommonWaveStart(void)
{
#ifdef MICBAND_USING_LCD_COMMON_PWM
    struct rt_device_pwm *device = (struct rt_device_pwm *)rt_device_find("pwma1");

    if (!device)
    {
        rt_kprintf("LS012 common wave PWM pwma1 not found\n");
        return;
    }

    if (RT_EOK != rt_pwm_set(device, 1, 16 * 1000 * 1000, 8 * 1000 * 1000))
    {
        rt_kprintf("LS012 common wave PWM set failed\n");
        return;
    }

    if (RT_EOK != rt_pwm_enable2(device, 1, 1))
    {
        rt_kprintf("LS012 common wave PWM enable failed\n");
    }
#endif
}

static void BSP_LCD_CommonWaveStop(void)
{
#ifdef MICBAND_USING_LCD_COMMON_PWM
    struct rt_device_pwm *device = (struct rt_device_pwm *)rt_device_find("pwma1");

    if (device)
    {
        rt_pwm_disable(device, 1);
    }
#endif
}

void BSP_LCD_Reset(uint8_t high1_low0)
{
    (void)high1_low0;
}

void BSP_LCD_PowerDown(void)
{
    BSP_LCD_CommonWaveStop();
}

void BSP_LCD_PowerUp(void)
{
    BSP_PIN_LCD();
    BSP_LCD_CommonWaveStart();
}

extern void BSP_PIN_Touch(void);

void BSP_TP_PowerUp(void)
{
    BSP_PIN_Touch();
}

void BSP_TP_PowerDown(void)
{
}

void BSP_TP_Reset(uint8_t high1_low0)
{
    (void)high1_low0;
}

#endif
