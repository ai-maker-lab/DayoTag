/*
 * micband boot-reset storm guard.
 * The board SDK patch includes this file from butterflmicro/board/main.c and
 * defines MICBAND_BOOT_GUARD_V1 or MICBAND_BOOT_GUARD_V2 in the bootloader.
 *
 * When the battery is deeply discharged, the ROM stage can get stuck in a
 * reset storm. Once the bootloader runs, this guard takes over:
 * 1) Trigger after 3 consecutive boots without application clearing the counter.
 * 2) V1 enables the internal charger (300mA CC, 30mA precharge). While VBUS is
 * present, hold for at most 15 minutes; shorten to 30 seconds when CV, EOC
 * or above-recharge status is already set. Sleep when VBUS is absent.
 * 3) V2 uses an external charger. Clear the counter and sleep until key wake.
 *
 * The counter lives in hwp_hpsys_aon->RESERVE1 (the 10 RTC backup registers
 * are used by the SDK; RESERVE0 is the SDK ram-hook). The upper 24 bits hold
 * the magic 0xB00700 so random values are ignored; clearing the battery clears
 * the counter. The application writes 0xB0070000 after its low-battery boot
 * gate passes, so normal boots never trigger this guard.
 */

#define MICBAND_GUARD_MAGIC   0xB0070000u
#define MICBAND_GUARD_CNT_MSK 0x000000FFu
#define MICBAND_GUARD_TRIP    3u
#define MICBAND_GUARD_HOLD_S  (15u * 60u)

#if !defined(MICBAND_BOOT_GUARD_V1) && !defined(MICBAND_BOOT_GUARD_V2)
#error "Micband boot guard requires an explicit board, not SDK default charger assumptions"
#endif

/* Keep in sync with the application parameters in micband_sf32_charger.c */
#define MICBAND_GUARD_CHG_CC_MA      (300)
#define MICBAND_GUARD_CHG_PRECC_MA   (30.0f)
#define MICBAND_GUARD_CHG_FULL_MV    (4200)
#define MICBAND_GUARD_CHG_REP_MV     (4200 - 135)
#define MICBAND_GUARD_CHG_VHIGH_MV   (4800)
#define MICBAND_GUARD_CHG_EOC_PCT    (10)
#define MICBAND_GUARD_CAL_CC_MN      (0x8)
#define MICBAND_GUARD_CAL_CC_MP      (0x14)
#define MICBAND_GUARD_CAL_CV_VCTRL   (0x27)
#define MICBAND_GUARD_CAL_BG_VREF    (0x7)

static void micband_guard_delay_s(uint32_t seconds)
{
    for (uint32_t s = 0; s < seconds; ++s)
    {
        for (int i = 0; i < 100; ++i)
        {
            HAL_Delay_us(10000); /* 10ms x100 = 1s; short intervals avoid counter overflow */
        }
    }
}

static void micband_storm_guard(void)
{
    uint32_t v = hwp_hpsys_aon->RESERVE1;
    uint32_t cnt = ((v & ~MICBAND_GUARD_CNT_MSK) == MICBAND_GUARD_MAGIC)
                       ? (v & MICBAND_GUARD_CNT_MSK)
                       : 0u;
    cnt += 1u;
    hwp_hpsys_aon->RESERVE1 =
        MICBAND_GUARD_MAGIC | (cnt > 255u ? 255u : cnt);
    if (cnt < MICBAND_GUARD_TRIP)
        return;

    boot_uart_tx(hwp_usart1, (uint8_t *)"MBGUARD\n", 8);

#ifdef MICBAND_BOOT_GUARD_V1
    /* Configure the charger with the same fallback calibration values as the
 * application (no factory calibration); the guard only needs the recovery
 * settings, and precise calibration remains in the application. */
    static PMU_ChgHandleTypeDef chg;
    PMU_ChgCalParamTypeDef cal;
    memset(&chg, 0, sizeof(chg));
    memset(&cal, 0, sizeof(cal));
    cal.cc_mn = MICBAND_GUARD_CAL_CC_MN;
    cal.cc_mp = MICBAND_GUARD_CAL_CC_MP;
    cal.cv_vctrl = MICBAND_GUARD_CAL_CV_VCTRL;
    cal.bg = MICBAND_GUARD_CAL_BG_VREF;
    cal.rep_vctrl = MICBAND_GUARD_CAL_CV_VCTRL - 7;
    if (HAL_PMU_ChgInit(&chg, &cal) == HAL_OK)
    {
        HAL_PMU_ChgConfigTargetVolt(&chg, MICBAND_GUARD_CHG_FULL_MV);
        HAL_PMU_ChgConfigRepVolt(&chg, MICBAND_GUARD_CHG_REP_MV);
        HAL_PMU_ChgConfigVbatHighVolt(&chg, MICBAND_GUARD_CHG_VHIGH_MV);
        HAL_PMU_ChgConfigCcCurrent(&chg, MICBAND_GUARD_CHG_CC_MA);
        HAL_PMU_ChgConfigPreCcCurrent(&chg, MICBAND_GUARD_CHG_PRECC_MA);
        HAL_PMU_ChgConfigEocCc(&chg, MICBAND_GUARD_CHG_EOC_PCT);
        HAL_PMU_ChgEnable(&chg, true);
    }
    HAL_PMU_EnableChgWakeup();

    int vbus = HAL_PMU_ChgReadStatus(&chg, PMU_CHG_IRQ_VBUS_RDY) > 0;
    if (vbus)
    {
        /* Charge-level check: the guard is meant for deeply discharged
 * batteries (CC or precharge stage). If the charger already reports
 * CV/EOC (battery above ~4.0V), use a 30-second hold only to debounce
 * a tightly repeated boot loop instead of keeping the screen dark. */
        uint32_t hold_s = MICBAND_GUARD_HOLD_S;
        {
            int cv   = HAL_PMU_ChgReadStatus(&chg, PMU_CHG_IRQ_CV) > 0;
            int eoc  = HAL_PMU_ChgReadStatus(&chg, PMU_CHG_IRQ_EOC) > 0;
            int high = HAL_PMU_ChgReadStatus(&chg, PMU_CHG_IRQ_ABOVE_REP) > 0;
            if (cv || eoc || high)
            {
                hold_s = 30u;
                boot_uart_tx(hwp_usart1, (uint8_t *)"MBGUARD HIBATT\n", 15);
            }
        }
        /* VBUS present: hold in bootloader for recovery (no flash image or
 * application running); poll the power key every second and VBUS every
 * 10 seconds. */
        boot_uart_tx(hwp_usart1, (uint8_t *)"MBGUARD HOLD\n", 13);
        /* Key exit: a level flip that stays changed for at least 2 seconds
 * counts as a long press and reboots with a cleared counter. Edge-based
 * detection is polarity-independent; PA34 is GPIO_A34. */
        GPIO_TypeDef *kgpio = hwp_gpio1;
        /* Explicitly configure PA34 as a GPIO input with no pull, matching the
 * application; pad state after reset may not be connected to the GPIO
 * block, which would read 0 permanently. */
        HAL_PIN_Set(PAD_PA34, GPIO_A34, PIN_NOPULL, 1);
        const int key_base = (int)HAL_GPIO_ReadPin(kgpio, 34);
        uint32_t key_flip_s = 0;
        int user_exit = 0;
        for (uint32_t held = 0; held < hold_s && !user_exit; held += 1u)
        {
            micband_guard_delay_s(1u);
            if ((held % 10u) == 0u &&
                HAL_PMU_ChgReadStatus(&chg, PMU_CHG_IRQ_VBUS_RDY) <= 0)
            {
                vbus = 0;
                break;
            }
            if ((int)HAL_GPIO_ReadPin(kgpio, 34) != key_base)
            {
                if (++key_flip_s >= 2u) user_exit = 1;
            }
            else
            {
                key_flip_s = 0;
            }
        }
        if (user_exit)
        {
            hwp_hpsys_aon->RESERVE1 = MICBAND_GUARD_MAGIC;
            boot_uart_tx(hwp_usart1, (uint8_t *)"MBGUARD KEYEXIT\n", 16);
            HAL_PMU_Reboot();
        }
        if (vbus)
        {
            /* Hold period elapsed; clear the counter and give the application a fresh boot attempt. */
            hwp_hpsys_aon->RESERVE1 = MICBAND_GUARD_MAGIC;
            boot_uart_tx(hwp_usart1, (uint8_t *)"MBGUARD RETRY\n", 14);
            HAL_PMU_Reboot();
        }
    }

#else
    /* V2 has an independent LGS4056 and floating SoC VBUS. Do not initialize
 * the V1 internal charger or infer charge presence from its registers.
 * Preserve the existing storm-hibernate fallback. Clear its counter so a
 * later physical key wake gets a fresh boot attempt instead of re-sleeping
 * forever before the application can clear the storm counter. */
    hwp_hpsys_aon->RESERVE1 = MICBAND_GUARD_MAGIC;
    boot_uart_tx(hwp_usart1, (uint8_t *)"MBGUARD V2 KEYWAKE\n", 18);
#endif

    /* Both boards configure PA34 as wake key; only V1 also enables VBUS plug-in wakeup. */
    boot_uart_tx(hwp_usart1, (uint8_t *)"MBGUARD SLEEP\n", 14);
    /* Cut the SD NAND rail before sleeping (EnterHibernate only turns off
 * LDO2, not LDO3; a powered NAND with floating chip-select leaks current).
 * The bootloader rtconfig has no board macro, so always execute this:
 * clearing an already-off rail is a no-op. */
    HAL_PIN_Set_Analog(PAD_PA24, 1);
    HAL_PIN_Set_Analog(PAD_PA25, 1);
    HAL_PIN_Set_Analog(PAD_PA28, 1);
    HAL_PIN_Set_Analog(PAD_PA29, 1);
    HAL_PMU_ConfigPeriLdo(PMU_PERI_LDO3_3V3, false, true);
    HAL_PMU_SelectWakeupPin(0, 34 - 24);
    HAL_PMU_EnablePinWakeup(0, 2);
    HAL_PMU_EnterHibernate();
    while (1)
    {
    }
}
