#include <key/bsp_irq_key.h>
#include <led/bsp_led.h>
#include <adc/bsp_adc.h>
#include <agt/bsp_agt_timing.h>
#include <SysTick/bsp_SysTick.h>
#include "hal_data.h"
#include "debug_uart/bsp_debug_uart.h"
#include "common_utils.h"
#include "timer_pwm.h"
#include <iic/iic.h>
#include "flash/flash.h"
#include "wdt/wdt.h"
#include "hawkeye_config.h"
#include "stats/bsp_stats.h"
#include "lvd/bsp_lvd.h"
#include <laser_safety/laser_safety.h>
#include "debug_uart/power_calibration.h"

/* ======================================================================
 *  HardFault Handler: 喂狗后软复位, 避免 WDT 粗暴复位导致 Data Flash 二次损坏
 * ====================================================================== */
void HardFault_Handler(void);
void HardFault_Handler(void)
{
    /* 简单标记: 写HardFault标志到SRAM, 下次启动可检测。
     * 放在最前面且不依赖 UART: HardFault 上下文里 uart9_send_blocking 是
     * 中断驱动(R_SCI_UART_Write + 等 TXI), TXI 中断被 HardFault(优先级-1)
     * 屏蔽 → 发不出字, 所以这里不做任何 UART 打印, 只写 SRAM 标记。 */
    *(volatile uint32_t *)0x20007FE0U = 0x48464155U;  /* "HFAU" */

    /* 喂狗: 防止 WDT 在 Flash 操作期间复位 → ECC 损坏 */
    R_WDT_Refresh(&g_wdt0_ctrl);

    /* 软复位: 比 WDT 复位更安全, 不打断 Flash 操作 */
    NVIC_SystemReset();

    while (1) { __WFI(); }
}

static uint32_t no_laser_idle_s = 0U;
static uint16_t g_calib_fail_cnt = 0;       /* 校准期间连续 I2C 读取失败计数 */
static uint16_t g_calib_timeout_cnt = 0;    /* 校准总超时计数 (50ms/次), 6s 未完成判失败 */

static int16_t acc[3];

/* IMU 校准原始采样缓冲: 三轴各 CALIBRATION_TRIALS 个, 排序去极值后求均值 */
static int16_t g_calib_buf_x[CALIBRATION_TRIALS];
static int16_t g_calib_buf_y[CALIBRATION_TRIALS];
static int16_t g_calib_buf_z[CALIBRATION_TRIALS];

extern volatile uint8_t gSystemTickFlag;   /* 1ms节拍标志 */
extern volatile int reference_voltage;
extern volatile int reference_voltage1;
extern volatile int reference_voltage2;
extern volatile uint16_t g_bat_adc_raw;

FSP_CPP_HEADER
void R_BSP_WarmStart(bsp_warm_start_event_t event);
FSP_CPP_FOOTER

/* ======================================================================
 *  静态辅助函数
 * ====================================================================== */

/** Flash 初始化并加载所有持久化数据 */
static void flash_load_all(void)
{
    if (flash_init() == FSP_SUCCESS)
    {
        /* 1. IMU 校准数据 + 校准时刻温度 (温漂补偿基准) */
        int16_t ox, oy, oz;
        if (flash_load_calibration(&ox, &oy, &oz, &g_calib_temp) == FSP_SUCCESS)
        {
            imu_offset[0] = ox;
            imu_offset[1] = oy;
            imu_offset[2] = oz;
        }

        /* 2. 参考电压 */
        int32_t front, side, horiz;
        if (flash_load_reference(&front, &side, &horiz) == FSP_SUCCESS)
        {
            reference_voltage  = (int)front;
            reference_voltage1 = (int)side;
            reference_voltage2 = (int)horiz;
        }

        /* 3. 版本信息：无数据则首次写入，版本变化则刷新 */
        flash_devinfo_t info;
        fsp_err_t dev_err = flash_load_devinfo(&info);

        if (dev_err == FSP_ERR_NOT_INITIALIZED)
        {
            flash_save_devinfo_from_config();
        }
        else if (dev_err == FSP_SUCCESS)
        {
            if (info.fw_major != HAWKEYE_VERSION_MAJOR ||
                info.fw_minor != HAWKEYE_VERSION_MINOR ||
                info.fw_patch != HAWKEYE_VERSION_PATCH ||
                info.fw_build != HAWKEYE_VERSION_BUILD)
            {
                flash_save_devinfo_from_config();
            }
        }

        /* 4. 运行统计 */
        stats_init();

        /* 5. MEMS 型号：初始化时检测一次并写入 datalog（产品一般不更换传感器） */
        flash_save_mems_model(imu_get_sensor_model());

        /* 6. 版本信息：数字化 HW/FW Rev 写入 datalog 预留区 @314-319
         *    (每次开机无条件写入, 保证重烧固件但版本未变时也刷新) */
        flash_save_rev_info();

    }
    else
    {
        /* Flash 初始化失败，统计模块仍初始化（全零数据） */
        stats_init();
    }
}

/** NTC 控制板温度保护：高温关机 + 低温标记 */
static void ntc_temp_protection_task(uint16_t ntc_adc)
{
    /* 高温模式已触发，等待闪烁完成后自动关机，不再检测温度 */
    if (gAngleMode == ANGLE_MODE_OVERHEAT) return;

    static uint16_t ntc_overheat_cnt = 0;
    static uint16_t ntc_low_temp_cnt  = 0;
    static bool     ntc_hot_latched   = false;
    static bool     ntc_cold_latched  = false;

    if (ntc_adc < NTC_OVERHEAT_THRESHOLD)
    {
        /* 高温保护: NTC ADC < 590 → >80°C */
        ntc_low_temp_cnt = 0;
        ntc_overheat_cnt++;
        if (ntc_overheat_cnt >= NTC_TEMP_CONFIRM_COUNT)
        {
            ntc_overheat_cnt = 0;
            //system_overheat_request(OVERHEAT_SOURCE_NTC_BOARD);
            /* 边沿计数: 进入高温仅计数一次, 回到正常后重新武装 */
            if (!ntc_hot_latched)
            {
                ntc_hot_latched = true;
                stats_protection_event(STATS_PROT_NTC_HOT_LASER);
            }
        }
    }
    else if (ntc_adc > NTC_LOW_TEMP_THRESHOLD)
    {
        /* 低温检测: NTC ADC > 3150 → <-7°C */
        ntc_overheat_cnt = 0;
        ntc_low_temp_cnt++;
        if (ntc_low_temp_cnt >= NTC_TEMP_CONFIRM_COUNT)
        {
            ntc_low_temp_cnt = 0;
            g_ntc_low_temp = true;
            /* 边沿计数: 进入低温仅计数一次 */
            if (!ntc_cold_latched)
            {
                ntc_cold_latched = true;
                stats_protection_event(STATS_PROT_NTC_COLD_LASER);
            }
        }
    }
    else
    {
        /* 正常温度区间 */
        ntc_overheat_cnt = 0;
        ntc_low_temp_cnt  = 0;
        /* 高温 latch 复位带滞回: ADC 需高于(阈值+回差)才重新武装, 防 80°C 附近抖动反复计数 */
        if (ntc_adc > (NTC_OVERHEAT_THRESHOLD + NTC_OVERHEAT_HYST))
        {
            ntc_hot_latched = false;
        }
        ntc_cold_latched  = false;

        /* 低温恢复: 带滞回, 需低于 (阈值 - 回差) 连续 N 次才退出 */
        static uint16_t ntc_recover_cnt = 0;
        if (g_ntc_low_temp)
        {
            if (ntc_adc < (NTC_LOW_TEMP_THRESHOLD - NTC_LOW_TEMP_HYST))
            {
                ntc_recover_cnt++;
                if (ntc_recover_cnt >= NTC_TEMP_CONFIRM_COUNT)
                {
                    ntc_recover_cnt = 0;
                    g_ntc_low_temp = false;
                }
            }
            else
            {
                ntc_recover_cnt = 0;
            }
        }
    }
}

/** 插入排序 (升序): CALIBRATION_TRIALS 规模小, 插入排序足够且无递归/额外内存开销 */
static void calib_sort_axis(int16_t *arr, uint16_t n)
{
    uint16_t i;
    for (i = 1U; i < n; i++)
    {
        int16_t key = arr[i];
        int16_t j   = (int16_t)i - 1;
        while (j >= 0 && arr[j] > key)
        {
            arr[j + 1] = arr[j];
            j--;
        }
        arr[j + 1] = key;
    }
}

/** 排序去极值均值: 去掉两端各 CALIBRATION_TRIM_SIDES 个野值, 中间求均值 */
static int16_t calib_trimmed_mean(int16_t *arr)
{
    int32_t sum = 0;
    uint16_t i;

    calib_sort_axis(arr, CALIBRATION_TRIALS);
    for (i = CALIBRATION_TRIM_SIDES; i < (CALIBRATION_TRIALS - CALIBRATION_TRIM_SIDES); i++)
    {
        sum += arr[i];
    }
    return (int16_t)(sum / (int32_t)CALIBRATION_VALID_COUNT);
}

/** IMU 校准 + 姿态更新 */
/* 开机激光恢复完成标志：key_restore_on_boot() 执行后置 true，
 * 用于把 2.4s 恒高锁定锚定到"开激光"时刻，而非上电时刻。 */
static bool laser_state_restored = false;

/* ===== 方案 3: Y/Z 轴中值滤波 (抗激光 PWM 的 EMI 尖峰) =====
 * EMI 会在 Y/Z 加速度上叠加 ±30 LSB 的瞬时尖峰, 经 max(|Y|,|Z|) 后被放大成姿态漂移。
 * 中值滤波取最近 3 个样本的中位数, 对单个野值完全免疫 (野值不会进入输出)。
 * 仅过滤 Y/Z; x 轴不过滤 (倒置是激光安全边界, 必须即时响应)。 */
static int16_t median3(int16_t a, int16_t b, int16_t c)
{
    int16_t t;
    if (a > b) { t = a; a = b; b = t; }
    if (b > c) { t = b; b = c; c = t; }
    if (a > b) { t = a; a = b; b = t; }
    return b;
}

static int16_t g_filt_y[3] = {0, 0, 0};
static int16_t g_filt_z[3] = {0, 0, 0};
static uint8_t g_filt_idx  = 0;
static uint8_t g_filt_fill = 0;

static void imu_calib_posture_task(void)
{
    /* 激光未恢复前：保持 UNCAL 且不消耗预热/锁定计数，
     * 仅空读暖机，把 2.4s 恒高锁定锚定到开激光时刻。 */
    if (!laser_state_restored)
    {
        (void)imu_get_acc(acc);
        return;
    }

    /* 上电预热: 丢弃前 N 次采样, 等待 MEMS 传感器稳定输出。
     * 期间空读一次, 既加速传感器进入稳态, 又避免把启动阶段的抖动
     * 采进校准偏移或姿态判定。 */
    static uint16_t warmup_discard = IMU_WARMUP_DISCARD;
    if (warmup_discard > 0U)
    {
        warmup_discard--;
        (void)imu_get_acc(acc);
        return;
    }

    if (g_calib_request)
    {
        /* 首次进入校准 → 仅开 H (idx=0) 开始闪烁, V1/V2 不参与校准 */
        if (!g_calib_laser_flash)
        {
            if (laser_serial_ctrl(0, true))
            {
                g_calib_laser_flash = true;
                g_calib_laser_on   = true;
                g_calib_fail_cnt    = 0;
                g_calib_timeout_cnt = 0;
            }
            /* 若 MOS 忙则等下个周期重试 */
        }
        else if (g_calib_cnt == 0)
        {
            /* 重新校准 (AT+CALIBRATION 再次发送): 同步失败计数 */
            g_calib_fail_cnt = 0;
        }

        /* 总体超时保护: 闪烁开始后每 50ms 递增, 6s 内未采满 32 次判失败,
         * 安全关激光(停闪 + EN1 断 + Flash 回写 0)避免无限闪烁烧管 */
        if (g_calib_laser_flash)
        {
            if (++g_calib_timeout_cnt >= CALIBRATION_TIMEOUT_CNT)
            {
                g_calib_laser_flash = false;
                g_calib_laser_on    = false;
                g_calib_request     = false;
                g_calib_cnt         = 0;
                laser_serial_ctrl_all(false);   /* 内部 EN1_OFF + 三路清零 + Flash 回写 0 */
                uart9_send_blocking("+RESP:CALIBRATION FAIL\r\n");
                return;
            }
        }

        if (imu_get_acc(acc) == 0)
        {
            wdt_feed();
            g_calib_fail_cnt = 0;
            g_calib_buf_x[g_calib_cnt] = acc[0];
            g_calib_buf_y[g_calib_cnt] = acc[1];
            g_calib_buf_z[g_calib_cnt] = acc[2];
            g_calib_cnt++;

            if (g_calib_cnt >= CALIBRATION_TRIALS)
            {
                wdt_feed();
                g_calib_request      = false;
                g_calib_laser_flash   = false;
                /* 校准完成：停止闪烁，设 H 亮 / V1,V2 载波 */
                gLaserOn[0] = 1;
                gLaserOn[1] = 0;
                gLaserOn[2] = 0;
                /* 同步 Flash 激光状态: 校准开始时 laser_serial_ctrl_all(true) 写入 0x07,
                 * 校准完成实际仅 H 亮, 回写 0x01 防止拔电池重上电恢复成三路全开 */
                flash_save_laser_state(0x01);
                /* 校准结束恢复调光: H 重新标记合法开启建立期, 覆盖电流爬升;
                 * V1/V2 清"曾经接通"标志 (关闭态, 防御性复位) */
                laser_opening_set(0);
                laser_was_connected_reset(1);
                laser_was_connected_reset(2);
                wdt_feed();
                set_laser1_200k_intensity(LASER_IDLE_DUTY, TIMER_PIN);
                set_laser2_200k_intensity(LASER_DEFAULT_DUTY_H, TIMER_PIN);
                set_laser3_200k_intensity(LASER_IDLE_DUTY, GPT_IO_PIN_GTIOCA);

                imu_offset[0] = calib_trimmed_mean(g_calib_buf_x);
                imu_offset[1] = calib_trimmed_mean(g_calib_buf_y);
                imu_offset[2] = calib_trimmed_mean(g_calib_buf_z);

                char msg[64];
                sprintf(msg, "+RESP:CALIB DONE X=%d Y=%d Z=%d\r\n",
                        imu_offset[0], imu_offset[1], imu_offset[2]);
                uart9_send_blocking(msg);
                wdt_feed();
                imu_get_temp(&g_calib_temp);   /* 记录校准时刻温度 (方案A 温补基准) */
                flash_save_calibration(imu_offset[0], imu_offset[1], imu_offset[2], g_calib_temp);
            }
        }
        else
        {
            /* I2C 读取失败: 累计连续失败次数 */
            g_calib_fail_cnt++;
            if (g_calib_fail_cnt >= 10)
            {
                g_calib_fail_cnt = 0;
                g_calib_cnt      = 0;
                uart9_send_blocking("+RESP:CALIBRATION RETRY\r\n");
            }
        }
    }
    else
    {
        /* 正常模式: 读取加速度并更新姿态 */
        if (imu_get_acc(acc) == 0)
        {
            wdt_feed();  /* I2C读取后喂狗 */

            /* 保存原始值用于调试打印 */
            int16_t raw_x = acc[0];
            int16_t raw_y = acc[1];
            int16_t raw_z = acc[2];

            acc[1] = (int16_t)(acc[1] - imu_offset[1]);
            acc[2] = (int16_t)(acc[2] - imu_offset[2] + IMU_Z_OFFSET_COMP);

            /* 方案 3: Y/Z 轴中值滤波抗 EMI 尖峰。
             * 前 2 个样本 (fill<3) 原样透传, 填满后输出中位数。 */
            g_filt_y[g_filt_idx] = acc[1];
            g_filt_z[g_filt_idx] = acc[2];
            g_filt_idx = (uint8_t)((g_filt_idx + 1U) % 3U);
            if (g_filt_fill < 3U)
                g_filt_fill++;
            if (g_filt_fill >= 3U)
            {
                acc[1] = median3(g_filt_y[0], g_filt_y[1], g_filt_y[2]);
                acc[2] = median3(g_filt_z[0], g_filt_z[1], g_filt_z[2]);
            }

            /* 方案 A: 温度零偏漂移补偿 (在中值滤波后的干净数据上修正 Z 零偏)。
             * Z 零偏随温度漂移约 -0.11 LSB/TMP, 用校准时刻温度作基准线性修正。 */
            if (g_calib_temp != 0x7FFF)
            {
                int16_t temp_now = 0;
                imu_get_temp(&temp_now);
                int32_t dtmp = (int32_t)temp_now - (int32_t)g_calib_temp;
                acc[2] = (int16_t)(acc[2] + (int16_t)(dtmp * TEMP_COMP_Z_X1000_ST / 1000));
            }

            /* 开激光应力阶跃补偿 (固定抬升, 与温度无关)。
             * 校准在 H 闪烁(半热)态采样, 持续亮(全热)态零偏更负约 40 LSB,
             * 激光开启时固定抬升抵消该应力阶跃。 */
            if (gLaserOn[0] || gLaserOn[1] || gLaserOn[2])
                acc[2] = (int16_t)(acc[2] + LASER_STRESS_Z_BIAS);

            posture_update(acc);

            if (g_imu_debug_enabled)
            {
                /* AT+IMUDBG=1: 8 次有效采样打印一次(约 400ms), 避免串口刷屏 */
                static uint8_t dbg_div = 0;
                if (++dbg_div >= 8U)
                {
                    dbg_div = 0;
                    int16_t temp_raw = 0;
                    imu_get_temp(&temp_raw);
                    char msg[160];
                    sprintf(msg, "+IMU:RAW=%d,%d,%d CAL=%d,%d,%d YZ=%d TMP=%d NTC=%d MODE=%d\r\n",
                            raw_x, raw_y, raw_z,
                            acc[0], acc[1], acc[2],
                            (int)g_posture_yz_angle,
                            (int)temp_raw,
                            (int)Read_ADC_Voltage_Value_NTC(),
                            (int)gAngleMode);
                    uart9_send_blocking(msg);
                }
            }
        }
    }
}

/*******************************************************************************************************************//**
 * main() is generated by the RA Configuration editor and is used to generate threads if an RTOS is used.  This function
 * is called by main() when no RTOS is used.
 **********************************************************************************************************************/
void hal_entry(void)
{
    fsp_err_t err = FSP_SUCCESS;
    R_BSP_PinAccessEnable();

    /* TODO: add your own code here */
    LED_Init();
    //system_power_on();

    /* 开机锁定开关检测：去抖确认，防止开锁/触点抖动误判关机 */
    {
        bsp_io_level_t lock_level;
        uint32_t lock_high_count = 0U;

        for (uint32_t i = 0U; i < LOCK_SW_BOOT_CONFIRM_COUNT; i++)
        {
            R_IOPORT_PinRead(&g_ioport_ctrl, BSP_IO_PORT_04_PIN_07, &lock_level);
            if (lock_level == BSP_IO_LEVEL_HIGH)
            {
                lock_high_count++;
            }
            R_BSP_SoftwareDelay(LOCK_SW_BOOT_CONFIRM_MS, BSP_DELAY_UNITS_MILLISECONDS);
        }

        if (lock_high_count == LOCK_SW_BOOT_CONFIRM_COUNT)
        {
            /* 连续 N 次读到 HIGH，锁定开关确实处于关闭位置，切断电源并软件复位 */
            LED1_OFF; LED2_OFF; LED3_OFF;
            Batt_OFF;
            Power_En_OFF;
            NVIC_SystemReset();
        }
    }
    //system_power_on();
    ADC_Init();
    Start_ADC();

    /* 开机电压采样：4 次取平均 */
    uint32_t bat_sum = 0;
    for (int i = 0; i < 4; i++)
    {
        scan_complete_flag = false;
        while (!scan_complete_flag)
        {
            wdt_feed();  /* ADC忙等待中喂狗, 防止扫描停转导致WDT复位 */
        }
        scan_complete_flag = false;
        uint16_t tmp = 0;
        R_ADC_Read(&g_adc0_ctrl, ADC_CHANNEL_9, &tmp);
        bat_sum += tmp;
    }
    uint16_t bat_adc_boot = (uint16_t)(bat_sum / 4);

    Debug_UART9_Init();

    if (bat_adc_boot < BAT_BOOT_MIN_ADC)
    {
        /* 电压不够，不维持供电，喂狗等电容放完电自然断电 */
        LED1_OFF; LED2_OFF; LED3_OFF;
        Batt_OFF;
        Power_En_OFF;
        while (1) { wdt_feed(); }
    }
    system_power_on();
    battery_state_init(bat_adc_boot);

    /* P100 同时启用 ADC AN022 和 UART RX (电池NTC温度采样) */
    R_IOPORT_PinCfg(&g_ioport_ctrl, BSP_IO_PORT_01_PIN_00,
        ((uint32_t)IOPORT_CFG_ANALOG_ENABLE | (uint32_t)IOPORT_CFG_PERIPHERAL_PIN
         | (uint32_t)IOPORT_PERIPHERAL_SCI0_2_4_6_8));

    GPT_Timing_Init();
    key_init();

    /* ==================================================================
     *  HardFault 复位检测: HardFault_Handler 在复位前写 SRAM 标记
     *  0x20007FE0 = "HFAU" (0x48464155)。软复位不清 SRAM, 此处检测并
     *  显性报告上次是否发生 HardFault, 然后清除标记避免下次误报。
     * ================================================================== */
    {
        volatile uint32_t *hardfault_mark = (volatile uint32_t *)0x20007FE0U;
        if (*hardfault_mark == 0x48464155U)
        {
            uart9_send_blocking("+RESP:LAST=HARDFAULT\r\n");
            *hardfault_mark = 0x00000000U;
            /* P212 复位指示脉冲暂时禁用：HardFault 复位不再拉高 P212 */
            //wdt_reset_pulse_start();
        }
    }

    wdt_init();

    /*
     *  idx  period  offset  用途
     *   0     10      0     按键扫描
     *   1     20      5     电源监控
     *   2     50     15     串口 + 电池电压 (相位 35ms)
     *   3     50     40     MEMS/姿态 + 电池NTC 100ms (相位 10ms)
     *   4    500     40     低频任务
     *   5   1000     50     运行统计
     */
    static const uint16_t PERIOD[] = { 10,  20,  50,  50,  500, 1000 };
    static       uint16_t CNT[]    = {  0,   5,  15,  40,   40,   50 };

    /* I2C + IMU 初始化 (自动检测 IIM42351/ICM40608) */
    i2c_master_init();
    if (imu_init(1) != 0)
    {
        system_power_off_request(POWER_OFF_REASON_I2C_FAIL);
    }

    /* 启动 GPT PWM */
    err = gpt_initialize();
    if (FSP_SUCCESS != err) { APP_ERR_TRAP(err); }
    err = gpt_start();
    if (FSP_SUCCESS != err) { APP_ERR_TRAP(err); }

    R_GPT_Start(&g_timer9_ctrl);    /* 1ms 中断 */

    /* 复位指示脉冲锚点：检测点拉高 P212 后，到这里约经过 30ms 的 I2C/IMU/GPT
     * 初始化，拉低结束脉冲（非阻塞，无忙等） */


    flash_load_all();
    wdt_reset_pulse_stop();
    /* 掉电抢救：LVD1 监测 3.3V 轨，拔电池时 NMI 写回统计（flash_init 之后才可启用） */
    lvd_powerloss_init();

    /* 光功率目标从 Flash 恢复 (AT+POWTARGET 持久化值, 未设置则用默认宏) */
    powcal_init();

    /* 启动时 控制板NTC 温度检测: 低温/高温即时生效, 不等运行期确认计数 */
    {
        uint16_t ntc_boot = Read_ADC_Voltage_Value_NTC();
        if (ntc_boot < NTC_OVERHEAT_THRESHOLD)
        {
            system_overheat_request(OVERHEAT_SOURCE_NTC_BOOT);
        }
        else if (ntc_boot > NTC_LOW_TEMP_THRESHOLD)
        {
            g_ntc_low_temp = true;
        }

        /* temp 段温度分区: 开机检测一次并初始化分区状态机 (电池包 NTC r_x100) */
        g_bat_ntc_r_x100 = bat_ntc_r_x100_calc(Read_ADC_Voltage_Value_BAT(),
                                               Read_ADC_Voltage_Value_Battery_Temp());
        stats_temp_band_init(g_bat_ntc_r_x100);
    }

    /* ==================================================================
     *  检测 UBOX 校准请求 flag
     *
     *  若 UBOX 通过 Honcho 协议写入了校准请求 flag,
     *  则在进入主循环前同步完成校准, 确保 APP 启动即处于已校准状态.
     * ================================================================== */

    if (flash_check_calib_request())
    {
        /* 清除 flag, 然后交给主循环的 imu_calib_posture_task() 执行校准 */
        flash_clear_calib_request();
        g_calib_request = true;
        //uart9_send_blocking("+RESP:BOOT CALIB REQ\r\n");
    }
    else
    {
        uart9_send_blocking("+RESP:BOOT CALIB NOT REQ\r\n");
    }

    LED1_ON; LED2_ON; LED3_ON;
    system_power_on();
    /* ==================================================================
     *  主循环：6 槽协作调度器，由 1ms 节拍驱动
     * ================================================================== */
    while (1)
    {
        if (gSystemTickFlag)
        {
            gSystemTickFlag = 0;
            wdt_feed();

            /* ---- 1ms 任务 ---- */
            key_en_delay_task_1ms();
            laser_main_loop_task();

            /* ---- 10ms 任务 ---- */
            if (++CNT[0] >= PERIOD[0])
            {
                wdt_feed();
                CNT[0] = 0;
                system_power_off_process_pending();
                key_scan_task();
                key_handle_events();
                lock_sw_read();

                /* 上电后延迟恢复激光状态 (10ms槽位)
                 *   冷复位(POR/掉电): 100ms (计数10次)
                 *   热复位(SW/WDT/HardFault): 5s (计数500次), 给激光与负载冷却 */
                static uint16_t restore_delay_10ms   = 0;
                if (!laser_state_restored)
                {
                    restore_delay_10ms++;
                    if (restore_delay_10ms >= (wdt_is_warm_reset() ? 500 : 10))
                    {
                        key_restore_on_boot();
                        laser_state_restored = true;
                    }
                }
            }

            /* ---- 20ms 任务: NTC 温度保护 ---- */
            if (++CNT[1] >= PERIOD[1])
            {
                wdt_feed();
                CNT[1] = 0;
                ntc_temp_protection_task(Read_ADC_Voltage_Value_NTC());
            }

            /* ---- 50ms 槽A (相位35ms): 串口 + 电池电压 ---- */
            if (++CNT[2] >= PERIOD[2])
            {
                wdt_feed();
                CNT[2] = 0;
                Debug_UART9_ProcessReceivedData();
                battery_voltage_task();
            }

            /* ---- 50ms 槽B (相位10ms): MEMS/姿态 + 电池NTC ---- */
            if (++CNT[3] >= PERIOD[3])
            {
                wdt_feed();
                CNT[3] = 0;
                imu_calib_posture_task();

                /* 电池 NTC 检测: 每 100ms (2×50ms) 一次 */
                static uint16_t bat_ntc_100ms_cnt = 0;
                if (++bat_ntc_100ms_cnt >= 2)
                {
                    bat_ntc_100ms_cnt = 0;
                    battery_temp_check();
                }
            }

            /* ---- 500ms 任务: 电池 LED ---- */
            if (++CNT[4] >= PERIOD[4])
            {
                wdt_feed();
                CNT[4] = 0;
                battery_led_task();
            }

            /* ---- 1000ms 任务 ---- */
            if (++CNT[5] >= PERIOD[5])
            {
                wdt_feed();
                CNT[5] = 0;
            }

            /* ---- 按秒统计 + 无激光超时关机 ---- */
            if (stats_tick_pending())
            {
                static uint16_t save_heartbeat_s = 0;

                wdt_feed();
                stats_tick_1s((const uint8_t *)gLaserOn,
                              (uint8_t)gAngleMode,
                              battery_is_low_blink(),
                              g_bat_ntc_r_x100);

                /* 心跳落盘：每 30min 写一次统计，减少拔电池丢数据。
                 * 写 Data Flash 不关中断，不会冻结 GPT9 → 激光不闪。 */
                if (++save_heartbeat_s >= 1800)
                {
                    save_heartbeat_s = 0;
                    flash_save_stats(stats_get_ptr());
                }

                if (gAngleMode != ANGLE_MODE_OVERHEAT)
                {
                    if (!gLaserOn[0] && !gLaserOn[1] && !gLaserOn[2])
                    {
                        no_laser_idle_s++;
                        if (no_laser_idle_s >= NO_LASER_POWEROFF_S)
                            system_power_off_request(POWER_OFF_REASON_IDLE_TIMEOUT);
                    }
                    else
                    {
                        no_laser_idle_s = 0U;
                    }
                }
            }
        }
        else
        {
            wdt_feed();  /* 后备喂狗: 定时器停转时防止WDT复位 */
        }
    }

#if BSP_TZ_SECURE_BUILD
    /* Enter non-secure code */
    R_BSP_NonSecureEnter();
#endif
}


/*******************************************************************************************************************//**
 * This function is called at various points during the startup process.  This implementation uses the event that is
 * called right before main() to set up the pins.
 *
 * @param[in]  event    Where at in the start up process the code is currently at
 **********************************************************************************************************************/
void R_BSP_WarmStart(bsp_warm_start_event_t event)
{
    if (BSP_WARM_START_RESET == event)
    {
#if BSP_FEATURE_FLASH_LP_VERSION != 0
        /* Enable reading from data flash. */
        R_FACI_LP->DFLCTL = 1U;
        /* Would normally have to wait tDSTOP(6us) for data flash recovery. Placing the enable here, before clock and
         * C runtime initialization, should negate the need for a delay since the initialization will typically take more than 6us. */
#endif
    }

    if (BSP_WARM_START_POST_C == event)
    {
        /* C runtime environment and system clocks are setup. */
        /* Configure pins. */
        R_IOPORT_Open (&IOPORT_CFG_CTRL, &IOPORT_CFG_NAME);

#if BSP_CFG_SDRAM_ENABLED
        /* Setup SDRAM and initialize it. Must configure pins first. */
        R_BSP_SdramInit(true);
#endif
    }
}

#if BSP_TZ_SECURE_BUILD

FSP_CPP_HEADER
BSP_CMSE_NONSECURE_ENTRY void template_nonsecure_callable ();

/* Trustzone Secure Projects require at least one nonsecure callable function in order to build (Remove this if it is not required to build). */
BSP_CMSE_NONSECURE_ENTRY void template_nonsecure_callable ()
{

}
FSP_CPP_FOOTER

#endif
