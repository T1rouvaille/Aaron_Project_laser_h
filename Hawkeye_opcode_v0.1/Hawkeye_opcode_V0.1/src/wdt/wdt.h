/*
 * wdt.h
 *
 *  Created on: 2026年3月3日
 *      Author: AT403
 */

#ifndef WDT_WDT_H_
#define WDT_WDT_H_
#include "hal_data.h"
#include "debug_uart/bsp_debug_uart.h"
#include "hawkeye_config.h"
/* -----------------------------------------------------------------------
 * 公共 API
 * ----------------------------------------------------------------------- */

/**
 * @brief  初始化并启动 WDT，同时通过串口打印上次复位原因
 */
void wdt_init(void);

/**
 * @brief  喂狗，在主循环 gSystemTickFlag 分支入口每 1ms 调用一次
 */
void wdt_feed(void);

/**
 * @brief  是否为热复位（SW / WDT / IWDT / HardFault）
 * @return true=热复位（激光恢复延时拉长到 5s），false=冷复位（POR/掉电，100ms）
 */
bool wdt_is_warm_reset(void);

/**
 * @brief  主动触发软件复位（打印原因后立即复位）
 * @param  reason  错误描述字符串，可为 NULL
 */
void wdt_force_reset(const char *reason);

/**
 * @brief  复位指示脉冲：立即拉高 P212（非阻塞）
 *         检测到 WDT 复位或 HardFault 复位时调用
 */
void wdt_reset_pulse_start(void);

/**
 * @brief  复位指示脉冲：拉低 P212，在初始化流程约 30ms 后的锚点调用
 */
void wdt_reset_pulse_stop(void);


#endif /* WDT_WDT_H_ */
