#ifndef __ROBOT_MODULE_CONFIG_H
#define __ROBOT_MODULE_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/*==================== 遥控器方案选择（互斥，编译期二选一） ====================
 * 0 = HotRC SBUS
 * 1 = DJI DR16 DBUS
 *
 * 两种遥控方案互斥，同一时刻只能存在一个。该宏同时控制：
 *   - A_APP/Tasks/app_remote_task.c 的任务逻辑与驱动头包含；
 *   - C_Device/Remote/{SBUS,DBUS}/sbus.c、dbus.c 的实现
 *     （未选中者编译为空翻译单元，不生成任何代码/符号）。
 *
 * 原因：两者共用 BSP_UART_CH_0（UART5），且 BSP UART 回调为单槽注册，
 * 若同时存在会互相覆盖回调并争抢 DMA 接收，故必须二选一。
 */
#define  USE_SBUS_OR_DBUS 0  // 0=SBUS, 1=DBUS

/* 编译期强制校验：非法取值直接报错，杜绝两者同时存在或都不存在 */
#if (USE_SBUS_OR_DBUS != 0) && (USE_SBUS_OR_DBUS != 1)
#error "USE_SBUS_OR_DBUS 只能为 0(SBUS) 或 1(DBUS)：两种遥控方案互斥，只能二选一"
#endif

/* 派生判定宏：供任务体与驱动统一使用，避免各处散落魔法数字 */
#if (USE_SBUS_OR_DBUS == 0)
#define REMOTE_USE_SBUS 1
#define REMOTE_USE_DBUS 0
#else
#define REMOTE_USE_SBUS 0
#define REMOTE_USE_DBUS 1
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ROBOT_MODULE_CONFIG_H */
