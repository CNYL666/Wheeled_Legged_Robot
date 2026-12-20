#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_THREAD_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_THREAD_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 线程不透明句柄 */
typedef struct osal_thread_obj *osal_thread_t;

/** 线程入口函数 */
typedef void (*osal_thread_entry_t)(void *argument);

/** 线程创建配置 */
typedef struct {
    const char *name;               /* 线程名，仅用于调试，可为 NULL */
    uint32_t stack_size_bytes;      /* 栈大小（字节） */
    osal_priority_e priority;       /* OSAL 逻辑优先级 */
    osal_thread_entry_t entry;      /* 线程入口，不能为 NULL */
    void *argument;                 /* 传给入口函数的参数 */
} osal_thread_config_t;

/**
 * @brief 创建线程（只有 A_APP/Tasks 允许调用）
 * @return OSAL_OK 成功；其它值为错误码
 */
osal_status_e Osal_Thread_Create(const osal_thread_config_t *config,
                                 osal_thread_t *out_thread);

/**
 * @brief 终止并删除线程
 */
osal_status_e Osal_Thread_Delete(osal_thread_t thread);

/**
 * @brief 挂起线程（保留资源，暂停调度）
 */
osal_status_e Osal_Thread_Suspend(osal_thread_t thread);

/**
 * @brief 恢复被挂起的线程
 */
osal_status_e Osal_Thread_Resume(osal_thread_t thread);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_THREAD_H */
