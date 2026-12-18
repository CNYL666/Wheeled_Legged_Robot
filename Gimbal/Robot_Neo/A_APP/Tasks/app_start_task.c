/**
  * @file    app_start_task.c
  * @brief   A_APP 任务启动管理：
  *          1) App_Tasks_Init 仅创建启动任务 StartDefaultTask；
  *          2) StartDefaultTask 在调度器启动后按任务表依次创建全部后续业务任务；
  *          3) 全部任务创建成功后删除启动任务自身；创建失败则保留启动任务进入休眠保持。
  * @note    仅使用 OSAL 接口，不直接包含 FreeRTOS/CMSIS-RTOS2 或 HAL/LL 头文件
  */

#include "app_tasks.h"
#include "osal_thread.h"
#include "osal_time.h"

/*==================== 启动任务参数 ====================*/
#define APP_BOOTSTRAP_TASK_NAME             "defaultTask"
#define APP_BOOTSTRAP_TASK_STACK_BYTES      (128u * 4u)
#define APP_BOOTSTRAP_TASK_PRIORITY         OSAL_PRIORITY_NORMAL
#define APP_BOOTSTRAP_ERROR_HOLD_MS         (1000u)

/*==================== 后续业务任务管理 ====================*/
#define APP_TASK_MAX_COUNT                  (8u)

typedef struct {
    const char *name;               /* 任务名（调试用） */
    uint32_t stack_size_bytes;      /* 栈大小（字节） */
    osal_priority_e priority;       /* OSAL 逻辑优先级 */
    osal_thread_entry_t entry;      /* 任务入口 */
    void *argument;                 /* 任务参数 */
} app_task_desc_t;

/*
 * 后续业务任务登记表：按创建顺序排列，以哨兵项终止。
 * TODO: 业务任务实现完成后在此登记，例如：
 *   { "ChassisTask", 1024u * 4u, OSAL_PRIORITY_HIGH, Chassis_Task, NULL },
 *   { "CommTask",    512u * 4u,  OSAL_PRIORITY_NORMAL, Comm_Task, NULL },
 * 注意：哨兵项必须保持在数组末尾，其 name/entry 均为 NULL。
 */
static const app_task_desc_t s_app_task_table[] = {
    { NULL, 0u, OSAL_PRIORITY_NORMAL, NULL, NULL }
};

/* 后续业务任务句柄表（供后续统一管理，如查询/挂起/恢复） */
static osal_thread_t s_app_task_handles[APP_TASK_MAX_COUNT];
/* 启动任务句柄（用于启动任务完成后删除自身） */
static osal_thread_t s_start_default_task_handle;

/**
  * @brief 按任务表创建全部后续应用任务
  * @return OSAL_OK 全部创建成功；否则返回首个失败任务的错误码
  */
static osal_status_e App_CreateAllApplicationTasks(void)
{
    uint32_t table_count = (uint32_t)(sizeof(s_app_task_table) / sizeof(s_app_task_table[0]));
    uint32_t created = 0u;
    uint32_t i;

    for (i = 0u; i < table_count; i++) {
        const app_task_desc_t *task = &s_app_task_table[i];
        osal_thread_config_t config = {0};
        osal_status_e status;

        /* 哨兵项：任务表结束 */
        if ((task->name == NULL) || (task->entry == NULL)) {
            break;
        }
        if (created >= APP_TASK_MAX_COUNT) {
            return OSAL_FULL;
        }

        config.name = task->name;
        config.stack_size_bytes = task->stack_size_bytes;
        config.priority = task->priority;
        config.entry = task->entry;
        config.argument = task->argument;

        status = Osal_Thread_Create(&config, &s_app_task_handles[created]);
        if (status != OSAL_OK) {
            return status;
        }
        created++;
    }

    return OSAL_OK;
}

/**
  * @brief 启动任务入口：完成后续所有任务创建后删除自身
  */
static void StartDefaultTask(void *argument)
{
    (void)argument;

    if (App_CreateAllApplicationTasks() == OSAL_OK) {
        /* 所有后续任务创建完成，删除启动任务自身 */
        (void)Osal_Thread_Delete(s_start_default_task_handle);
    }

    /* 创建失败时保留启动任务并进入低负载保持，避免系统静默异常继续运行 */
    for (;;) {
        (void)Osal_Time_DelayMs(APP_BOOTSTRAP_ERROR_HOLD_MS);
    }
}

/* FreeRTOSConfig.h 中 configUSE_IDLE_HOOK = 1 所需的空钩子 */
void vApplicationIdleHook(void)
{
}

osal_status_e App_Tasks_Init(void)
{
    osal_thread_config_t config = {0};

    config.name = APP_BOOTSTRAP_TASK_NAME;
    config.stack_size_bytes = APP_BOOTSTRAP_TASK_STACK_BYTES;
    config.priority = APP_BOOTSTRAP_TASK_PRIORITY;
    config.entry = StartDefaultTask;
    config.argument = NULL;

    return Osal_Thread_Create(&config, &s_start_default_task_handle);
}
