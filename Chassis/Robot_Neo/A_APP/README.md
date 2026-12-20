# A_APP 应用层说明

`A_APP` 是 `Robot_Neo` 的最高层，负责应用入口、任务调度、控制策略编排与业务状态机，允许调用 `B_RobotAL`、`C_Device`、`D_Platform/OSAL`、`D_Platform/BSP`、`E_Common` 的公开 API。

## 目录结构

```text
A_APP/
├── Tasks/                  # 应用入口与任务创建/启动管理
│   ├── main.c              # 应用入口（组合根）
│   ├── app_tasks.h         # 应用任务管理接口（保持不变）
│   ├── app_start_task.c    # 启动任务与后续任务创建管理（app_xxx_task.c 命名）
├── Control/                # 控制策略、模式调度、状态机
└── Algorithm/              # 应用专属纯算法（如五连杆）
```

## 启动与任务创建流程

```text
startup_stm32h723xx.s:Reset_Handler
  -> ExitRun0Mode / SystemInit / .data+.bss / __libc_init_array
  -> A_APP/Tasks/main.c: main()
       -> Bsp_Board_Init()      # BSP 板级初始化（HAL/时钟/外设）
       -> Osal_Kernel_Init()    # osKernelInitialize
       -> App_Tasks_Init()      # 只创建启动任务 StartDefaultTask
       -> Osal_Kernel_Start()   # 启动调度器
            -> StartDefaultTask
                 -> App_CreateAllApplicationTasks()  # 创建全部后续业务任务
                 -> 全部成功后 Osal_Thread_Delete(...) 删除自身
                 -> 若创建失败：不删除自身，进入 1s 周期低负载保持
```

要点：

- `main.c` 只做组合调用，不直接包含 HAL/LL 或 FreeRTOS/CMSIS-RTOS2 头文件。
- `App_Tasks_Init()` 只创建启动任务 `StartDefaultTask`，必须在调度器启动前调用。
- `StartDefaultTask` 是**临时启动任务**：在调度器启动后负责创建所有后续应用任务，创建完成后删除自身；系统后续只保留业务任务与 FreeRTOS 空闲任务。
- 启动任务创建失败时不会删除自身，而是进入周期延时的保持循环，避免带故障继续运行或静默退出。

## 如何新增业务任务

1. 在 `A_APP/Tasks/` 下创建任务模块，源文件统一使用 `app_xxx_task.c` 命名（如 `app_chassis_task.c`、`app_comm_task.c`），实现任务入口函数：

```c
void Chassis_Task(void *argument)
{
    (void)argument;
    for (;;) {
        /* 业务处理，周期任务使用 Osal_Time_DelayUntilMs */
    }
}
```

2. 在 [app_start_task.c](Tasks/app_start_task.c) 的 `s_app_task_table` 哨兵项之前登记任务描述（名称、栈字节数、OSAL 逻辑优先级、入口、参数）：

```c
static const app_task_desc_t s_app_task_table[] = {
    { "ChassisTask", 1024u * 4u, OSAL_PRIORITY_HIGH, Chassis_Task, NULL },
    /* 其他任务... */
    { NULL, 0u, OSAL_PRIORITY_NORMAL, NULL, NULL }  /* 哨兵必须在末尾 */
};
```

3. 确认任务名、栈大小、优先级等参数集中、具名，不散落魔法数字；如需在运行时管理任务句柄，通过 `s_app_task_handles` 数组索引访问（最多 `APP_TASK_MAX_COUNT = 8` 个后续任务）。

## 层级与编码约束

- 任务创建与周期调度只允许出现在 `A_APP/Tasks`，且统一通过 OSAL 接口（`Osal_Thread_*`、`Osal_Time_*` 等）完成。
- 禁止在 `A_APP` 中包含 `FreeRTOS.h`、`cmsis_os2.h`、`stm32h7xx_hal*.h`、`stm32h7xx_ll_*.h` 或 `D_Platform/.../{Target,ThirdParty,Runtime}` 内部头文件。
- 应用层只能调用下层公开接口（`B_RobotAL`、`C_Device`、`D_Platform/OSAL`、`D_Platform/BSP`、`E_Common`），禁止反向被下层包含。
- 禁止在业务任务中直接操作寄存器、裸全局变量或未受保护的共享数据；跨任务数据交换走快照 + 指令语义，临界区统一使用 OSAL。
- 业务任务应保持非阻塞主循环；周期任务使用 `Osal_Time_DelayUntilMs` 绝对节拍延时，避免周期漂移。
