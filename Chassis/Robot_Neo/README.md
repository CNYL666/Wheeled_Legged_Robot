# Robot_Neo 架构设计说明

本文档描述 `Robot_Neo` 的分层结构、依赖规则、OS/BSP 抽象约束，以及全局变量和宏的使用规范。

## 1. 设计目标

- **单向依赖**：只允许高层调用低层 API，任何层都不得反向依赖上层。
- **同级解耦**：同一层允许包含多个平级子域，但同层子域之间禁止相互调用。
- **平台隔离**：OS 能力统一经 `OSAL` 获取，硬件外设统一经 `BSP` 获取，业务与驱动不直接接触 FreeRTOS 或 STM32 HAL/LL。
- **集中配置**：板级资源映射放在 BSP，板级资源映射之外的功能开关、机构参数、控制参数统一放在 `E_Common/Config`。
- **可测试、可替换**：纯算法不依赖 RTOS 与外设；更换 RTOS 只改 OSAL Port，更换 MCU/板卡只改 BSP Port 与 Board。

## 2. 目录结构与层级

```text
Robot_Neo/
├── A_APP/                              # A 应用层（最高层）
│   ├── Tasks/                          # 任务入口与周期调度（含 main.c、app_tasks.h、app_start_task.c）
│   ├── Control/                        # 控制策略、模式调度、状态机
│   └── Algorithm/                      # 应用专属纯算法（如五连杆）
├── B_RobotAL/                          # B 机器人硬件功能抽象层（FAL）
│   └── HipMotor / WheelMotor / Attitude / Remote / Communication
├── C_Device/                           # C 设备/协议驱动层
│   ├── Actuator/                       # 电机协议驱动
│   ├── Sensor/                         # 传感器驱动
│   ├── Remote/                         # 遥控接收驱动（DBUS / SBUS，编译期互斥二选一）
│   ├── Bus/                            # CAN/RS485 等总线协议与路由（CanRouter / RS485）
│   ├── Terminal/                       # 调试终端
│   └── Communication/                  # 云台-底盘通信端口
├── D_Platform/                         # D 平台抽象层（OSAL/BSP 两个平级子域）
│   ├── OSAL/                           # OS 抽象域
│   │   ├── Interface/                  # osal_* 公共接口（含 osal_kernel.h）
│   │   ├── Src/
│   │   ├── Config/                     # FreeRTOSConfig.h
│   │   └── Port/FreeRTOS/              # OSAL 的 FreeRTOS/CMSIS-RTOS2 适配实现
│   │       ├── osal_*_freertos.c/.h
│   │       ├── Runtime/                # syscalls.c、sysmem.c
│   │       └── ThirdParty/FreeRTOS/    # 原 Middlewares/Third_Party/FreeRTOS
│   └── BSP/                            # BSP 抽象域
│       ├── Interface/                  # bsp_* 公共接口（含 bsp_board.h）
│       ├── Board/                      # 引脚、外设实例、DMA/中断资源映射
│       ├── Src/
│       └── Port/STM32H7/               # STM32H7 平台适配实现
│           ├── bsp_*_port.c/.h         # GPIO/CAN/UART/SPI/PWM/DMA 适配
│           ├── IRQ/                    # 中断入口 bsp_irq_port.c、禁用的 stm32h7xx_it.c
│           ├── Target/                 # 原 Core 硬件相关部分
│           │   ├── Inc/                # main.h、外设头、HAL 配置头
│           │   ├── Src/                # 外设初始化、MSP、时基、系统、bsp_board_port.c
│           │   └── Startup/            # startup_stm32h723xx.s、STM32H723XG_FLASH.ld
│           └── ThirdParty/             # 原 Drivers/STM32H7xx_HAL_Driver
└── E_Common/                           # E 公共基础层（最底层）
    ├── Config/                         # 统一配置入口
    ├── Algorithm/                      # 通用纯算法（积分器/滤波/EKF 等）
    ├── Protocol/                       # 通信帧定义与编解码
    ├── Utils/                          # 环形缓冲、错误码、断言等
    └── ThirdParty/CMSIS/               # 原 Drivers/CMSIS（共享第三方头文件）
```

### 各层职责

| 层 | 职责 | 典型内容 |
|---|---|---|
| `A_APP` | 业务编排、任务调度、控制策略与状态机 | 1ms 控制任务、平衡/速度/转向策略、跳跃状态机 |
| `B_RobotAL` | 对机器人功能部件做统一抽象，隔离“机构语义”与“设备协议” | 髋/轮电机 HAL、姿态 HAL、遥控归一化 HAL、底盘通信服务 |
| `C_Device` | 具体芯片/电机协议的收发、解析、组帧，不包含应用业务策略 | DM8009P、Unitree8010、BMI088、SBUS/DBUS、CAN Router、RS485、Terminal |
| `D_Platform/OSAL` | 线程、互斥量、信号量、队列、事件、时间与临界区抽象 | `osal_thread_*`、`osal_mutex_*`、`osal_time_*` |
| `D_Platform/BSP` | 板级资源与外设外设抽象，屏蔽具体 MCU/引脚/寄存器 | `bsp_gpio_*`、`bsp_can_*`、`bsp_uart_*`、`board_*` |
| `E_Common` | 与硬件和 OS 无关的公共能力 | 纯数学算法、协议帧定义、配置、工具宏/错误码 |

> `D_Platform` 是层名，只包含 `OSAL` 与 `BSP` 两个**平级抽象子域**，二者不是上下级关系。原 `Core/Drivers/Middlewares` 不是作为额外层，而是按职责拆分：硬件初始化/启动/链接脚本归入 `D_Platform/BSP/Port/STM32H7/Target`，FreeRTOS 与运行时归入 `D_Platform/OSAL/Port/FreeRTOS/{ThirdParty,Runtime}`，HAL 驱动归入 `D_Platform/BSP/Port/STM32H7/ThirdParty`，共享 CMSIS 头归入最底层 `E_Common/ThirdParty/CMSIS`，应用入口与任务初始化归入 `A_APP/Tasks`。上表层（`A_APP`、`B_RobotAL`、`C_Device`）只能调用 `D_Platform/OSAL` 与 `D_Platform/BSP` 的 Interface API，禁止直接包含或调用 `Target`、`Runtime`、`ThirdParty` 中的内部头文件和 API。

### C_Robot_MOD 移植状态（适配 + 可编译，不实装）

参考工程 `Z_Reference/Robot/C_Robot_MOD` 已按本文件分层规则完整移植；`Robot_IMU` 沿用此前已实装版本，未重复移植。移植后各模块落位与实装状态：

| 模块 | 落位 | 状态 |
|---|---|---|
| 髋关节电机 HAL | `B_RobotAL/HipMotor/robot_hal_hip_motor.*` | 被动库，未实装 |
| 轮毂电机 HAL | `B_RobotAL/WheelMotor/robot_hal_wheel_motor.*` | 被动库，未实装 |
| 遥控器 HAL | `B_RobotAL/Remote/robot_hal_remote.*` | 被动库，未实装 |
| 通信帧 HAL | `B_RobotAL/Communication/robot_hal_communication.*` | 被动库，未实装 |
| CAN 路由 | `C_Device/Bus/CanRouter/can_router.*`、`can1_router.*`、`can2_router.*` | 被动库，未实装 |
| RS485 驱动 | `C_Device/Bus/RS485/rs485_driver.*` | 被动库，未实装 |
| DBUS / SBUS（互斥） | `C_Device/Remote/{DBUS, SBUS}/dbus.*`、`sbus.*` | 被动库，未实装；由 `USE_SBUS_OR_DBUS` 编译期二选一，未选中者为空翻译单元、无代码无符号 |
| Terminal | `C_Device/Terminal/terminal.*` | 被动库，未实装 |
| 两电机驱动 | `C_Device/Actuator/{DM8009P, Unitree8010}/*_driver.*` | 被动库，未实装 |
| 通信端口 | `C_Device/Communication/communication_port.*` | 被动库，未实装 |
| 5 个任务体 | `A_APP/Tasks/app_{dm8009p,unitree,remote,terminal,communication}_task.c` | **仅声明、未注册** |

适配约定：
- 原 `osThreadNew` / `osKernelGetState` 等线程创建一律移除，`*_Init()` 只建 OSAL 同步对象、注册 BSP 回调；周期体拆为 `*_PollOnce()` 由任务体调用。
- 原 `osSemaphore*` / `osMutex*` / `osKernelLock*` / `taskENTER_CRITICAL` 改为 OSAL 信号量、互斥量与临界区；`HAL_UART_*` / `HAL_GPIO_*` / `fdcan.h` / `usart.h` 改为 BSP 接口。
- 原跨层 `extern` 全局帧/容器/通道数组改为 B 层 `ReadAll`/`ReadSnapshot` 快照与 `Port_Update` 灌入 API。
- 遥控方案**互斥、只能存在一个**：原 `app_sbus_task.c` / `app_dbus_task.c` 合并为单一 `app_remote_task.c`（`Remote_Task`）。`E_Common/Config/module_config.h` 的 `USE_SBUS_OR_DBUS`（0=SBUS，1=DBUS，非法值 `#error`）派生 `REMOTE_USE_SBUS` / `REMOTE_USE_DBUS`，同时控制任务体的驱动头包含/门限分支与 `sbus.c`、`dbus.c` 的实现包裹；未选中驱动编译为空翻译单元，最终 obj 中只存在一套 `Sbus_*` 或 `Dbus_*` 符号。两者共用 `BSP_UART_CH_0`（UART5）且 BSP UART 回调为单槽，故必须二选一。
- 当前 `s_app_task_table` 仍只有 `ImuTask`；上述 5 个任务体在 `app_tasks.h` 声明但不注册、启动流程不调用其初始化。未来实装须由 `A_APP` 统一经 OSAL 注册。

## 3. 依赖与调用规则

### 3.1 允许的调用方向

按 `A → B → C → D_Platform → E_Common` 方向，高层可调用任意低层 API，也允许跨层调用。

| 当前层 / 子域 | 允许调用 | 禁止调用 |
|---|---|---|
| `A_APP` | `B_RobotAL`、`C_Device`、`D_Platform/OSAL`、`D_Platform/BSP`、`E_Common` | — |
| `B_RobotAL` | `C_Device`、`D_Platform/OSAL`、`D_Platform/BSP`、`E_Common` | `A_APP` |
| `C_Device` | `D_Platform/OSAL`、`D_Platform/BSP`、`E_Common` | `A_APP`、`B_RobotAL` |
| `D_Platform/OSAL` | `E_Common` | `A_APP`、`B_RobotAL`、`C_Device`、`D_Platform/BSP` |
| `D_Platform/BSP` | `E_Common` | `A_APP`、`B_RobotAL`、`C_Device`、`D_Platform/OSAL` |
| `E_Common` | 标准 C 库、纯数学库 | 任何其他 Robot_Neo 层 |

### 3.2 编译期与运行期约束

- **头文件只能被同层或上层包含**：低层头文件不得 `#include` 上层头文件。
- **同层禁止互调**：`D_Platform/OSAL` 与 `D_Platform/BSP` 之间不得互相包含头文件或调用函数。
- **低层通知上层**：
  - 优先使用“低层维护状态/环形缓冲 + 上层轮询读取”；
  - 或由低层在自身接口中定义抽象回调类型，由上层注入函数指针；
  - 低层不得直接引用上层符号或上层头文件。
- **依赖倒置**：BSP/OSAL 的 `Interface` 中只暴露自身抽象类型，不暴露上层类型，也不暴露 FreeRTOS/HAL/LL 类型。
- **禁止反向包含**：不允许为了“方便”让 C 层包含 B 层头文件、B 层包含 A 层头文件。
- **禁止跨层直接访问数据**：跨模块数据交互必须走接口函数，而不是 `extern` 其他模块变量。

## 4. OSAL 抽象规则（D_Platform/OSAL）

- 业务与平台适配代码中，只有 `D_Platform/OSAL/Port/FreeRTOS` 允许包含：
  - `FreeRTOS.h`
  - `task.h`
  - `cmsis_os2.h`
  等 RTOS 相关头文件。
- 上层统一使用 `osal_*` 接口：
  - 内核启动：`Osal_Kernel_Init`、`Osal_Kernel_Start`（`osal_kernel.h`）
  - 线程：`Osal_Thread_*`（`osal_thread.h`）
  - 互斥量/信号量：`Osal_Mutex_*`、`Osal_Semaphore_*`
  - 队列/事件：`Osal_Queue_*`、`Osal_Event_*`
  - 时间/延时：`Osal_Time_*`（`osal_time.h`）
  - 临界区：`Osal_Critical_*`
- `OSAL/Interface` 中不得出现 `osThreadId_t`、`osMutexId_t` 等内核类型，需使用 OSAL 自定义的不透明句柄。
- **任务创建归属**：只有 `A_APP/Tasks` 允许通过 OSAL 创建线程和设置周期调度；`B_RobotAL`、`C_Device`、`D_Platform` 均为被动库，不得内部创建隐藏任务。
- 中断上下文与任务上下文使用不同的 API 形态（如 `osal_*_from_isr` / `osal_*`），不得在 ISR 中调用可能阻塞的 OSAL 接口。
- 时间单位在接口命名中明确（如 `_ms`、`_ticks`），禁止混用。

## 5. BSP 抽象规则（D_Platform/BSP）

- 业务与平台适配代码中，只有 `D_Platform/BSP/Port/STM32H7`（含其 `Target/` 与 `ThirdParty/STM32H7xx_HAL_Driver/`）允许包含 `stm32h7xx_hal*.h`、`stm32h7xx_ll_*.h`；共享的 CMSIS 设备/核心头位于最底层 `E_Common/ThirdParty/CMSIS`，允许 OSAL/BSP Port 作为向下依赖包含，但上表层禁止包含。`Platform` 顶级目录已移除。
- 上层只使用 `bsp_*` 接口和逻辑通道 ID（例如 `BSP_CAN_CH_MOTOR`、`BSP_UART_CH_TERMINAL`），禁止直接操作 `GPIOx`、`GPIO_PIN_x`、寄存器或外设实例。
- **板级资源映射集中在 `D_Platform/BSP/Board`**：
  - 引脚复用、上下拉、速度/电平配置
  - 外设实例与逻辑通道对应关系
  - DMA 通道、中断优先级、时钟配置
- `BSP/Interface` 中不得出现 `GPIO_TypeDef*`、`FDCAN_HandleTypeDef*` 等 HAL/LL 类型，使用 BSP 自定义句柄或整数通道 ID。
- **BSP 不依赖 OSAL**：BSP 内部不使用任务、互斥量、信号量、`osal_delay` 等 OS 语义；需要临界区时使用 BSP 自身的原子/无锁设计，或由上层通过 OSAL 保护。
- 中断回调与中断分发统一放在 `D_Platform/BSP/Port/STM32H7/IRQ`：
  - ISR 中只做短小处理：清标志、读取数据到 BSP 缓冲、置状态位；
  - 不在 ISR 中直接调用 `A_APP`/`B_RobotAL`/`C_Device` API；
  - 不在 ISR 中阻塞等待。
- 原 `Core/`、`Drivers/`、`Middlewares/` 已按职责拆分到各层，不存在顶层 `Platform/`：
  - `Core` 硬件部分（外设初始化、MSP、时基、系统文件、启动文件、链接脚本、`bsp_board_port.c`）→ `D_Platform/BSP/Port/STM32H7/Target`
  - `Core` 的应用入口与任务 → `A_APP/Tasks`（`main.c` 只调用 `Bsp_Board_Init`、`Osal_Kernel_Init`、`App_Tasks_Init`、`Osal_Kernel_Start`；`App_Tasks_Init` 只创建启动任务 `StartDefaultTask`，其余业务任务由 `StartDefaultTask` 按任务表统一创建后删除自身，详见 [A_APP/README.md](A_APP/README.md)）
  - `Core` 的 FreeRTOS 配置与运行时 → `D_Platform/OSAL/Config/FreeRTOSConfig.h`、`D_Platform/OSAL/Port/FreeRTOS/Runtime`
  - `Core` 的中断文件 → `D_Platform/BSP/Port/STM32H7/IRQ`（`stm32h7xx_it.c` 整体注释禁用，`stm32h7xx_it.h` 保留在 IRQ）
  - `Middlewares` 的 FreeRTOS → `D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS`
  - `Drivers` 的 HAL/LL → `D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver`
  - `Drivers` 的 CMSIS → `E_Common/ThirdParty/CMSIS`（共享第三方头文件依赖，仅允许向下引用）
- 工程已脱离 `.ioc` 与 CubeMX 代码生成流程，平台初始化、外设配置、HAL/LL/FreeRTOS 源码均作为普通源码纳入版本管理；禁止再通过 CubeMX 重新生成覆盖 `Robot_Neo` 下的文件。
- 顶层 `CMakeLists.txt` 的 `SCAN_AUTO_DIRS` 已启用业务层 `A_APP/B_RobotAL/C_Device/E_Common`，扫描宏自动排除 `/(Vendor|ThirdParty|Target|Runtime)/` 目录；`D_Platform` 全部源码与平台第三方/启动代码由 `cmake/stm32cubemx/CMakeLists.txt` 显式引用，禁止重复扫描整棵目录树。

### 5.1 平台代码与中断入口约束

- 所有 Cortex 异常与 STM32H7 外设中断入口统一位于 `D_Platform/BSP/Port/STM32H7/IRQ/bsp_irq_port.c`。
- `D_Platform/BSP/Port/STM32H7/IRQ/stm32h7xx_it.c` 保持整体注释/禁用状态，且不加入 CMake 编译源列表；禁止在其中重新启用任何中断处理函数，避免与 `bsp_irq_port.c` 重复定义 `*_IRQHandler`。
- 新增中断入口统一补充到 `D_Platform/BSP/Port/STM32H7/IRQ/bsp_irq_port.c`（并包含同目录 `stm32h7xx_it.h` 原型声明），并同步使能对应外设与 NVIC 中断。
- 修改平台外设配置时直接修改 `D_Platform/BSP/Port/STM32H7/Target/Src` 中的初始化代码；`tim.c` 的 `USER CODE` 区块保留 TIM3/TIM12 分频与重装值覆盖，防止生成逻辑差异影响 PWM 参数。
- `D_Platform/OSAL/Config/FreeRTOSConfig.h` 中 `CMSIS_device_header` 依赖的 `stm32h7xx.h` 来自 `E_Common/ThirdParty/CMSIS/Device/ST/STM32H7xx/Include`，属于底层共享第三方头文件，不得包含任何业务层头文件。

### 5.2 启动链路与中断链路

- **启动链路**：
  `startup_stm32h723xx.s:Reset_Handler`
  → `ExitRun0Mode` / `SystemInit`
  → `.data` 拷贝 / `.bss` 清零
  → `__libc_init_array`
  → `A_APP/Tasks/main.c:main()`
  → `Bsp_Board_Init()`（`bsp_board.h` 声明，`BSP/Port/STM32H7/Target/Src/bsp_board_port.c` 实现：`HAL_Init`、`SystemClock_Config`、各 `MX_*_Init`）
  → `Osal_Kernel_Init()`（`osKernelInitialize`）
  → `App_Tasks_Init()`（仅通过 `Osal_Thread_Create` 创建启动任务 `StartDefaultTask`）
  → `Osal_Kernel_Start()`（`osKernelStart`）
  → `StartDefaultTask` 调度器启动后按 `s_app_task_table` 创建全部后续业务任务
  → 全部创建成功后调用 `Osal_Thread_Delete` 删除启动任务自身（失败则保持延时循环）。
- `main.c` 不直接包含 HAL/LL 或 FreeRTOS/CMSIS-RTOS2 头文件；`app_start_task.c` 只使用 OSAL 接口（任务源文件统一按 `app_xxx_task.c` 命名，`app_tasks.h` 作为任务管理接口保持不变）；原 `HAL_TIM_PeriodElapsedCallback`、`Error_Handler`、`SystemClock_Config` 已收口到 `bsp_board_port.c`。应用层任务新增规范见 [A_APP/README.md](A_APP/README.md)。
- **中断链路**：
  - Cortex 异常：`NMI/HardFault/MemManage/BusFault/UsageFault/DebugMon` 位于 `D_Platform/BSP/Port/STM32H7/IRQ/bsp_irq_port.c`；
  - 外设中断：`DMA1_Stream0~7`、`DMA2_Stream0~4`、`USART1/2/3`、`UART5/7`、`USART10`、`FDCAN1/2_IT0/IT1`、`SPI2`、`TIM7` 均在该文件定义并转发到 BSP/OSAL 分发或 HAL 公共中断处理函数；
  - `SVC_Handler` / `PendSV_Handler` 由 FreeRTOS Port 宏映射产生，`SysTick_Handler` 由 `cmsis_os2.c` 提供，HAL 时基使用 TIM7；
  - `EXTI15_10` 当前未使能 NVIC 且无中断入口；若启用 BMI088 外部数据就绪中断，需在 `bsp_irq_port.c` 增加 `EXTI15_10_IRQHandler` 并使能对应 NVIC；
  - 外设初始化/驱动源码中使能的 NVIC 中断必须与 `bsp_irq_port.c` 中的入口一一对应。

## 6. 全局变量规则

### 6.1 基本原则

- **能不用全局就不用全局**：模块内部状态优先放在模块实例或 `static` 变量中。
- **头文件禁止定义变量**：头文件中不得写 `int x;` 这类变量定义，避免多重定义；公共接口通过函数声明表达。
- **默认文件作用域私有**：只在本 `.c` 使用的变量必须加 `static`，命名为 `s_<模块名>_<含义>`。
- **跨模块唯一共享实例**：确需全局唯一实例时，在对应的 `.c` 中定义并命名为 `g_<层/模块>_<含义>`，头文件不直接暴露该变量，而是通过 `Read/Write/Get/Set` 函数访问。
- **单写者原则**：每个全局共享数据只允许一个职责明确的写入端（如 HAL 容器只由对应 Port/服务更新），避免多处写入难以追踪。
- **快照读取**：跨任务/跨层共享的数据通过 `ReadAll`/`ReadSnapshot` 这类接口一次性拷贝读取，返回数据副本而不是返回内部指针。
- **仅调试观测变量可局部放开**：为调试器在线观察保留的全局量需在定义处注释说明用途，并尽量集中；不得被业务代码作为隐式通道读写。

### 6.2 禁止事项

- 禁止在头文件中定义非 `const` 全局变量，或使用 `#define` 伪装全局可变状态。
- 禁止 `extern` 引用其他层的内部变量；跨层只能调用公开接口。
- 禁止在任务和中断之间共享无保护的普通全局变量；必须使用：
  - 中断安全环形缓冲；
  - `volatile` 标志位 + 内存序/临界区；
  - 或 OSAL 提供的同步对象。
- 禁止使用未命名的大块全局数组传递临时数据；缓冲应归属具体模块，由接口申请/释放或由调用方传入。
- 禁止在多个 `.c` 中定义同名全局变量，或依赖 `COMMON` 弱符号合并。

### 6.3 初始化与内存

- 全局容器默认零初始化（BSS），不写依赖运行期地址的非常量初始化。
- 初始化逻辑集中在显式 `Init()` 函数中，要求幂等、可重入检查（重复调用不重复创建资源），失败返回错误码。
- 全局缓冲区大小由 `E_Common/Config` 宏或常量统一给出，禁止在模块内部散落裸数字。

#### 串口 DMA 可访问 RAM 区与每设备独立缓冲

STM32H7 的 DMA1/DMA2 **无法访问 DTCMRAM**（`0x20000000`，默认 `.data`/`.bss` 所在区），因此链接脚本 `Target/Startup/STM32H723XG_FLASH.ld` 显式定义输出段：

```text
.ramD1_mem (NOLOAD) : ALIGN(32) { ... } > RAM_D1   /* 0x24000000, 320K AXI SRAM */
```

并给出 `__ramD1_mem_start__`/`__ramD1_mem_end__`/`__ramD1_mem_size`/`__ramD1_mem_limit` 与 `ASSERT` 防止溢出；`KEEP()` 保证 `--gc-sections` 不回收。CubeMX 源工程 `Wheel_Leg_Robot_Chassis/STM32H723XG_FLASH.ld` 与本脚本保持同步。

代码侧由 `D_Platform/BSP/Interface/bsp_uart.h` 的 `BSP_UART_DMA_BUFFER` 统一表达 `__attribute__((section(".ramD1_mem"), aligned(32)))`（32 字节 = D-Cache line），**每个串口设备各自声明独立的静态缓冲区**，禁止共享或留在普通 `.bss`：

| 串口设备 | 通道 / 外设 | 独立静态缓冲 |
|---|---|---|
| SBUS 遥控 | `CH_0` / UART5 | `sbus.c: s_dma_buf[128]` |
| DBUS 遥控 | `CH_0` / UART5 | `dbus.c: s_dma_buf[64]`（与 SBUS 编译期互斥） |
| 调试终端 | `CH_2` / USART1 | `terminal.c: s_terminal_uart1`（含 `dma_rx_buf[128]`、`tx_print_buf[512]`） |
| Unitree 轮毂电机（经 RS485） | `CH_4` / USART3 | `unitree_driver.c: s_tx_buf` / `s_rx_buf` |

> 注：`communication_port.c` 与 `dm8009p_driver.c` 的 `s_tx_buf`/`s_rx_buf` 走 CAN Router，不经 UART DMA，故仍留在 `.bss`（DTCMRAM）。若启用 D-Cache，DMA 前后需 `SCB_Clean/InvalidateDCache_by_Addr` 或用 MPU 将本区配置为 non-cacheable。

## 7. 宏规则

### 7.1 集中管理与分类

- **功能开关与可调参数**统一放在 `E_Common/Config/`，例如 `robot_config.h`、`chassis_parameter.h`、`module_config.h`，各模块只引用不重复定义。
- **硬件引脚/外设资源映射**只放在 `D_Platform/BSP/Board/`，不得出现在业务层或通用配置中。
- **同一物理常量必须单一来源**：如减速比、几何尺寸、协议长度、超时时间等只能定义一处，其他地方引用该定义；禁止在两个文件里各写一份数值。
- 禁止在 `.c` 正文中出现未命名的“魔法数字”，至少以具名宏/枚举/`static const` 表达其含义。

### 7.2 命名与书写规范

- 宏名统一为大写字母加下划线，并带模块前缀，避免全局命名冲突，例如 `CHASSIS_HIP_KP_DEFAULT`、`BSP_CAN_CH_MOTOR`。
- 禁止使用过于通用的宏名，如 `MAX`、`MIN`、`SIZE`、`DEBUG`、`ENABLE`。
- 表达式宏必须给参数和整体加括号：`#define XXX(a) ((a) + 1U)`；避免参数带副作用。
- 多语句宏使用 `do { ... } while (0)` 包裹。
- 纯数值常量优先使用 `enum` 或 `static const`；只有需要预处理条件编译或跨编译单元作为配置表达式时才用 `#define`。
- 类型相关的常量带明确后缀（`U`、`UL`、`f`），避免隐式类型转换和浮点精度告警。
- 头文件保护宏使用唯一且不与标准库冲突的形式，例如 `ROBOT_NEO_<模块>_<文件>_H`，不要使用以下划线开头的保留标识符。

### 7.3 使用边界

- `#if` / `#ifdef` 仅用于配置裁剪、平台选择、调试开关等编译期条件，不用来表达业务运行逻辑。
- 宏定义尽量放在 `.c` 或私有头文件中；只将确实需要对外可见的接口宏放入公共头文件。
- 禁止在头文件中通过宏重定义已有函数、类型或标准库符号。
- 禁止使用宏隐藏控制流或副作用；能用 `static inline` 函数表达且需要类型检查的，优先函数形式。
- 公共头文件不得依赖某个 `.c` 中定义的宏状态。
- 修改配置宏后应保证所有层仍能独立编译，不允许某层通过定义同名宏覆盖另一层的配置语义。

## 8. 头文件与文件组织规则

- 每个模块对外只暴露必要的公共头文件（`Interface/` 或模块目录内 `xxx.h`），内部实现细节放 `.c` 或私有头文件。
- 头文件必须自包含：包含自身声明所需的全部头文件，并有唯一保护宏。
- 公共头文件中禁止出现 FreeRTOS、HAL/LL 的类型和头文件，必须使用抽象类型/不透明句柄。
- 源文件命名与主要模块一致，建议统一使用小写加下划线或统一风格，不混用多种命名风格。
- 一个 `.c` 只承担一个清晰职责；若出现多个独立职责，拆分子模块而不是无限增长单文件。
- 函数命名带模块/层语义前缀（如 `HAL_HipMotor_ReadAll`、`Bsp_Can_Send`、`Osal_Thread_Create`），类型名以 `_t` 结尾，枚举名以 `_e` 结尾。

## 9. 任务、并发与安全规则

- 任务创建、周期调度只允许出现在 `A_APP/Tasks`，周期任务使用绝对节拍延时接口，避免周期漂移。
- 跨层数据交换采用“快照读取 + 指令影子区 + 提交/Flush”模式：
  - 上层只写影子指令，不直接组帧；
  - 低层在统一提交点读取并下发；
  - 一次读取/提交尽量保持同一时间点一致性。
- 临界区统一通过 `OSAL` 获取，禁止业务代码直接操作内核锁或关中断。
- 初始化接口幂等，并检查依赖资源（调度器状态、外设句柄、堆内存）是否就绪。
- 涉及电机、执行器的输出必须有安全默认值；通信超时、传感器离线、控制帧失效时应能进入阻尼/锁定等安全状态。
- 错误码统一在 `E_Common/Utils` 定义，所有接口返回错误码时必须检查，不得静默忽略失败。
- 断言用于捕获编程错误；对外部输入、总线数据和通信帧必须做边界与有效性校验。

## 10. 新增模块检查清单

- [ ] 新文件放在正确层级，未向上层包含头文件
- [ ] 公共头文件中没有 FreeRTOS/HAL/LL 类型
- [ ] OS 调用走 `OSAL`，外设调用走 `BSP`
- [ ] 没有新增无保护全局变量，跨模块共享数据走接口
- [ ] 参数/开关放入 `E_Common/Config`，无重复数值定义
- [ ] 宏命名带前缀、加括号、无通用名冲突
- [ ] 模块初始化幂等，错误码有处理
- [ ] 中断处理不阻塞、不直接调用上层 API
- [ ] 平台外设/启动修改位于 `D_Platform/BSP/Port/STM32H7/Target`；FreeRTOS 配置/运行时位于 `D_Platform/OSAL/Config` 与 `D_Platform/OSAL/Port/FreeRTOS/Runtime`；第三方库位于 `D_Platform/BSP/Port/STM32H7/ThirdParty`、`D_Platform/OSAL/Port/FreeRTOS/ThirdParty` 与 `E_Common/ThirdParty/CMSIS`；未重新引入顶层 `Platform/` 目录
- [ ] 新增/使能 NVIC 中断时已在 `D_Platform/BSP/Port/STM32H7/IRQ/bsp_irq_port.c` 补充对应 `*_IRQHandler`，并确认 `stm32h7xx_it.c` 保持禁用且未加入编译
