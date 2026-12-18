cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# ===================== 自定义工具宏（用户新增） =====================
# 工具宏：Windows 反斜杠转 Unix 斜杠 /，支持列表/单路径变量，空变量安全
macro(WIN2CMAKE var_name)
    if(DEFINED ${var_name})
        string(REPLACE "\\" "/" _w2c_tmp "${${var_name}}")
        set(${var_name} "${_w2c_tmp}")
        unset(_w2c_tmp)
    endif()
endmacro()

# 递归扫描目录下全部 .c 追加到输出列表（自动排除第三方库与平台目标代码目录）
macro(SCAN_C_FILES root_var out_list)
    WIN2CMAKE(${root_var})
    file(GLOB_RECURSE _scf_tmp CONFIGURE_DEPENDS "${${root_var}}/*.c")
    list(FILTER _scf_tmp EXCLUDE REGEX "/(Vendor|ThirdParty|Target|Runtime)/")
    list(APPEND ${out_list} ${_scf_tmp})
    unset(_scf_tmp)
endmacro()

# 递归扫描目录下全部 .h，提取所有头文件目录（同样排除第三方/平台目标代码目录）
macro(SCAN_H_DIRS root_var out_inc_list)
    WIN2CMAKE(${root_var})
    file(GLOB_RECURSE _shd_tmp CONFIGURE_DEPENDS "${${root_var}}/*.h")
    list(FILTER _shd_tmp EXCLUDE REGEX "/(Vendor|ThirdParty|Target|Runtime)/")
    foreach(_shd_h_file ${_shd_tmp})
        get_filename_component(_shd_h_dir "${_shd_h_file}" DIRECTORY)
        list(APPEND ${out_inc_list} "${_shd_h_dir}")
    endforeach()
    unset(_shd_tmp)
    unset(_shd_h_file)
    unset(_shd_h_dir)
endmacro()

# ===================== 编译器与工程设置 =====================
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(CMAKE_PROJECT_NAME Wheeled-Legged-Robot)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

enable_language(C ASM)

add_executable(${CMAKE_PROJECT_NAME})

# 平台实现子目录（原 CubeMX 生成代码已拆分迁入 Robot_Neo 各层）
add_subdirectory(cmake/stm32cubemx)

# ===================== 用户配置区（全部 [[Win路径]] 格式） =====================
# 1. 自动扫描文件夹：递归加载所有 .c + 自动提取 h 目录
# 平台实现（D_Platform 全部源码、Platform 拆分后的 Target/Vendor/Runtime/ThirdParty）
# 由 cmake/stm32cubemx 显式编译；扫描宏仍会排除 /(Vendor|ThirdParty|Target|Runtime)/ 目录。
set(SCAN_AUTO_DIRS
    [[Robot_Neo\A_APP]]
    [[Robot_Neo\B_RobotAL]]
    [[Robot_Neo\C_Device]]
    [[Robot_Neo\E_Common]]
)
WIN2CMAKE(SCAN_AUTO_DIRS)

# 2. 手动单独添加 .c 文件
set(MANUAL_C_SRCS
    # TODO: 手动补充单个源文件，例如：
    # [[Robot\test.c]]
)
WIN2CMAKE(MANUAL_C_SRCS)

# 3. 手动补充头文件目录
set(MANUAL_INC_DIRS
    # [[Robot]]
    [[Robot_Neo\E_Common\ThirdParty\CMSIS\DSP\Include]]
    [[Robot_Neo\E_Common\ThirdParty\CMSIS\Include]]
)
WIN2CMAKE(MANUAL_INC_DIRS)

# 4. 静态库两种模式
set(LIBRARY_SEARCH_DIRS
    # TODO: 静态库搜索目录，只放文件夹，例如：
    # [[Lib\GCC]]
)
WIN2CMAKE(LIBRARY_SEARCH_DIRS)

set(FULL_STATIC_LIBS
    # TODO: 完整库文件名（含路径）或 -lxxx 形式库
)
WIN2CMAKE(FULL_STATIC_LIBS)

set(SIMPLE_LIB_NAMES
    # TODO: 简单库名，例如：
    # arm_cortexM7lfdp_math
)

# 5. 芯片全局编译宏
set(USER_COMPILE_DEFS
    STM32H723xx
)

# ===================== 自动扫描合并逻辑 =====================
set(AUTO_SCAN_SRCS "")
set(AUTO_SCAN_INC "")
foreach(_scan_root ${SCAN_AUTO_DIRS})
    SCAN_C_FILES(_scan_root AUTO_SCAN_SRCS)
    SCAN_H_DIRS(_scan_root AUTO_SCAN_INC)
endforeach()
unset(_scan_root)

set(ALL_SOURCE_FILES ${AUTO_SCAN_SRCS} ${MANUAL_C_SRCS})
list(REMOVE_DUPLICATES ALL_SOURCE_FILES)

set(ALL_INCLUDE_DIRS ${AUTO_SCAN_INC} ${MANUAL_INC_DIRS})
list(REMOVE_DUPLICATES ALL_INCLUDE_DIRS)

# ===================== 目标绑定 =====================
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${ALL_SOURCE_FILES}
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${ALL_INCLUDE_DIRS}
)

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_COMPILE_DEFS}
)

# 库搜索目录（只放文件夹，禁止放 .a 文件）
if(LIBRARY_SEARCH_DIRS)
    target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${LIBRARY_SEARCH_DIRS}
    )
endif()

# 移除错误的 libob.a 隐式链接依赖（使用 cpp 文件时的关键修复）
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 启用 %f 浮点格式化
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "-u_printf_float")

# 链接库：plain 签名，兼容平台子库 stm32cubemx
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    ${SIMPLE_LIB_NAMES}
    ${FULL_STATIC_LIBS}
)

# ===================== 调试打印 =====================
list(LENGTH ALL_SOURCE_FILES SRC_COUNT)
list(LENGTH ALL_INCLUDE_DIRS INC_COUNT)
message(STATUS "==== Auto Scan C Files Count: ${SRC_COUNT} ====")
message(STATUS "==== All Include Dirs Count: ${INC_COUNT} ====")
