cmake_minimum_required(VERSION 3.22)

#
# 工训大赛 智能搬运车主控 —— 树莓派串口桥 + X42S 车轮 CAN 桥
#
# 本文件可自由修改；CubeMX 重新生成代码时不会覆盖它。
# 应用层源文件都加在下面的 target_sources 里。
#

# CLion 默认的 Debug 配置不读 CMakePresets.json，不指定工具链就会拿 ARM gcc
# 当 Windows 编译器去链接（报 unrecognized option '--major-image-version'）。
# 这里兜底：没指定工具链时，用工程自带的 ARM 工具链文件。必须在 project() 之前。
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake")
endif()

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME SmartHandling_RC)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
set(RC_YAW_NATIVE_PROFILE "speed_remote" CACHE STRING "Native commissioning profile: factory, ki001, ki002, kp2, baseline, speed, speed_p_only, speed_high, speed_teleop, speed_teleop_bw80, speed_point_delay18, speed_remote_trial or speed_remote")
if(NOT RC_YAW_NATIVE_PROFILE MATCHES "^(factory|ki001|ki002|kp2|baseline|speed|speed_p_only|speed_high|speed_teleop|speed_teleop_bw80|speed_point_delay18|speed_remote_trial|speed_remote)$")
    message(FATAL_ERROR "Unknown native profile")
endif()
if(RC_YAW_NATIVE_PROFILE MATCHES "^speed")
    set(RC_YAW_CONTROL_MODE "3" CACHE STRING "Selected native control mode" FORCE)
else()
    set(RC_YAW_CONTROL_MODE "2" CACHE STRING "Selected native control mode" FORCE)
endif()
# Reject stale experimental caches: shipping firmware uses native position/velocity.
foreach(_old RC_YAW_BREAKAWAY_CAP_MNM RC_YAW_HOST_SPEED_CAP_MNM)
    if(DEFINED ${_old} AND NOT "${${_old}}" STREQUAL "0")
        message(FATAL_ERROR "Superseded MIT experiment cache; use the normal native build")
    endif()
endforeach()
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
option(RC_ENCODER_MANUAL "Use EN1 wheel feedback instead of the OPS OP2 drive profile" ON)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_ENCODER_MANUAL=$<BOOL:${RC_ENCODER_MANUAL}>)
option(RC_EN1_OPS "Receive PB11 OPS alongside independent EN1 interlocks" ON)
option(RC_COMPETITION_ARM "Enable competition 3-axis arm speeds and dynamic X tracking" ON)
option(RC_LIFT_TRACE "Enable explicitly requested, RAM-only ID5 diagnostics" OFF)
option(RC_DISABLE_CAN2 "Disable CAN2 peripheral for CAN1+OPS50 chassis-only operation" OFF)
if(RC_DISABLE_CAN2)
    if(RC_LIFT_TRACE OR NOT RC_ENCODER_MANUAL OR NOT RC_EN1_OPS)
        message(FATAL_ERROR "RC_DISABLE_CAN2 requires EN1 + OPS50 and RC_LIFT_TRACE=OFF")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_CAN2_COMMON_BITRATE=0u)
endif()
if(RC_LIFT_TRACE)
    if(NOT RC_ENCODER_MANUAL OR NOT RC_EN1_OPS)
        message(FATAL_ERROR "Lift trace requires the combined EN1 + OPS profile")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_LIFT_TRACE=1)
endif()
if(RC_ENCODER_MANUAL)
    if(RC_EN1_OPS)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_EN1_OPS=1)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/ops_port.c)
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/encoder_port.c)
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/ops_port.c)
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # 应用层
    Core/Src/app.c
    Core/Src/competition_task.c
    Core/Src/uart_io.c
    Core/Src/pi_link.c
    Core/Src/can_bridge.c
    Core/Src/slcan.c
    Core/Src/tjc6_wire.c
    Core/Src/tjc6_screen.c
    Core/Src/tjc6_ui.c
    Core/Src/ops.c
    Core/Src/nav_core.c
    Core/Src/nav_bus.c
    Core/Src/nav_io.c
    Core/Src/x_step_observer.c
    Core/Src/x_step_tracker.c
    Core/Src/mechanism_parallel.c
    Core/Src/mechanism_remote.c
    Core/Src/mechanism_app.c
    Core/Src/mechanism_port.c
    Core/Src/actuator_frames.c
    Core/Src/dm_j4310_yaw_guard.c
    Core/Src/yaw_point_plan.c
    Core/Src/velocity_reference.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c
)

if(RC_YAW_NATIVE_PROFILE STREQUAL "ki001")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.001f)
elseif(RC_YAW_NATIVE_PROFILE STREQUAL "ki002")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.002f)
elseif(RC_YAW_NATIVE_PROFILE STREQUAL "kp2")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.002f RC_YAW_NATIVE_KP_TUNING=1 RC_YAW_NATIVE_KP_ASR=0.00744f)
elseif(RC_YAW_NATIVE_PROFILE STREQUAL "baseline")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.002f RC_YAW_NATIVE_KP_TUNING=1 RC_YAW_NATIVE_KP_ASR=0.00372f)
elseif(RC_YAW_NATIVE_PROFILE STREQUAL "speed")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.002f RC_YAW_NATIVE_KP_TUNING=1 RC_YAW_NATIVE_KP_ASR=0.00744f RC_YAW_NATIVE_SPEED_SERVO=1)
elseif(RC_YAW_NATIVE_PROFILE STREQUAL "speed_p_only")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.0f RC_YAW_NATIVE_KP_TUNING=1 RC_YAW_NATIVE_KP_ASR=0.00744f RC_YAW_NATIVE_SPEED_SERVO=1)
elseif(RC_YAW_NATIVE_PROFILE STREQUAL "speed_high")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.002f RC_YAW_NATIVE_KP_TUNING=1 RC_YAW_NATIVE_KP_ASR=0.00744f RC_YAW_NATIVE_SPEED_SERVO=1 RC_YAW_HIGH_SPEED_TRIAL=1 RC_YAW_COMMAND_MAX_EFFORT=5000)
elseif(RC_YAW_NATIVE_PROFILE STREQUAL "speed_teleop")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.002f RC_YAW_NATIVE_KP_TUNING=1 RC_YAW_NATIVE_KP_ASR=0.00744f RC_YAW_NATIVE_SPEED_SERVO=1 RC_YAW_HIGH_SPEED_TRIAL=1 RC_YAW_COMMAND_MAX_EFFORT=5000 RC_YAW_TELEOP_VELOCITY=1 RC_YAW_NATIVE_BW_TUNING=1 RC_YAW_NATIVE_BW_HZ=40.0f)
elseif(RC_YAW_NATIVE_PROFILE MATCHES "^speed_remote")
    if(RC_COMPETITION_ARM)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_COMPETITION_ARM=1 RC_YAW_COMMAND_MAX_EFFORT=15000)
    else()
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_COMMAND_MAX_EFFORT=5000)
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.002f RC_YAW_NATIVE_KP_TUNING=1 RC_YAW_NATIVE_KP_ASR=0.00744f RC_YAW_NATIVE_SPEED_SERVO=1 RC_YAW_HIGH_SPEED_OPERATION=1 RC_YAW_TELEOP_VELOCITY=1 RC_YAW_NATIVE_BW_TUNING=1 RC_YAW_NATIVE_BW_HZ=40.0f RC_YAW_POINT_DELAY_MS=18)
elseif(RC_YAW_NATIVE_PROFILE STREQUAL "speed_point_delay18")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.002f RC_YAW_NATIVE_KP_TUNING=1 RC_YAW_NATIVE_KP_ASR=0.00744f RC_YAW_NATIVE_SPEED_SERVO=1 RC_YAW_HIGH_SPEED_TRIAL=1 RC_YAW_COMMAND_MAX_EFFORT=5000 RC_YAW_TELEOP_VELOCITY=1 RC_YAW_NATIVE_BW_TUNING=1 RC_YAW_NATIVE_BW_HZ=40.0f RC_YAW_POINT_DELAY_MS=18)
elseif(RC_YAW_NATIVE_PROFILE STREQUAL "speed_teleop_bw80")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_YAW_NATIVE_KI_TUNING=1 RC_YAW_NATIVE_KI_ASR=0.002f RC_YAW_NATIVE_KP_TUNING=1 RC_YAW_NATIVE_KP_ASR=0.00744f RC_YAW_NATIVE_SPEED_SERVO=1 RC_YAW_HIGH_SPEED_TRIAL=1 RC_YAW_COMMAND_MAX_EFFORT=5000 RC_YAW_TELEOP_VELOCITY=1 RC_YAW_NATIVE_BW_TUNING=1 RC_YAW_NATIVE_BW_HZ=80.0f)
endif()

# The localization adapter owns I2C1 without modifying CubeMX-generated config.
# Apply consistently to the executable and generated HAL driver targets.
target_compile_definitions(stm32cubemx INTERFACE HAL_I2C_MODULE_ENABLED)
set_source_files_properties(Core/Src/x_step_observer.c Core/Src/x_step_tracker.c Core/Src/mechanism_parallel.c Core/Src/mechanism_remote.c Core/Src/mechanism_app.c
 Core/Src/mechanism_port.c Core/Src/actuator_frames.c Core/Src/dm_j4310_yaw_guard.c Core/Src/yaw_point_plan.c Core/Src/velocity_reference.c
 PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror;-fstack-usage")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    RC_YAW_NATIVE_POSITION_VELOCITY=1
    RC_YAW_COMMISSIONING=$<IF:$<STREQUAL:${RC_YAW_NATIVE_PROFILE},speed_remote>,0,1>
    # Add user defined symbols
)

# 应用层按较严格的告警编译，HAL 驱动沿用默认设置
set_source_files_properties(
    Core/Src/app.c
    Core/Src/uart_io.c
    Core/Src/pi_link.c
    Core/Src/can_bridge.c
    Core/Src/slcan.c
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra"
)

set_source_files_properties(Core/Src/ops.c Core/Src/ops_port.c Core/Src/encoder_port.c Core/Src/competition_task.c Core/Src/nav_core.c Core/Src/nav_io.c Core/Src/nav_bus.c
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror;-fstack-usage")

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# 生成 .bin 和 .hex，便于烧录和校验。
# 工程路径里有中文（工训大赛），传绝对路径会在 cmd 里被转码弄乱，
# 所以这里只用文件名，命令本身就在 build 目录下执行。
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE_NAME:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE_NAME:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE_NAME:${CMAKE_PROJECT_NAME}>
    COMMAND ${CMAKE_COMMAND} -E sha256sum $<TARGET_FILE_NAME:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin ${CMAKE_PROJECT_NAME}.hex
    COMMENT "Generating .bin/.hex and printing size"
)
