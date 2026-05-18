cmake_minimum_required(VERSION 3.16)
project(mecanum_rover_firmware C)
set(CMAKE_C_STANDARD 99)

add_library(rover_core STATIC
    middleware/ring_buffer.c
    middleware/comm_protocol.c
    middleware/mecanum_kinematics.c
    middleware/pid_controller.c
    config/robot_params.c
    driver/esp32_wireless.c
    app/freertos_tasks.c
)
target_include_directories(rover_core PUBLIC driver middleware config app)

add_executable(test_rover tests/test_rover.c)
target_link_libraries(test_rover PRIVATE rover_core)
