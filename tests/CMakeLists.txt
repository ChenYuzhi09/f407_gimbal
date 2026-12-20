cmake_minimum_required(VERSION 3.22)
project(f407_host_tests C)
enable_testing()
set(CMAKE_C_STANDARD 11)
set(USER_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../User)
include_directories(stubs ${USER_DIR}/App ${USER_DIR}/App/Task ${USER_DIR}/App/Module ${USER_DIR}/Device ${USER_DIR}/Algorithm ${USER_DIR}/Bsp)
add_executable(test_bmi088 test_bmi088.c ${USER_DIR}/Device/bmi088.c ${USER_DIR}/Bsp/bsp_spi.c)
add_executable(test_control test_control.c ${USER_DIR}/App/Module/gimbal_control.c
    ${USER_DIR}/App/Module/gimbal_behaviour.c
    bench/control_test.c bench/pitch_test.c
    ${USER_DIR}/App/config.c
    ${USER_DIR}/Algorithm/pid.c ${USER_DIR}/Algorithm/lpf.c ${USER_DIR}/Algorithm/trajectory_limiter.c)
target_compile_definitions(test_control PRIVATE F407_PITCH_TEST)
target_include_directories(test_control PRIVATE bench)
add_test(NAME control_test_dispatch COMMAND test_control pitch_test)
add_test(NAME motor_relock COMMAND test_control motor_relock)
add_test(NAME auto_aim_control COMMAND test_control auto_aim)
set_tests_properties(control_test_dispatch PROPERTIES TIMEOUT 10)
add_executable(test_can test_can.c)
foreach(name bmi088 control can)
    add_test(NAME ${name} COMMAND test_${name})
    set_tests_properties(${name} PROPERTIES TIMEOUT 10)
endforeach()

add_executable(test_dr16 test_dr16.c ${USER_DIR}/Device/remote_control.c)
target_compile_options(test_dr16 PRIVATE -UNDEBUG -Wall -Wextra)
add_test(NAME dr16_chassis_packet COMMAND test_dr16)

add_executable(test_can_task test_can_task.c)
target_compile_options(test_can_task PRIVATE -UNDEBUG -Wall -Wextra -Werror -Wno-unused-parameter)
add_test(NAME c_board_can_schedule COMMAND test_can_task)
set_tests_properties(c_board_can_schedule PROPERTIES TIMEOUT 10)

foreach(solver IN ITEMS ekf vqf)
    set(ins_test test_ins_task_${solver})
    add_executable(${ins_test} test_ins_task.c ${USER_DIR}/Algorithm/pid.c ${USER_DIR}/Algorithm/lpf.c
        ${USER_DIR}/Device/imu_calibration_store.c ${USER_DIR}/Algorithm/crc.c ${USER_DIR}/App/config.c)
    target_compile_options(${ins_test} PRIVATE -UNDEBUG -Wall -Wextra -Werror -Wno-unused-parameter)
    string(TOUPPER "${solver}" solver_macro)
    target_compile_definitions(${ins_test} PRIVATE
        INS_ALGORITHM=INS_ALGORITHM_${solver_macro}
        IMU_CALIBRATION_MODE=IMU_CALIBRATION_FLASH_CALIBRATE)
    if(solver STREQUAL "vqf")
        target_sources(${ins_test} PRIVATE ${USER_DIR}/Algorithm/vqf.c)
    endif()
    if(NOT WIN32)
        target_link_libraries(${ins_test} PRIVATE m)
    endif()
    add_test(NAME ins_task_${solver}_recovery COMMAND ${ins_test})
    set_tests_properties(ins_task_${solver}_recovery PROPERTIES TIMEOUT 10)
endforeach()

add_executable(test_shoot_control test_shoot_control.c
    ${USER_DIR}/App/Module/shoot_control.c
    ${USER_DIR}/App/Module/feeder_jam.c
    ${USER_DIR}/App/config.c
    ${USER_DIR}/Algorithm/pid.c ${USER_DIR}/Algorithm/lpf.c)
target_compile_definitions(test_shoot_control PRIVATE SHOOT_FRICTION_RPM=7000.0f)
target_compile_options(test_shoot_control PRIVATE -UNDEBUG -Wall -Wextra -Werror -Wno-unused-parameter)
add_test(NAME shoot_control COMMAND test_shoot_control)
set_tests_properties(shoot_control PROPERTIES TIMEOUT 10)

add_executable(test_feeder_jam test_feeder_jam.c ${USER_DIR}/App/Module/feeder_jam.c)
target_compile_options(test_feeder_jam PRIVATE -UNDEBUG -Wall -Wextra -Werror)
if(NOT WIN32)
    target_link_libraries(test_feeder_jam PRIVATE m)
endif()
add_test(NAME feeder_jam COMMAND test_feeder_jam)
set_tests_properties(feeder_jam PROPERTIES TIMEOUT 10)

add_executable(pid_features_tests test_pid_features.c ${CMAKE_CURRENT_SOURCE_DIR}/../User/Algorithm/pid.c ${CMAKE_CURRENT_SOURCE_DIR}/../User/Algorithm/lpf.c)
target_compile_options(pid_features_tests PRIVATE -UNDEBUG -Wall -Wextra -Werror)
add_test(NAME pid_features COMMAND pid_features_tests)
if(NOT WIN32)
    target_link_libraries(pid_features_tests PRIVATE m)
endif()

add_executable(test_vision test_vision.c)
target_compile_options(test_vision PRIVATE -UNDEBUG -Wall -Wextra -Werror -Wno-unused-parameter)
add_test(NAME vision_protocol COMMAND test_vision)

add_executable(test_image_transmission test_image_transmission.c ${USER_DIR}/Algorithm/crc.c)
target_compile_options(test_image_transmission PRIVATE -UNDEBUG -Wall -Wextra -Werror)
add_test(NAME vt13_uart_stream COMMAND test_image_transmission)
