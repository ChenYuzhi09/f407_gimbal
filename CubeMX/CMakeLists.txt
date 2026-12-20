cmake_minimum_required(VERSION 3.22)

# Direct IDE imports need the same ARM toolchain as the presets, before project().
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/gcc-arm-none-eabi.cmake" CACHE FILEPATH "ARM GCC toolchain")
endif()

# User-maintained entry point; CubeMX maintains cmake/stm32cubemx/.
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()
set(CMAKE_PROJECT_NAME f407_framework)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
project(${CMAKE_PROJECT_NAME} C CXX ASM)

add_executable(${CMAKE_PROJECT_NAME})
add_subdirectory(cmake/stm32cubemx)

set(USER_DIRS App App/Task App/Module Device Algorithm Bsp)
list(TRANSFORM USER_DIRS PREPEND ${CMAKE_CURRENT_SOURCE_DIR}/../User/)
foreach(dir IN LISTS USER_DIRS)
    file(GLOB dir_sources CONFIGURE_DEPENDS ${dir}/*.c)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${dir_sources})
endforeach()
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${USER_DIRS})
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ARM_MATH_CM4)
option(F407_PITCH_TEST "Disable the shooting mechanism during Pitch testing" OFF)
if(F407_PITCH_TEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE F407_PITCH_TEST)
endif()
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
target_link_libraries(${CMAKE_PROJECT_NAME} stm32cubemx)

# 2026-12-19 统一唯一 ELF 输出：Debug/Release 都直接输出到 build/active/f407_framework.elf。
set(F407_ACTIVE_ELF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/build/active")
file(MAKE_DIRECTORY "${F407_ACTIVE_ELF_DIR}")
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${F407_ACTIVE_ELF_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_DEBUG "${F407_ACTIVE_ELF_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${F407_ACTIVE_ELF_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO "${F407_ACTIVE_ELF_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL "${F407_ACTIVE_ELF_DIR}"
)
