cmake_minimum_required(VERSION 3.20)

# Project name and language
project(jittertuner C)
set(CMAKE_C_STANDARD 11)

# Executable sources
add_executable(jittertuner
    src/main.c
    src/dsp.c
    src/ringbuf.c
)

target_include_directories(jittertuner PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# =========================
# FreeRTOS (Windows/MingW)
# =========================
set(FREERTOS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/FreeRTOS-Kernel)
set(FREERTOS_PORT_DIR ${FREERTOS_DIR}/portable/MSVC-MingW)
set(FREERTOS_MEMMANG_DIR ${FREERTOS_DIR}/portable/MemMang)

add_library(freertos_kernel
    ${FREERTOS_DIR}/list.c
    ${FREERTOS_DIR}/queue.c
    ${FREERTOS_DIR}/tasks.c
    ${FREERTOS_DIR}/timers.c
    ${FREERTOS_DIR}/event_groups.c
    ${FREERTOS_DIR}/stream_buffer.c
    ${FREERTOS_PORT_DIR}/port.c
    ${FREERTOS_MEMMANG_DIR}/heap_4.c
)

target_include_directories(freertos_kernel PUBLIC
    ${FREERTOS_DIR}/include
    ${FREERTOS_PORT_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include    # for FreeRTOSConfig.h
)

if (WIN32)
  target_link_libraries(freertos_kernel PUBLIC winmm)
endif()

add_executable(jt_rtos
    src/main_freertos.c
    src/ringbuf.c
    src/dsp.c
)
target_include_directories(jt_rtos PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(jt_rtos freertos_kernel)


# Link math lib on MinGW/Unix
if (MINGW OR UNIX)
  target_link_libraries(jt_rtos m)
endif()


if (WIN32)
  target_link_options(jt_rtos PRIVATE -Wl,-subsystem,console)
endif()

if (MSVC)
  target_compile_options(jt_rtos PRIVATE /W4)
else()
  target_compile_options(jt_rtos PRIVATE -Wall -Wextra -Wpedantic)
endif()



# Link math library for trig, sinf, cosf, etc. (needed on MinGW/Unix)
if (MINGW OR UNIX)
  target_link_libraries(jittertuner m)
endif()

# Console subsystem for MinGW (ensures we get main())
if (WIN32)
  target_link_options(jittertuner PRIVATE -Wl,-subsystem,console)
endif()

# Warnings
if (MSVC)
  target_compile_options(jittertuner PRIVATE /W4)
else()
  target_compile_options(jittertuner PRIVATE -Wall -Wextra -Wpedantic)
endif()
