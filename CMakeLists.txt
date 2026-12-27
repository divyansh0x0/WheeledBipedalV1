cmake_minimum_required(VERSION 3.10)

# 1. ENABLE CMAKE CROSS COMPILATION
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Prevent CMake from trying to link a test binary during configuration
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# 2. DEFINE THE ARM TOOLCHAIN
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)

project(BipedalV1 CXX C ASM)

# -----------------------------------------------------------------------------
# GCC VERSION REQUIREMENT
# -----------------------------------------------------------------------------

set(MIN_GCC_VERSION "10.3.1")

if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    message(FATAL_ERROR
            "GNU GCC is required. Detected: ${CMAKE_CXX_COMPILER_ID}"
    )
endif()

if(CMAKE_CXX_COMPILER_VERSION VERSION_LESS "${MIN_GCC_VERSION}")
    message(FATAL_ERROR
            "GCC ${MIN_GCC_VERSION} or newer is required.\n"
            "Detected: ${CMAKE_CXX_COMPILER_VERSION}\n"
            "Compiler: ${CMAKE_CXX_COMPILER}"
    )
endif()

message(STATUS "GCC version: ${CMAKE_CXX_COMPILER_VERSION} (minimum: ${MIN_GCC_VERSION})")
# 3. SETTING C++ STANDARD
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# -----------------------------------------------------------------------------
# 4. COMPILER FLAGS (Separated by Build Type)
# -----------------------------------------------------------------------------

# Common Flags (Always active: Architecture, Strict Warnings, C++ stripping)
set(CPU_FLAGS "-mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16")
set(WARNING_FLAGS "-Wall -Wextra -Wdouble-promotion -Wfloat-conversion -Werror=double-promotion")
set(CXX_ONLY_FLAGS "-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit")

# Apply Common Flags
set(CMAKE_CXX_FLAGS "${CPU_FLAGS} ${WARNING_FLAGS} ${CXX_ONLY_FLAGS}")
set(CMAKE_C_FLAGS "${CPU_FLAGS} ${WARNING_FLAGS}")

# --- DEBUG BUILD FLAGS ---
set(CMAKE_CXX_FLAGS_DEBUG "-Og -g3 -DDEBUG")
set(CMAKE_C_FLAGS_DEBUG "-Og -g3 -DDEBUG")

# --- RELEASE BUILD FLAGS ---
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")
set(CMAKE_C_FLAGS_RELEASE "-O3 -DNDEBUG")

# Default to Debug if the user doesn't specify a type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Choose the type of build." FORCE)
    message(STATUS "No build type selected, defaulting to Debug")
endif()

# -----------------------------------------------------------------------------
# 5. DEFINE SOURCES
# -----------------------------------------------------------------------------
include_directories(include)

add_executable(BipedalV1
        startup.cpp
        src/ServoManager.cpp
        src/BalancePID.cpp
        src/Buzzer.cpp
        src/FanController.cpp
        src/main.cpp
        src/drivers/Clock.cpp
        src/Context.cpp
        src/INA219.cpp
        src/EncoderI2CMux.cpp
        include/PIDController.h
        src/PIDController.cpp
)

set_target_properties(BipedalV1 PROPERTIES SUFFIX ".elf")



# -----------------------------------------------------------------------------
# 6. LINKER FLAGS
# -----------------------------------------------------------------------------
target_link_options(BipedalV1 PRIVATE
        -T${CMAKE_SOURCE_DIR}/linker.ld
        -nostartfiles
        --specs=nano.specs
        --specs=nosys.specs
        -mcpu=cortex-m4
        -mthumb
        -mfloat-abi=hard
        -mfpu=fpv4-sp-d16
        -Wl,--gc-sections
)

# 7. GENERATE THE RAW BINARY
add_custom_command(TARGET BipedalV1 POST_BUILD
        COMMAND arm-none-eabi-objcopy -O binary $<TARGET_FILE:BipedalV1> ${CMAKE_CURRENT_BINARY_DIR}/BipedalV1.bin
)