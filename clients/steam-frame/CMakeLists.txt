# SPDX-License-Identifier: MPL-2.0
#
# OXRSys native client for the Steam Frame (SteamOS, arm64): OpenXR (SteamVR on-device runtime,
# Vulkan) + V4L2 stateful hardware decode + the OXRSys network transport.
#
#   oxrf_core    portable protocol/session logic (Linux + macOS, unit tested everywhere)
#   oxrf_decode  V4L2 decoder (Linux)
#   oxrsys-frame the headset app (Linux, needs Vulkan + OpenXR)

cmake_minimum_required(VERSION 3.20)
project(oxrsys_steam_frame LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(OXRF_LINUX OFF)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(OXRF_LINUX ON)
endif()

option(OXRF_BUILD_TESTS "Build unit tests" ON)
option(OXRF_BUILD_APP "Build the headset application (needs Vulkan + OpenXR)" ${OXRF_LINUX})
option(OXRF_BUILD_FUZZERS "Build libFuzzer targets (clang)" OFF)
option(OXRF_SANITIZE "Build with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)
option(OXRF_TEST_FFMPEG "End-to-end tests that decode real streams with libavcodec" OFF)
option(OXRF_WERROR "Treat warnings as errors" OFF)

set(OXRF_PROTOCOL_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/../../common/protocol/include")

set(OXRF_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Wcast-align
                  -Wnull-dereference -Wdouble-promotion -Wformat=2)
if(OXRF_WERROR)
    list(APPEND OXRF_WARNINGS -Werror)
endif()

if(OXRF_SANITIZE)
    # -O1 as the sanitizer docs recommend: -O0 makes the property tests ~70x slower under GCC.
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer
                        -fno-sanitize-recover=undefined -O1)
    add_link_options(-fsanitize=address,undefined)
endif()

find_package(Threads REQUIRED)

# ---- Core -----------------------------------------------------------------------------------
add_library(oxrf_core STATIC
    src/core/Log.cpp
    src/core/Bitstream.cpp
    src/core/VideoReassembler.cpp
    src/core/RenderPoseStore.cpp
    src/core/Messages.cpp
    src/core/ViewMath.cpp
    src/core/Session.cpp
    src/core/Discovery.cpp
    src/core/TextImage.cpp
    src/core/StatusPanel.cpp
    src/core/PacketReceiver.cpp
)
target_include_directories(oxrf_core PUBLIC src ${OXRF_PROTOCOL_INCLUDE})
target_compile_options(oxrf_core PRIVATE ${OXRF_WARNINGS})
target_link_libraries(oxrf_core PUBLIC Threads::Threads)

# ---- Decoder (V4L2) ---------------------------------------------------------------------------
if(OXRF_LINUX)
    add_library(oxrf_decode STATIC
        src/decode/V4l2Decoder.cpp
        src/decode/V4l2DeviceLinux.cpp
    )
    target_include_directories(oxrf_decode PUBLIC src)
    target_compile_options(oxrf_decode PRIVATE ${OXRF_WARNINGS})
    target_link_libraries(oxrf_decode PUBLIC oxrf_core)
endif()

# ---- Tests ------------------------------------------------------------------------------------
if(OXRF_BUILD_TESTS)
    include(FetchContent)
    FetchContent_Declare(Catch2
        URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.7.1.tar.gz
        URL_HASH SHA256=c991b247a1a0d7bb9c39aa35faf0fe9e19764213f28ffba3109388e62ee0269c
        DOWNLOAD_EXTRACT_TIMESTAMP ON)
    FetchContent_MakeAvailable(Catch2)
    enable_testing()

    set(OXRF_TEST_SOURCES
        tests/TestBitstream.cpp
        tests/TestVideoReassembler.cpp
        tests/TestRenderPoseStore.cpp
        tests/TestMessages.cpp
        tests/TestViewMath.cpp
        tests/TestSession.cpp
        tests/TestPipeline.cpp
        tests/TestHandoff.cpp
        tests/TestDiscovery.cpp
        tests/TestStatusPanel.cpp
        tests/TestPacketReceiver.cpp
    )
    if(OXRF_LINUX)
        list(APPEND OXRF_TEST_SOURCES tests/FakeV4l2Device.cpp tests/TestV4l2Decoder.cpp)
    endif()
    add_executable(oxrf_tests ${OXRF_TEST_SOURCES})
    target_include_directories(oxrf_tests PRIVATE tests)
    # Catch2's macros use __COUNTER__, which -Wpedantic flags on recent compilers.
    set(OXRF_TEST_WARNINGS ${OXRF_WARNINGS})
    list(REMOVE_ITEM OXRF_TEST_WARNINGS -Wpedantic)
    target_compile_options(oxrf_tests PRIVATE ${OXRF_TEST_WARNINGS})
    target_link_libraries(oxrf_tests PRIVATE oxrf_core Catch2::Catch2WithMain)
    if(OXRF_LINUX)
        target_link_libraries(oxrf_tests PRIVATE oxrf_decode)
        target_compile_definitions(oxrf_tests PRIVATE OXRF_HAVE_V4L2=1)
    endif()
    if(OXRF_TEST_FFMPEG)
        find_package(PkgConfig REQUIRED)
        pkg_check_modules(AVCODEC REQUIRED IMPORTED_TARGET libavcodec libavutil)
        target_sources(oxrf_tests PRIVATE tests/TestFfmpegEndToEnd.cpp)
        target_link_libraries(oxrf_tests PRIVATE PkgConfig::AVCODEC)
        target_compile_definitions(oxrf_tests PRIVATE OXRF_HAVE_FFMPEG=1)
    endif()
    include(Catch)
    catch_discover_tests(oxrf_tests DISCOVERY_MODE PRE_TEST)
endif()

# ---- Fuzzers ----------------------------------------------------------------------------------
if(OXRF_BUILD_FUZZERS)
    foreach(fuzzer FuzzReassembler FuzzAnnounce FuzzAssembler)
        add_executable(${fuzzer} tests/fuzz/${fuzzer}.cpp)
        target_link_libraries(${fuzzer} PRIVATE oxrf_core)
        target_compile_options(${fuzzer} PRIVATE -fsanitize=fuzzer,address,undefined)
        target_link_options(${fuzzer} PRIVATE -fsanitize=fuzzer,address,undefined)
    endforeach()
    if(OXRF_LINUX)
        add_executable(FuzzV4l2Decoder tests/fuzz/FuzzV4l2Decoder.cpp tests/FakeV4l2Device.cpp)
        target_include_directories(FuzzV4l2Decoder PRIVATE tests)
        target_link_libraries(FuzzV4l2Decoder PRIVATE oxrf_decode)
        target_compile_options(FuzzV4l2Decoder PRIVATE -fsanitize=fuzzer,address,undefined)
        target_link_options(FuzzV4l2Decoder PRIVATE -fsanitize=fuzzer,address,undefined)
    endif()
endif()

# ---- Application ------------------------------------------------------------------------------
if(OXRF_BUILD_APP)
    add_subdirectory(src/app)
endif()
