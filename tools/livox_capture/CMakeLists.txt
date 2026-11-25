cmake_minimum_required(VERSION 3.20)

project(livox_capture LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# ---------------------------------------------------------------------------
# Pre-built Livox SDK2 (already compiled with VS2022 x64 Release).
# Override with -DLIVOX_SDK_ROOT=<path> if the SDK lives somewhere else.
# ---------------------------------------------------------------------------
set(LIVOX_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../sdk/Livox-SDK2"
    CACHE PATH "Root of the Livox SDK2 checkout")

set(LIVOX_SDK_INCLUDE_DIR "${LIVOX_SDK_ROOT}/include")
set(LIVOX_SDK_LIB_DIR "${LIVOX_SDK_ROOT}/build/sdk_core/Release")
set(LIVOX_SDK_STATIC_LIB "${LIVOX_SDK_LIB_DIR}/livox_lidar_sdk_static.lib")
set(LIVOX_SDK_SHARED_DLL "${LIVOX_SDK_LIB_DIR}/livox_lidar_sdk_shared.dll")

foreach(required_file
    "${LIVOX_SDK_INCLUDE_DIR}/livox_lidar_api.h"
    "${LIVOX_SDK_INCLUDE_DIR}/livox_lidar_def.h"
    "${LIVOX_SDK_STATIC_LIB}"
    "${LIVOX_SDK_SHARED_DLL}")
  if(NOT EXISTS "${required_file}")
    message(FATAL_ERROR
      "Missing Livox SDK2 artifact: ${required_file}\n"
      "Build the SDK first (VS2022 x64 Release) or pass -DLIVOX_SDK_ROOT=<path>.")
  endif()
endforeach()

# ---------------------------------------------------------------------------
# Target
# ---------------------------------------------------------------------------
add_executable(livox_capture
  main.cpp
  cli.cpp
  capture.cpp
  pcd_writer.cpp
)

target_include_directories(livox_capture PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}"
  "${LIVOX_SDK_INCLUDE_DIR}"
)

# The static library is the same API surface as the DLL, so only one of them is
# linked; the DLL is still copied next to the executable for deployments that
# switch to the shared build.
target_link_libraries(livox_capture PRIVATE "${LIVOX_SDK_STATIC_LIB}")

if(WIN32)
  # Winsock + IP helper APIs used by the Livox SDK networking layer.
  target_link_libraries(livox_capture PRIVATE ws2_32 iphlpapi)
  # The SDK headers pull in winsock2.h, keep the winsock/windows include order sane.
  target_compile_definitions(livox_capture PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX _CRT_SECURE_NO_WARNINGS)
  if(MSVC)
    target_compile_options(livox_capture PRIVATE /W4 /permissive- /utf-8)
  endif()
endif()

add_custom_command(TARGET livox_capture POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "${LIVOX_SDK_SHARED_DLL}"
          "$<TARGET_FILE_DIR:livox_capture>"
  COMMENT "Copying livox_lidar_sdk_shared.dll next to livox_capture.exe"
)

message(STATUS "Livox SDK2 include : ${LIVOX_SDK_INCLUDE_DIR}")
message(STATUS "Livox SDK2 library : ${LIVOX_SDK_STATIC_LIB}")
