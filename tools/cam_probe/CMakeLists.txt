cmake_minimum_required(VERSION 3.20)
project(cam_probe CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(MSVC)
  # /utf-8: 让 MSVC 按 UTF-8 读源码。否则中文字符串字面量会被按 GBK 截断，
  #        导致"缺类型说明符""printf 重定义"这类完全误导的报错。
  # /wd4819 /wd4828: 大华 GBK 头文件在 UTF-8 模式下必然触发的编码告警，与本项目无关
  add_compile_options(/utf-8 /wd4819 /wd4828 /W3 /wd4996)
endif()

# 大华 NetSDK 根目录（ASCII 路径，见 docs/01）
set(DAHUA_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../sdk/dahua_netsdk_v3.061")
if(NOT EXISTS "${DAHUA_ROOT}/Include/Common/dhnetsdk.h")
  message(FATAL_ERROR "找不到 NetSDK: ${DAHUA_ROOT}/Include/Common/dhnetsdk.h")
endif()

add_executable(cam_probe main.cpp)
target_include_directories(cam_probe PRIVATE "${DAHUA_ROOT}/Include/Common")
target_link_directories(cam_probe PRIVATE "${DAHUA_ROOT}/Lib/Win64")
target_link_libraries(cam_probe PRIVATE dhnetsdk ws2_32)

# 把 NetSDK 运行时 DLL 全量拷到 exe 旁边（dhnetsdk.dll 还依赖 Infra/StreamConvertor 等）
add_custom_command(TARGET cam_probe POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${DAHUA_ROOT}/Bin" "$<TARGET_FILE_DIR:cam_probe>"
  COMMENT "Copying Dahua NetSDK runtime DLLs next to cam_probe.exe")
