# 工程顶层构建脚本：基于 ESP-IDF 的 OD2 PTZ 简单 FOC 闭环例程工程。
cmake_minimum_required(VERSION 3.22)

# 版本号唯一来源：根目录 VERSION 文件（语义化 MAJOR.MINOR.PATCH），发版时手动更新。
file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/VERSION" OD_PTZ_VERSION LIMIT_COUNT 1)
string(STRIP "${OD_PTZ_VERSION}" OD_PTZ_VERSION)
if(NOT OD_PTZ_VERSION MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+$")
    message(FATAL_ERROR "Invalid VERSION file content: '${OD_PTZ_VERSION}' (expected MAJOR.MINOR.PATCH)")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/VERSION")
set(PROJECT_VER "${OD_PTZ_VERSION}")

# 短提交号仅作构建信息展示，无 git 环境或命令失败时回退 unknown，不影响版本号。
execute_process(
    COMMAND git rev-parse --short HEAD
    WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}"
    OUTPUT_VARIABLE OD_PTZ_GIT_COMMIT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    RESULT_VARIABLE OD_PTZ_GIT_COMMIT_RESULT
)
if(NOT OD_PTZ_GIT_COMMIT_RESULT STREQUAL "0" OR OD_PTZ_GIT_COMMIT STREQUAL "")
    set(OD_PTZ_GIT_COMMIT "unknown")
endif()

# 通过 cache 变量跨目录传递给 main 组件，写入固件版本编译宏。
set(OD_PTZ_VERSION "${OD_PTZ_VERSION}" CACHE STRING "OD PTZ firmware version from VERSION file" FORCE)
set(OD_PTZ_GIT_COMMIT "${OD_PTZ_GIT_COMMIT}" CACHE STRING "OD PTZ build git short commit" FORCE)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(od_ptz)
