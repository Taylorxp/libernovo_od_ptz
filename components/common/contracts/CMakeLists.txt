# 公共值类型、默认参数、版本快照与单写者仲裁契约（零 SDK 依赖）。
idf_component_register(
    SRCS
        "axis_arbiter.c"
        "firmware_version.c"
    INCLUDE_DIRS "include"
)

if(NOT OD_PTZ_VERSION MATCHES "^[0-9]+\.[0-9]+\.[0-9]+$")
    message(FATAL_ERROR "OD_PTZ_VERSION is not set; root CMakeLists.txt must read VERSION first")
endif()

target_compile_definitions(${COMPONENT_LIB} PRIVATE
    OD_PTZ_VERSION_STRING="${OD_PTZ_VERSION}"
    OD_PTZ_GIT_COMMIT_STRING="${OD_PTZ_GIT_COMMIT}")
