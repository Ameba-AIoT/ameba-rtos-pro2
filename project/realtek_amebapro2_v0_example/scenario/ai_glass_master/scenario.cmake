cmake_minimum_required(VERSION 3.6)

enable_language(C CXX ASM)

#Find the uart command library
set(UARTCMD_CMAKE_PATH "${CMAKE_CURRENT_LIST_DIR}/src/common_basics/source/libcommbasics.cmake")

if(EXISTS "${UARTCMD_CMAKE_PATH}")
    include("${UARTCMD_CMAKE_PATH}")
    message(STATUS "Using libcommonbasics.cmake")
else()
    message(STATUS "Using libcommonbasics.a")

    set(LIBUARTCMD_PATH "${CMAKE_CURRENT_LIST_DIR}/src/output/libcommonbasics.a")

    add_library(commonbasics STATIC IMPORTED)
    set_target_properties(commonbasics PROPERTIES IMPORTED_LOCATION "${LIBUARTCMD_PATH}")
endif()

#MMF_MODULES (needed by SDK atcmd_isp.c for video_show_fps and _meta)
list(
    APPEND scn_sources
    ${sdk_root}/component/media/mmfv2/module_video.c
)

#USER
list(
    APPEND scn_sources
    ${CMAKE_CURRENT_LIST_DIR}/src/ai_glass_initialize.c
    ${CMAKE_CURRENT_LIST_DIR}/src/vmcu_monitor.c
    ${CMAKE_CURRENT_LIST_DIR}/src/atcmd_single_cmd.c
)

#ENTRY for the project
list(
    APPEND scn_sources
    ${CMAKE_CURRENT_LIST_DIR}/src/main.c
)

list(
    APPEND scn_inc_path
    ${CMAKE_CURRENT_LIST_DIR}/src
    ${CMAKE_CURRENT_LIST_DIR}/src/common_basics/include
)

list(
    APPEND scn_flags
)

list(
    APPEND scn_libs
    commonbasics
)
