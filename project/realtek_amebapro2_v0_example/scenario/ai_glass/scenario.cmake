cmake_minimum_required(VERSION 3.6)

enable_language(C CXX ASM)

if(DEFINED SCENARIO AND SCENARIO AND NOT "${SCENARIO}" STREQUAL "standard")
    if(NOT DEFINED VERSION OR "${VERSION}" STREQUAL "")
        message(FATAL_ERROR "ERROR: VERSION must be specified when using SCENARIO (e.g., -DVERSION=1.0.0.0)")
    endif()

    string(REPLACE "." ";" VERSION_LIST ${VERSION})
    list(LENGTH VERSION_LIST VERSION_LEN)
    if(VERSION_LEN LESS 4)
        message(FATAL_ERROR "ERROR: VERSION format must be X.Y.Z.W (e.g., -DVERSION=1.0.0.0)")
    endif()

    list(GET VERSION_LIST 0 VERSION_RESERVE)
    list(GET VERSION_LIST 1 VERSION_MAJOR)
    list(GET VERSION_LIST 2 VERSION_MINOR)
    list(GET VERSION_LIST 3 VERSION_PATCH)

    list(APPEND scn_flags
        VERSION_RESERVE=${VERSION_RESERVE}
        VERSION_MAJOR=${VERSION_MAJOR}
        VERSION_MINOR=${VERSION_MINOR}
        VERSION_PATCH=${VERSION_PATCH}
    )
endif()

#Find the uart command library
set(UARTCMD_CMAKE_PATH "${CMAKE_CURRENT_LIST_DIR}/src/common_basics/source/libcommbasics.cmake")

#message(STATUS "${UARTCMD_CMAKE_PATH}")
if(EXISTS "${UARTCMD_CMAKE_PATH}")
    include("${UARTCMD_CMAKE_PATH}")
    message(STATUS "Using libcommonbasics.cmake")

else()
    message(STATUS "Using libcommonbasics.a")

    set(LIBUARTCMD_PATH "${CMAKE_CURRENT_LIST_DIR}/src/output/libcommonbasics.a")

    add_library(commonbasics STATIC IMPORTED)
    set_target_properties(commonbasics PROPERTIES IMPORTED_LOCATION "${LIBUARTCMD_PATH}")

endif()

#MMF_MODULES
list(
    APPEND scn_sources
    ${sdk_root}/component/media/mmfv2/module_video.c
    ${sdk_root}/component/media/mmfv2/module_audio.c
    ${sdk_root}/component/media/mmfv2/module_aac.c
    ${sdk_root}/component/media/mmfv2/module_i2s.c
    ${sdk_root}/component/media/mmfv2/module_mp4.c
    ${sdk_root}/component/media/mmfv2/module_filesaver.c
    ${sdk_root}/component/media/mmfv2/module_rtsp2.c
    ${sdk_root}/component/media/mmfv2/module_opusc.c
    ${sdk_root}/component/media/mmfv2/module_sport.c
)

#NN module
list(
    APPEND app_sources

    ${sdk_root}/component/media/mmfv2/module_vipnn.c
)

#GYROSENSOR
list(
    APPEND scn_sources
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/gyrosensor_api.c
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/gyrosensor_data_box.c
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/mpu6050/src/driver_mpu6050.c
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/mpu6050/interface/driver_mpu6050_interface_template.c
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/mpu6050/example/driver_mpu6050_basic.c
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/mpu6050/example/driver_mpu6050_fifo.c

    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/icm42670p/src/imu/inv_imu_driver.c
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/icm42670p/src/imu/inv_imu_transport.c
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/icm42670p/src/inv_time.c
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/icm42670p/src/icm42670p_hal.c
)

#SPI
list(
    APPEND scn_sources
    ${CMAKE_CURRENT_LIST_DIR}/src/spi/spi_init.c
)

#USER
list(
    APPEND scn_sources
    ${CMAKE_CURRENT_LIST_DIR}/src/ai_glass_initialize.c
    ${CMAKE_CURRENT_LIST_DIR}/src/ai_glass_media_params.c
    ${CMAKE_CURRENT_LIST_DIR}/src/ai_snapshot_initialize.c
    ${CMAKE_CURRENT_LIST_DIR}/src/lifetime_recording_initialize.c
    ${CMAKE_CURRENT_LIST_DIR}/src/lifetime_snapshot_initialize.c
    ${CMAKE_CURRENT_LIST_DIR}/src/lifetime_audio_initialize.c
    ${CMAKE_CURRENT_LIST_DIR}/src/lifetime_streaming_initialize.c
    ${CMAKE_CURRENT_LIST_DIR}/src/media_filesystem.c
    ${CMAKE_CURRENT_LIST_DIR}/src/nv12tojpg.c
    ${CMAKE_CURRENT_LIST_DIR}/src/wlan_scenario.c
    ${CMAKE_CURRENT_LIST_DIR}/src/ai_glass_version.c
    ${CMAKE_CURRENT_LIST_DIR}/src/wifi_streaming_initialize.c
    ${CMAKE_CURRENT_LIST_DIR}/src/common_basics/source/uart_cmd.c
)

#ENTRY for the project
list(
    APPEND scn_sources
    ${CMAKE_CURRENT_LIST_DIR}/src/main.c
)

list(
    APPEND scn_inc_path
    ${CMAKE_CURRENT_LIST_DIR}/src
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/mpu6050/src
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/mpu6050/interface
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/mpu6050/example
    ${CMAKE_CURRENT_LIST_DIR}/src/gyrosensor/icm42670p/src
    ${CMAKE_CURRENT_LIST_DIR}/src/common_basics/include
    ${CMAKE_CURRENT_LIST_DIR}/src/spi
    ${CMAKE_CURRENT_LIST_DIR}/src/stabilize
    ${CMAKE_CURRENT_LIST_DIR}/src/common_basics/source
)

list(
    APPEND scn_flags
)

list(
    APPEND scn_libs
    commonbasics
)

list(
    APPEND _wrapper
    "-Wl,-wrap,get_fattime"
)

list(JOIN _wrapper " " function_wrapper)

# remosaic library for mmf2_video_example_v1_snapshot_hr_init
ADD_LIBRARY (librtsremosaic STATIC IMPORTED )
SET_PROPERTY ( TARGET librtsremosaic PROPERTY IMPORTED_LOCATION ${sdk_root}/component/video/driver/RTL8735B/librtsremosaic.a )

list(
	APPEND libs
	librtsremosaic
)

#AINR
list(
	APPEND app_sources
	${prj_root}/src/test_model/ainr/ainr.c
	${prj_root}/src/test_model/ainr/ulaw_encode_lookup.S
	${prj_root}/src/test_model/ainr/ulaw_decode_lookup.S
    ${prj_root}/src/test_model/ainr/ulaw_mixup_decode_lookup.S
)

#NN_UTILS
list(
    APPEND scn_sources
	${prj_root}/src/test_model/nn_utils/sigmoid.c
	${prj_root}/src/test_model/nn_utils/quantize.c
	${prj_root}/src/test_model/nn_utils/iou.c
	${prj_root}/src/test_model/nn_utils/nms.c
	${prj_root}/src/test_model/nn_utils/tensor.c
	${prj_root}/src/test_model/nn_utils/class_name.c

	${prj_root}/src/test_model/roi_delta_qp/roi_delta_qp.c   
    ${prj_root}/src/test_model/nnlite/nnlite_api.c
)
list(
	APPEND scn_inc_path
	${prj_root}/src/test_model/ainr
	${prj_root}/src/test_model/nnlite
    ${prj_root}/src/test_model/svm
	${prj_root}/src/test_model
	${prj_root}/src
	${prj_root}/src/${viplite}/sdk/inc
	${prj_root}/src/${viplite}/driver/inc
	${prj_root}/src/${viplite}/hal/inc
	${prj_root}/src/${viplite}/hal/user
	${prj_root}/src/${viplite}/hal/user/freeRTOS
	${prj_root}/src/${viplite}/include
	${prj_root}/src/${viplite}/include/nbg_linker
)
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${function_wrapper}" CACHE INTERNAL "")


