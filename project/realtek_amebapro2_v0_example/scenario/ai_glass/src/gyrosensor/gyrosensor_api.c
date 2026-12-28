/******************************************************************************
*
* Copyright(c) 2007 - 2018 Realtek Corporation. All rights reserved.
*
******************************************************************************/
#include "FreeRTOS.h"
#include "task.h"
#include "diag.h"
#include "hal.h"
#include "log_service.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "gyrosensor_api.h"
#include "ai_glass_media.h"
#include "ftl_common_api.h"

#if defined(AI_DEMO_MPU6050)
#include <driver_mpu6050_basic.h>
#include <driver_mpu6050_fifo.h>
#define MPU6050_FIFO_READ
#elif defined(AI_DEMO_ICM42670P)
#include <icm42670p_hal.h>
#endif

CameraConfig g_camera_cfg = {
    .imu_rate_hz = DEFAULT_IMU_RATE_HZ,
    .enable_stabilization = DEFAULT_ENABLE_STABILIZATION,
    .stabilization_alpha = DEFAULT_STABILIZATION_ALPHA,
    .crop_ratio_min = DEFAULT_CROP_RATIO_MIN,
    .crop_ratio_max = DEFAULT_CROP_RATIO_MAX,
    .rs_readout_time_ms = DEFAULT_RS_READOUT_TIME_MS,
    .ldc_params = {
        .fisheye_params = {
            .rms_error = DEFAULT_RMS_ERROR,
            .camera_matrix = {
                {DEFAULT_CAMERA_MATRIX_00, DEFAULT_CAMERA_MATRIX_01, DEFAULT_CAMERA_MATRIX_02},
                {DEFAULT_CAMERA_MATRIX_10, DEFAULT_CAMERA_MATRIX_11, DEFAULT_CAMERA_MATRIX_12},
                {DEFAULT_CAMERA_MATRIX_20, DEFAULT_CAMERA_MATRIX_21, DEFAULT_CAMERA_MATRIX_22}
            },
            .distortion_coeffs = {
                DEFAULT_DIST_COEFF_0,
                DEFAULT_DIST_COEFF_1,
                DEFAULT_DIST_COEFF_2,
                DEFAULT_DIST_COEFF_3
            },
            .radial_distortion_limit = DEFAULT_RADIAL_DIST_LIMIT
        }
    }
};

static int gyroscope_inited = 0;

// ---------------------------------------------------------------------------
// Calibration offsets
// ---------------------------------------------------------------------------
// Stored in the reserved FLASH_GYRO_OFFSET_BLOCK_BASE block (0x20 bytes):
//   0..3   tag 'G','C','A','L'
//   4..15  gyro offset X/Y/Z (dps)
//   16..27 accel offset X/Y/Z (g)
//   28..31 reserved
typedef struct {
	uint8_t tag[4];
	float gyro_offset_dps[3];
	float accel_offset_g[3];
	uint32_t reserved;
} gyro_calib_flash_t;

typedef char gyro_calib_flash_size_check[(sizeof(gyro_calib_flash_t) <= FLASH_GYRO_OFFSET_BLOCK_SIZE) ? 1 : -1];

static const uint8_t gyro_calib_tag[4] = {'G', 'C', 'A', 'L'};
// Offsets currently applied to readings returned by gyroscope_fifo_read().
static float s_gyro_offset_dps[3] = {0.0f, 0.0f, 0.0f};
static float s_accel_offset_g[3] = {0.0f, 0.0f, 0.0f};
static int s_calib_loaded = 0;

static int gyro_calib_value_valid(float v)
{
	// Reject NaN / Inf and absurd values that would poison compensated samples.
	return isfinite(v) && (fabsf(v) <= 10000.0f);
}

int gyroscope_calib_load(void)
{
	gyro_calib_flash_t cfg;

	memset(&cfg, 0, sizeof(cfg));
	int ret = ftl_common_read(FLASH_GYRO_OFFSET_BLOCK_BASE, (unsigned char *)&cfg, sizeof(cfg));
	if (ret < 0) {
		printf("gyroscope_calib_load: flash read failed %d\r\n", ret);
		memset(s_gyro_offset_dps, 0, sizeof(s_gyro_offset_dps));
		memset(s_accel_offset_g, 0, sizeof(s_accel_offset_g));
		s_calib_loaded = 1;
		return -1;
	}

	if (memcmp(cfg.tag, gyro_calib_tag, sizeof(gyro_calib_tag)) == 0) {
		int valid = 1;
		for (int i = 0; i < 3; i++) {
			if (!gyro_calib_value_valid(cfg.gyro_offset_dps[i]) ||
				!gyro_calib_value_valid(cfg.accel_offset_g[i])) {
				valid = 0;
				break;
			}
		}
		if (valid) {
			memcpy(s_gyro_offset_dps, cfg.gyro_offset_dps, sizeof(s_gyro_offset_dps));
			memcpy(s_accel_offset_g, cfg.accel_offset_g, sizeof(s_accel_offset_g));
			printf("gyroscope_calib_load: gyro=(%f, %f, %f) dps accel=(%f, %f, %f) g\r\n",
				   s_gyro_offset_dps[0], s_gyro_offset_dps[1], s_gyro_offset_dps[2],
				   s_accel_offset_g[0], s_accel_offset_g[1], s_accel_offset_g[2]);
		} else {
			printf("gyroscope_calib_load: flash data invalid, offsets ignored\r\n");
			memset(s_gyro_offset_dps, 0, sizeof(s_gyro_offset_dps));
			memset(s_accel_offset_g, 0, sizeof(s_accel_offset_g));
		}
	} else {
		// No calibration stored yet: no compensation.
		memset(s_gyro_offset_dps, 0, sizeof(s_gyro_offset_dps));
		memset(s_accel_offset_g, 0, sizeof(s_accel_offset_g));
	}

	s_calib_loaded = 1;
	return 0;
}

int gyroscope_calib_save(const float gyro_offset_dps[3], const float accel_offset_g[3])
{
	gyro_calib_flash_t cfg;

	memset(&cfg, 0, sizeof(cfg));
	memcpy(cfg.tag, gyro_calib_tag, sizeof(cfg.tag));
	memcpy(cfg.gyro_offset_dps, gyro_offset_dps, sizeof(cfg.gyro_offset_dps));
	memcpy(cfg.accel_offset_g, accel_offset_g, sizeof(cfg.accel_offset_g));

	int ret = ftl_common_write(FLASH_GYRO_OFFSET_BLOCK_BASE, (unsigned char *)&cfg, sizeof(cfg));
	if (ret < 0) {
		printf("gyroscope_calib_save: flash write failed %d\r\n", ret);
		return -1;
	}

	memcpy(s_gyro_offset_dps, gyro_offset_dps, sizeof(s_gyro_offset_dps));
	memcpy(s_accel_offset_g, accel_offset_g, sizeof(s_accel_offset_g));
	s_calib_loaded = 1;
	return 0;
}

int gyroscope_calib_get_offsets(float gyro_offset_dps[3], float accel_offset_g[3])
{
	if (!s_calib_loaded) {
		gyroscope_calib_load();
	}
	memcpy(gyro_offset_dps, s_gyro_offset_dps, sizeof(s_gyro_offset_dps));
	memcpy(accel_offset_g, s_accel_offset_g, sizeof(s_accel_offset_g));
	return 0;
}

int gyroscope_is_inited(void)
{
	return gyroscope_inited;
}

int gyroscope_fifo_init(void)
{
#if defined(AI_DEMO_MPU6050) && defined(MPU6050_FIFO_READ)
	mpu6050_address_t addr = MPU6050_ADDRESS_AD0_LOW;
	int ret = mpu6050_fifo_init_with_pin(addr, GYROSENSOR_I2C_MTR_SDA, GYROSENSOR_I2C_MTR_SCL);
	if (ret != 0) {
		printf("mpu6050 fifo init failed\r\n");
		return -1;
	} else {
		printf("mpu6050 fifo init success\r\n");
	}
	mpu6050_interface_delay_ms(100);
	mpu6050_fifo_reset2();
	gyroscope_inited = 1;
	return 0;
#elif defined(AI_DEMO_ICM42670P)
	int ret = icm42670p_i2c_init_with_pin(GYROSENSOR_I2C_MTR_SDA, GYROSENSOR_I2C_MTR_SCL);
	if (ret != 0) {
		printf("icm42670p or icm42607p init failed\r\n");
		return -1;
	} else {
		printf("icm42670p or icm42607p init success\r\n");
	}
	gyroscope_inited = 1;
	return 0;
#endif
	return -1;
}


#if defined(AI_DEMO_ICM42670P)
#define GYRO_FS 2000 //must sync with inv_imu_set_gyro_fsr() of icm42670p_hal.c
#define ACCEL_FS 8 //must sync with inv_imu_set_accel_fsr() of icm42670p_hal.c
#define GYRO_ODR 800 //must sync with inv_imu_set_gyro_frequency() of icm42670p_hal.c
static float convert_gyro(int16_t raw, uint16_t fs)
{
	return ((float)raw * fs) / (INT16_MAX);
}
#if !IGN_ACC_DATA
static float convert_accel(int16_t raw, uint16_t fs)
{
	return ((float)raw * fs) / (INT16_MAX);
}
#endif
static gyro_data_t *_gyro_data = NULL;
static uint16_t _gyro_data_len = 0;
static uint16_t _gyro_data_widx = 0;
static float gyroUpdateInterval = 1000.0 / GYRO_ODR; //milliseconds
static float gyrots = 0.0;
static void event_cb(inv_imu_sensor_event_t *evt)
{
	if (!evt || !_gyro_data || _gyro_data_widx >= _gyro_data_len) {
		return;
	}
	// Skip invalid FIFO frames (no valid gyro sample in the event).
	if (!(evt->sensor_mask & (1 << INV_SENSOR_GYRO))) {
		return;
	}

	// Convert to physical units and subtract the stored calibration offsets.
	_gyro_data[_gyro_data_widx].dps[0] = convert_gyro(evt->gyro[0], GYRO_FS) - s_gyro_offset_dps[0];
	_gyro_data[_gyro_data_widx].dps[1] = convert_gyro(evt->gyro[1], GYRO_FS) - s_gyro_offset_dps[1];
	_gyro_data[_gyro_data_widx].dps[2] = convert_gyro(evt->gyro[2], GYRO_FS) - s_gyro_offset_dps[2];
#if !IGN_ACC_DATA
	if (evt->sensor_mask & (1 << INV_SENSOR_ACCEL)) {
		_gyro_data[_gyro_data_widx].g[0] = convert_accel(evt->accel[0], ACCEL_FS) - s_accel_offset_g[0];
		_gyro_data[_gyro_data_widx].g[1] = convert_accel(evt->accel[1], ACCEL_FS) - s_accel_offset_g[1];
		_gyro_data[_gyro_data_widx].g[2] = convert_accel(evt->accel[2], ACCEL_FS) - s_accel_offset_g[2];
	} else {
		_gyro_data[_gyro_data_widx].g[0] = 0.0f;
		_gyro_data[_gyro_data_widx].g[1] = 0.0f;
		_gyro_data[_gyro_data_widx].g[2] = 0.0f;
	}
#endif

	//TODO: every gyro data must sync with video's timestamp
	_gyro_data[_gyro_data_widx].timestamp = gyrots;
	gyrots += gyroUpdateInterval;
	_gyro_data_widx++;
	if (_gyro_data_widx >= _gyro_data_len) {
		printf("icm42670p or icm42607p event_cb: buffer full\r\n");
	}
}
#endif

int gyroscope_fifo_read(gyro_data_t *data, uint16_t len)
{
#if defined(AI_DEMO_MPU6050) && defined(MPU6050_FIFO_READ)
	if (len > 128) {
		return -1;
	}
	static int16_t gs_accel_raw[128][3] = {0};
	static float gs_accel_g[128][3] = {0};
	static int16_t gs_gyro_raw[128][3] = {0};
	static float gs_gyro_dps[128][3] = {0};

	if (data == NULL) {
		return -2;
	}
	if (gyroscope_inited == 0) {

		return -3;

	}
	if (!s_calib_loaded) {
		gyroscope_calib_load();
	}
	if (mpu6050_fifo_read(gs_accel_raw, gs_accel_g,
						  gs_gyro_raw, gs_gyro_dps, &len) != 0) {
		printf("mpu6050 fifo read failed\r\n");
		gyroscope_inited = 0;
		return -4;
	}

	float gyroUpdateInterval = 1000.0 / MPU6050_FIFO_DEFAULT_RATE;
	float timestamp = 0;
	for (int i = 0; i < len ; i++) {
#if !IGN_ACC_DATA
		data[i].g[0] = gs_accel_g[i][0] - s_accel_offset_g[0];
		data[i].g[1] = gs_accel_g[i][1] - s_accel_offset_g[1];
		data[i].g[2] = gs_accel_g[i][2] - s_accel_offset_g[2];
#endif
		//data[i].g_raw[0] = gs_accel_raw[i][0];
		//data[i].g_raw[1] = gs_accel_raw[i][1];
		//data[i].g_raw[2] = gs_accel_raw[i][2];
		data[i].dps[0] = gs_gyro_dps[i][0] - s_gyro_offset_dps[0];
		data[i].dps[1] = gs_gyro_dps[i][1] - s_gyro_offset_dps[1];
		data[i].dps[2] = gs_gyro_dps[i][2] - s_gyro_offset_dps[2];
		//data[i].dps_raw[0] = gs_gyro_raw[i][0];
		//data[i].dps_raw[1] = gs_gyro_raw[i][1];
		//data[i].dps_raw[2] = gs_gyro_raw[i][2];

		//TODO: every gyro data must sync with video's timestamp
		data[i].timestamp = timestamp;
		timestamp += gyroUpdateInterval;
	}

	return len;
#elif defined(AI_DEMO_ICM42670P)
	if (!s_calib_loaded) {
		gyroscope_calib_load();
	}
	_gyro_data = data;
	_gyro_data_len = len;
	_gyro_data_widx = 0;
	int ret = icm42670p_read_fifo(event_cb);
	int written = (int)_gyro_data_widx;
	if (ret >= 0) {
		//printf("icm42670p_read_fifo: %d\r\n", ret);
	} else {
		printf("icm42670p_read_fifo failed: %d\r\n", ret);
	}

	_gyro_data = NULL;
	_gyro_data_len = 0;
	_gyro_data_widx = 0;
	if (ret < 0) {
		return ret;
	}
	// Return the number of samples actually written into data[] (never more than len).
	return written;
#endif
	return -5;
}

int gyroscope_calib_sample(float gyro_avg_dps[3], float accel_avg_g[3], int *sample_count)
{
	static gyro_data_t samples[GYRO_CALIB_SAMPLE_COUNT];
	double sum_dps[3] = {0.0, 0.0, 0.0};
	double sum_g[3] = {0.0, 0.0, 0.0};
	int total = 0;

	if (sample_count) {
		*sample_count = 0;
	}
	memset(gyro_avg_dps, 0, 3 * sizeof(float));
	memset(accel_avg_g, 0, 3 * sizeof(float));

	if (!gyroscope_inited) {
		if (gyroscope_fifo_init() != 0) {
			printf("gyroscope_calib_sample: gyroscope_fifo_init failed\r\n");
			return -1;
		}
	}
	if (!s_calib_loaded) {
		gyroscope_calib_load();
	}

	// Drop any stale samples already queued in the FIFO.
	(void)gyroscope_fifo_read(samples, GYRO_CALIB_SAMPLE_COUNT);

	TickType_t start = xTaskGetTickCount();
	while (total < GYRO_CALIB_SAMPLE_COUNT) {
		if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(3000)) {
			break;
		}
		int n = gyroscope_fifo_read(&samples[total], (uint16_t)(GYRO_CALIB_SAMPLE_COUNT - total));
		if (n > 0) {
			if (n > (GYRO_CALIB_SAMPLE_COUNT - total)) {
				n = GYRO_CALIB_SAMPLE_COUNT - total;
			}
			for (int i = 0; i < n; i++) {
				sum_dps[0] += samples[total + i].dps[0];
				sum_dps[1] += samples[total + i].dps[1];
				sum_dps[2] += samples[total + i].dps[2];
#if !IGN_ACC_DATA
				sum_g[0] += samples[total + i].g[0];
				sum_g[1] += samples[total + i].g[1];
				sum_g[2] += samples[total + i].g[2];
#endif
			}
			total += n;
		} else {
			vTaskDelay(pdMS_TO_TICKS(10));
		}
	}

	if (total > 0) {
		for (int i = 0; i < 3; i++) {
			// samples[] are already offset-compensated; add the applied offset back
			// so the returned averages are raw offsets (same as AT+CALIGSENSOR).
			gyro_avg_dps[i] = (float)(sum_dps[i] / total) + s_gyro_offset_dps[i];
#if !IGN_ACC_DATA
			accel_avg_g[i] = (float)(sum_g[i] / total) + s_accel_offset_g[i];
#else
			accel_avg_g[i] = 0.0f;
#endif
		}
		if (sample_count) {
			*sample_count = total;
		}
	} else {
		printf("gyroscope_calib_sample: no data read\r\n");
		return -1;
	}

	return (total >= GYRO_CALIB_SAMPLE_COUNT) ? 0 : -2;
}

int gyroscope_reset_fifo(void)
{
#if defined(AI_DEMO_MPU6050) && defined(MPU6050_FIFO_READ)
	return mpu6050_fifo_reset2();
#elif defined(AI_DEMO_ICM42670P)
	return icm42670p_reset_fifo();
#endif
	return -1;
}
