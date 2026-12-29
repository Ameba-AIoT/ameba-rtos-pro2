/******************************************************************************
 *
 * Copyright(c) 2007 - 2015 Realtek Corporation. All rights reserved.
 *
 *
 ******************************************************************************/
#include <platform_opts.h>
#include "FreeRTOS.h"
#include "task.h"
#include <platform_stdlib.h>
#include "semphr.h"
#include "device.h"
#include "serial_api.h"
#include "uart_service.h"
#include "wifi_structures.h"
#include "ai_glass_initialize.h"
#include "log_service.h"
#include "sliding_windows.h"
#include "vmcu_monitor.h"
#include "mmf2_mediatime_8735b.h"
#include "ai_glass_dbg.h"
#include "atcmd_single_cmd.h"
#include "gpio_api.h"
#include "vfs.h"
#define SLAVE_CHIP_EN_PIN   PD_18
static gpio_t slave_en_gpio;
static uint8_t slave_en_inited = 0;
static uint8_t slave_en_state = 0;
static volatile uint8_t initial_boot_sync = 1;
static volatile uint8_t query_info_in_progress = 0;
static SemaphoreHandle_t slave_ready_sema = NULL;

typedef struct aisnap_pic_s {
	uint32_t num;
	uint16_t data_length;
	uint8_t *data;
	struct aisnap_pic_s *next;
} aisnap_pic_t;

#define EXTDISK_PLATFORM    VFS_INF_SD //VFS_INF_SD //VFS_INF_EMMC
#define UART_TX             PA_2 //PA_2
#define UART_RX             PA_3 //PA_3
#define UART_BAUDRATE       2000000 //115200 //2000000 //3750000 //4000000
#define MAX_FILENAME_SIZE   128

#define FLOAT_SCALE 1000000.0

volatile uint32_t isp_exposure_time = 0;
volatile uint16_t isp_exposure_gain = 0;
volatile uint16_t isp_red_gain = 0;
volatile uint16_t isp_blue_gain = 0;

static void ai_glass_init_external_disk(void);
static void ai_glass_init_ram_disk(void);
void uart_service_log_init(void);

static const char *ai_glass_disk_name = "aiexdisk";
static uint32_t withsack = 0;
static aisnap_pic_t *filehead = NULL;
static int fw_num = 0;
static int seq_number = 0;
FILE *fw_file = NULL;

typedef struct {
    double rms_error;
    double camera_matrix[3][3];
    double distortion_coeffs[4];
    double radial_distortion_limit;
} FisheyeParams;

typedef struct {
    FisheyeParams fisheye_params;
} LdcParams;

typedef struct {
    int32_t imu_rate_hz;
    bool enable_stabilization;
    float stabilization_alpha;
    float crop_ratio_min;
    float crop_ratio_max;
    float rs_readout_time_ms;
    LdcParams ldc_params;
} CameraConfig;

static uint32_t uart_unpack_uint32(const uint8_t *buf, size_t *offset) {
    uint32_t val = (uint32_t)buf[(*offset)] |
                   ((uint32_t)buf[(*offset) + 1] << 8) |
                   ((uint32_t)buf[(*offset) + 2] << 16) |
                   ((uint32_t)buf[(*offset) + 3] << 24);
    *offset += 4;
    return val;
}

static float uart_unpack_float(const uint8_t *buf, size_t *offset) {
    int32_t raw = (int32_t)uart_unpack_uint32(buf, offset);
    return (float)raw / (float)FLOAT_SCALE;
}

static double uart_unpack_double(const uint8_t *buf, size_t *offset) {
    uint64_t raw_u = 0;
    for (int i = 0; i < 8; i++) {
        raw_u |= ((uint64_t)buf[(*offset)++]) << (8 * i);
    }
    int64_t raw = (int64_t)raw_u;
    return (double)raw / FLOAT_SCALE;
}

static bool uart_unpack_bool(const uint8_t *buf, size_t *offset) {
    return buf[(*offset)++] != 0;
}

static void uart_deserialize_camera_config(const uint8_t *buf, CameraConfig *cfg) {
    size_t offset = 0;
    cfg->imu_rate_hz = (int32_t)uart_unpack_uint32(buf, &offset);
    cfg->enable_stabilization = uart_unpack_bool(buf, &offset);
    cfg->stabilization_alpha = uart_unpack_float(buf, &offset);
    cfg->crop_ratio_min = uart_unpack_float(buf, &offset);
    cfg->crop_ratio_max = uart_unpack_float(buf, &offset);
    cfg->rs_readout_time_ms = uart_unpack_float(buf, &offset);

    FisheyeParams *fp = &cfg->ldc_params.fisheye_params;
    fp->rms_error = uart_unpack_double(buf, &offset);
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            fp->camera_matrix[r][c] = uart_unpack_double(buf, &offset);
        }
    }
    for (int i = 0; i < 4; i++) {
        fp->distortion_coeffs[i] = uart_unpack_double(buf, &offset);
    }
    fp->radial_distortion_limit = uart_unpack_double(buf, &offset);
}

static void print_camera_config(const CameraConfig *cfg) {
    printf("=== CameraConfig Debug Dump ===\n");
    printf("imu_rate_hz = %d\n", cfg->imu_rate_hz);
    printf("enable_stabilization = %d\n", cfg->enable_stabilization);
    printf("stabilization_alpha = %f\n", cfg->stabilization_alpha);
    printf("crop_ratio_min = %f\n", cfg->crop_ratio_min);
    printf("crop_ratio_max = %f\n", cfg->crop_ratio_max);
    printf("rs_readout_time_ms = %f\n", cfg->rs_readout_time_ms);

    const FisheyeParams *fp = &cfg->ldc_params.fisheye_params;
    printf("RMS_error = %lf\n", fp->rms_error);

    for (int r = 0; r < 3; r++) {
        printf("camera_matrix[%d] = [%lf, %lf, %lf]\n",
               r,
               fp->camera_matrix[r][0],
               fp->camera_matrix[r][1],
               fp->camera_matrix[r][2]);
    }

    printf("distortion_coeffs = [%lf, %lf, %lf, %lf]\n",
           fp->distortion_coeffs[0],
           fp->distortion_coeffs[1],
           fp->distortion_coeffs[2],
           fp->distortion_coeffs[3]);

    printf("radial_distortion_limit = %lf\n", fp->radial_distortion_limit);
}

volatile int snap_mode =0;
static void check_req_sample_fun(uartcmdpacket_t *param)
{
#if 0
	printf("cmd sync_word = 0x%02x\r\n", param->uart_pkt.sync_word);
	printf("cmd seq_number = 0x%02x\r\n", param->uart_pkt.seq_number);
	printf("cmd length = 0x%04x\r\n", param->uart_pkt.length);
	printf("cmd opcode = 0x%04x\r\n", param->uart_pkt.opcode);
	for (int i = 0; i < param->uart_pkt.length - 2; i++) {
		printf("cmd data_buf[%d] = 0x%02x\r\n", i, param->uart_pkt.data_buf[i]);
	}
	printf("cmd checksum = 0x%02x\r\n", param->uart_pkt.checksum);
	printf("cmd exp_seq_number = 0x%02x\r\n", param->exp_seq_number);
#endif
}

void slave_chip_enable_high(void)
{
	if (!slave_en_inited) {
		gpio_init(&slave_en_gpio, SLAVE_CHIP_EN_PIN);
		gpio_dir(&slave_en_gpio, PIN_OUTPUT);
		gpio_mode(&slave_en_gpio, PullNone);
		slave_en_inited = 1;
	}
	if (!slave_ready_sema) {
		slave_ready_sema = xSemaphoreCreateBinary();
	}
	if (slave_en_state == 0) {
		xSemaphoreTake(slave_ready_sema, 0); // clear any stale signal
		gpio_write(&slave_en_gpio, 1);
		slave_en_state = 1;
		if (!initial_boot_sync) {
			printf("Slave CHIP_EN set HIGH, waiting for Slave POWER_ON + QUERY_INFO sync...\r\n");
			if (xSemaphoreTake(slave_ready_sema, pdMS_TO_TICKS(3000)) == pdTRUE) {
				printf("Slave QUERY_INFO sync done, proceeding with command!\r\n");
			} else {
				printf("Wait Slave QUERY_INFO sync timeout, proceeding anyway...\r\n");
			}
		}
	} else {
		gpio_write(&slave_en_gpio, 1);
	}
}

void slave_chip_enable_low(void)
{
	if (!slave_en_inited) {
		gpio_init(&slave_en_gpio, SLAVE_CHIP_EN_PIN);
		gpio_dir(&slave_en_gpio, PIN_OUTPUT);
		gpio_mode(&slave_en_gpio, PullNone);
		slave_en_inited = 1;
	}
	gpio_write(&slave_en_gpio, 0);
	slave_en_state = 0;
}

void print_wlan_soc_power_status(uint16_t pwr_status)
{
	switch (pwr_status) {
	case UART_PWR_NORMAL:
		printf("get wlan soc power status UART_PWR_NORMAL\r\n");
		break;
	case UART_PWR_DLPS:
		printf("get wlan soc power status UART_PWR_DLPS\r\n");
		break;
	case UART_PWR_OFF:
		printf("get wlan soc power status UART_PWR_OFF\r\n");
		break;
	case UART_PWR_APON:
		printf("get wlan soc power status UART_PWR_APON\r\n");
		break;
	case UART_PWR_HTTP_CONN:
		printf("get wlan soc power status UART_PWR_HTTP_CONN\r\n");
		break;
	case UART_PWR_WIFI_OTA_SUCCESS:
		printf("get wlan soc power status UART_PWR_WIFI_OTA_SUCCESS\r\n");
		break;
	case UART_PWR_WIFI_OTA_SUCCESS_BT_OTA_READY:
		printf("get wlan soc power status UART_PWR_WIFI_OTA_SUCCESS_BT_OTA_READY\r\n");
		break;
	case AI_GLASS_WIFI_OTA_FAILED:
		printf("get wlan soc power status AI_GLASS_WIFI_OTA_FAILED\r\n");
		break;
	default:
		printf("get wlan soc power status unkown\r\n");
		break;
	}
}

void print_wlan_soc_status(ai_glass_status_e status)
{
	switch (status) {
	case AI_GLASS_CMD_COMPLETE:
		printf("get wlan soc status AI_GLASS_CMD_COMPLETE\r\n");
		break;
	case AI_GLASS_CMD_DISALLOW:
		printf("get wlan soc status AI_GLASS_CMD_DISALLOW\r\n");
		break;
	case AI_GLASS_CMD_UNKNOWN:
		printf("get wlan soc status AI_GLASS_CMD_UNKNOWN\r\n");
		break;
	case AI_GLASS_PARAMS_ERR:
		printf("get wlan soc status AI_GLASS_PARAMS_ERR\r\n");
		break;
	case AI_GLASS_BUSY:
		printf("get wlan soc status AI_GLASS_BUSY\r\n");
		break;
	case AI_GLASS_PROC_FAIL:
		printf("get wlan soc status AI_GLASS_PROC_FAIL\r\n");
		break;
	case AI_GLASS_ONE_WIRE_EXT:
		printf("get wlan soc status AI_GLASS_ONE_WIRE_EXT\r\n");
		break;
	case AI_GLASS_TTS_REQ:
		printf("get wlan soc status AI_GLASS_TTS_REQ\r\n");
		break;
	case AI_GLASS_MUSIC_REQ:
		printf("get wlan soc status AI_GLASS_MUSIC_REQ\r\n");
		break;
	case AI_GLASS_VERS_INCOMP:
		printf("get wlan soc status AI_GLASS_VERS_INCOMP\r\n");
		break;
	case AI_GLASS_GATT:
		printf("get wlan soc status AI_GLASS_GATT\r\n");
		break;
	case AI_GLASS_GATT_ERR:
		printf("get wlan soc status AI_GLASS_GATT_ERR\r\n");
		break;
	case AI_GLASS_SD_FULL:
		printf("get wlan soc status AI_GLASS_SD_FULL\r\n");
		break;
	case AI_GLASS_OTA_FILE_NOT_EXISTED:
		printf("get wlan soc status AI_GLASS_OTA_FILE_NOT_EXISTED\r\n");
		break;
	case AI_GLASS_SCEN_ERR:
		printf("get wlan soc status AI_GLASS_SCEN_ERR\r\n");
		break;
	case AI_GLASS_OTA_PROCESS_FAILED:
		printf("get wlan soc status AI_GLASS_OTA_PROCESS_FAILED\r\n");
		break;
	case AI_GLASS_OTA_BATTERY_LOW:
		printf("get wlan soc status AI_GLASS_OTA_BATTERY_LOW\r\n");
		break;
	default:
		printf("get wlan soc status Unkown\r\n");
		break;
	}
}

static aisnap_pic_t *insert_by_num(aisnap_pic_t *head, aisnap_pic_t *new_node)
{
	if (head == NULL || new_node->num < head->num) {
		new_node->next = head;
		return new_node;
	}

	aisnap_pic_t *current = head;

	while (current->next != NULL && current->next->num < new_node->num) {
		current = current->next;
	}

	if (current->num != new_node->num) {
		new_node->next = current->next;
		current->next = new_node;
	}

	return head;
}

static void delete_all_nodes(aisnap_pic_t **head_ref)
{
	aisnap_pic_t *current = *head_ref;
	aisnap_pic_t *next_node;

	while (current != NULL) {
		next_node = current->next;
		free(current);
		current = next_node;
	}

	*head_ref = NULL;
}

static int find_first_existing_interval(aisnap_pic_t *head, uint32_t *seq_start, uint32_t seq_end, uint32_t *exist_interval_start, uint32_t *exist_interval_end)
{
	if (head == NULL) {
		return 0;
	}

	aisnap_pic_t *current = head;
	int found = 0;

	while (current != NULL && current->num < *seq_start) {
		current = current->next;
	}

	if (current != NULL && current->num == *seq_start) {
		while (current != NULL && current->num == *seq_start) {
			(*seq_start)++;
			current = current->next;
		}
	}

	while (current != NULL && current->num <= seq_end) {
		if (current->num == *seq_start) {
			if (!found) {
				*exist_interval_start = current->num;
				found = 1;
			}
			*exist_interval_end = current->num;
			(*seq_start)++;
		} else if (found) {
			return 1;
		}

		current = current->next;
	}

	return found;
}

static aisnap_pic_t *create_node(uint32_t num, uint32_t data_length, uint8_t *data)
{
	aisnap_pic_t *new_node = (aisnap_pic_t *)malloc(sizeof(aisnap_pic_t));
	if (!new_node) {
		printf("Memory allocation failed!\n");
		return NULL;
	}

	new_node->num = num;
	new_node->data_length = data_length;

	if (data_length > 0 && data != NULL) {
		new_node->data = (uint8_t *)malloc(data_length * sizeof(uint8_t));
		if (new_node->data) {
			memcpy(new_node->data, data, data_length);
		} else {
			printf("Data memory allocation failed!\n");
			free(new_node);
			return NULL;
		}
	} else {
		new_node->data = NULL;
	}

	new_node->next = NULL;
	return new_node;
}

static void write_list_to_file(const char *filename, aisnap_pic_t *head)
{
	static uint32_t ai_snap_idx = 0;
	char unique_filename[64] = {0};
	snprintf(unique_filename, sizeof(unique_filename), "sd:/ai_snapshot_%lu_%lu.jpg",
	         (unsigned long)mm_read_mediatime_ms(), (unsigned long)(++ai_snap_idx));

	FILE *file = fopen(unique_filename, "wb");
	if (file == NULL) {
		printf("Error opening file %s for writing.\r\n", unique_filename);
		return;
	}

	uint32_t total_wb = 0;
	aisnap_pic_t *current = head;
	while (current != NULL) {
		if (current->data_length > 0 && current->data != NULL) {
			int wb = fwrite(current->data, sizeof(uint8_t), current->data_length, file);
			if (wb > 0) {
				total_wb += wb;
			}
		}
		current = current->next;
	}
	printf("Saved AI snapshot to %s, total_wb = %lu\r\n", unique_filename, total_wb);
	fclose(file);
}

typedef struct snapshot_pkt_s {
	uint8_t     status;
	uint8_t     version;
	uint8_t     q_vlaue;
	float       ROIX_TL;
	float       ROIY_TL;
	float       ROIX_BR;
	float       ROIY_BR;
	uint16_t    RESIZE_W;
	uint16_t    RESIZE_H;
	uint8_t     lifetime_file_name_len;
	char        lifetime_file_name[49];
	uint32_t    isp_exposure_time;
	uint16_t    isp_exposure_gain;
	uint16_t    isp_red_gain;
	uint16_t    isp_blue_gain;
} snapshot_pkt_t;

// UART_RX_OPC_RESP_POWER_ON
static void ai_glass_get_power_on(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_POWER_ON at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	//vmcu_on_booted_complete();
	printf("End of UART_RX_OPC_RESP_POWER_ON at %lu\r\n", mm_read_mediatime_ms());
	if (!query_info_in_progress) {
		query_info_in_progress = 1;
		fCMDGETQINFO(NULL);
	}

	// take snapshot
	// printf("Take snapshot after power on\r\n");
	// uint8_t reserve_buffer[128] = {0};
	// // int argc = 0;
	// // char *argv[MAX_ARGC] = {0};
	// uint8_t mode = 0; // 0: lifetime snapshot, 1: AI snapshot
	// uint8_t snap_status = 0;

	// snapshot_pkt_t *ai_snap_pkt_params = malloc(sizeof(snapshot_pkt_t));

	// memset(ai_snap_pkt_params, 0x00, sizeof(snapshot_pkt_t));

	// ai_snap_pkt_params->status = snap_status;
	// ai_snap_pkt_params->version = 1;
	// ai_snap_pkt_params->q_vlaue = 0;//8;
	// ai_snap_pkt_params->ROIX_TL = 0.0;
	// ai_snap_pkt_params->ROIY_TL = 0.0;
	// ai_snap_pkt_params->ROIX_BR = 0.0;
	// ai_snap_pkt_params->ROIY_BR = 0.0;
	// ai_snap_pkt_params->RESIZE_W = 0;//640;
	// ai_snap_pkt_params->RESIZE_H = 0;//480;
	// ai_snap_pkt_params->lifetime_file_name_len = 30;
	// snprintf(ai_snap_pkt_params->lifetime_file_name,
    //      sizeof(ai_snap_pkt_params->lifetime_file_name),
    //      "%s", "PICTURE_0_0_19800106_000146");
	// ai_snap_pkt_params->isp_exposure_time = isp_exposure_time;
	// ai_snap_pkt_params->isp_exposure_gain = isp_exposure_gain;
	// ai_snap_pkt_params->isp_red_gain = isp_red_gain;
	// ai_snap_pkt_params->isp_blue_gain = isp_blue_gain;

	// printf("[SNAPSHOT PARAM SENT] isp_exposure_time:%u\r\n", ai_snap_pkt_params->isp_exposure_time);
	// printf("[SNAPSHOT PARAM SENT] isp_exposure_gain:%u\r\n", ai_snap_pkt_params->isp_exposure_gain);
	// printf("[SNAPSHOT PARAM SENT] isp_red_gain:%u\r\n", ai_snap_pkt_params->isp_red_gain);
	// printf("[SNAPSHOT PARAM SENT] isp_blue_gain:%u\r\n", ai_snap_pkt_params->isp_blue_gain);
	
	// uart_params_t reserve_param = {
	// 	.data = (uint8_t *)(reserve_buffer),
	// 	.length = 41,
	// 	.next = NULL
	// };
	// uart_params_t isp_blue_gain_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->isp_blue_gain),
	// 	.length = 3,
	// 	.next = &reserve_param
	// };
	// uart_params_t isp_red_gain_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->isp_red_gain),
	// 	.length = 3,
	// 	.next = &isp_blue_gain_param
	// };
	// uart_params_t isp_exposure_gain_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->isp_exposure_gain),
	// 	.length = 4,
	// 	.next = &isp_red_gain_param
	// };
	// uart_params_t isp_exposure_time_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->isp_exposure_time),
	// 	.length = 5,
	// 	.next = &isp_exposure_gain_param
	// };
	// uart_params_t lifetime_filename_param = {
	// 	.data = (uint8_t *)(ai_snap_pkt_params->lifetime_file_name),
	// 	.length = 48,
	// 	.next = &isp_exposure_time_param
	// };
	// uart_params_t lifetime_filename_len_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->lifetime_file_name_len),
	// 	.length = 1,
	// 	.next = &lifetime_filename_param
	// };
	// uart_params_t RESIZE_H_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->RESIZE_H),
	// 	.length = 2,
	// 	.next = &lifetime_filename_len_param
	// };
	// uart_params_t RESIZE_W_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->RESIZE_W),
	// 	.length = 2,
	// 	.next = &RESIZE_H_param
	// };
	// uart_params_t ROIY_BR_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->ROIY_BR),
	// 	.length = 4,
	// 	.next = &RESIZE_W_param
	// };
	// uart_params_t ROIX_BR_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->ROIX_BR),
	// 	.length = 4,
	// 	.next = &ROIY_BR_param
	// };
	// uart_params_t ROIY_TL_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->ROIY_TL),
	// 	.length = 4,
	// 	.next = &ROIX_BR_param
	// };
	// uart_params_t ROIX_TL_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->ROIX_TL),
	// 	.length = 4,
	// 	.next = &ROIY_TL_param
	// };
	// uart_params_t q_value_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->q_vlaue),
	// 	.length = 1,
	// 	.next = &ROIX_TL_param
	// };
	// uart_params_t version_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->version),
	// 	.length = 1,
	// 	.next = &q_value_param
	// };
	// uart_params_t status_param = {
	// 	.data = (uint8_t *)(&ai_snap_pkt_params->status),
	// 	.length = 1,
	// 	.next = &version_param
	// };
	// uart_params_t mode_param = {
	// 	.data = (uint8_t *)(&mode),
	// 	.length = 1,
	// 	.next = &status_param
	// };
	// ai_glass_status_e ack_result;
	// printf("snapshot status = 0x%02x\r\n", uart_send_packet(UART_TX_OPC_CMD_SNAPSHOT, &mode_param, false, 800, 3, &ack_result));
	// printf("UART_TX_OPC_CMD_SNAPSHOT = %lu\r\n", mm_read_mediatime_ms());
	// free(ai_snap_pkt_params);
}

static void ai_glass_get_power_down(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_POWER_DOWN at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	if (result == AI_GLASS_CMD_COMPLETE) {
		printf("Power down complete (0x00), setting slave CHIP_EN LOW\r\n");
		slave_chip_enable_low();
	} else if (result == AI_GLASS_BUSY) {
		printf("Slave is BUSY (0x04), retrying power down after 5 seconds...\r\n");
		vTaskDelay(pdMS_TO_TICKS(5000));
		fCMDPOWERDOWN(NULL);
	}
	//vmcu_on_booted_complete();
	printf("End of UART_RX_OPC_RESP_POWER_DOWN at %lu\r\n", mm_read_mediatime_ms());
}

// UART_RX_OPC_RESP_QUERY_INFO
static void ai_glass_get_query_info(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_QUERY_INFO at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint16_t temp_pic_size = param->uart_pkt.data_buf[0] | (param->uart_pkt.data_buf[1] << 8);
	uint16_t temp_buffer_size = param->uart_pkt.data_buf[2] | (param->uart_pkt.data_buf[3] << 8);
	uint8_t protocol_ver = param->uart_pkt.data_buf[4];
	uint8_t wifi_ic_type = param->uart_pkt.data_buf[5];
	uint8_t ai_glass_version_reserve = param->uart_pkt.data_buf[6];
	uint8_t ai_glass_version_major = param->uart_pkt.data_buf[7];
	uint8_t ai_glass_version_minor = param->uart_pkt.data_buf[8];
	uint8_t ai_glass_version_patch = param->uart_pkt.data_buf[9];
	isp_exposure_time = param->uart_pkt.data_buf[10] | (param->uart_pkt.data_buf[11] << 8) |
										(param->uart_pkt.data_buf[12] << 16) | (param->uart_pkt.data_buf[13] << 24) | (param->uart_pkt.data_buf[14] << 32);
	isp_exposure_gain = param->uart_pkt.data_buf[15] | (param->uart_pkt.data_buf[16] << 8) | (param->uart_pkt.data_buf[17] << 16) | (param->uart_pkt.data_buf[18] << 24);
	isp_red_gain = param->uart_pkt.data_buf[19] | (param->uart_pkt.data_buf[20] << 8) | (param->uart_pkt.data_buf[21] << 16);
	isp_blue_gain = param->uart_pkt.data_buf[22] | (param->uart_pkt.data_buf[23] << 8) | (param->uart_pkt.data_buf[24] << 16);


	printf("get pic size = %u\r\n", temp_pic_size);
	printf("get buffer size = %u\r\n", temp_buffer_size);
	printf("get protocol ver = %u\r\n", protocol_ver);
	printf("get wifi ic type = %u\r\n", wifi_ic_type);
	printf("get ai_glass version reserve = %u\r\n", ai_glass_version_reserve);
	printf("get ai_glass version major = %u\r\n", ai_glass_version_major);
	printf("get ai_glass_version_minor = %u\r\n", ai_glass_version_minor);
	printf("get ai_glass_version_patch = %u\r\n", ai_glass_version_patch);
	printf("get isp_exposure_time = %lu\r\n", isp_exposure_time);
	printf("get isp_exposure_gain = %u\r\n", isp_exposure_gain);
	printf("get isp_red_gain = %u\r\n", isp_red_gain);
	printf("get isp_blue_gain = %u\r\n", isp_blue_gain);

	uart_service_set_pic_size(temp_pic_size + EMPTY_PACKET_LEN);
	uart_service_set_buff_size(temp_buffer_size + EMPTY_PACKET_LEN);
	printf("End of UART_RX_OPC_RESP_QUERY_INFO at %lu\r\n", mm_read_mediatime_ms());
	query_info_in_progress = 0;
	if (initial_boot_sync) {
		initial_boot_sync = 0;
		fCMDPOWERDOWN(NULL);
	} else if (slave_ready_sema) {
		xSemaphoreGive(slave_ready_sema);
	}
}

// UART_RX_OPC_RESP_GET_POWER_STATE
static void ai_glass_get_power_status(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_GET_POWER_STATE at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	print_wlan_soc_power_status(result);
	printf("End of UART_RX_OPC_RESP_GET_POWER_STATE at %lu\r\n", mm_read_mediatime_ms());
}

// UART_RX_OPC_RESP_UPDATE_WIFI_INFO
static void ai_glass_get_update_wifi_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_UPDATE_WIFI_INFO at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	printf("End of UART_RX_OPC_RESP_UPDATE_WIFI_INFO at %lu\r\n", mm_read_mediatime_ms());
}

// UART_RX_OPC_RESP_SNAPSHOT
static void ai_glass_get_snapshot_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_SNAPSHOT at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	printf("End of UART_RX_OPC_RESP_SNAPSHOT at %lu\r\n", mm_read_mediatime_ms());
	if (snap_mode == 0) {
		if (result == AI_GLASS_CMD_COMPLETE) {
			fCMDPOWERDOWN(NULL);
		}
	} else if (snap_mode == 1) {
		if (result == AI_GLASS_CMD_COMPLETE) {
			fCMDGETFNAME(NULL);
		}
	}
}

// UART_RX_OPC_RESP_GET_FILE_NAME
static void ai_glass_get_filename_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_GET_FILE_NAME at %lu\r\n", mm_read_mediatime_ms());
	uint8_t ai_file_name[MAX_FILENAME_SIZE] = {0};
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	uint16_t filenamelength = param->uart_pkt.data_buf[1] | (param->uart_pkt.data_buf[2] << 8);
	uint32_t temp_snapshot_image_size = param->uart_pkt.data_buf[3] | (param->uart_pkt.data_buf[4] << 8) | (param->uart_pkt.data_buf[5] << 16) |
										(param->uart_pkt.data_buf[6] << 24);
	uint8_t temp_file_name[MAX_FILENAME_SIZE] = {0};
	memset(temp_file_name, 0x00, MAX_FILENAME_SIZE);
	for (uint16_t i = 0; i < filenamelength && i < (MAX_FILENAME_SIZE - 1); i++) {
		temp_file_name[i] = param->uart_pkt.data_buf[i + 7];
	}
	printf("result = 0X%02x\r\n", result);
	printf("filename length = %u\r\n", filenamelength);
	printf("snapshot image size = %lu\r\n", temp_snapshot_image_size);
	printf("file name = %s\r\n", temp_file_name);
	vmcu_set_ai_img_size(temp_snapshot_image_size);
	memcpy(ai_file_name, temp_file_name, MAX_FILENAME_SIZE);
	printf("End of UART_RX_OPC_RESP_GET_FILE_NAME at %lu\r\n", mm_read_mediatime_ms());
	if (snap_mode == 1 && result == AI_GLASS_CMD_COMPLETE) {
		fCMDGETPICDATASL(NULL);
	}
}

// Function to determine if a sequence number is in range considering overflow
static bool is_seq_in_range(uint32_t seq, uint32_t base, uint32_t next)
{
	if (base <= next) {
		return (seq > base && seq <= next);
	} else {  // handle wrap-around scenario
		return (seq > base || seq <= next);
	}
}

static uint32_t expected_next_seq_num = 0;
static uint32_t expected_current_seq_num = 0;

// UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW
static void tcp_ack_with_sack(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW SACK  at %lu\r\n", mm_read_mediatime_ms());
	
	uint16_t windows_size = vmcu_get_window_size();
	uint8_t ack_label;
	uartcmdpacket_t *query_pkt = (uartcmdpacket_t *) & (param->uart_pkt);
	uint32_t recv_pic_packet_seq_num = query_pkt->uart_pkt.data_buf[0] | (query_pkt->uart_pkt.data_buf[1] << 8) | (query_pkt->uart_pkt.data_buf[2] << 16) |
									   (query_pkt->uart_pkt.data_buf[3] << 24);
	uint8_t packet_label = query_pkt->uart_pkt.data_buf[4];
	uint32_t reserve = query_pkt->uart_pkt.data_buf[5] | (query_pkt->uart_pkt.data_buf[6] << 8) | (query_pkt->uart_pkt.data_buf[7] << 16);
	uint16_t data_length = (query_pkt->uart_pkt.data_buf[8]) | (query_pkt->uart_pkt.data_buf[9] << 8);

	printf("recv_pic_packet_seq_num: %lu\r\n", recv_pic_packet_seq_num);
	printf("received packet_label: %u\r\n", packet_label);
	printf("reserve: %lu\r\n", reserve);
	printf("data_length: %u\r\n", data_length);

	expected_current_seq_num = get_expected_tcp_seq_num();
	printf("tcp_ack_with_sack: expected_current_seq_num=%u, expected_next_seq_num=%u\n",
       expected_current_seq_num, expected_next_seq_num);
	if (is_seq_in_range(recv_pic_packet_seq_num, expected_current_seq_num, expected_current_seq_num + windows_size)) {

	}

	if (recv_pic_packet_seq_num == expected_current_seq_num) {
		filehead = insert_by_num(filehead, create_node(recv_pic_packet_seq_num, data_length, &(param->uart_pkt.data_buf[10])));
		expected_next_seq_num = expected_current_seq_num + 1;
		set_expected_tcp_seq_num(expected_next_seq_num);
	} else {
		expected_next_seq_num = expected_current_seq_num;
	}

	//Send acknowledgement command
	if ((packet_label & 0x01) != 0) {
		ack_label = packet_label | 0x02; // set FIN = 1
		// close the file
		//check_req_sample_fun(param);
		printf("get final data\r\n");
		write_list_to_file("aiglass:/ai_snapshot.jpg", filehead);
		delete_all_nodes(&filehead);
		filehead = NULL;
	} else {
		ack_label = packet_label;
	}

	// uint32_t expected_seq_num = pic_packet_seq_num + 1;

	uart_params_t acklabel_param = {
		.data = (uint8_t *)(&ack_label),
		.length = 1,
		.next = NULL
	};
	uart_params_t winsize_param = {
		.data = (uint8_t *)(&windows_size),
		.length = 2,
		.next = &acklabel_param
	};
	uart_params_t seqnum_param = {
		.data = (uint8_t *)(&expected_next_seq_num),
		.length = 4,
		.next = &winsize_param
	};

	static int duplicate_time = 0;
	uint32_t get_cur_time = mm_read_mediatime_ms();
	// if ((get_cur_time % 10 >= 1 && get_cur_time % 10 <= 5) || duplicate_time > 6) {
	// 	duplicate_time = 0;
	// 	ai_glass_status_e ack_result;
	// 	uart_send_packet(UART_TX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW_ACK, &seqnum_param, true, 2000, 1, &ack_result);
	// 	printf("UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW = %lu, %lu\r\n", get_cur_time, expected_next_seq_num);
	if ((get_cur_time % 10 >= 1 && get_cur_time % 10 <= 8) || duplicate_time > 6) {
    duplicate_time = 0;
	ai_glass_status_e ack_result;
    uart_send_packet(UART_TX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW_ACK, &seqnum_param, true, 2000, 1, &ack_result);
    printf("UART_RX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW_ACK = %u, %u\r\n",get_cur_time, expected_next_seq_num);
	} else {
		duplicate_time ++;
		printf("not send UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW SACK = %lu, %lu\r\n", get_cur_time, expected_next_seq_num);
	}
	printf("End of UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW SACK at %lu\r\n", mm_read_mediatime_ms());
	if ((packet_label & 0x01) != 0) {
		fCMDSTOPPIC(NULL);
	}
}

// UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW
static void tcp_ack_without_sack(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW at %lu\r\n", mm_read_mediatime_ms());
	//uint32_t expected_next_seq_num = 0;
	uint16_t windows_size = vmcu_get_window_size();
	uint8_t ack_label;
	uartcmdpacket_t *query_pkt = (uartcmdpacket_t *) & (param->uart_pkt);
	uint32_t recv_pic_packet_seq_num = query_pkt->uart_pkt.data_buf[0] | (query_pkt->uart_pkt.data_buf[1] << 8) | (query_pkt->uart_pkt.data_buf[2] << 16) |
									   (query_pkt->uart_pkt.data_buf[3] << 24);
	uint8_t packet_label = query_pkt->uart_pkt.data_buf[4];
	uint32_t reserve = query_pkt->uart_pkt.data_buf[5] | (query_pkt->uart_pkt.data_buf[6] << 8) | (query_pkt->uart_pkt.data_buf[7] << 16);
	uint16_t data_length = (query_pkt->uart_pkt.data_buf[8]) | (query_pkt->uart_pkt.data_buf[9] << 8);

	printf("recv_pic_packet_seq_num: %lu\r\n", recv_pic_packet_seq_num);
	printf("received packet_label: %u\r\n", packet_label);
	printf("reserve: %lu\r\n", reserve);
	printf("data_length: %u\r\n", data_length);
	printf("tcp_ack_without_sack: expected_current_seq_num=%u, expected_next_seq_num=%u\n",
       expected_current_seq_num, expected_next_seq_num);
	expected_current_seq_num = get_expected_tcp_seq_num();

	if (recv_pic_packet_seq_num == expected_current_seq_num) {
		filehead = insert_by_num(filehead, create_node(recv_pic_packet_seq_num, data_length, &(param->uart_pkt.data_buf[10])));
		expected_next_seq_num = expected_current_seq_num + 1;
		set_expected_tcp_seq_num(expected_next_seq_num);
	} else {
		expected_next_seq_num = expected_current_seq_num;
	}

	//Send acknowledgement command
	if ((packet_label & 0x01) != 0) {
		ack_label = packet_label | 0x02; // set FIN = 1
		// close the file
		//check_req_sample_fun(param);
		printf("get final data\r\n");
		write_list_to_file("aiglass:/ai_snapshot.jpg", filehead);
		delete_all_nodes(&filehead);
		filehead = NULL;
	} else {
		ack_label = packet_label;
	}

	// uint32_t expected_seq_num = pic_packet_seq_num + 1;

	uart_params_t acklabel_param = {
		.data = (uint8_t *)(&ack_label),
		.length = 1,
		.next = NULL
	};
	uart_params_t winsize_param = {
		.data = (uint8_t *)(&windows_size),
		.length = 2,
		.next = &acklabel_param
	};
	uart_params_t seqnum_param = {
		.data = (uint8_t *)(&expected_next_seq_num),
		.length = 4,
		.next = &winsize_param
	};

	static int duplicate_time = 0;
	uint32_t get_cur_time = mm_read_mediatime_ms();
	if (1) {//(get_cur_time % 10 >= 1 && get_cur_time % 10 <= 5) || duplicate_time > 6) {
		duplicate_time = 0;
		ai_glass_status_e ack_result;
		uart_send_packet(UART_TX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW_ACK, &seqnum_param, true, 2000, 1, &ack_result);
		printf("UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW = %lu, %lu\r\n", get_cur_time, expected_next_seq_num);
	} else {
		duplicate_time ++;
		printf("not send UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW = %lu, %lu\r\n", get_cur_time, expected_next_seq_num);
	}
	printf("End of UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW at %lu\r\n", mm_read_mediatime_ms());
	if ((packet_label & 0x01) != 0) {
		fCMDSTOPPIC(NULL);
	}
}

// UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW
static void ai_glass_get_pic_data_tcp_resp(uartcmdpacket_t *param)
{
	if (withsack) {
		tcp_ack_with_sack(param);
	} else {
		tcp_ack_without_sack(param);
	}
}

// UART_RX_OPC_RESP_TRANS_PIC_STOP
static void ai_glass_get_stop_trans_pic_resp(uartcmdpacket_t *param)
{
	// close the file
	printf("Get UART_RX_OPC_RESP_TRANS_PIC_STOP at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	printf("End of UART_RX_OPC_RESP_TRANS_PIC_STOP at %lu\r\n", mm_read_mediatime_ms());
	fCMDPOWERDOWN(NULL);
}

// UART_RX_OPC_RESP_RECORD_START
static void ai_glass_get_record_start_resp(uartcmdpacket_t *param)
{
	// close the file
	printf("Get UART_RX_OPC_RESP_RECORD_START at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	printf("End of UART_RX_OPC_RESP_RECORD_START at %lu\r\n", mm_read_mediatime_ms());
}

// UART_RX_OPC_RESP_RECORD_CONT
static void ai_glass_get_record_cont_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_RECORD_CONT at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	printf("End of UART_RX_OPC_RESP_RECORD_CONT at %lu\r\n", mm_read_mediatime_ms());
}

// UART_RX_OPC_RESP_RECORD_STOP
static void ai_glass_get_record_stop_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_RECORD_STOP at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	printf("End of UART_RX_OPC_RESP_RECORD_STOP at %lu\r\n", mm_read_mediatime_ms());
	fCMDPOWERDOWN(NULL);
}

// UART_RX_OPC_RESP_GET_FILE_CNT
static void ai_glass_get_file_cnt_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_GET_FILE_CNT at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	uint16_t snapshot_filenum = param->uart_pkt.data_buf[1] | (param->uart_pkt.data_buf[2] << 8);
	uint16_t video_filenum = param->uart_pkt.data_buf[3] | (param->uart_pkt.data_buf[4] << 8);

	printf("result = 0x%02x\r\n", result);
	printf("snapshot filenum = %u\r\n", snapshot_filenum);
	printf("video filenum = %u\r\n", video_filenum);
	printf("End of UART_RX_OPC_RESP_GET_FILE_CNT at %lu\r\n", mm_read_mediatime_ms());
}

// UART_RX_OPC_RESP_DELETE_FILE
static void ai_glass_get_delete_file_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_DELETE_FILE at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	printf("End of UART_RX_OPC_RESP_DELETE_FILE at %lu\r\n", mm_read_mediatime_ms());
}

// UART_RX_OPC_RESP_DELETE_ALL_FILES
static void ai_glass_get_delete_all_file_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_DELETE_ALL_FILES at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	printf("result = 0x%02x\r\n", result);
	printf("End of UART_RX_OPC_RESP_DELETE_ALL_FILES at %lu\r\n", mm_read_mediatime_ms());
}

// UART_RX_OPC_RESP_GET_SD_INFO
static void ai_glass_get_sd_info_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_GET_SD_INFO at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint32_t used_size = param->uart_pkt.data_buf[0] | (param->uart_pkt.data_buf[1] << 8) | (param->uart_pkt.data_buf[2] << 16) |
						 (param->uart_pkt.data_buf[3] << 24);
	uint32_t total_size =  param->uart_pkt.data_buf[4] | (param->uart_pkt.data_buf[5] << 8) | (param->uart_pkt.data_buf[6] << 16) |
						   (param->uart_pkt.data_buf[7] << 24);

	printf("Get memory size = %lu/%luKB\r\n", used_size, total_size);
	printf("End of UART_RX_OPC_RESP_GET_SD_INFO at %lu\r\n", mm_read_mediatime_ms());
}

// UART_RX_OPC_RESP_SET_WIFI_MODE
static void print_wifi_security(rtw_security_t security_type)
{
	switch (security_type) {
	case RTW_SECURITY_OPEN:
		printf("SECURITY => OPEN\n\r");
		break;
	case RTW_SECURITY_WEP_PSK:
		printf("SECURITY => WEP\n\r");
		break;
	case RTW_SECURITY_WPA_TKIP_PSK:
		printf("SECURITY => WPA TKIP\n\r");
		break;
	case RTW_SECURITY_WPA2_TKIP_PSK:
		printf("SECURITY => WPA2 TKIP\n\r");
		break;
	case RTW_SECURITY_WPA_AES_PSK:
		printf("SECURITY => WPA AES\n\r");
		break;
	case RTW_SECURITY_WPA_MIXED_PSK:
		printf("SECURITY => WPA Mixed\n\r");
		break;
	case RTW_SECURITY_WPA2_AES_PSK:
		printf("SECURITY => WPA2 AES\n\r");
		break;
	case RTW_SECURITY_WPA2_MIXED_PSK:
		printf("SECURITY => WPA2 Mixed\n\r");
		break;
	case RTW_SECURITY_WPA_WPA2_TKIP_PSK:
		printf("SECURITY => WPA/WPA2 TKIP\n\r");
		break;
	case RTW_SECURITY_WPA_WPA2_AES_PSK:
		printf("SECURITY => WPA/WPA2 AES\n\r");
		break;
	case RTW_SECURITY_WPA_WPA2_MIXED_PSK:
		printf("SECURITY => WPA/WPA2 Mixed\n\r");
		break;
	case RTW_SECURITY_WPA3_AES_PSK:
		printf("SECURITY => WPA3 AES\n\r");
		break;
	case RTW_SECURITY_WPA2_WPA3_MIXED:
		printf("SECURITY => WPA2/WPA3 AES\n\r");
		break;
	case RTW_SECURITY_WPA3_GCMP_PSK:
		printf("SECURITY => GCMP\n\r");
		break;
	default:
		printf("SECURITY => UNKNOWN\r\n");
	}
}

// UART_RX_OPC_RESP_SET_WIFI_MODE
static void ai_glass_get_wifi_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_SET_WIFI_MODE at %lu\r\n", mm_read_mediatime_ms());
	check_req_sample_fun(param);
	uint8_t result = param->uart_pkt.data_buf[0];
	uint8_t ssid_length = param->uart_pkt.data_buf[1];
	uint8_t ssid_value[33] = {0};
	memcpy(ssid_value, &(param->uart_pkt.data_buf[2]), ssid_length > 33 ? 33 : ssid_length);
	uint32_t security_type = param->uart_pkt.data_buf[36] | (param->uart_pkt.data_buf[37] << 8) | (param->uart_pkt.data_buf[38] << 16) |
							 (param->uart_pkt.data_buf[39] << 24);
	uint8_t channel = param->uart_pkt.data_buf[40];
	uint8_t password_length = param->uart_pkt.data_buf[41];
	uint8_t password[65] = {0};
	memcpy(password, &(param->uart_pkt.data_buf[42]), password_length > 65 ? 65 : password_length);

	printf("result = 0x%02x\r\n", result);
	printf("ssid length = %u\r\n", ssid_length);
	printf("ssid = %s\r\n", ssid_value);
	printf("security type = 0x%04lx\r\n", security_type);
	print_wifi_security(security_type);
	printf("channel = %u\r\n", channel);
	printf("password length = %u\r\n", password_length);
	printf("password = %s\r\n", password);
	printf("End of UART_RX_OPC_RESP_SET_WIFI_MODE at %lu\r\n", mm_read_mediatime_ms());
}

static void ai_glass_get_sta_resp(uartcmdpacket_t *param)
{
	printf("UART_OPC_RESP_SET_STA_MODE = %u\r\n", mm_read_mediatime_ms());

	uint8_t result = param->uart_pkt.data_buf[0];
	uint8_t ip_idx_0 = param->uart_pkt.data_buf[1];
	uint8_t ip_idx_1 = param->uart_pkt.data_buf[2];
	uint8_t ip_idx_2 = param->uart_pkt.data_buf[3];
	uint8_t ip_idx_3 = param->uart_pkt.data_buf[4];

	printf("result = 0x%02x\r\n", result);
	printf("ip_idx_0 = 0x%02x\r\n", ip_idx_0);
	printf("ip_idx_1 = 0x%02x\r\n", ip_idx_1);
	printf("ip_idx_2 = 0x%02x\r\n", ip_idx_2);
	printf("ip_idx_3 = 0x%02x\r\n", ip_idx_3);
}

static void ai_glass_get_request_set_sys_upgrade_resp(uartcmdpacket_t *param)
{
	printf("UART_OPC_RESP_REQUEST_SET_SYS_UPGRADE = %u\r\n", mm_read_mediatime_ms());

	if (!param || !param->uart_pkt.data_buf) {
		printf("Error: NULL parameter received!\n");
		return;
	}

	// Read the received OTA status
	uint8_t error_status = param->uart_pkt.data_buf[0];

	if (error_status == AI_GLASS_OTA_FILE_NOT_EXISTED) {
		printf("OTA File Not Found!\n");
	} else if (error_status == AI_GLASS_OTA_PROCESS_FAILED) {
		printf("OTA Process Failed!\n");
	} else if (error_status == AI_GLASS_OTA_BATTERY_LOW) {
		printf("OTA Process Failed Due To Battery Low!\n");
	} else if (error_status == AI_GLASS_CMD_COMPLETE) {
		vTaskDelay(5000);
		//fCMDGETQINFO(NULL);
	} else {
		printf("Unkown OTA Status: 0x%02X\n", error_status);
	}
}

void ai_glass_get_live_stop_resp(uartcmdpacket_t *param)
{
	
	printf("UART_RX_OPC_CMD_LIVE_STOP = %u\r\n", mm_read_mediatime_ms());
	if (f && f1) {
		printf("======close sd=====\n");
		fclose(f);
		fclose(f1);
		f = NULL;
		f1 = NULL;
	}
	set_expected_tcp_seq_num(0);
	expected_current_seq_num = get_expected_tcp_seq_num();
	expected_next_seq_num = 0;
	printf("Receiver seq reset: expected_current_seq_num=%u, expected_next_seq_num=%u\n",
       expected_current_seq_num, expected_next_seq_num);

}

#define MAX_FRAME_SIZE 2* 1024 *1024  // Adjust as needed
static uint8_t frame_buffer[MAX_FRAME_SIZE];
static uint32_t frame_offset = 0;
static size_t total_bytes_written = 0;
static size_t total_bytes_written1 = 0;
static uint32_t last_written_seq_num = UINT32_MAX;
// static void ai_glass_get_stream_data_resp(uartcmdpacket_t *param)
// {
// 	printf("Get UART_RX_OPC_CMD_LIVE_STREAM at %lu\r\n", mm_read_mediatime_ms());
// 	//uint32_t expected_next_seq_num = 0;
// 	uint8_t ack_label;
// 	uartcmdpacket_t *query_pkt = (uartcmdpacket_t *) & (param->uart_pkt);
// 	uint32_t recv_pic_packet_seq_num = query_pkt->uart_pkt.data_buf[0] | (query_pkt->uart_pkt.data_buf[1] << 8) | (query_pkt->uart_pkt.data_buf[2] << 16) |
// 									   (query_pkt->uart_pkt.data_buf[3] << 24);
// 	uint8_t data_type = query_pkt->uart_pkt.data_buf[4];
// 	// uint32_t reserve = query_pkt->uart_pkt.data_buf[4] | (query_pkt->uart_pkt.data_buf[5] << 8)| (query_pkt->uart_pkt.data_buf[6] << 16) | (query_pkt->uart_pkt.data_buf[7] << 24);
// 	uint32_t reserve = query_pkt->uart_pkt.data_buf[5] | (query_pkt->uart_pkt.data_buf[6] << 8) | (query_pkt->uart_pkt.data_buf[7] << 16);
// 	uint16_t data_length = (query_pkt->uart_pkt.data_buf[8]) | (query_pkt->uart_pkt.data_buf[9] << 8);
// 	// Payload starts at offset 14
// 	uint8_t *payload_data = &query_pkt->uart_pkt.data_buf[10];
// 	printf("recv_pic_packet_seq_num: %lu\r\n", recv_pic_packet_seq_num);
// 	printf("data_type: %lu\r\n", data_type);
// 	printf("reserve: %lu\r\n", reserve);
// 	printf("data_length: %u\r\n", data_length);
// 	printf("tcp_ack_without_sack: expected_current_seq_num=%u, expected_next_seq_num=%u\n",
//        expected_current_seq_num, expected_next_seq_num);
	

// 	printf("Received seq: %u, len: %u\n", recv_pic_packet_seq_num, data_length);
//     printf("First few bytes: ");
//     for (int i = 0; i < (data_length < 16 ? data_length : 16); i++) {
//         printf("%02X ", payload_data[i]);
//     }
//     printf("\n");

// 	if (recv_pic_packet_seq_num == expected_current_seq_num) {
//         if ((frame_offset + data_length) <= MAX_FRAME_SIZE) {
//             memcpy(&frame_buffer[frame_offset], payload_data, data_length);
//             frame_offset += data_length;
//             expected_next_seq_num = expected_current_seq_num + 1;
//             expected_current_seq_num += 1;
//         } else {
//             printf("ERROR: Frame buffer overflow!\n");
//             frame_offset = 0;
//             return;
//         }
//     } else {
//         if ((frame_offset + data_length) <= MAX_FRAME_SIZE) {
//             memcpy(&frame_buffer[frame_offset], payload_data, data_length);
//             frame_offset += data_length;
//             expected_next_seq_num = expected_current_seq_num + 1;
//             expected_current_seq_num += 1;
//         } else {
//             printf("ERROR: Frame buffer overflow!\n");
//             frame_offset = 0;
//             return;
//         }
//     }

//     printf("expected_next_stream_seq_num: %u, expected_current_stream_seq_num: %u\n", expected_next_seq_num, expected_current_seq_num);

	
//     printf("Full frame received (%u bytes)\n", frame_offset);
//     // if (recv_pic_packet_seq_num != last_written_seq_num) {
//     //     last_written_seq_num = recv_pic_packet_seq_num;
//     //      if (f) {
//     //         printf("=====write to sd=====\n");
//     //         size_t bytes_written = fwrite(frame_buffer, 1, frame_offset, f);
//     //         total_bytes_written += bytes_written;
//     //         fflush(f);
//     //     }
//     //     printf("================ bytes_written :%u ==================\n", total_bytes_written);
//     // } else {
//     //     printf("Duplicate frame detected (seq=%u), skipping write.\n", recv_pic_packet_seq_num);
//     // }
// 	// frame_offset = 0;
// 	if (recv_pic_packet_seq_num != last_written_seq_num) {
//     	last_written_seq_num = recv_pic_packet_seq_num;

// 		if (frame_offset > 4) {
// 			// if (frame_buffer[0] == 0x00 && frame_buffer[1] == 0x00 &&
// 			// 	frame_buffer[2] == 0x00 && frame_buffer[3] == 0x01) {
// 			if (data_type == 2 || data_type == 3 || data_type == 4 || data_type == 5 || data_type == 6) {
// 				// Video (H.264 / H.265 NAL unit)
// 				if (f) {
// 					printf("=====write video to sd=====\n");
// 					size_t bytes_written = fwrite(frame_buffer, 1, frame_offset, f);
// 					total_bytes_written += bytes_written;
// 					fflush(f);
// 					printf("Wrote %u bytes to video file\n", frame_offset);
// 					printf("Total bytes written to video file: %u\n", total_bytes_written);
// 				}
// 			// } else if (frame_buffer[0] == 0xFF && (frame_buffer[1] & 0xF6) == 0xF0) {
// 			} else if (data_type == 1) {
// 				// Audio (AAC ADTS header: 0xFFF + profile bits)
// 				if (f1) {
// 					printf("=====write audio to sd=====\n");
// 					size_t bytes_written = fwrite(frame_buffer, 1, frame_offset, f1);
// 					total_bytes_written1 += bytes_written;
// 					fflush(f1);
// 					printf("Wrote %u bytes to audio file\n", frame_offset);
// 					printf("Total bytes_written to audio file: %u\n", total_bytes_written1);
// 				}
// 			} else {
// 				printf("Unknown frame type, first bytes: %02X %02X %02X %02X\n",
// 					frame_buffer[0], frame_buffer[1], frame_buffer[2], frame_buffer[3]);
// 			}
// 		}

// 	} else {
// 		printf("Duplicate frame detected (seq=%u), skipping write.\n", recv_pic_packet_seq_num);
// 	}

// 	frame_offset = 0;

// 	printf("End of UART_RX_OPC_CMD_LIVE_STREAM at %lu\r\n", mm_read_mediatime_ms());
// }
uint32_t expected_video_seq = 0;
uint32_t expected_audio_seq = 0;

static void ai_glass_get_stream_data_resp(uartcmdpacket_t *param)
{
    printf("Get UART_RX_OPC_CMD_LIVE_STREAM at %lu\r\n", mm_read_mediatime_ms());

    uartcmdpacket_t *query_pkt = (uartcmdpacket_t *)&(param->uart_pkt);

    uint32_t recv_seq = query_pkt->uart_pkt.data_buf[0] |
                      (query_pkt->uart_pkt.data_buf[1] << 8) |
                      (query_pkt->uart_pkt.data_buf[2] << 16) |
                      (query_pkt->uart_pkt.data_buf[3] << 24);

    uint8_t data_type  = query_pkt->uart_pkt.data_buf[4];   // 1 = audio, 2 = video
    uint8_t reserve    = query_pkt->uart_pkt.data_buf[5];
    uint16_t timebase  = query_pkt->uart_pkt.data_buf[6] | (query_pkt->uart_pkt.data_buf[7] << 8);
    uint32_t timestamp = query_pkt->uart_pkt.data_buf[8]  |
                        (query_pkt->uart_pkt.data_buf[9] << 8) |
                        (query_pkt->uart_pkt.data_buf[10] << 16) |
                        (query_pkt->uart_pkt.data_buf[11] << 24);

    uint16_t data_length = query_pkt->uart_pkt.data_buf[12] |
                          (query_pkt->uart_pkt.data_buf[13] << 8);

    uint8_t *payload_data = &query_pkt->uart_pkt.data_buf[14];

    printf("recv_seq: %lu (type=%u) timebase=%u\n", recv_seq, data_type, timebase);

    //-----------------------------------------------------------------------
    // NEW LOGIC: choose the correct expected_seq depending on TYPE
    //-----------------------------------------------------------------------
    uint32_t *expected_seq_ptr = (data_type == 2) ? &expected_video_seq : &expected_audio_seq;
    uint32_t expected_seq = *expected_seq_ptr;

    //-----------------------------------------------------------------------
    // SEQ CHECKING WITH SEPARATE AUDIO/VIDEO SEQ
    //-----------------------------------------------------------------------
    if (recv_seq == expected_seq)
    {
        printf("SEQ OK (%u)\n", recv_seq);
        memcpy(&frame_buffer[frame_offset], payload_data, data_length);
        frame_offset += data_length;

        // increase only the matching seq
        (*expected_seq_ptr)++;
    }
    else
    {
        printf("SEQ OUT OF ORDER: recv=%u expected=%u → still assembling frame\n", recv_seq, expected_seq);

        memcpy(&frame_buffer[frame_offset], payload_data, data_length);
        frame_offset += data_length;

        // also move forward
        (*expected_seq_ptr)++;
    }

    //-----------------------------------------------------------------------
    // Save frame to SD when full chunk is received
    //-----------------------------------------------------------------------
    if (recv_seq != last_written_seq_num)
    {
        last_written_seq_num = recv_seq;

        if (frame_offset > 4)
        {
            if (data_type == 2)   // video chunk
            {
                if (f)
                {
                    printf("=====write video to sd=====\n");
                    size_t bytes_written = fwrite(frame_buffer, 1, frame_offset, f);
                    total_bytes_written += bytes_written;
                    fflush(f);
                }
            }
            else if (data_type == 1)  // audio chunk
            {
                if (f1)
                {
                    printf("=====write audio to sd=====\n");
                    size_t bytes_written = fwrite(frame_buffer, 1, frame_offset, f1);
                    total_bytes_written1 += bytes_written;
                    fflush(f1);
                }
            }
        }
    }
    else
    {
        printf("Duplicate frame detected (seq=%u), skipping write.\n", recv_seq);
    }

    frame_offset = 0;

    printf("End of UART_RX_OPC_CMD_LIVE_STREAM at %lu\r\n", mm_read_mediatime_ms());
}


static size_t total_bt_bytes_written = 0;

void ai_glass_get_transfer_upgrade_data_resp(uartcmdpacket_t *param)
{
    printf("UART_TX_OPC_CMD_TRANSFER_UPGRADE_DATA = %u\r\n", mm_read_mediatime_ms());

    #define UART_CHUNK_SIZE 960
    if (!param || !param->uart_pkt.data_buf) {
        printf("Error: NULL parameter received!\n");
        return;
    }

    uint16_t data_length = param->uart_pkt.length - 2;

    printf("[8735(1) Received] Data Length: %d bytes\n", data_length);

    uint8_t data_buffer[1541];
    memcpy(data_buffer, param->uart_pkt.data_buf, data_length);

    printf("Rec data (First 3 bytes): 0x%02X 0x%02X 0x%02X\n",
           data_buffer[0], data_buffer[1], data_buffer[2]);

    if (fw_file) {
        size_t bytes_written = fwrite(data_buffer, 1, data_length, fw_file);
        if (bytes_written != data_length) {
            printf("Error: fwrite() failed. Expected %d, wrote %u bytes\n",
                   data_length, bytes_written);
            return;
        }
        total_bt_bytes_written += bytes_written;
        fflush(fw_file);
    } else {
        total_bt_bytes_written += data_length;
    }

    printf("Received %u bytes of BT firmware. Total bytes: %u bytes.\r\n",
           data_length, total_bt_bytes_written);

    // If sender uses smaller last chunk → transfer complete
    if (data_length < UART_CHUNK_SIZE) {
        printf("Firmware update transfer completed!\r\n");
        if (fw_file) {
            fclose(fw_file);
            fw_file = NULL;
        }
    }
}

void ai_glass_get_bt_ota_start_resp(uartcmdpacket_t *param)
{
	printf("UART_OPC_CMD_START_BT_SOC_FW_UPGRADE = %u\r\n", mm_read_mediatime_ms());
	total_bt_bytes_written = 0;
	char *filename = "sd:/bt_ota_v1.0.0.0.bin";
	fw_file = fopen(filename, "wb");
	if (!fw_file) {
		printf("Warning: SD card not available, receiving BT OTA in RAM only\r\n");
	}
	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_RESP_START_BT_SOC_FW_UPGRADE, NULL, false, 2000, 1, &ack_result);
}

void ai_glass_get_finish_bt_ota_resp(uartcmdpacket_t *param)
{
	printf("UART_OPC_CMD_FINISH_BT_SOC_FW_UPGRADE = %u\r\n", mm_read_mediatime_ms());
	if (fw_file) {
		fclose(fw_file);
		fw_file = NULL;
	}
}

static void ai_glass_get_sys_upgrade_progress_resp(uartcmdpacket_t *param)
{
	if (param && param->uart_pkt.data_buf && param->uart_pkt.length >= 4) {
		uint8_t dev_id = param->uart_pkt.data_buf[0];
		uint8_t progress = param->uart_pkt.data_buf[1];
		printf("[OTA Progress 0x0635] dev=%u, progress=%u%%\r\n", dev_id, progress);
	}
}

static void ai_glass_get_wifi_fw_rollback_resp(uartcmdpacket_t *param)
{
	printf("Get UART_RX_OPC_RESP_SET_WIFI_FW_UPGRADE (Rollback) at %lu\r\n", mm_read_mediatime_ms());
	if (param && param->uart_pkt.data_buf) {
		uint8_t status = param->uart_pkt.data_buf[0];
		printf("Rollback status = 0x%02x\r\n", status);
		if (status == AI_GLASS_CMD_COMPLETE) {
			printf("OTA rollback success (0x00), powering down slave...\r\n");
			fCMDPOWERDOWN(NULL);
		} else {
			printf("OTA rollback failed! status = 0x%02x\r\n", status);
		}
	}
}

void ai_glass_get_wifi_parameter(uartcmdpacket_t *param)
{
    printf("UART_RX_OPC_CMD_GET_WIFI_PARAMETER = %u\r\n", mm_read_mediatime_ms());

    if (!param || !param->uart_pkt.data_buf) {
        printf("Error: NULL parameter received!\n");
        return;
    }

    uint8_t *buf = param->uart_pkt.data_buf;
    size_t total_len = param->uart_pkt.length;

    if (total_len < 3) {
        printf("Error: packet too short (len=%lu)\n", total_len);
        return;
    }

    // Byte 0: mode
    uint8_t mode = buf[0];

    // Byte 1–2: length (little endian)
    uint16_t cfg_len = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);

    // Remaining bytes: payload data
    if (total_len < 3 + cfg_len) {
        printf("Error: packet length mismatch. Expected %u, got %zu\n", cfg_len, total_len - 3);
        return;
    }

    uint8_t *payload = &buf[3];

    printf("Mode: %u\n", mode);
    printf("Payload Length: %u bytes\n", cfg_len);

    if (mode == 1) {
        if (cfg_len >= 141) {
            CameraConfig cfg = {0};
            uart_deserialize_camera_config(payload, &cfg);
            print_camera_config(&cfg);
        } else {
            printf("Error: CameraConfig payload too short (%u bytes)\n", cfg_len);
        }
    } else if (mode == 2) {
        if (cfg_len >= 6) {
            printf("MAC Address: %02X:%02X:%02X:%02X:%02X:%02X\n",
                   payload[0], payload[1], payload[2], payload[3], payload[4], payload[5]);
        } else {
            printf("Error: MAC Address payload too short (%u bytes)\n", cfg_len);
        }
    } else if (mode == 3) {
        if (cfg_len >= 1) {
            uint8_t sensor_status = payload[0];
            printf("Combined sensor status = 0x%02X (camera=%u, gsensor=%u, storage=%u)\n",
                   sensor_status,
                   (sensor_status >> 0) & 0x01,
                   (sensor_status >> 1) & 0x01,
                   (sensor_status >> 2) & 0x01);
        } else {
            printf("Error: Sensor status payload too short (%u bytes)\n", cfg_len);
        }
    } else {
        printf("Unknown mode %u: ", mode);
        for (int i = 0; i < cfg_len; i++) {
            printf("%02X ", payload[i]);
        }
        printf("\n");
    }
}

// {opcode, {is_critical, is_no_ack, callback}, {NULL, NULL})
static rxopc_item_t rx_opcode_basic_items[ ] = {
	{UART_RX_OPC_RESP_POWER_ON,         {false, false, ai_glass_get_power_on},              {NULL, NULL}},
	{UART_RX_OPC_RESP_POWER_DOWN,       {false, false, ai_glass_get_power_down},            {NULL, NULL}},
	{UART_RX_OPC_RESP_QUERY_INFO,       {false, false, ai_glass_get_query_info},            {NULL, NULL}},
	{UART_RX_OPC_RESP_GET_POWER_STATE,  {false, false, ai_glass_get_power_status},          {NULL, NULL}},
	{UART_RX_OPC_RESP_UPDATE_WIFI_INFO, {false, false, ai_glass_get_update_wifi_resp},      {NULL, NULL}},
	{UART_RX_OPC_RESP_SNAPSHOT,         {false, false, ai_glass_get_snapshot_resp},         {NULL, NULL}},
	{UART_RX_OPC_RESP_GET_FILE_NAME,    {false, false, ai_glass_get_filename_resp},         {NULL, NULL}},
	{UART_RX_OPC_RESP_TRANS_PIC_STOP,   {false, false, ai_glass_get_stop_trans_pic_resp},   {NULL, NULL}},
	{UART_RX_OPC_RESP_RECORD_START,     {false, false, ai_glass_get_record_start_resp},     {NULL, NULL}},
	{UART_RX_OPC_RESP_RECORD_CONT,      {false, false, ai_glass_get_record_cont_resp},      {NULL, NULL}},
	{UART_RX_OPC_RESP_RECORD_STOP,      {false, false, ai_glass_get_record_stop_resp},      {NULL, NULL}},
	{UART_RX_OPC_RESP_GET_FILE_CNT,     {false, false, ai_glass_get_file_cnt_resp},         {NULL, NULL}},
	{UART_RX_OPC_RESP_DELETE_FILE,      {false, false, ai_glass_get_delete_file_resp},      {NULL, NULL}},
	{UART_RX_OPC_RESP_DELETE_ALL_FILES, {false, false, ai_glass_get_delete_all_file_resp},  {NULL, NULL}},
	{UART_RX_OPC_RESP_GET_SD_INFO,      {false, false, ai_glass_get_sd_info_resp},          {NULL, NULL}},
	{UART_RX_OPC_RESP_SET_WIFI_MODE,    {false, false, ai_glass_get_wifi_resp},             {NULL, NULL}},
	{UART_RX_OPC_RESP_SET_STA_MODE,     {false, false, ai_glass_get_sta_resp},              {NULL, NULL}},

	{UART_RX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW,  {true, true, ai_glass_get_pic_data_tcp_resp},              {NULL, NULL}},
	{UART_RX_OPC_RESP_SET_WIFI_FW_UPGRADE,      {false, false, ai_glass_get_wifi_fw_rollback_resp},          {NULL, NULL}},
	{UART_RX_OPC_RESP_SET_SYS_UPGRADE,          {false, false, ai_glass_get_request_set_sys_upgrade_resp},  {NULL, NULL}},

	{UART_RX_OPC_CMD_LIVE_STOP,          {false, false, ai_glass_get_live_stop_resp},  {NULL, NULL}},
	{UART_RX_OPC_CMD_LIVE_STREAM,  {true, true, ai_glass_get_stream_data_resp},              {NULL, NULL}},

	{UART_RX_OPC_CMD_START_BT_SOC_FW_UPGRADE,  {false, false, ai_glass_get_bt_ota_start_resp},              {NULL, NULL}},
	{UART_RX_OPC_CMD_TRANSFER_UPGRADE_DATA,  {false, false, ai_glass_get_transfer_upgrade_data_resp},              {NULL, NULL}},
	{UART_RX_OPC_CMD_FINISH_BT_SOC_FW_UPGRADE,  {false, false, ai_glass_get_finish_bt_ota_resp},              {NULL, NULL}},
	{UART_RX_OPC_CMD_GET_SYS_UPGRADE,           {false, false, ai_glass_get_sys_upgrade_progress_resp},        {NULL, NULL}},

	{UART_RX_OPC_CMD_GET_WIFI_PARAMETER,  {false, false, ai_glass_get_wifi_parameter},              {NULL, NULL}},
	
};

void uart_fun_regist(void)
{
	uart_service_add_table(rx_opcode_basic_items, sizeof(rx_opcode_basic_items) / sizeof(rx_opcode_basic_items[0]));
}

void uart_service_log_init(void);

void ai_glass_service_thread(void *param)
{
	printf("ai_glass_service_thread start %lu\r\n", mm_read_mediatime_ms());

	vfs_init(NULL);
	if (vfs_user_register("sd", VFS_FATFS, EXTDISK_PLATFORM) < 0) {
		printf("Failed to mount Master SD/eMMC disk\r\n");
	} else {
		printf("Master SD/eMMC disk mounted at sd:/\r\n");
	}

	uart_service_init(UART_TX, UART_RX, UART_BAUDRATE);

	uart_fun_regist();
	uart_service_start(0);
	printf("uart service send data time %lu\r\n", mm_read_mediatime_ms());
	slave_chip_enable_high();
	vTaskDelete(NULL);
}

void ai_glass_init(void)
{
	if (xTaskCreate(ai_glass_service_thread, ((const char *)"example_uart_service_thread"), 4096, NULL, tskIDLE_PRIORITY + 5, NULL) != pdPASS) {
		printf("\n\r%s xTaskCreate(example_uart_service_thread) failed", __FUNCTION__);
	}
}

void ai_glass_simulate_thread(void *param)
{
	vmcu_initial_pwr_status(VPWR_STATE_POWERED_DOWN);
	ai_glass_init();
	aiglass_single_cmd_init();
	//start_idle_timeout_timer(2000);

	vTaskDelete(NULL);
}

void ai_glass_simulate_init(void)
{
	if (xTaskCreate(ai_glass_simulate_thread, ((const char *)"ai_glass_simulate_thread"), 4096, NULL, tskIDLE_PRIORITY + 5, NULL) != pdPASS) {
		printf("\n\r%s xTaskCreate(ai_glass_simulate_thread) failed", __FUNCTION__);
	}
}