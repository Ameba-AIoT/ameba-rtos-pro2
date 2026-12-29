/******************************************************************************
 *
 * Copyright(c) 2007 - 2015 Realtek Corporation. All rights reserved.
 *
 *
 ******************************************************************************/
#include <platform_opts.h>
#include "FreeRTOS.h"
#include "task.h"
#include "stream_buffer.h"
#include <platform_stdlib.h>
#include "uart_cmd.h"
#include "uart_service.h"
#include "uart_dbg.h"
#include "sliding_windows.h"
#include "../../ai_glass_version.h"
#include "isp_ctrl_api.h"
#include "../../media_filesystem.h"
#include "../../gyrosensor/gyrosensor_api.h"
#include "sensor.h"
#include "hal_video.h"
#include "../../ai_glass_initialize.h"
#include "ftl_common_api.h"
#include "sys_api.h"

// Definition for AI SNAPSHOT STATUS
#define AISNAPSHOT_IDLE             0
#define AISNAPSHOT_START            1
#define AISNAPSHOT_STOP             2

// Definition for buffer size
#define WIFI_RESERVED_SIZE          128
#define QUERY_INFO_TOTAL            32

static uint8_t wifi_reserve_buf[WIFI_RESERVED_SIZE] = {0};
static uint8_t reserve_query_info[QUERY_INFO_TOTAL] = {0};
static SlidingWindow *uart_sliding_window = NULL;
static int pic_trans_status = AISNAPSHOT_IDLE;

// These functions are for ai glass needed
static void check_cmd_sample_fun(uartcmdpacket_t *param)
{
	UART_CMD_MSG("cmd sync_word = 0x%02x\r\n", param->uart_pkt.sync_word);
	UART_CMD_MSG("cmd seq_number = 0x%02x\r\n", param->uart_pkt.seq_number);
	UART_CMD_MSG("cmd length = 0x%04x\r\n", param->uart_pkt.length);
	UART_CMD_MSG("cmd opcode = 0x%04x\r\n", param->uart_pkt.opcode);
	for (int i = 0; i < param->uart_pkt.length - 2; i++) {
		UART_CMD_MSG("cmd data_buf[%d] = 0x%02x\r\n", i, param->uart_pkt.data_buf[i]);
	}
	UART_CMD_MSG("cmd checksum = 0x%02x\r\n", param->uart_pkt.checksum);
	UART_CMD_MSG("cmd exp_seq_number = 0x%02x\r\n", param->exp_seq_number);
}

// For UART_RX_OPC_CMD_QUERY_INFO
int uart_resp_get_query_info(uartcmdpacket_t *param)
{
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);
	uint8_t temp_protocal_version = 0;
	uint8_t temp_wifi_ic_type = 0;
	uint8_t temp_bt_role = 0;
	uint16_t temp_buff_size = 0;
	uint16_t temp_pic_size = 0;
	ai_glass_fw_version_t fw_version = ai_glass_get_fw_version();
	static uint8_t version_buf[4];
	version_buf[0] = fw_version.reserve;
	version_buf[1] = fw_version.major;
	version_buf[2] = fw_version.minor;
	version_buf[3] = fw_version.patch;

	//FOR DEBUG
	printf("get FW version = %u.%u.%u.%u\r\n", fw_version.reserve, fw_version.major, fw_version.minor, fw_version.patch);

	// The pic size do not include empty packet size and need to add this size
	if (query_pkt->length >= 6) {
		temp_pic_size = query_pkt->data_buf[0] | (query_pkt->data_buf[1] << 8);
		temp_buff_size = query_pkt->data_buf[2] | (query_pkt->data_buf[3] << 8);
	} else {
		UART_CMD_WARN("query cmd invalid\r\n");
	}
	if (query_pkt->length >= 7) {
		temp_bt_role = query_pkt->data_buf[4];
	}
	UART_CMD_MSG("get Packet size = %d\r\n", temp_pic_size);
	UART_CMD_MSG("get Buffer check size = %d\r\n", temp_buff_size);
	temp_pic_size += EMPTY_PACKET_LEN;
	temp_buff_size += EMPTY_PACKET_LEN;

	uart_service_set_buff_size(temp_buff_size);
	temp_buff_size = uart_service_get_buff_size() - EMPTY_PACKET_LEN;

	uart_service_set_pic_size(temp_pic_size);
	temp_pic_size = uart_service_get_pic_size() - EMPTY_PACKET_LEN;

	temp_protocal_version = uart_service_get_protocal_version();
	temp_wifi_ic_type = uart_service_get_wifi_ic_type();

	if (temp_bt_role == AI_GLASS_BT_ROLE_SINGLE || temp_bt_role == AI_GLASS_BT_ROLE_LEFT || temp_bt_role == AI_GLASS_BT_ROLE_RIGHT) {
		uart_service_set_bt_role(temp_bt_role);
		UART_CMD_MSG("get BT role = %d\r\n", temp_bt_role);
	}
	uint32_t ae_exposure_time = 0;
	uint16_t ae_gain = 0;
	isp_get_exposure_time(&ae_exposure_time);
	isp_get_ae_gain(&ae_gain);

	uint16_t awb_rgain = 0;
	uint16_t awb_bgain = 0;
	isp_get_red_balance(&awb_rgain);
	isp_get_blue_balance(&awb_bgain);

	UART_CMD_MSG("[ISP INFO SYNC] ae_exposure_time = %lu\r\n", ae_exposure_time);
	UART_CMD_MSG("[ISP INFO SYNC] ae_gain = %u\r\n", ae_gain);
	UART_CMD_MSG("[ISP INFO SYNC] awb_rgain = %u\r\n", awb_rgain);
	UART_CMD_MSG("[ISP INFO SYNC] awb_bgain = %u\r\n", awb_bgain);

	// // Try to load cached sensor status from flash
	// uint8_t sensor_status = 0;

	// if (query_info_load_from_flash(&sensor_status) == 0) {
	// 	// Cache hit - use combined sensor_status directly from flash
	// 	printf("[Query Info] Using cached sensor_status=0x%02x from flash\r\n", sensor_status);
	// } else {
	// 	// Cache miss - do full hardware init

	// 	//Check Camera status
	// 	uint8_t camera_status = 0;
	// 	if (USE_SENSOR == SENSOR_IMX681) {
	// 		struct rts_isp_i2c_reg reg;
	// 		int ret;
	// 		reg.addr = 0x0022;
	// 		reg.data = 0;
	// 		ret = hal_video_i2c_read(&reg);
	// 		if(reg.data == 0x68) { //0x68 for imx681
	// 			printf("[Query Info] IMX681 = 0x%02x\r\n", reg.data);
	// 			camera_status = 1;
	// 		} else {
	// 			camera_status = 0;
	// 		}
	// 	}
	// 	else if (USE_SENSOR == SENSOR_OV13B10) {
	// 		struct rts_isp_i2c_reg reg;
	// 		int ret;
	// 		reg.addr = 0x300B; //0x300B for ov13b10, 0x0a for F37
	// 		reg.data = 0;
	// 		ret = hal_video_i2c_read(&reg);
	// 		printf("[Query Info] OV13B10 = 0x%02x\r\n", reg.data);
	// 		if(reg.data == 0x0D) { //0x0D for ov13b10, 0x08 for F37
	// 			camera_status = 1;
	// 		} else {
	// 			camera_status = 0;
	// 		}
	// 	}
	// 	else {
	// 		//Right now only check for 2 12M cameras (ai glass), other cameras will just default to return 0 as status
	// 		//Need to future implement this function
	// 		camera_status = 0;
	// 	}
	// 	printf("[Query Info] Camera status = %u\r\n", camera_status);

	// 	//Check Gsensor status
	// 	uint8_t gsensor_status = 0;
	// 	if (ENABLE_GET_GSENSOR_INFO == (uint8_t) 1) {
	// 		gyroscope_fifo_init();

	// 		//Read gyroscope data up to 100 times, return 1 if a reading is found
	// 		gyro_data_t temp_gsensor_data[100] = {0};
	// 		int read_count = 0;
	// 		TickType_t gsensor_t_start = xTaskGetTickCount();

	// 		for (int i = 0; i < 100; i++) {
	// 			int ret = gyroscope_fifo_read(temp_gsensor_data, 100);
	// 			printf("ret: %d \r\n ", ret);
	// 			if (ret > 0) {
	// 				read_count = ret;
	// 				TickType_t gsensor_elapsed_ms = (xTaskGetTickCount() - gsensor_t_start) * portTICK_RATE_MS;
	// 				printf("[Query Info] Gsensor first data after %lu ms (attempt %d)\r\n", (unsigned long)gsensor_elapsed_ms, i + 1);
	// 				break;  // Found data, no need to retry
	// 			}
	// 			vTaskDelay(20);  // Small delay between reads (20ms)
	// 		}

	// 		if (read_count == 0) {
	// 			TickType_t gsensor_elapsed_ms = (xTaskGetTickCount() - gsensor_t_start) * portTICK_RATE_MS;
	// 			printf("[Query Info] Gsensor no data after %lu ms (all 100 attempts)\r\n", (unsigned long)gsensor_elapsed_ms);
	// 		}

	// 		gsensor_status = (read_count > 0) ? 1 : 0;  // 1 = working, 0 = no data
	// 	}

	// 	printf("[Query Info] Gsensor status = %u\r\n", gsensor_status);

	// 	//Check EMMC/SD status
	// 	ai_glass_init_external_disk();
	// 	uint8_t storage_status = extdisk_get_init_status();
	// 	printf("[Query Info] Storage status = %u\r\n", storage_status);

	// 	// Build combined status
	// 	sensor_status = 0;
	// 	sensor_status |= (camera_status & 0x01) << 0;  // bit 0: camera
	// 	sensor_status |= (gsensor_status & 0x01) << 1;  // bit 1: gsensor
	// 	sensor_status |= (storage_status & 0x01) << 2;  // bit 2: storage

	// 	// Save combined status to flash for subsequent queries
	// 	query_info_save_to_flash(sensor_status);
	// 	printf("[Query Info] Saved sensor_status=0x%02x to flash\r\n", sensor_status);
	// }
	// printf("[Query Info] Combined sensor status = 0x%02x\r\n", sensor_status);

	uart_params_t reserve_param = {
		.data = reserve_query_info,
		.length = 7,
		.next = NULL
	};
	// uart_params_t sensor_status_param = {
	// 	.data = &sensor_status,
	// 	.length = 1,
	// 	.next = &reserve_param
	// };
	uart_params_t isp_blue_gain = {
		.data = (uint8_t *)(&awb_bgain),
		.length = 3,
		.next = &reserve_param
	};
	uart_params_t isp_red_gain = {
		.data = (uint8_t *)(&awb_rgain),
		.length = 3,
		.next = &isp_blue_gain
	};
	uart_params_t isp_exposure_gain = {
		.data = (uint8_t *)(&ae_gain),
		.length = 4,
		.next = &isp_red_gain
	};	
	uart_params_t isp_exposure_time = {
		.data = (uint8_t *)(&ae_exposure_time),
		.length = 5,
		.next = &isp_exposure_gain
	};
	uart_params_t version_param = {
		.data = version_buf,
		.length = 4,
		.next = &isp_exposure_time
	};
	uart_params_t wifiic_param = {
		.data = &temp_wifi_ic_type,
		.length = 1,
		.next = &version_param
	};
	uart_params_t protoc_param = {
		.data = &temp_protocal_version,
		.length = 1,
		.next = &wifiic_param
	};
	uart_params_t bufchk_param = {
		.data = (uint8_t *)(&temp_buff_size),
		.length = 2,
		.next = &protoc_param
	};
	uart_params_t pic_param = {
		.data = (uint8_t *)(&temp_pic_size),
		.length = 2,
		.next = &bufchk_param
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_QUERY_INFO, &pic_param, false, 2000, 3, &ack_result);

	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_POWER_DOWN
int uart_resp_get_power_down(uartcmdpacket_t *param, uint8_t result)
{
	uart_params_t result_param = {
		.data = &result,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_POWER_DOWN, &result_param, false, 2000, 3, &ack_result);
	UART_CMD_MSG("Wait BT SOC power down\r\n");
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_GET_POWER_STATE
int uart_resp_get_power_state(uartcmdpacket_t *param, uint8_t power_result)
{
	uart_params_t power_param = {
		.data = &power_result,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_GET_POWER_STATE, &power_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_UPDATE_WIFI_INFO
void *uart_parser_wifi_info_video_info(uartcmdpacket_t *param, uint8_t *info_mode, uint16_t *info_size)
{
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);
	*info_mode = query_pkt->data_buf[0];
	*info_size = query_pkt->data_buf[1] | (query_pkt->data_buf[2] << 8);

	return &(query_pkt->data_buf[3]);
}

int uart_resp_update_wifi_info(uartcmdpacket_t *param, uint8_t resp_stat)
{
	//uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	uart_params_t info_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_UPDATE_WIFI_INFO, &info_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_SET_GPS
void uart_parser_gps_data(uartcmdpacket_t *param, uint32_t *gps_week, uint32_t *gps_seconds, float *gps_latitude, float *gps_longitude, float *gps_altitude)
{
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	UART_CMD_MSG("get UART_RX_OPC_CMD_SET_GPS packet length = %d\r\n", query_pkt->length);
	uint8_t *raw_buf = (uint8_t *)query_pkt->data_buf;

	memcpy(gps_latitude, raw_buf, sizeof(float));
	raw_buf += sizeof(float);
	memcpy(gps_longitude, raw_buf, sizeof(float));
	raw_buf += sizeof(float);
	memcpy(gps_altitude, raw_buf, sizeof(float));
	raw_buf += sizeof(float);

	memcpy(gps_week, raw_buf, sizeof(uint32_t));
	raw_buf += sizeof(uint32_t);
	memcpy(gps_seconds, raw_buf, sizeof(uint32_t));
	raw_buf += sizeof(uint32_t);
}

int uart_resp_gps_data(uartcmdpacket_t *param, uint8_t status)
{
	//uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	uart_params_t set_gps_status_param = {
		.data = &status,
		.length = 1,
		.next = NULL
	};
	status = AI_GLASS_CMD_COMPLETE;
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_SET_GPS, &set_gps_status_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_SNAPSHOT
void *uart_parser_snapshot_video_info(uartcmdpacket_t *param, uint8_t *info_mode)
{
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	*info_mode = query_pkt->data_buf[0];
	return &(query_pkt->data_buf[1]);
}

int uart_resp_snapshot(uartcmdpacket_t *param, uint8_t resp_stat)
{
	//uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	uart_params_t snapshot_status_param = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_SNAPSHOT, &snapshot_status_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_GET_FILE_NAME
int uart_resp_get_file_name(uartcmdpacket_t *param, const char *file_name, uint32_t file_length, uint8_t status)
{
	uint16_t name_length = strlen(file_name);
	uart_params_t filename_param = {
		.data = file_name,
		.length = strlen((const char *)file_name),
		.next = NULL
	};
	uart_params_t filelen_param = {
		.data = (uint8_t *)(&file_length),
		.length = 4,
		.next = &filename_param
	};
	uart_params_t length_param = {
		.data = (uint8_t *)(&name_length),
		.length = 2,
		.next = &filelen_param
	};
	uart_params_t result_param = {
		.data = (uint8_t *)(&status),
		.length = 1,
		.next = &length_param
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_GET_FILE_NAME, &result_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_GET_PICTURE_DATA
// Todo: Return
int uart_resp_get_pic_data(uartcmdpacket_t *param, FILE *ai_snapshot_rfile, file_seek_func file_seek, file_read_func file_read, file_eof_func file_eof)
{
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);
	uint32_t file_offset = query_pkt->data_buf[0] | (query_pkt->data_buf[1] << 8) | (query_pkt->data_buf[2] << 16) | (query_pkt->data_buf[3] << 24);
	uint8_t packet_num = query_pkt->data_buf[4];

	uint16_t data_length = 0;
	UART_CMD_MSG("file_offset = %lu\r\n", file_offset);
	UART_CMD_MSG("packet_num = %u\r\n", packet_num);
	uint16_t tmp_uart_pic_size = uart_service_get_pic_size() - EMPTY_PACKET_LEN;
	uint8_t *data_buffer = malloc(tmp_uart_pic_size);
	uint8_t num_data = 0;
	uint8_t result = AI_GLASS_CMD_COMPLETE;
	ai_glass_status_e ack_result = 0;

	if (data_buffer) {
		if (pic_trans_status == AISNAPSHOT_IDLE) {
			pic_trans_status = AISNAPSHOT_START;
			uart_params_t filedata_param = {
				.data = data_buffer,
				.length = tmp_uart_pic_size,
				.next = NULL
			};
			uart_params_t filelength_param = {
				.data = (uint8_t *)(&data_length),
				.length = 2,
				.next = &filedata_param
			};
			uart_params_t cnt_param = {
				.data = (uint8_t *)(&num_data),
				.length = 1,
				.next = &filelength_param
			};
			if (ai_snapshot_rfile != NULL) {
				file_seek(ai_snapshot_rfile, file_offset);
				for (uint8_t i = 0; i < packet_num; i++) {
					if (pic_trans_status == AISNAPSHOT_STOP) {
						UART_CMD_MSG("Get stop\r\n");
						break;
					}
					data_length = 0;
					memset(data_buffer, 0x00, tmp_uart_pic_size);
					int bytesRead = file_read(data_buffer, tmp_uart_pic_size, ai_snapshot_rfile);
					if (bytesRead > 0) {
						data_length = bytesRead;
						filedata_param.length = data_length;
					} else {
						UART_CMD_MSG("bytesRead = %d\r\n", bytesRead);
						break;
					}
					if (file_eof(ai_snapshot_rfile)) {
						num_data = 0xFF;
						uart_send_packet(UART_TX_OPC_RESP_GET_PICTURE_DATA, &cnt_param, false, 2000, 3, &ack_result);
						break;
					} else {
						num_data = i;
					}
					uart_send_packet(UART_TX_OPC_RESP_GET_PICTURE_DATA, &cnt_param, false, 2000, 3, &ack_result);
				}
				ai_snapshot_rfile = NULL;
				result = AI_GLASS_CMD_COMPLETE;
			} else {
				result = AI_GLASS_PROC_FAIL;
			}
			free(data_buffer);
			pic_trans_status = AISNAPSHOT_IDLE;
		} else {
			free(data_buffer);
			result = AI_GLASS_BUSY;
		}
	} else {
		result = AI_GLASS_PROC_FAIL;
	}
	return result;
}

// For UART_RX_OPC_CMD_TRANS_PIC_STOP
int uart_resp_get_trans_pic_stop(uartcmdpacket_t *param)
{
	//uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);
	uint8_t result = AI_GLASS_CMD_COMPLETE;
	uart_params_t result_param = {
		.data = &result,
		.length = 1,
		.next = NULL
	};
	if (pic_trans_status == AISNAPSHOT_START) {
		pic_trans_status = AISNAPSHOT_STOP;
		while (pic_trans_status == AISNAPSHOT_STOP) {
			vTaskDelay(1);
		}
		result = AI_GLASS_CMD_COMPLETE;
	} else if (pic_trans_status == AISNAPSHOT_IDLE) {
		result = AI_GLASS_CMD_COMPLETE;
	} else {
		result = AI_GLASS_BUSY;
	}
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_TRANS_PIC_STOP, &result_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_RECORD_START
uint8_t *uart_parser_recording_video_info(uartcmdpacket_t *param, uint8_t *record_filename_length)
{
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	// Ensure at least 1 byte exists for the length
	if (query_pkt->length < 2) {
		return NULL;
	}

	uint8_t len = query_pkt->data_buf[0];
	*record_filename_length = len;

	// Ensure full payload is present: 1 byte for len + 'len' bytes of data
	if (query_pkt->length < (1 + len)) {
		return NULL;
	}

	return &query_pkt->data_buf[1];  // Returns filename
}

// For UART_RX_OPC_CMD_RECORD_START
int uart_resp_record_start(uint8_t resp_stat)
{
	uart_params_t record_start_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_RX_OPC_CMD_RECORD_START, &record_start_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_AUDIO_START
int uart_resp_audio_record_start(uint8_t resp_stat)
{
	uart_params_t record_start_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_RX_OPC_CMD_AUDIO_START, &record_start_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_TX_OPC_RESP_RECORD_CONT
int uart_resp_record_cont(uint8_t resp_stat)
{
	uart_params_t record_cont_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_RECORD_CONT, &record_cont_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_TX_OPC_RESP_AUDIO_RECORD_CONT
int uart_resp_audio_record_cont(uint8_t resp_stat)
{
	uart_params_t record_cont_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_AUDIO_RECORD_CONT, &record_cont_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_RECORD_SYNC_TS
int uart_resp_record_sync_ts(uartcmdpacket_t *param)
{
	// Todo: will use in the future
	//uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);
	return 0;
}

// For UART_TX_OPC_RESP_RECORD_STOP
int uart_resp_record_stop(uint8_t resp_stat)
{
	uart_params_t record_stop_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_RECORD_STOP, &record_stop_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_TX_OPC_CMD_AUDIO_STOP
int uart_resp_audio_record_stop(uint8_t resp_stat)
{
	uart_params_t record_stop_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_CMD_AUDIO_STOP, &record_stop_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_GET_FILE_CNT
int uart_resp_get_file_cnt(uartcmdpacket_t *param, uint16_t film_num, uint16_t snapshot_num, uint8_t result)
{
	uart_params_t videofile_param = {
		.data = (uint8_t *)(&film_num),
		.length = 2,
		.next = NULL
	};
	uart_params_t snapshotfile_param = {
		.data = (uint8_t *)(&snapshot_num),
		.length = 2,
		.next = &videofile_param
	};
	uart_params_t result_param = {
		.data = (uint8_t *)(&result),
		.length = 1,
		.next = &snapshotfile_param
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_GET_FILE_CNT, &result_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_DELETE_FILE Todo
int uart_resp_delete_file(uartcmdpacket_t *param)
{
	// Todo: will use in the future
	//check_cmd_sample_fun(param);
	//uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);
	return 0;
}

// For UART_RX_OPC_CMD_DELETE_ALL_FILES Todo
int uart_resp_delete_all_file(uint8_t resp_stat)
{
	uart_params_t delete_all_file_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_DELETE_ALL_FILES, &delete_all_file_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_GET_SD_INFO
int uart_resp_get_sd_info(uartcmdpacket_t *param, uint32_t total_Kbytes, uint32_t used_Kbytes)
{
	uart_params_t total_param = {
		.data = (uint8_t *)(&total_Kbytes),
		.length = 4,
		.next = NULL
	};
	uart_params_t used_param = {
		.data = (uint8_t *)(&used_Kbytes),
		.length = 4,
		.next = &total_param
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_GET_SD_INFO, &used_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_SET_WIFI_MODE
int uart_resp_set_ap_mode(uartcmdpacket_t *param, rtw_softap_info_t *wifi_cfg, uint32_t ssid_buf_size, uint32_t password_buf_size, uint8_t result)
{
	uint8_t ssid_length = wifi_cfg->ssid.len;
	uint32_t security_type = wifi_cfg->security_type;
	uint8_t password_length = wifi_cfg->password_len;
	uint8_t channel = wifi_cfg->channel;

	uart_params_t resv1_param = {
		.data = (uint8_t *)wifi_reserve_buf,
		.length = 5,
		.next = NULL
	};
	uart_params_t password_param = {
		.data = (uint8_t *)(wifi_cfg->password),
		.length = password_buf_size,
		.next = &resv1_param
	};
	uart_params_t password_len_param = {
		.data = (uint8_t *)(&password_length),
		.length = 1,
		.next = &password_param
	};
	uart_params_t channel_param = {
		.data = (uint8_t *)(&channel),
		.length = 1,
		.next = &password_len_param
	};
	uart_params_t sectype_param = {
		.data = (uint8_t *)(&security_type),
		.length = 4,
		.next = &channel_param
	};
	uart_params_t resv0_param = {
		.data = (uint8_t *)wifi_reserve_buf,
		.length = 1,
		.next = &sectype_param
	};
	uart_params_t ssid_param = {
		.data = (uint8_t *)wifi_cfg->ssid.val,
		.length = ssid_buf_size,
		.next = &resv0_param
	};
	uart_params_t ssidlen_param = {
		.data = (uint8_t *)(&ssid_length),
		.length = 1,
		.next = &ssid_param
	};
	uart_params_t result_param = {
		.data = (uint8_t *)(&result),
		.length = 1,
		.next = &ssidlen_param
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_SET_WIFI_MODE, &result_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_SET_STA_MODE //TODO
int uart_resp_set_sta_mode(uartcmdpacket_t *param, uint8_t status, uint8_t ip_index0, uint8_t ip_index1, uint8_t ip_index2, uint8_t ip_index3, uint8_t bandwidth)
{
	uint8_t sta_status = status;
	uint8_t ip_idx0 = ip_index0;
	uint8_t ip_idx1 = ip_index1;
	uint8_t ip_idx2 = ip_index2;
	uint8_t ip_idx3 = ip_index3;
	uint8_t bandwidth_check = bandwidth;

	uart_params_t resv_param = {
		.data = (uint8_t *)wifi_reserve_buf,
		.length = 10,
		.next = NULL
	};

	uart_params_t bandwidth_param = {
		.data = &bandwidth_check,
		.length = 1,
		.next = &resv_param
	};

	uart_params_t ip_idx3_param = {
		.data = &ip_idx3,
		.length = 1,
		.next = &bandwidth_param
	};

	uart_params_t ip_idx2_param = {
		.data = &ip_idx2,
		.length = 1,
		.next = &ip_idx3_param
	};

	uart_params_t ip_idx1_param = {
		.data = &ip_idx1,
		.length = 1,
		.next = &ip_idx2_param
	};

	uart_params_t ip_idx0_param = {
		.data = &ip_idx0,
		.length = 1,
		.next = &ip_idx1_param
	};

	uart_params_t sta_status_param = {
		.data = &sta_status,
		.length = 1,
		.next = &ip_idx0_param
	};

	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_SET_STA_MODE, &sta_status_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

static int send_packet(const sliding_pkt_t *spacket)
{
	// For sending ai-snapshot, the last image means this transmitision need to end
	if (spacket->spayload->label & PACKET_LABEL_EOF) {
		spacket->spayload->label |= PACKET_LABEL_FIN;
	}
	uart_params_t payload_param = {
		.data = (uint8_t *)(spacket->spayload->payload),
		.length = spacket->spayload->length,
		.next = NULL
	};
	uart_params_t packet_param = {
		.data = (uint8_t *)(spacket->spayload),
		.length = sizeof(uint8_t) + sizeof(uint8_t) * 3 + sizeof(uint16_t),
		.next = &payload_param
	};
	uart_params_t seq_param = {
		.data = (uint8_t *)(&(spacket->seq)),
		.length = 4,
		.next = &packet_param
	};
	UART_CMD_MSG("send seq %u \r\n", spacket->seq);
	UART_CMD_MSG("send label %02x \r\n", spacket->spayload->label);
	UART_CMD_MSG("send pkt length %u \r\n", spacket->spayload->length);
	ai_glass_status_e ack_result = 0;
	vTaskDelay(pdMS_TO_TICKS(2));
	int ret = uart_send_packet(UART_TX_OPC_RESP_GET_PICTURE_DATA_SLIDING_WINDOW, &seq_param, true, 200, 0, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW
int uart_resp_get_pic_data_sliding_window(uartcmdpacket_t *param, FILE *ai_snapshot_rfile, file_seek_func file_seek, file_read_func file_read,
		file_eof_func file_eof)
{
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);
	uint32_t file_offset = query_pkt->data_buf[0] | (query_pkt->data_buf[1] << 8) | (query_pkt->data_buf[2] << 16) | (query_pkt->data_buf[3] << 24);
	uint32_t file_length = query_pkt->data_buf[4] | (query_pkt->data_buf[5] << 8) | (query_pkt->data_buf[6] << 16) | (query_pkt->data_buf[7] << 24);
	uint32_t start_pic_packet_seq_num = query_pkt->data_buf[8] | (query_pkt->data_buf[9] << 8) | (query_pkt->data_buf[10] << 16) | (query_pkt->data_buf[11] << 24);
	uint16_t max_window_size = query_pkt->data_buf[12] | (query_pkt->data_buf[13] << 8);

	UART_CMD_MSG("file_offset = %lu\r\n", file_offset);
	UART_CMD_MSG("file_length = %lu\r\n", file_length);
	UART_CMD_MSG("start_pic_packet_seq_num = %lu\r\n", start_pic_packet_seq_num);
	UART_CMD_MSG("max_window_size = %u\r\n", max_window_size);
	uint16_t tmp_pic_size = uart_service_get_pic_size() - EMPTY_PACKET_LEN;
	uint16_t pic_buf_size = tmp_pic_size * MAX_WINDOW_SIZE;

	if (!uart_sliding_window) {
		uart_sliding_window = create_sliding_window(send_packet, max_window_size, start_pic_packet_seq_num, tmp_pic_size);
		sliding_update_seg_data_size(uart_sliding_window, tmp_pic_size);
	}

	uint8_t *data_buffer = malloc(pic_buf_size);
	int remain_size = file_length;
	UART_CMD_MSG("first remain_size = %u\r\n", remain_size);

	if (data_buffer) {
		if (pic_trans_status == AISNAPSHOT_IDLE) {
			pic_trans_status = AISNAPSHOT_START;
			file_seek(ai_snapshot_rfile, file_offset);
			while (1) {
				if (pic_trans_status == AISNAPSHOT_STOP) {
					UART_CMD_MSG("Get stop\r\n");
					break;
				}
				memset(data_buffer, 0x00, pic_buf_size);
				int bytesRead = file_read(data_buffer, remain_size > pic_buf_size ? pic_buf_size : remain_size, ai_snapshot_rfile);
				if (bytesRead > 0) {
					remain_size -= bytesRead;
					UART_CMD_MSG("reamin %d, send = %d\r\n", remain_size, bytesRead);
					if (file_eof(ai_snapshot_rfile) || remain_size == 0) {
						UART_CMD_MSG("send last frame = %d\r\n", bytesRead);
						sliding_send_data(uart_sliding_window, data_buffer, bytesRead, false, 4000);
						break;
					} else {
						sliding_send_data(uart_sliding_window, data_buffer, bytesRead, true, 4000);
					}
				} else {
					UART_CMD_ERR("read file error bytesRead = %d\r\n", bytesRead);
					break;
				}
			}

			UART_CMD_MSG("all data has been push into sliding window buffer\r\n");
			free(data_buffer);
			pic_trans_status = AISNAPSHOT_IDLE;
		} else {
			free(data_buffer);
			UART_CMD_WARN("sliding window system busy\r\n");
		}
	} else {
		UART_CMD_ERR("data buffer allocate fail\r\n");
	}
	return 0;
}

// For UART_RX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW_ACK
int uart_resp_get_pic_data_sliding_window_ack(uartcmdpacket_t *param)
{
	ai_glass_status_e ack_result = 0;
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	ack_info_t ack_info = {0};
	uint8_t *extend_ack_info = NULL;

	ack_info.ack_seq = query_pkt->data_buf[0] | (query_pkt->data_buf[1] << 8) | (query_pkt->data_buf[2] << 16) | (query_pkt->data_buf[3] << 24);
	ack_info.window_size = query_pkt->data_buf[4] | (query_pkt->data_buf[5] << 8) ;
	ack_info.label = query_pkt->data_buf[6];
	ack_info.extend_length = query_pkt->data_buf[8] | (query_pkt->data_buf[9] << 8) | (query_pkt->data_buf[10] << 16) | (query_pkt->data_buf[11] << 24);

	// length include 2 bytes opcode
	if (query_pkt->length > 14) {
		extend_ack_info = &query_pkt->data_buf[12];
	}

	UART_CMD_MSG("length = %u\r\n", query_pkt->length);
	UART_CMD_MSG("ack_seq = %lu\r\n", ack_info.ack_seq);
	UART_CMD_MSG("window_size = %u\r\n", ack_info.window_size);
	UART_CMD_MSG("packet_label = %u\r\n", ack_info.label);
	UART_CMD_MSG("extend_length = %lu\r\n", ack_info.extend_length);

	if (uart_sliding_window) {
		sliding_on_ack_received(uart_sliding_window, &ack_info, extend_ack_info);
	}
	if (ack_info.label & PACKET_LABEL_FIN) {
		uint8_t result = AI_GLASS_CMD_COMPLETE;
		uart_params_t result_param = {
			.data = &result,
			.length = 1,
			.next = NULL
		};
		if (pic_trans_status == AISNAPSHOT_START) {
			pic_trans_status = AISNAPSHOT_STOP;
			while (pic_trans_status == AISNAPSHOT_STOP) {
				vTaskDelay(1);
			}
			result = AI_GLASS_CMD_COMPLETE;
			delete_sliding_window(uart_sliding_window);
			uart_sliding_window = NULL;
		} else if (pic_trans_status == AISNAPSHOT_IDLE) {
			result = AI_GLASS_CMD_COMPLETE;
			delete_sliding_window(uart_sliding_window);
			uart_sliding_window = NULL;
		} else {
			result = AI_GLASS_BUSY;
		}
		//uart_send_packet(UART_TX_OPC_RESP_TRANS_PIC_STOP, &result_param, false, 2000, 3, &ack_result); // BT requested not to send this command here
	}
	return 0;
}

// For UART_RX_OPC_CMD_SET_SYS_UPGRADE
int uart_resp_sys_upgrade(uint8_t resp_stat)
{
	uart_params_t status_param = {
		.data = &resp_stat,
		.length = sizeof(resp_stat),
		.next = NULL
	};

	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_SET_WIFI_FW_UPGRADE, &status_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

int uart_resp_request_sys_upgrade(uint8_t resp_stat)
{
	uart_params_t status_param = {
		.data = &resp_stat,
		.length = sizeof(resp_stat),
		.next = NULL
	};

	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_REQUEST_SET_SYS_UPGRADE, &status_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

UpgradeInfo uart_parser_version_and_upgradetype(uartcmdpacket_t *param)
{
	UpgradeInfo info;
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	info.upgradetype = query_pkt->data_buf[0];

	info.version[0] = query_pkt->data_buf[4];
	info.version[1] = query_pkt->data_buf[5];
	info.version[2] = query_pkt->data_buf[6];
	info.version[3] = query_pkt->data_buf[7];

	// ai_glass_fw_version_set(info.version[0], info.version[1], info.version[2], info.version[3]);

	return info;
}

void *uart_parser_version(uartcmdpacket_t *param, uint8_t *version)
{
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	version[0] = query_pkt->data_buf[0];
	version[1] = query_pkt->data_buf[1];
	version[2] = query_pkt->data_buf[2];
	version[3] = query_pkt->data_buf[3];

	return version;  // Return the pointer to the version array
}

// For UART_TX_OPC_CMD_TRANSFER_UPGRADE_DATA
int uart_resp_transfer_upgrade_data(uint8_t *data_buffer, uint16_t data_length)
{
	uart_params_t filedata_param = {
		.data = data_buffer,
		.length = data_length,
		.next = NULL
	};

	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_CMD_TRANSFER_UPGRADE_DATA, &filedata_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

int uart_resp_finish_bt_soc_fw_upgrade(void)
{
	// uart_params_t status_param = {
	// 	.data = &resp_stat,
	// 	.length = sizeof(resp_stat),
	// 	.next = NULL
	// };

	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_CMD_FINISH_BT_SOC_FW_UPGRADE, NULL, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}
// For UART_RX_OPC_CMD_SET_WIFI_FW_ROLLBACK
int uart_resp_set_wifi_fw_rollback(uint8_t resp_stat)
{
	uart_params_t status_param = {
		.data = &resp_stat,
		.length = sizeof(resp_stat),
		.next = NULL
	};

	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_SET_WIFI_FW_UPGRADE, &status_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_START_BT_SOC_FW_UPGRADE
int uart_resp_start_bt_soc_fw_upgrade_ack(uint8_t resp_stat)
{
	uart_params_t status_param = {
		.data = &resp_stat,
		.length = sizeof(resp_stat),
		.next = NULL
	};

	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_RX_OPC_RESP_START_BT_SOC_FW_UPGRADE, &status_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_GET_SYS_UPGRADE 0x0635
int uart_resp_get_sys_upgrade(uint8_t device_id, uint8_t device_upgrade_status)
{
	//0: glass, 1: left cambud, 2: right cambud
	uint8_t retrieved_bt_role = uart_service_get_bt_role();

	uart_params_t resv_param = {
		.data = (uint8_t *)wifi_reserve_buf,
		.length = 5,
		.next = NULL
	};

	uart_params_t device_upgrade_status_param = {
		.data = &device_upgrade_status,
		.length = 1,
		.next = &resv_param
	};

	uart_params_t device_id_param = {
		.data = &device_id,
		.length = 1,
		.next = &device_upgrade_status_param
	};

	uart_params_t bt_role_param = {
		.data = &retrieved_bt_role,
		.length = 1,
		.next = &device_id_param
	};

	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_GET_SYS_UPGRADE, &bt_role_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

int uart_resp_cancel_sys_upgrade(uint8_t resp_stat)
{
	uart_params_t status_param = {
		.data = &resp_stat,
		.length = sizeof(resp_stat),
		.next = NULL
	};

	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_CANCEL_SYS_UPGRADE, &status_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

void *uart_parser_stream_info(uartcmdpacket_t *param)
{
	uartpacket_t *query_pkt = (uartpacket_t *) & (param->uart_pkt);

	return query_pkt->data_buf;
}

// For UART_RX_OPC_CMD_LIVE_START
int uart_resp_rtsp_live_start(uartcmdpacket_t *param, uint8_t resp_stat)
{
	uart_params_t result_param = {
		.data = (uint8_t *)(&resp_stat),
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_RTSP_LIVE_START, &result_param, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_LIVE_STOP
int uart_resp_rtsp_live_stop(uartcmdpacket_t *param, uint8_t resp_stat)
{
	uart_params_t info_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_RESP_RTSP_LIVE_STOP, &info_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_LIVE_START
int uart_resp_live_start(uartcmdpacket_t *param, uint8_t resp_stat)
{
	uart_params_t info_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_CMD_LIVE_START, &info_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// For UART_RX_OPC_CMD_LIVE_STOP
int uart_resp_live_stop(uartcmdpacket_t *param, uint8_t resp_stat)
{
	uart_params_t info_pkt = {
		.data = &resp_stat,
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result = 0;
	int ret = uart_send_packet(UART_TX_OPC_CMD_LIVE_STOP, &info_pkt, false, 2000, 3, &ack_result);
	if (ret == UART_OK) {
		return ack_result;
	} else {
		return ret;
	}
}

// UART_RX_OPC_CMD_GET_WIFI_PARAMETER

// Mode 4 (G-sensor calibration): application-registered callback.
static gsensor_calib_cb_t s_gsensor_calib_cb = NULL;

void uart_cmd_register_gsensor_calib_cb(gsensor_calib_cb_t cb)
{
	s_gsensor_calib_cb = cb;
}

#define GSENSOR_CALIB_STATUS_NO_CB    0x01  // mode 4 received but no callback registered
#define GSENSOR_CALIB_PARAM_LEN       25    // status(1) + 6 * float(24)

static void put_float_le(uint8_t *p, float value)
{
	uint32_t u = 0;
	memcpy(&u, &value, sizeof(u));
	p[0] = (uint8_t)(u & 0xFF);
	p[1] = (uint8_t)((u >> 8) & 0xFF);
	p[2] = (uint8_t)((u >> 16) & 0xFF);
	p[3] = (uint8_t)((u >> 24) & 0xFF);
}

int uart_resp_get_wifi_parameter(uartcmdpacket_t *param, uint8_t *buf, size_t length, unsigned char sensor_flag, bool enable_gsensor, unsigned char storage_flag)
{
    uartpacket_t *query_pkt = (uartpacket_t *)&(param->uart_pkt);
    uint8_t mode = query_pkt->data_buf[0];
	// Scratch buffer for payloads built inside this function (mode 3 / mode 4).
	// Must live in function scope: the pointer is handed to uart_send_packet below.
	uint8_t internal_buf[GSENSOR_CALIB_PARAM_LEN];

	if (mode == 3) {
        // Build sensor status (camera, gsensor, storage)
        uint8_t sensor_status = 0;

        // Camera status
        uint8_t camera_status = 0;
		printf("[Query Info] sensor_flag = %u\r\n", sensor_flag);
		if (sensor_flag == 1) { // IMX681
			struct rts_isp_i2c_reg reg = { .addr = 0x0022, .data = 0 };
			hal_video_i2c_read(&reg);
			if (reg.data == 0x68) {
				printf("[Query Info] IMX681 = 0x%02x\r\n", reg.data);
				camera_status = 1;
			}
		} else if (sensor_flag == 2) { // OV13B10
			struct rts_isp_i2c_reg reg = { .addr = 0x300B, .data = 0 };
			hal_video_i2c_read(&reg);
			if (reg.data == 0x0D) {
				printf("[Query Info] OV13B10 = 0x%02x\r\n", reg.data);
				camera_status = 1;
			}
		}
        printf("[Query Info] Camera status = %u\r\n", camera_status);

        // Gsensor status
        uint8_t gsensor_status = 0;
        if (enable_gsensor == 1) {
            gyroscope_fifo_init();
            gyro_data_t temp_gsensor_data[100] = {0};
            int read_count = 0;
            TickType_t gsensor_t_start = xTaskGetTickCount();

            for (int i = 0; i < 100; i++) {
                int ret = gyroscope_fifo_read(temp_gsensor_data, 100);
                printf("ret: %d\r\n", ret);
                if (ret > 0) {
                    read_count = ret;
                    TickType_t elapsed = (xTaskGetTickCount() - gsensor_t_start) * portTICK_RATE_MS;
                    printf("[Query Info] Gsensor first data after %lu ms (attempt %d)\r\n",
                           (unsigned long)elapsed, i + 1);
                    break;
                }
                vTaskDelay(20);
            }

            if (read_count == 0) {
                TickType_t elapsed = (xTaskGetTickCount() - gsensor_t_start) * portTICK_RATE_MS;
                printf("[Query Info] Gsensor no data after %lu ms (all 100 attempts)\r\n",
                       (unsigned long)elapsed);
            }
            gsensor_status = (read_count > 0) ? 1 : 0;
        }
        printf("[Query Info] Gsensor status = %u\r\n", gsensor_status);

        // Storage status
        uint8_t storage_status = storage_flag;
        printf("[Query Info] Storage status = %u\r\n", storage_status);

        // Combine into sensor_status
        sensor_status |= (camera_status & 0x01) << 0;
        sensor_status |= (gsensor_status & 0x01) << 1;
        sensor_status |= (storage_status & 0x01) << 2;

        printf("[Query Info] Combined sensor status = 0x%02x\r\n", sensor_status);

        internal_buf[0] = sensor_status;
        buf = internal_buf;
        length = 1;
    } else if (mode == 4) {
        // G-sensor calibration: invoke the application callback and reply with
        // status + 6 float offsets (gyro X/Y/Z dps, accel X/Y/Z g).
        float gyro_offset_dps[3] = {0.0f, 0.0f, 0.0f};
        float accel_offset_g[3] = {0.0f, 0.0f, 0.0f};
        uint8_t calib_status = GSENSOR_CALIB_STATUS_NO_CB;

        if (s_gsensor_calib_cb != NULL) {
            printf("[Calib] mode 4: triggering G-sensor calibration\r\n");
            calib_status = s_gsensor_calib_cb(gyro_offset_dps, accel_offset_g);
            printf("[Calib] status=%u gyro=(%f, %f, %f) dps accel=(%f, %f, %f) g\r\n",
                   calib_status,
                   gyro_offset_dps[0], gyro_offset_dps[1], gyro_offset_dps[2],
                   accel_offset_g[0], accel_offset_g[1], accel_offset_g[2]);
        } else {
            printf("[Calib] mode 4 received but no G-sensor calibration callback registered\r\n");
        }

        internal_buf[0] = calib_status;
        put_float_le(&internal_buf[1], gyro_offset_dps[0]);
        put_float_le(&internal_buf[5], gyro_offset_dps[1]);
        put_float_le(&internal_buf[9], gyro_offset_dps[2]);
        put_float_le(&internal_buf[13], accel_offset_g[0]);
        put_float_le(&internal_buf[17], accel_offset_g[1]);
        put_float_le(&internal_buf[21], accel_offset_g[2]);

        buf = internal_buf;
        length = GSENSOR_CALIB_PARAM_LEN;
    }

    uint8_t length_bytes[2];
    length_bytes[0] = (uint8_t)(length & 0xFF);
    length_bytes[1] = (uint8_t)((length >> 8) & 0xFF);
 
    uart_params_t data_param = {
        .data = buf,
        .length = length,
        .next = NULL
    };

    uart_params_t length_param = {
        .data = length_bytes,
        .length = 2,
        .next = &data_param
    };

    uart_params_t mode_param = {
        .data = &mode,
        .length = 1,
        .next = &length_param
    };
	ai_glass_status_e ack_result = 0;
	if (mode == 1 || mode == 2 || mode == 3 || mode == 4) {
		ack_result = 0;
	} else {
		ack_result = 3;
	}
   
    int ret = uart_send_packet(UART_TX_OPC_CMD_GET_WIFI_PARAMETER, &mode_param, false, 2000, 3, &ack_result);
    if (ret == UART_OK) {
        return ack_result;
    } else {
        return ret;
    }
}