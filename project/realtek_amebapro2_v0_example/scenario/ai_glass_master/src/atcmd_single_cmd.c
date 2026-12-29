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
#include "uart_service.h"
#include "wifi_structures.h"
#include "log_service.h"
#include "sliding_windows.h"
#include "ai_glass_media.h"
#include "vmcu_monitor.h"
#include "atcmd_single_cmd.h"
#include "mmf2_mediatime_8735b.h"
#include "ai_glass_initialize.h"
static uint32_t foffset = 0;  //4 bytes of offset, default is 0.
static uint32_t flength = 10240;  //temporary default set to 10240.
static uint32_t start_pic_packet_seq_num = 0; //default is 0.

typedef struct {
    uint8_t upgradetype;
    uint8_t version[4];
} UpgradeInfo;

// Use command to monitor
// UART_TX_OPC_CMD_QUERY_INFO
#define QUERY_INFO_TOTAL 32
void fCMDGETQINFO(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	uint16_t temp_pic_size = uart_service_get_pic_size() - EMPTY_PACKET_LEN;
	uint16_t temp_buff_size = uart_service_get_buff_size() - EMPTY_PACKET_LEN;
	printf("temp_pic_size = %u, temp_buff_size = %u\r\n", temp_pic_size, temp_buff_size);
	uint8_t reserve_query_info[QUERY_INFO_TOTAL] = {0};
	uart_params_t reserve_param = {
		.data = (uint8_t *)(reserve_query_info),
		.length = QUERY_INFO_TOTAL - 2 - 2,
		.next = NULL
	};
	uart_params_t bufchk_param = {
		.data = (uint8_t *)(&temp_buff_size),
		.length = 2,
		.next = &reserve_param
	};
	uart_params_t pic_param = {
		.data = (uint8_t *)(&temp_pic_size),
		.length = 2,
		.next = &bufchk_param
	};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_QUERY_INFO, &pic_param, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_QUERY_INFO = %lu\r\n", mm_read_mediatime_ms());
}

// UART_TX_OPC_CMD_POWER_DOWN
void fCMDPOWERDOWN(void *arg)
{
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_POWER_DOWN, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_POWER_DOWN = %lu\r\n", mm_read_mediatime_ms());
}

// UART_TX_OPC_CMD_GET_POWER_STATE
static void fCMDGETPOWER(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_GET_POWER_STATE, NULL, false, 2000, 3, &ack_result);
}

void print_record_data(const ai_glass_record_param_t *params)
{
	printf("record_params print\r\n");
	printf("type = %u\r\n", params->type);
	printf("width = %u\r\n", params->width);
	printf("height = %u\r\n", params->height);
	printf("bps = %lu\r\n", params->bps);
	printf("fps = %u\r\n", params->fps);
	printf("gop = %u\r\n", params->gop);
	printf("roi.xmin = %lu\r\n", params->roi.xmin);
	printf("roi.ymin = %lu\r\n", params->roi.ymin);
	printf("roi.xmax = %lu\r\n", params->roi.xmax);
	printf("roi.ymax = %lu\r\n", params->roi.ymax);
	printf("minQp = %u\r\n", params->minQp);
	printf("maxQp = %u\r\n", params->maxQp);
	printf("rotation = %u\r\n", params->rotation);
	printf("rc_mode = %u\r\n", params->rc_mode);
	printf("record_length = %u\r\n", params->record_length);
}

void print_snapshot_data(const ai_glass_snapshot_param_t *params)
{
	printf("snapshot_params print\r\n");
	printf("status = %u\r\n", params->status);
	printf("type = %u\r\n", params->type);
	printf("width = %lu\r\n", params->width);
	printf("height = %lu\r\n", params->height);
	printf("jpeg_qlevel = %u\r\n", params->jpeg_qlevel);
	printf("roi.xmin = %lu\r\n", params->roi.xmin);
	printf("roi.ymin = %lu\r\n", params->roi.ymin);
	printf("roi.xmax = %lu\r\n", params->roi.xmax);
	printf("roi.ymax = %lu\r\n", params->roi.ymax);
	printf("minQp = %u\r\n", params->minQp);
	printf("maxQp = %u\r\n", params->maxQp);
	printf("rotation = %u\r\n", params->rotation);
	printf("LF file name length = %u\r\n", params->lifetime_file_name_len);
	printf("LF file name = %s\r\n", params->lifetime_file_name);
	printf("isp_exposure_time = %lu\r\n", params->isp_exposure_time);
	printf("isp_exposure_gain = %u\r\n", params->isp_exposure_gain);
	printf("isp_red_gain = %u\r\n", params->isp_red_gain);
	printf("isp_blue_gain = %u\r\n", params->isp_blue_gain);

}

// Todo done
// UART_RX_OPC_RESP_UPDATE_WIFI_INFO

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

static void print_snapshot_pkt(const snapshot_pkt_t *params)
{
	printf("snapshot_pkt_t print\r\n");
	printf("version = %u\r\n", params->version);
	printf("q_vlaue = %u\r\n", params->q_vlaue);
	printf("ROIX_TL = %f\r\n", params->ROIX_TL);
	printf("ROIY_TL = %f\r\n", params->ROIY_TL);
	printf("ROIX_BR = %f\r\n", params->ROIX_BR);
	printf("ROIY_BR = %f\r\n", params->ROIY_BR);
	printf("RESIZE_W = %u\r\n", params->RESIZE_W);
	printf("RESIZE_H = %u\r\n", params->RESIZE_H);
	printf("LF file name length = %u\r\n", params->lifetime_file_name_len);
	printf("LF file name = %s\r\n", params->lifetime_file_name);
	printf("isp_exposure_time = %lu\r\n", params->isp_exposure_time);
	printf("isp_exposure_gain = %u\r\n", params->isp_exposure_gain);
	printf("isp_red_gain = %u\r\n", params->isp_red_gain);
	printf("isp_blue_gain = %u\r\n", params->isp_blue_gain);
}
typedef struct lf_snapshot_pkt_s {
	uint8_t     lifetime_file_name_len;
	char        lifetime_file_name[49];
	uint32_t    isp_exposure_time;
	uint16_t    isp_exposure_gain;
	uint16_t    isp_red_gain;
	uint16_t    isp_blue_gain;
} lf_snapshot_pkt_t;

// UART_TX_OPC_CMD_UPDATE_WIFI_INFO
static void fCMDUPWIFIINFO(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	uint8_t     mode = 0;
	uint16_t    record_length = 0;
	uint16_t    param_length = 0;

	argc = parse_param(arg, argv);
	ai_glass_snapshot_param_t packet_dat = {0};
	packet_dat.type = VIDEO_JPEG;
	float float_number;
	char *end_ptr;
	ai_glass_record_param_t record_params = {0};
	uart_params_t mode_param = {0};
	uart_params_t paramlen_param = {0};

	if (argc) {
		printf("argc = %d\r\n", argc);
		if (atoi(argv[1]) == 1) {
			mode = 1;
			printf("Set snapshot default parameters\r\n");
			for (int i = 2; i < argc; i++) {
				switch (i) {
				case 2:
					packet_dat.width = atoi(argv[2]);
					break;
				case 3:
					packet_dat.height = atoi(argv[3]);
					break;
				case 4:
					packet_dat.jpeg_qlevel = atoi(argv[4]);
					break;
				case 5:
					packet_dat.roi.xmin = atoi(argv[5]);
					break;
				case 6:
					packet_dat.roi.ymin = atoi(argv[6]);
					break;
				case 7:
					packet_dat.roi.xmax = atoi(argv[7]);
					break;
				case 8:
					packet_dat.roi.ymax = atoi(argv[8]);
					break;
				case 9:
					packet_dat.minQp = atoi(argv[9]);
					break;
				case 10:
					packet_dat.maxQp = atoi(argv[10]);
					break;
				case 11:
					packet_dat.rotation = atoi(argv[11]);
					break;
				}
			}
			print_snapshot_data(&packet_dat);
			uart_params_t rotation_param;
			rotation_param.data = (uint8_t *) & (packet_dat.rotation);
			rotation_param.length = sizeof(packet_dat.rotation);
			rotation_param.next = NULL;
			param_length += rotation_param.length;

			uart_params_t maxQp_param;
			maxQp_param.data = (uint8_t *) & (packet_dat.maxQp);
			maxQp_param.length = sizeof(packet_dat.maxQp);
			maxQp_param.next = &rotation_param;
			param_length += maxQp_param.length;

			uart_params_t minQp_param;
			minQp_param.data = (uint8_t *) & (packet_dat.minQp);
			minQp_param.length = sizeof(packet_dat.minQp);
			minQp_param.next = &maxQp_param;
			param_length += minQp_param.length;

			uart_params_t ymax_param;
			ymax_param.data = (uint8_t *) & (packet_dat.roi.ymax);
			ymax_param.length = sizeof(packet_dat.roi.ymax);
			ymax_param.next = &minQp_param;
			param_length += ymax_param.length;

			uart_params_t xmax_param;
			xmax_param.data = (uint8_t *) & (packet_dat.roi.xmax);
			xmax_param.length = sizeof(packet_dat.roi.xmax);
			xmax_param.next = &ymax_param;
			param_length += xmax_param.length;

			uart_params_t ymin_param;
			ymin_param.data = (uint8_t *) & (packet_dat.roi.ymin);
			ymin_param.length = sizeof(packet_dat.roi.ymin);
			ymin_param.next = &xmax_param;
			param_length += ymin_param.length;

			uart_params_t xmin_param;
			xmin_param.data = (uint8_t *) & (packet_dat.roi.xmin);
			xmin_param.length = sizeof(packet_dat.roi.xmin);
			xmin_param.next = &ymin_param;
			param_length += xmin_param.length;

			uart_params_t qlevel_param;
			qlevel_param.data = (uint8_t *) & (packet_dat.jpeg_qlevel);
			qlevel_param.length = sizeof(packet_dat.jpeg_qlevel);
			qlevel_param.next = &xmin_param;
			param_length += qlevel_param.length;

			uart_params_t height_param;
			height_param.data = (uint8_t *) & (packet_dat.height);
			height_param.length = sizeof(packet_dat.height);
			height_param.next = &qlevel_param;
			param_length += height_param.length;

			uart_params_t width_param;
			width_param.data = (uint8_t *) & (packet_dat.width);
			width_param.length = sizeof(packet_dat.width);
			width_param.next = &height_param;
			param_length += width_param.length;

			uart_params_t type_param;
			type_param.data = (uint8_t *) & (packet_dat.type);
			type_param.length = sizeof(packet_dat.type);
			type_param.next = &width_param;
			param_length += type_param.length;

			paramlen_param.data = (uint8_t *)&param_length;
			paramlen_param.length = sizeof(param_length);
			paramlen_param.next = &type_param;

			mode_param.data = (uint8_t *)(&mode);
			mode_param.length = 1;
			mode_param.next = &paramlen_param;

			ai_glass_status_e ack_result;
			uart_send_packet(UART_TX_OPC_CMD_UPDATE_WIFI_INFO, &mode_param, false, 2000, 3, &ack_result);
			printf("UART_TX_OPC_CMD_UPDATE_WIFI_INFO = %lu\r\n", mm_read_mediatime_ms());
		} else if (atoi(argv[1]) == 2) {
			mode = 2;
			printf("Set record default parameters\r\n");
			for (int i = 2; i < argc; i++) {
				switch (i) {
				case 2:
					record_params.type = DEFAULT_RECORD_TYPE;
					//record_params.type = atoi(argv[2]);
					break;
				case 3:
					record_params.width = atoi(argv[3]);
					// record_params.roi.xmax = record_params.width;
					break;
				case 4:
					record_params.height = atoi(argv[4]);
					// record_params.roi.ymax = record_params.height;
					break;
				case 5:
					// record_params.bps = DEFAULT_RECORD_BPS;
					record_params.bps = atoi(argv[5]);
					break;
				case 6:
					// record_params.fps = DEFAULT_RECORD_FPS;
					record_params.fps = atoi(argv[6]);
					break;
				case 7:
					// record_params.gop = DEFAULT_RECORD_GOP;
					record_params.gop = atoi(argv[7]);
					break;
				case 8:
					// record_params.roi.xmin = 0;
					record_params.roi.xmin = atoi(argv[8]);
					break;
				case 9:
					// record_params.roi.ymin = 0;
					record_params.roi.ymin = atoi(argv[9]);
					break;
				case 10:
					// record_params.roi.xmax = 0;
					record_params.roi.xmax = atoi(argv[10]);
					break;
				case 11:
					// record_params.roi.ymax = 0;
					record_params.roi.ymax = atoi(argv[11]);
					break;
				case 12:
					// record_params.minQp = 0;
					record_params.minQp = atoi(argv[12]);
					break;
				case 13:
					// record_params.maxQp = 0;
					record_params.maxQp = atoi(argv[13]);
					break;
				case 14:
					// record_params.rotation = 0;
					record_params.rotation = atoi(argv[14]);
					break;
				case 15:
					// record_params.rc_mode = DEFAULT_RECORD_RCMODE;
					record_params.rc_mode = atoi(argv[15]);
					break;
				case 16:
					record_params.record_length = atoi(argv[16]);
					break;
				}
			}

			print_record_data(&record_params);

			uart_params_t record_length_param;
			record_length_param.data = (uint8_t *)&record_params.record_length;
			record_length_param.length = sizeof(record_params.record_length);
			record_length_param.next = NULL;
			param_length += record_length_param.length;

			uart_params_t rc_mode_param;
			rc_mode_param.data = (uint8_t *)&record_params.rc_mode;
			rc_mode_param.length = sizeof(record_params.rc_mode);
			rc_mode_param.next = &record_length_param;
			param_length += rc_mode_param.length;

			uart_params_t rotation_param;
			rotation_param.data = (uint8_t *)&record_params.rotation;
			rotation_param.length = sizeof(record_params.rotation);
			rotation_param.next = &rc_mode_param;
			param_length += rotation_param.length;

			uart_params_t maxQp_param;
			maxQp_param.data = (uint8_t *)&record_params.maxQp;
			maxQp_param.length = sizeof(record_params.maxQp);
			maxQp_param.next = &rotation_param;
			param_length += maxQp_param.length;

			uart_params_t minQp_param;
			minQp_param.data = (uint8_t *)&record_params.minQp;
			minQp_param.length = sizeof(record_params.minQp);
			minQp_param.next = &maxQp_param;
			param_length += minQp_param.length;

			uart_params_t ymax_param;
			ymax_param.data = (uint8_t *)&record_params.roi.ymax;
			ymax_param.length = sizeof(record_params.roi.ymax);
			ymax_param.next = &minQp_param;
			param_length += ymax_param.length;

			uart_params_t xmax_param;
			xmax_param.data = (uint8_t *)&record_params.roi.xmax;
			xmax_param.length = sizeof(record_params.roi.xmax);
			xmax_param.next = &ymax_param;
			param_length += xmax_param.length;

			uart_params_t ymin_param;
			ymin_param.data = (uint8_t *)&record_params.roi.ymin;
			ymin_param.length = sizeof(record_params.roi.ymin);
			ymin_param.next = &xmax_param;
			param_length += ymin_param.length;

			uart_params_t xmin_param;
			xmin_param.data = (uint8_t *)&record_params.roi.xmin;
			xmin_param.length = sizeof(record_params.roi.xmin);
			xmin_param.next = &ymin_param;
			param_length += xmin_param.length;

			uart_params_t gop_param;
			gop_param.data = (uint8_t *)&record_params.gop;
			gop_param.length = sizeof(record_params.gop);
			gop_param.next = &xmin_param;
			param_length += gop_param.length;

			uart_params_t fps_param;
			fps_param.data = (uint8_t *)&record_params.fps;
			fps_param.length = sizeof(record_params.fps);
			fps_param.next = &gop_param;
			param_length += fps_param.length;

			uart_params_t bps_param;
			bps_param.data = (uint8_t *)&record_params.bps;
			bps_param.length = sizeof(record_params.bps);
			bps_param.next = &fps_param;
			param_length += bps_param.length;

			uart_params_t height_param;
			height_param.data = (uint8_t *)&record_params.height;
			height_param.length = sizeof(record_params.height);
			height_param.next = &bps_param;
			param_length += height_param.length;

			uart_params_t width_param;
			width_param.data = (uint8_t *)&record_params.width;
			width_param.length = sizeof(record_params.width);
			width_param.next = &height_param;
			param_length += width_param.length;

			uart_params_t type_param;
			type_param.data = (uint8_t *)&record_params.type;
			type_param.length = sizeof(record_params.type);
			type_param.next = &width_param;
			param_length += type_param.length;

			paramlen_param.data = (uint8_t *)&param_length;
			paramlen_param.length = sizeof(param_length);
			paramlen_param.next = &type_param;

			mode_param.data = (uint8_t *)(&mode);
			mode_param.length = 1;
			mode_param.next = &paramlen_param;

			ai_glass_status_e ack_result;
			uart_send_packet(UART_TX_OPC_CMD_UPDATE_WIFI_INFO, &mode_param, false, 2000, 3, &ack_result);
			printf("UART_TX_OPC_CMD_UPDATE_WIFI_INFO = %lu\r\n", mm_read_mediatime_ms());
		} else if (atoi(argv[1]) == 3) {
			mode = 3;
			record_length = atoi(argv[2]);

			uart_params_t record_length_param;
			record_length_param.data = (uint8_t *)&record_length;
			record_length_param.length = sizeof(record_length);
			record_length_param.next = NULL;
			param_length += record_length_param.length;

			paramlen_param.data = (uint8_t *)&param_length;
			paramlen_param.length = sizeof(param_length);
			paramlen_param.next = &record_length_param;

			mode_param.data = (uint8_t *)(&mode);
			mode_param.length = 1;
			mode_param.next = &paramlen_param;

			ai_glass_status_e ack_result;
			uart_send_packet(UART_TX_OPC_CMD_UPDATE_WIFI_INFO, &mode_param, false, 2000, 3, &ack_result);
			printf("UART_TX_OPC_CMD_UPDATE_WIFI_INFO = %lu\r\n", mm_read_mediatime_ms());
		} else {
			printf("invalid mode %d for CMDUPWIFIINFO\r\n", atoi(argv[1]));
		}
	}

	printf("End of UART_TX_OPC_CMD_UPDATE_WIFI_INFO\r\n");
}

// UART_TX_OPC_CMD_SET_GPS
static void fCMDSETGPS(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
#if 0
	uint8_t gps_info[8] = {0};
	gps_info[0] = 0x01;
	gps_info[1] = 0x02;
	gps_info[2] = 0x03;
	gps_info[3] = 0x04;
	gps_info[4] = 0x05;
	gps_info[5] = 0x06;
	gps_info[6] = 0x07;
	gps_info[7] = 0x08;

	uart_params_t gps_param = {
		.data = (uint8_t *)(gps_info),
		.length = 8,
		.next = NULL
	};
#else
	uint8_t gps_info[] = {0xa6, 0xac, 0xfa, 0x41, 0x06, 0x6f, 0xf1, 0x42, 0x00, 0x00, 0x00, 0x00, 0x3b, 0x09,
						  0x00, 0x00, 0xa4, 0xa6, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
						 };
	uart_params_t gps_param = {
		.data = (uint8_t *)(gps_info),
		.length = sizeof(gps_info),
		.next = NULL
	};
#endif
	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_SET_GPS, &gps_param, false, 2000, 3, &ack_result);
}

#define SNAPSHOT_DATA_TOTAL 128
uint8_t reserve_buffer[128] = {0};
// UART_TX_OPC_CMD_SNAPSHOT
static void fCMDSNAPSHOT(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	uint8_t mode = 0;
	uint8_t snap_status = 0;
	argc = parse_param(arg, argv);
	if (argc) {
		printf("argc = %d\r\n", argc);
		if (atoi(argv[1]) == 0) {
			mode = 0;
		} else {
			mode = 1;
		}
		if (atoi(argv[2]) == 0) {
			snap_status = 0;
		} else {
			snap_status = 1;
		}
	}
	snap_mode = mode;

	if (mode == 1) {
		snapshot_pkt_t *ai_snap_pkt_params = malloc(sizeof(snapshot_pkt_t));
		memset(ai_snap_pkt_params, 0x00, sizeof(snapshot_pkt_t));
		ai_snap_pkt_params->status = snap_status;
		ai_snap_pkt_params->version = 1;
		ai_snap_pkt_params->q_vlaue = 0;//8;
		ai_snap_pkt_params->ROIX_TL = 0.0;
		ai_snap_pkt_params->ROIY_TL = 0.0;
		ai_snap_pkt_params->ROIX_BR = 0.0;
		ai_snap_pkt_params->ROIY_BR = 0.0;
		ai_snap_pkt_params->RESIZE_W = 0;//640;
		ai_snap_pkt_params->RESIZE_H = 0;//480;
		ai_snap_pkt_params->lifetime_file_name_len = 30;
		snprintf(ai_snap_pkt_params->lifetime_file_name,
			sizeof(ai_snap_pkt_params->lifetime_file_name),
			"%s", "PICTURE_0_0_19800106_000146");
		ai_snap_pkt_params->isp_exposure_time = isp_exposure_time;
		ai_snap_pkt_params->isp_exposure_gain = isp_exposure_gain;
		ai_snap_pkt_params->isp_red_gain = isp_red_gain;
		ai_snap_pkt_params->isp_blue_gain = isp_blue_gain;

		printf("[SNAPSHOT PARAM SENT] isp_exposure_time:%u\r\n", ai_snap_pkt_params->isp_exposure_time);
		printf("[SNAPSHOT PARAM SENT] isp_exposure_gain:%u\r\n", ai_snap_pkt_params->isp_exposure_gain);
		printf("[SNAPSHOT PARAM SENT] isp_red_gain:%u\r\n", ai_snap_pkt_params->isp_red_gain);
		printf("[SNAPSHOT PARAM SENT] isp_blue_gain:%u\r\n", ai_snap_pkt_params->isp_blue_gain);
		
		uart_params_t reserve_param = {
			.data = (uint8_t *)(reserve_buffer),
			.length = 41,
			.next = NULL
		};
		uart_params_t isp_blue_gain_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->isp_blue_gain),
			.length = 3,
			.next = &reserve_param
		};
		uart_params_t isp_red_gain_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->isp_red_gain),
			.length = 3,
			.next = &isp_blue_gain_param
		};
		uart_params_t isp_exposure_gain_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->isp_exposure_gain),
			.length = 4,
			.next = &isp_red_gain_param
		};
		uart_params_t isp_exposure_time_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->isp_exposure_time),
			.length = 5,
			.next = &isp_exposure_gain_param
		};
		uart_params_t lifetime_filename_param = {
			.data = (uint8_t *)(ai_snap_pkt_params->lifetime_file_name),
			.length = 48,
			.next = &isp_exposure_time_param
		};
		uart_params_t lifetime_filename_len_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->lifetime_file_name_len),
			.length = 1,
			.next = &lifetime_filename_param
		};
		uart_params_t RESIZE_H_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->RESIZE_H),
			.length = 2,
			.next = &lifetime_filename_len_param
		};
		uart_params_t RESIZE_W_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->RESIZE_W),
			.length = 2,
			.next = &RESIZE_H_param
		};
		uart_params_t ROIY_BR_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->ROIY_BR),
			.length = 4,
			.next = &RESIZE_W_param
		};
		uart_params_t ROIX_BR_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->ROIX_BR),
			.length = 4,
			.next = &ROIY_BR_param
		};
		uart_params_t ROIY_TL_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->ROIY_TL),
			.length = 4,
			.next = &ROIX_BR_param
		};
		uart_params_t ROIX_TL_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->ROIX_TL),
			.length = 4,
			.next = &ROIY_TL_param
		};
		uart_params_t q_value_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->q_vlaue),
			.length = 1,
			.next = &ROIX_TL_param
		};
		uart_params_t version_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->version),
			.length = 1,
			.next = &q_value_param
		};
		uart_params_t status_param = {
			.data = (uint8_t *)(&ai_snap_pkt_params->status),
			.length = 1,
			.next = &version_param
		};
		uart_params_t mode_param = {
			.data = (uint8_t *)(&mode),
			.length = 1,
			.next = &status_param
		};
		ai_glass_status_e ack_result;
		printf("snapshot status = 0x%02x\r\n", uart_send_packet(UART_TX_OPC_CMD_SNAPSHOT, &mode_param, false, 800, 3, &ack_result));
		printf("UART_TX_OPC_CMD_SNAPSHOT = %lu\r\n", mm_read_mediatime_ms());
		free(ai_snap_pkt_params);
	} else {
		lf_snapshot_pkt_t *lf_snap_pkt_params = malloc(sizeof(lf_snapshot_pkt_t));
		memset(lf_snap_pkt_params, 0x00, sizeof(lf_snapshot_pkt_t));
		lf_snap_pkt_params->lifetime_file_name_len = 30;
		snprintf(lf_snap_pkt_params->lifetime_file_name,
			sizeof(lf_snap_pkt_params->lifetime_file_name),
			"%s", "PICTURE_0_0_19800106_000146");
		lf_snap_pkt_params->isp_exposure_time = isp_exposure_time;
		lf_snap_pkt_params->isp_exposure_gain = isp_exposure_gain;
		lf_snap_pkt_params->isp_red_gain = isp_red_gain;
		lf_snap_pkt_params->isp_blue_gain = isp_blue_gain;

		printf("[SNAPSHOT PARAM SENT] isp_exposure_time:%u\r\n", lf_snap_pkt_params->isp_exposure_time);
		printf("[SNAPSHOT PARAM SENT] isp_exposure_gain:%u\r\n", lf_snap_pkt_params->isp_exposure_gain);
		printf("[SNAPSHOT PARAM SENT] isp_red_gain:%u\r\n", lf_snap_pkt_params->isp_red_gain);
		printf("[SNAPSHOT PARAM SENT] isp_blue_gain:%u\r\n", lf_snap_pkt_params->isp_blue_gain);

		uart_params_t reserve_param = {
			.data = (uint8_t *)(reserve_buffer),
			.length = 63,
			.next = NULL
		};
		uart_params_t isp_blue_gain_param = {
			.data = (uint8_t *)(&lf_snap_pkt_params->isp_blue_gain),
			.length = 3,
			.next = &reserve_param
		};
		uart_params_t isp_red_gain_param = {
			.data = (uint8_t *)(&lf_snap_pkt_params->isp_red_gain),
			.length = 3,
			.next = &isp_blue_gain_param
		};
		uart_params_t isp_exposure_gain_param = {
			.data = (uint8_t *)(&lf_snap_pkt_params->isp_exposure_gain),
			.length = 4,
			.next = &isp_red_gain_param
		};
		uart_params_t isp_exposure_time_param = {
			.data = (uint8_t *)(&lf_snap_pkt_params->isp_exposure_time),
			.length = 5,
			.next = &isp_exposure_gain_param
		};
		uart_params_t lifetime_filename_param = {
			.data = (uint8_t *)(lf_snap_pkt_params->lifetime_file_name),
			.length = 48,
			.next = &isp_exposure_time_param
		};
		uart_params_t lifetime_filename_len_param = {
			.data = (uint8_t *)(&lf_snap_pkt_params->lifetime_file_name_len),
			.length = 1,
			.next = &lifetime_filename_param
		};
		uart_params_t mode_param = {
			.data = (uint8_t *)(&mode),
			.length = 1,
			.next = &lifetime_filename_len_param
		};
		ai_glass_status_e ack_result;
		printf("snapshot status = 0x%02x\r\n", uart_send_packet(UART_TX_OPC_CMD_SNAPSHOT, &mode_param, false, 800, 3, &ack_result));
		printf("UART_TX_OPC_CMD_SNAPSHOT = %lu\r\n", mm_read_mediatime_ms());
		free(lf_snap_pkt_params);
	}
}

// UART_TX_OPC_CMD_GET_FILE_NAME
void fCMDGETFNAME(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_GET_FILE_NAME, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_GET_FILE_NAME = %lu\r\n", mm_read_mediatime_ms());
}

//UART_TX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW
void fCMDGETPICDATASL(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	uint16_t windows_size = vmcu_get_window_size();

	argc = parse_param(arg, argv);
	if (argc > 1) {
		printf("argc = %d\r\n", argc);
		if (atoi(argv[1]) >= 0) {
			foffset = atoi(argv[1]);
			printf("file offset: %ld \r\n", foffset);
		} else {
			printf("default file offset is 0. File offset is not updated as file offset must be positive integer.\r\n");
		}
		if (argc > 2 && atoi(argv[2]) >= 0) {
			flength = atoi(argv[2]);
			printf("file length: %ld \r\n", flength);
		} else {
			printf("default file length is 10240. File length is not updated as file length must be positive integer.\r\n");
		}
		if (argc > 3 && atoi(argv[3]) >= 0 && atoi(argv[3]) <= flength) {
			start_pic_packet_seq_num = atoi(argv[3]);
			set_expected_tcp_seq_num(start_pic_packet_seq_num);
			printf("start_pic_seq_number: %lu \r\n", start_pic_packet_seq_num);
		} else {
			printf("default sequence number is zero. Start pic packet seq number is not updated as valid range is 0 to length of requested file.\r\n");
		}
		if (argc > 4 && atoi(argv[4]) >= 1 && atoi(argv[4]) <= 0XFF) {
			windows_size = atoi(argv[4]);
			vmcu_set_window_size(windows_size);
			printf("windows_size: %u \r\n", windows_size);
		} else {
			printf("default window size is three. Windows size is not updated as valid range is 1 to 255.\r\n");
		}
	} else {
		foffset = 0;
		uint32_t img_size = vmcu_get_ai_img_size();
		flength = (img_size > 0) ? img_size : 65535;
		start_pic_packet_seq_num = 0;
		set_expected_tcp_seq_num(0);
	}

	uart_params_t windows_size_param = {
		.data = (uint8_t *)(&windows_size),
		.length = 2,
		.next = NULL
	};

	uart_params_t seqnum_param = {
		.data = (uint8_t *)(&start_pic_packet_seq_num),
		.length = 4,
		.next = &windows_size_param
	};

	uart_params_t filelength_param = {
		.data = (uint8_t *)(&flength),
		.length = 4,
		.next = &seqnum_param
	};

	uart_params_t offset_param = {
		.data = (uint8_t *)(&foffset),
		.length = 4,
		.next = &filelength_param
	};

	printf("UART_TX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW get offset %lu, filelength %lu, seq number %lu, windows size %u\r\n", foffset, flength,
		   start_pic_packet_seq_num,
		   windows_size);

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW, &offset_param, true, 2000, 3, &ack_result);
	printf("Time taken [MM_READ_MEDIATIME_MS] UART_TX_OPC_CMD_GET_PICTURE_DATA_SLIDING_WINDOW = %lu ms\r\n", mm_read_mediatime_ms());
}

// UART_TX_OPC_CMD_TRANS_PIC_STOP
void fCMDSTOPPIC(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_TRANS_PIC_STOP, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_TRANS_PIC_STOP = %lu\r\n", mm_read_mediatime_ms());
}

// UART_TX_OPC_CMD_RECORD_START
static void fCMDRECSTART(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_RECORD_START, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_RECORD_START = %lu\r\n", mm_read_mediatime_ms());
}

// static void fCMDRECSTART(void *arg)
// {
//     int argc = 0;
//     char *argv[MAX_ARGC] = {0};
//     argc = parse_param(arg, argv);

//     if (argc < 2) {
//         printf("Invalid parameters for record start\n");
//         return;
//     }

//     // argv[1] = filename prefix (VIDEO_0_0_ or AUDIO_0_0_)
//     char filename[128] = {0};
//     snprintf(filename, sizeof(filename), "%s", argv[1]);
//     uint8_t filename_len = strlen(filename);
//     printf("Record filename = %s, length = %d\n", filename, filename_len);

//     // Send filename length + filename
//     uart_params_t name_param = {
// 		.data = (uint8_t *)filename,
// 		.length = filename_len,
// 		.next = NULL
// 	};
// 	uart_params_t len_param = {
// 		.data = &filename_len,
// 		.length = 1,
// 		.next = &name_param  // chain filename after length
// 	};

//     ai_glass_status_e ack_result;
//     uart_send_packet(UART_TX_OPC_CMD_RECORD_START, &len_param, false, 2000, 3, &ack_result);

//     printf("UART_TX_OPC_CMD_RECORD_START sent = %lu\r\n", mm_read_mediatime_ms());
// }

// UART_TX_OPC_CMD_RECORD_STOP
static void fCMDRECSTOP(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_RECORD_STOP, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_RECORD_STOP = %lu\r\n", mm_read_mediatime_ms());
}

// UART_TX_OPC_CMD_GET_FILE_CNT
static void fCMDFILENUM(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_GET_FILE_CNT, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_GET_FILE_CNT = %lu\r\n", mm_read_mediatime_ms());
}

// Todo done
// UART_TX_OPC_CMD_DELETE_FILE
static void fCMDDELETEFILE(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	uint16_t dfilename_length = 0;
	uint8_t *dfilename = malloc(128);
	memset(dfilename, 0x00, 128);
	argc = parse_param(arg, argv);
	if (argc) {
		printf("argc = %d\r\n", argc);
		strncpy((char *)dfilename, argv[1], 128);
	}
	dfilename_length = strlen((const char *)dfilename);
	printf("delete file name length = %d\r\n", dfilename_length);
	printf("delete file name = %s\r\n", dfilename);
	uart_params_t namelen_param = {
		.data = (uint8_t *)(&dfilename_length),
		.length = 2,
		.next = NULL
	};
	uart_params_t name_param = {
		.data = (uint8_t *)(dfilename),
		.length = dfilename_length,
		.next = &namelen_param
	};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_DELETE_FILE, &name_param, false, 2000, 3, &ack_result);
	printf("UART_RX_OPC_RESP_DELETE_FILE = %lu\r\n", mm_read_mediatime_ms());
	free(dfilename);
}

// UART_TX_OPC_CMD_DELETE_ALL_FILES
static void fCMDDELETEALL(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_DELETE_ALL_FILES, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_DELETE_ALL_FILES = %lu\r\n", mm_read_mediatime_ms());
}

// UART_TX_OPC_CMD_GET_SD_INFO
static void fCMDSDINFO(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_GET_SD_INFO, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_GET_SD_INFO = %lu\r\n", mm_read_mediatime_ms());
}

// Todo done
// UART_TX_OPC_CMD_SET_WIFI_MODE
static void fCMDSETWIFIMODE(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	uint8_t mode = 0;
	argc = parse_param(arg, argv);
	if (argc) {
		printf("argc = %d\r\n", argc);
		if (atoi(argv[1]) == 0) {
			mode = 0;
			printf("Set wifi idle mode\r\n");
		} if (atoi(argv[1]) == 3) {
			mode = 3;
			printf("Set wifi AP RTSP mode\r\n");
		} else {
			mode = 1;
			printf("Set wifi AP mode\r\n");
		}
	}

	uart_params_t wifimode_param = {
		.data = (uint8_t *)(&mode),
		.length = 1,
		.next = NULL
	};
	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_SET_WIFI_MODE, &wifimode_param, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_SET_WIFI_MODE = %lu\r\n", mm_read_mediatime_ms());
}
#define MAX_SSID_LEN 33
#define MAX_PASSWORD_LEN 65
void fCMDSETSTAMODE(void *arg)
{
	slave_chip_enable_high();
	//TODO send the parameters to WIFI SOC for connection
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	uint8_t mode  = 0;
	uint8_t ssid_length = MAX_SSID_LEN; //default max value
	char ssid[MAX_SSID_LEN] = {0}; // +1 for null terminator
	uint32_t security_type = 0;
	uint8_t channel = 0;
	uint8_t resv = 0;
	uint8_t password_length = MAX_PASSWORD_LEN; //default max value
	char password[MAX_PASSWORD_LEN] = {0}; // +1 for null terminator
	argc = parse_param(arg, argv);
	if (argc) {
		printf("argc = %d\r\n", argc);
		//mode
		if (atoi(argv[1]) == 0) {
			mode = 0;
			printf("Set wifi STA idle mode\r\n");
		} else if (atoi(argv[1]) == 4){
			mode = 4;
			printf("Set wifi STA RTSP mode\r\n");
		} else {
			mode = 1;
			printf("Set wifi STA mode\r\n");
		}
		// ssid length
		if ((atoi(argv[2]) > 0) && (atoi(argv[2]) < MAX_SSID_LEN)) {
			ssid_length = atoi(argv[2]);
		} else {
			ssid_length = MAX_SSID_LEN;
			printf("Negative parameter set for SSID Length OR parameter is above than MAX_SSID_LEN, set to default max length for SSID\r\n");
		}
		// ssid string
		if (argc > 3 && strlen(argv[3]) <= ssid_length) {
			strncpy(ssid, argv[3], ssid_length);
			ssid[ssid_length] = '\0'; // Ensure null-termination
			printf("SSID: %s\r\n", ssid);
		} else {
			printf("SSID not provided or exceeds specified length\r\n");
		}
		// security type (right now security type do not check which values are valid)
		if (argc > 4) {
			security_type = (uint32_t) strtoul(argv[4], NULL, 0); // supports hex (e.g., 0x00400004)
			printf("Security Type: 0x%08X\r\n", security_type);
		} else {
			security_type = 0; // RTW_SECURITY_OPEN
			printf("No Security Type provided, defaulting to OPEN (0x%08X)\r\n", security_type);
		}
		// channel (right now no validation of channel yet)
		if (argc > 5) {
			channel = atoi(argv[5]);
			printf("Channel: %d\r\n", channel);
		}
		// password length
		if ((argc > 6) && (atoi(argv[6]) > 0) && (atoi(argv[6]) < MAX_PASSWORD_LEN)) {
			password_length = atoi(argv[6]);
		} else {
			password_length = MAX_PASSWORD_LEN;
			printf("Negative parameter set for Password Length OR parameter is above than MAX_PASSWORD_LEN, set to default max length for Password\r\n");
		}
		// Password string
		if (argc > 7 && strlen(argv[7]) <= password_length) {
			strncpy(password, argv[7], password_length);
			password[password_length] = '\0'; // Ensure null-termination
			printf("Password: %s\r\n", password);
		} else {
			printf("Password not provided or exceeds specified length\r\n");
		}
		uart_params_t resv2_param = {
			.data = (uint8_t *)(&resv),
			.length = 4,
			.next = NULL
		};
		uart_params_t passwordval_param = {
			.data = (uint8_t *)(&password),
			.length = MAX_PASSWORD_LEN,
			.next = &resv2_param
		};
		uart_params_t passwordlength_param = {
			.data = (uint8_t *)(&password_length),
			.length = 1,
			.next = &passwordval_param
		};
		uart_params_t channel_param = {
			.data = (uint8_t *)(&channel),
			.length = 1,
			.next = &passwordlength_param
		};
		uart_params_t security_type_param = {
			.data = (uint8_t *)(&security_type),
			.length = 4,
			.next = &channel_param
		};
		uart_params_t resv_param = {
			.data = (uint8_t *)(&resv),
			.length = 1,
			.next = &security_type_param
		};

		uart_params_t ssidval_param = {
			.data = (uint8_t *)(&ssid),
			.length = MAX_SSID_LEN,
			.next = &resv_param
		};

		uart_params_t ssidlength_param = {
			.data = (uint8_t *)(&ssid_length),
			.length = 1,
			.next = &ssidval_param
		};

		uart_params_t mode_param = {
			.data = (uint8_t *)(&mode),
			.length = 1,
			.next = &ssidlength_param
		};
		ai_glass_status_e ack_result;
		uart_send_packet(UART_TX_OPC_CMD_SET_STA_MODE, &mode_param, false, 2000, 3, &ack_result);
		printf("UART_TX_OPC_RESP_SET_STA_MODE = %u\r\n", mm_read_mediatime_ms());
	}
}

//streaming
void print_stream_data(const ai_glass_stream_param_t *params)
{
    printf("stream_params print\r\n");
    printf("type = %u\r\n", params->type);
	printf("resolution = %lu\r\n", params->resolution);
    printf("width = %u\r\n", params->width);
    printf("height = %u\r\n", params->height);
	printf("fps = %u\r\n", params->fps);
    printf("bps = %lu\r\n", params->bps);
    printf("minQp = %u\r\n", params->minQp);
    printf("maxQp = %u\r\n", params->maxQp);
    printf("rotation = %u\r\n", params->rotation);
    printf("rc_mode = %u\r\n", params->rc_mode);
}

FILE *f = NULL;
FILE *f1 = NULL;
static void fCMDLIVESTART(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
    char *argv[MAX_ARGC] = {0};
	ai_glass_stream_param_t stream_params = {0};
	argc = parse_param(arg, argv);
    if (argc) {
        stream_params.type       = atoi(argv[1]);
        stream_params.resolution = atoi(argv[2]);
        stream_params.width      = atoi(argv[3]);
        stream_params.height     = atoi(argv[4]);
        stream_params.fps        = atoi(argv[5]);
        stream_params.bps        = atoi(argv[6]);
        stream_params.minQp      = atoi(argv[7]);
        stream_params.maxQp      = atoi(argv[8]);
        stream_params.rotation   = atoi(argv[9]);
        stream_params.rc_mode    = atoi(argv[10]);
		stream_params.audio_type = atoi(argv[11]);
    }
	uint32_t reserved = 0;
    // Print for debug
    print_stream_data(&stream_params);
	// Create UART parameters linked list
	uart_params_t audio_type_param = {
        .data = (uint8_t *)(&stream_params.audio_type),
        .length = 1,
        .next = NULL
    };
    uart_params_t rc_mode_param = {
        .data = (uint8_t *)(&stream_params.rc_mode),
        .length = 1,
        .next = &audio_type_param
    };

    uart_params_t rotation_param = {
        .data = (uint8_t *)(&stream_params.rotation),
        .length = 1,
        .next = &rc_mode_param
    };

    uart_params_t maxQp_param = {
        .data = (uint8_t *)(&stream_params.maxQp),
        .length = 2,
        .next = &rotation_param
    };

    uart_params_t minQp_param = {
        .data = (uint8_t *)(&stream_params.minQp),
        .length = 2,
        .next = &maxQp_param
    };

    uart_params_t bps_param = {
        .data = (uint8_t *)(&stream_params.bps),
        .length = 4,
        .next = &minQp_param
    };

    uart_params_t fps_param = {
        .data = (uint8_t *)(&stream_params.fps),
        .length = 4,
        .next = &bps_param
    };

    uart_params_t height_param = {
        .data = (uint8_t *)(&stream_params.height),
        .length = 2,
        .next = &fps_param
    };

    uart_params_t width_param = {
        .data = (uint8_t *)(&stream_params.width),
        .length = 2,
        .next = &height_param
    };

    uart_params_t resolution_param = {
        .data = (uint8_t *)(&stream_params.resolution),
        .length = 1,
        .next = &width_param
    };

    uart_params_t type_param = {
        .data = (uint8_t *)(&stream_params.type),
        .length = 1,
        .next = &resolution_param
    };
	ai_glass_status_e ack_result;
    uart_send_packet(UART_RX_OPC_CMD_LIVE_START, &type_param, true, 2000, 3, &ack_result);

}

void fCMDLIVESTOP(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	ai_glass_status_e ack_result;
	uart_send_packet(UART_RX_OPC_CMD_LIVE_STOP, NULL, false, 2000, 3, &ack_result);

}

void fCMDOTAUPGRADE(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	argc = parse_param(arg, argv);
	UpgradeInfo info;
    if (argc) {
    	info.upgradetype    = atoi(argv[1]);
        info.version[0] 	= atoi(argv[2]);
        info.version[1]     = atoi(argv[3]);
        info.version[2]     = atoi(argv[4]);
        info.version[3]     = atoi(argv[5]);
    }
	
	uint8_t reserve_buf[3] = {0};

	uart_params_t version_param = {
		.data = (uint8_t *)(info.version),
		.length = 4,
		.next = NULL
	};

	uart_params_t reserve_param = {
		.data = reserve_buf,
		.length = 3,
		.next = &version_param
	};

	uart_params_t upgradetype_param = {
		.data = (uint8_t *)(&info.upgradetype),
		.length = 1,
		.next = &reserve_param
	};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_RX_OPC_RESP_SET_SYS_UPGRADE, &upgradetype_param, false, 2000, 3, &ack_result);

}

void fCMDOTACANCEL(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	argc = parse_param(arg, argv);
	uint8_t cancel_type;
    if (argc) {
    	cancel_type = atoi(argv[1]);
    }

	uart_params_t canceltype_param = {
		.data = &cancel_type,
		.length = 1,
		.next = NULL
	};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_RX_OPC_CMD_CANCEL_SYS_UPGRADE, &canceltype_param, false, 2000, 3, &ack_result);
}

// UART_TX_OPC_CMD_AUDIO_START
static void fCMDARECSTART(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_AUDIO_START, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_AUDIO_START = %lu\r\n", mm_read_mediatime_ms());
}

// UART_TX_OPC_CMD_AUDIO_STOP
static void fCMDARECSTOP(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};

	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_AUDIO_STOP, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_AUDIO_STOP = %lu\r\n", mm_read_mediatime_ms());
}

static void fCMDRTSPLIVESTART(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
    char *argv[MAX_ARGC] = {0};
	ai_glass_stream_param_t stream_params = {0};
	argc = parse_param(arg, argv);
    if (argc) {
        stream_params.type       = atoi(argv[1]);
        stream_params.resolution = atoi(argv[2]);
        stream_params.width      = atoi(argv[3]);
        stream_params.height     = atoi(argv[4]);
        stream_params.fps        = atoi(argv[5]);
        stream_params.bps        = atoi(argv[6]);
        stream_params.minQp      = atoi(argv[7]);
        stream_params.maxQp      = atoi(argv[8]);
        stream_params.rotation   = atoi(argv[9]);
        stream_params.rc_mode    = atoi(argv[10]);
		stream_params.audio_type = atoi(argv[11]);
    }
	uint8_t reserve_buf[4] = {0};
    // Print for debug
    print_stream_data(&stream_params);
	// Create UART parameters linked list
	uart_params_t audio_type_param = {
        .data = (uint8_t *)(&stream_params.audio_type),
        .length = 1,
        .next = NULL
    };
    uart_params_t rc_mode_param = {
        .data = (uint8_t *)(&stream_params.rc_mode),
        .length = 1,
        .next = &audio_type_param
    };

    uart_params_t rotation_param = {
        .data = (uint8_t *)(&stream_params.rotation),
        .length = 1,
        .next = &rc_mode_param
    };

    uart_params_t maxQp_param = {
        .data = (uint8_t *)(&stream_params.maxQp),
        .length = 2,
        .next = &rotation_param
    };

    uart_params_t minQp_param = {
        .data = (uint8_t *)(&stream_params.minQp),
        .length = 2,
        .next = &maxQp_param
    };

    uart_params_t bps_param = {
        .data = (uint8_t *)(&stream_params.bps),
        .length = 4,
        .next = &minQp_param
    };

    uart_params_t fps_param = {
        .data = (uint8_t *)(&stream_params.fps),
        .length = 4,
        .next = &bps_param
    };

    uart_params_t height_param = {
        .data = (uint8_t *)(&stream_params.height),
        .length = 2,
        .next = &fps_param
    };

    uart_params_t width_param = {
        .data = (uint8_t *)(&stream_params.width),
        .length = 2,
        .next = &height_param
    };

    uart_params_t resolution_param = {
        .data = (uint8_t *)(&stream_params.resolution),
        .length = 1,
        .next = &width_param
    };

    uart_params_t type_param = {
        .data = (uint8_t *)(&stream_params.type),
        .length = 1,
        .next = &resolution_param
    };
	uart_params_t reserve_param = {
		.data = reserve_buf,
		.length = 4,
		.next = &type_param
	};
	ai_glass_status_e ack_result;
    uart_send_packet(UART_RX_OPC_CMD_RTSP_LIVE_START, &reserve_param, true, 2000, 3, &ack_result);

}

void fCMDRTSPLIVESTOP(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	ai_glass_status_e ack_result;
	uart_send_packet(UART_RX_OPC_CMD_RTSP_LIVE_STOP, NULL, false, 2000, 3, &ack_result);

}

void fCMDBTOTAUPGRADE(void *arg)
{
	slave_chip_enable_high();
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	ai_glass_status_e ack_result;
	uart_send_packet(UART_RX_OPC_CMD_START_BT_SOC_FW_UPGRADE, NULL, false, 2000, 3, &ack_result);

}

void fCMDOTAROLLBACK(void *arg)
{
	slave_chip_enable_high();
	(void)arg;
	ai_glass_status_e ack_result;
	uart_send_packet(UART_TX_OPC_CMD_SET_WIFI_FW_ROLLBACK, NULL, false, 2000, 3, &ack_result);
	printf("UART_TX_OPC_CMD_SET_WIFI_FW_ROLLBACK = %lu\r\n", mm_read_mediatime_ms());
}

void fCMDGSENSORCFG(void *arg)
{
	slave_chip_enable_high();
	uint8_t mode = 0;
	int argc = 0;
	char *argv[MAX_ARGC] = {0};
	argc = parse_param(arg, argv);
	if (argc) {
        mode = (uint8_t)atoi(argv[1]);
	}
	uart_params_t mode_param = {
        .data = (uint8_t *)(&mode),
        .length = 1,
        .next = NULL
    };
	ai_glass_status_e ack_result;
	uart_send_packet(UART_RX_OPC_CMD_GET_WIFI_PARAMETER, &mode_param, false, 2000, 3, &ack_result);

}

static log_item_t at_single_cmd_items[ ] = {
	{"AT+QINFO",            fCMDGETQINFO,       {NULL, NULL}}, // auto
	{"AT+POWERDOWN",        fCMDPOWERDOWN,      {NULL, NULL}}, // auto
	{"AT+POWERSTAT",        fCMDGETPOWER,       {NULL, NULL}},
	{"AT+WLSOCINFO",        fCMDUPWIFIINFO,     {NULL, NULL}},
	{"AT+SETGPS",           fCMDSETGPS,         {NULL, NULL}},
	{"AT+SNAP",             fCMDSNAPSHOT,       {NULL, NULL}}, // snapshot: 12M: AT+SNAP=0, ai_snap: AT+SNAP=1
	{"AT+GETPICINFO",       fCMDGETFNAME,       {NULL, NULL}},
	{"AT+GETPICDATA",       fCMDGETPICDATASL,   {NULL, NULL}},
	{"AT+STOPPICDATA",      fCMDSTOPPIC,        {NULL, NULL}},
	{"AT+RECSTART",         fCMDRECSTART,       {NULL, NULL}},
	{"AT+RECSTOP",          fCMDRECSTOP,        {NULL, NULL}},
	{"AT+FILENUM",          fCMDFILENUM,        {NULL, NULL}},
	{"AT+DELETEFILE",       fCMDDELETEFILE,     {NULL, NULL}},
	{"AT+DELETEALL",        fCMDDELETEALL,      {NULL, NULL}},
	{"AT+DISKINFO",         fCMDSDINFO,         {NULL, NULL}},
	{"AT+SETAPMODE",        fCMDSETWIFIMODE,    {NULL, NULL}},  // set AP: On: AT+SETAPMODE=1, Off: AT+SETAPMODE=0
	{"AT+SETSTAMODE",       fCMDSETSTAMODE,     {NULL, NULL}},  //This will be the official command for BT simulator
	{"AT+BTLIVESTART",      fCMDLIVESTART,      {NULL, NULL}},
	{"AT+BTLIVESTOP",       fCMDLIVESTOP,       {NULL, NULL}},
	{"AT+OTAUPGRADE",       fCMDOTAUPGRADE,     {NULL, NULL}},
	{"AT+OTACANCEL",        fCMDOTACANCEL,      {NULL, NULL}},
	{"AT+OTAROLLBACK",      fCMDOTAROLLBACK,    {NULL, NULL}},
	{"AT+BTOTAUPGRADE",     fCMDBTOTAUPGRADE,   {NULL, NULL}},
	{"AT+ARECSTART",        fCMDARECSTART,      {NULL, NULL}},
	{"AT+ARECSTOP",         fCMDARECSTOP,       {NULL, NULL}},
	{"AT+RTSPLIVESTART",    fCMDRTSPLIVESTART,  {NULL, NULL}},
	{"AT+RTSPLIVESTOP",     fCMDRTSPLIVESTOP,   {NULL, NULL}},
	{"AT+GSENSORCFG",       fCMDGSENSORCFG,     {NULL, NULL}},
};

void aiglass_single_cmd_init(void)
{
	log_service_add_table(at_single_cmd_items, sizeof(at_single_cmd_items) / sizeof(at_single_cmd_items[0]));
}

log_module_init(uart_service_log_init);