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
#include <platform_opts.h>
#include "FreeRTOS.h"
#include "vmcu_monitor.h"
#include "mmf2_mediatime_8735b.h"
#include "uart_service.h"

#define DEFAULT_WINDOW_SIZE 8

// This structure is for keeping the status for other mcu
// user could add other memeber to keep the more information
typedef struct vmcu_state_s {
	power_state_e pwr_statue;
	uint16_t windows_size;  // Need update not the best way
	uint16_t file_offset;   // Need update not the best way
	uint32_t ai_img_size;   // Need update not the best way
	uint32_t expected_current_seq_num;  // Need update not the best way
	uint32_t idle_start_time;  // Need update not the best way
	uint32_t timeout_length;  // Need update not the best way
	TimerHandle_t power_down_timer;
} vmcu_state_t;

// Todo: Maybe we could have a function for users to keep their own status
static vmcu_state_t vmcu_state = {
	.pwr_statue = VPWR_STATE_NOT_READY,
	.windows_size = DEFAULT_WINDOW_SIZE,
	.file_offset = 0,
	.ai_img_size = 0,
	.expected_current_seq_num = 0,
};

void vmcu_initial_pwr_status(power_state_e pwr_statue)
{
	if (!IS_VALID_PWR_STATUS(pwr_statue)) {
		printf("Could not set as STATE_UNKNOWN\r\n");
		return;
	}
	if (vmcu_state.pwr_statue == VPWR_STATE_NOT_READY) {
		vmcu_state.pwr_statue = pwr_statue;
	} else {
		printf("The video mcu has been initialed\r\n");
	}
}

void vmcu_deinitial_pwr_status(void)
{
	vmcu_state.pwr_statue = VPWR_STATE_NOT_READY;
}

static int vmcu_update_pwr_status(power_state_e pwr_statue)
{
	if (pwr_statue == vmcu_state.pwr_statue) {
		printf("set the same state, current %d, set %d\r\n", vmcu_state.pwr_statue, pwr_statue);
		return SET_STATUS_SAME;
	}
	printf("Set status current %d, set %d\r\n", vmcu_state.pwr_statue, pwr_statue);
	switch (pwr_statue) {
	case VPWR_STATE_WAKING_UP:
		if (vmcu_state.pwr_statue == VPWR_STATE_POWERED_DOWN) {
			vmcu_state.pwr_statue = VPWR_STATE_WAKING_UP;
			return SET_STATUE_OK;
		} else {
			printf("The mcu is waked\r\n");
			return SET_STATUE_OK;
		}
		break;
	case VPWR_STATE_IDLE:
		if (vmcu_state.pwr_statue == VPWR_STATE_POWERED_DOWN || vmcu_state.pwr_statue == VPWR_STATE_WAKING_UP || vmcu_state.pwr_statue == VPWR_STATE_OPERATIONAL) {
			vmcu_state.pwr_statue = VPWR_STATE_IDLE;
			vmcu_state.idle_start_time = mm_read_mediatime_ms();
			return SET_STATUE_OK;
		} else {
			printf("Set idle mode failed\r\n");
			return SET_STATUS_FAILED;
		}
		break;
	case VPWR_STATE_OPERATIONAL:
		if (vmcu_state.pwr_statue == VPWR_STATE_IDLE) {
			vmcu_state.pwr_statue = VPWR_STATE_OPERATIONAL;
			return SET_STATUE_OK;
		} else {
			printf("Set opertionaled failed\r\n");
			return SET_STATUS_FAILED;
		}
		break;
	case VPWR_STATE_POWERED_DOWN:
		if (vmcu_state.pwr_statue == VPWR_STATE_IDLE) {
			vmcu_state.pwr_statue = VPWR_STATE_POWERED_DOWN;
			return SET_STATUE_OK;
		} else {
			printf("Set power down failed\r\n");
			return SET_STATUS_FAILED;
		}
		break;
	default:
		return SET_STATUS_FAILED;
		break;
	}
	return SET_STATUS_FAILED;
}

power_state_e vmcu_get_power_status(void)
{
	return vmcu_state.pwr_statue;
}

int vmcu_set_power_on(void)
{
	return vmcu_update_pwr_status(VPWR_STATE_WAKING_UP);
}

int vmcu_on_booted_complete(void)
{
	if (vmcu_state.pwr_statue == VPWR_STATE_OPERATIONAL || vmcu_state.pwr_statue == VPWR_STATE_IDLE) {
		return SET_STATUE_OK;
	} else {
		return vmcu_update_pwr_status(VPWR_STATE_IDLE);
	}
}

int vmcu_set_power_down(void)
{
	return vmcu_update_pwr_status(VPWR_STATE_POWERED_DOWN);
}

int vmcu_on_task_complete(void)
{
	return vmcu_update_pwr_status(VPWR_STATE_IDLE);
}

int vmcu_set_do_task(void)
{
	return vmcu_update_pwr_status(VPWR_STATE_OPERATIONAL);
}

uint16_t vmcu_get_window_size(void)
{
	return vmcu_state.windows_size;
}

void vmcu_set_window_size(uint16_t windows_size)
{
	vmcu_state.windows_size = windows_size;
}

uint16_t vmcu_get_file_offset(void)
{
	return vmcu_state.file_offset;
}

void vmcu_set_file_offset(uint16_t file_offset)
{
	vmcu_state.file_offset = file_offset;
}

uint32_t vmcu_get_ai_img_size(void)
{
	return vmcu_state.ai_img_size;
}

void vmcu_set_ai_img_size(uint32_t ai_img_size)
{
	vmcu_state.ai_img_size = ai_img_size;
}

uint32_t get_expected_tcp_seq_num(void)
{
	return vmcu_state.expected_current_seq_num;
}

void set_expected_tcp_seq_num(uint32_t seq_num)
{
	vmcu_state.expected_current_seq_num = seq_num;
}

static void poweridle_detect_callback(struct tmrTimerControl *parm)
{
	if (vmcu_state.pwr_statue == VPWR_STATE_IDLE) {
		if (vmcu_state.timeout_length < (mm_read_mediatime_ms() - vmcu_state.idle_start_time)) {
			printf("Idle Time OUT, send down down command\r\n");
			ai_glass_status_e ack_result;
			uart_send_packet(UART_TX_OPC_CMD_POWER_DOWN, NULL, false, 2000, 3, &ack_result);
			vmcu_set_power_down();
		}
	}
	//printf("vmcu_state.pwr_statue = %d, timeout %d, time = %d\r\n", vmcu_state.pwr_statue, vmcu_state.timeout_length, mm_read_mediatime_ms() - vmcu_state.idle_start_time);
	if (xTimerStart(vmcu_state.power_down_timer, 0) != pdPASS) {
		printf("Send vmcu_state.power_down_timer failed\r\n");
	}
}

void start_idle_timeout_timer(uint32_t timeout_time)
{
	if (timeout_time < 100) {
		printf("Power down wait time %d ms too short, set to 100 ms\r\n", timeout_time);
		vmcu_state.timeout_length = 100;
	} else {
		printf("Power down wait time %d ms\r\n", timeout_time);
		vmcu_state.timeout_length = timeout_time;
	}
	vmcu_state.power_down_timer = xTimerCreate("poweridle_detect_callback", 100 / portTICK_PERIOD_MS, pdFALSE, NULL, poweridle_detect_callback);
	if (xTimerStart(vmcu_state.power_down_timer, 0) != pdPASS) {
		printf("Send vmcu_state.power_down_timer failed\r\n");
	}
}