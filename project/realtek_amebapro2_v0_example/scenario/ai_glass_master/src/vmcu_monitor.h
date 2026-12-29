#ifndef __VMCU_MONITOR_H__
#define __VMCU_MONITOR_H__

/******************************************************************************
 *
 * Copyright(c) 2007 - 2015 Realtek Corporation. All rights reserved.
 *
 *
 ******************************************************************************/
typedef enum {
	VPWR_STATE_NOT_READY = -1,
	VPWR_STATE_WAKING_UP,           // Waking up the mcu
	VPWR_STATE_IDLE,                // mcu waked but idle
	VPWR_STATE_OPERATIONAL,         // Work mode
	VPWR_STATE_POWERED_DOWN,        // set vmcu to power down
} power_state_e;

#define IS_VALID_PWR_STATUS(value) \
    ((value) == VPWR_STATE_WAKING_UP || \
     (value) == VPWR_STATE_IDLE || \
     (value) == VPWR_STATE_OPERATIONAL || \
     (value) == VPWR_STATE_POWERED_DOWN)

#define SET_STATUE_OK       0
#define SET_STATUS_SAME     -1
#define SET_STATUS_FAILED   -2

void vmcu_initial_pwr_status(power_state_e pwr_statue);
void vmcu_deinitial_pwr_status(void);
power_state_e vmcu_get_power_status(void);

int vmcu_set_power_on(void);
int vmcu_on_booted_complete(void);
int vmcu_set_power_down(void);
int vmcu_on_task_complete(void);
int vmcu_set_do_task(void);

uint16_t vmcu_get_window_size(void);
void vmcu_set_window_size(uint16_t windows_size);

uint16_t vmcu_get_file_offset(void);
void vmcu_set_file_offset(uint16_t file_offset);

uint32_t vmcu_get_ai_img_size(void);
void vmcu_set_ai_img_size(uint32_t ai_img_size);

uint32_t get_expected_tcp_seq_num(void);
void set_expected_tcp_seq_num(uint32_t seq_num);

void start_idle_timeout_timer(uint32_t timeout_time);

#endif //#ifndef __VMCU_MONITOR_H__
