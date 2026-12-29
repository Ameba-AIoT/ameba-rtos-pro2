#ifndef __AI_GLASS_INITIALIZE_H__
#define __AI_GLASS_INITIALIZE_H__

/******************************************************************************
 *
 * Copyright(c) 2007 - 2015 Realtek Corporation. All rights reserved.
 *
 *
 ******************************************************************************/

void ai_glass_init(void);
void set_expected_tcp_seq_num(uint32_t seq_num);
void ai_glass_simulate_init(void);
void slave_chip_enable_high(void);
void slave_chip_enable_low(void);

extern volatile uint32_t isp_exposure_time;
extern volatile uint16_t isp_exposure_gain;
extern volatile uint16_t isp_red_gain;
extern volatile uint16_t isp_blue_gain;

#endif //#ifndef __AI_GLASS_INITIALIZE_H__
