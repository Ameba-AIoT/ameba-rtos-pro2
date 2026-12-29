#ifndef __ATCMD_SINGLE_CMD_H__
#define __ATCMD_SINGLE_CMD_H__

/******************************************************************************
 *
 * Copyright(c) 2007 - 2015 Realtek Corporation. All rights reserved.
 *
 *
 ******************************************************************************/
void aiglass_single_cmd_init(void);
extern FILE *f;
extern FILE *f1;
void fCMDGETQINFO(void *arg);
void fCMDPOWERDOWN(void *arg);
void fCMDGETFNAME(void *arg);
void fCMDGETPICDATASL(void *arg);
void fCMDSTOPPIC(void *arg);
extern volatile int snap_mode;
#endif //#ifndef __ATCMD_SINGLE_CMD_H__
