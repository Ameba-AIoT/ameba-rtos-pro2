#ifndef _ATCMD_MQTT_H_
#define _ATCMD_MQTT_H_

// Initialize, return 0 on success and -1 on failure
int atcmd_mqtt_init(void);

// Execute an AT command and capture its console output into response
int atcmd_mqtt_process(const char *at_command, char *response, int max_resp_len);

void atcmd_mqtt_deinit(void);

#endif
