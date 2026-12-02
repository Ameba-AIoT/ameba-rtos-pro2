#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "atcmd_mqtt.h"
#include "MQTTClient.h"
#include "lwipconf.h"
#include "diag.h"
#include "log_service.h"
#include "stream_buffer.h"
#include "stdio_port_func.h"

#define ATCMD_MQTT_STREAM_SIZE		4096
#define ATCMD_MQTT_RECV_TIMEOUT_MS	50

static StreamBufferHandle_t response_stream = NULL;
static int atcmd_mqtt_enabled = 0;

extern char log_buf[LOG_SERVICE_BUFLEN];
extern xSemaphoreHandle log_rx_interrupt_sema;
extern void remote_stdio_init(void *read_cb, void *write_cb);
extern void remote_stdio_get(void **read_cb, void **write_cb);

// MQTT Output redirection
extern int check_in_critical(void);
static unsigned atcmd_mqtt_write_buffer(unsigned fd, const void *buf, unsigned len)
{
	if (buf && len > 0 && response_stream) {
		// Using Stream Buffer to cache response data
		if (check_in_critical()) {
			BaseType_t xHigherPriorityTaskWoken = pdFALSE;
			size_t bytes_sent = xStreamBufferSendFromISR(response_stream, buf, len, &xHigherPriorityTaskWoken);
			portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
			return bytes_sent;
		} else {
			size_t bytes_sent = xStreamBufferSend(response_stream, buf, len, pdMS_TO_TICKS(100));
			return bytes_sent;
		}
	}
	return len;
}

static unsigned atcmd_mqtt_read_buffer(unsigned fd, void *buf, unsigned len)
{
	return 0;
}

int atcmd_mqtt_process(const char *at_command, char *response, int max_resp_len)
{
	if (!atcmd_mqtt_enabled || !at_command || at_command[0] == '\0') {
		return -1;
	}

	// Reject instead of truncating, a truncated command may still be valid but wrong
	int cmd_len = strlen(at_command);
	if (cmd_len >= LOG_SERVICE_BUFLEN) {
		mqtt_printf(MQTT_WARNING, "AT command too long (%d >= %d), rejected\n", cmd_len, LOG_SERVICE_BUFLEN);
		return -1;
	}

	mqtt_printf(MQTT_INFO, "Executing AT command: %s\n", at_command);

	// Clear the response stream
	if (response_stream) {
		xStreamBufferReset(response_stream);
	}

	// Save any existing redirection (telnetd/tinyssh share this hook) and
	// redirect console output to the response stream while the command runs
	void *prev_read_cb = NULL, *prev_write_cb = NULL;
	remote_stdio_get(&prev_read_cb, &prev_write_cb);
	remote_stdio_init(atcmd_mqtt_read_buffer, atcmd_mqtt_write_buffer);

	memset(log_buf, '\0', LOG_SERVICE_BUFLEN);
	memcpy(log_buf, at_command, cmd_len);

	// Trigger AT command processing
	if (log_rx_interrupt_sema != NULL) {
		rtw_up_sema((_sema *)&log_rx_interrupt_sema);
	}

	vTaskDelay(pdMS_TO_TICKS(100));

	// Stop when no output arrives for max_idle_count receive timeouts,
	// or when the total wait reaches max_iterations receive timeouts
	int max_iterations = 100;	// 5 seconds
	int max_idle_count = 5;		// 250 ms without output
	int start_idle_count = 40;	// 2 s grace before the first output arrives

	// Ping prints one reply per second
	if (strncmp(at_command, "ATWI=", 5) == 0) {
		max_iterations = 240;	// 12 seconds for ping
		max_idle_count = 40;
	}

	int total_received = 0;
	if (response_stream && response && max_resp_len > 1) {
		int remaining_space = max_resp_len - 1;
		int idle_count = 0;

		for (int i = 0; i < max_iterations && remaining_space > 0; i++) {
			size_t bytes_received = xStreamBufferReceive(response_stream, response + total_received, remaining_space,
									pdMS_TO_TICKS(ATCMD_MQTT_RECV_TIMEOUT_MS));
			if (bytes_received == 0) {
				// Be patient before the first byte, then use the shorter idle limit
				int idle_limit = (total_received == 0) ? start_idle_count : max_idle_count;
				if (++idle_count >= idle_limit) {
					break;
				}
			} else {
				idle_count = 0;
				total_received += bytes_received;
				remaining_space -= bytes_received;
			}
		}
		response[total_received] = '\0';
	} else if (!response_stream && response && max_resp_len > 0) {
		// Handling Stream Buffer Unavailability
		mqtt_printf(MQTT_WARNING, "Stream buffer not available, cannot capture response\n");
		response[0] = '\0';
	}

	// Restore the previous console output redirection, unless someone else
	// has taken over the hook in the meantime
	void *cur_read_cb = NULL, *cur_write_cb = NULL;
	remote_stdio_get(&cur_read_cb, &cur_write_cb);
	if (cur_write_cb == (void *)atcmd_mqtt_write_buffer) {
		remote_stdio_init(prev_read_cb, prev_write_cb);
	}

	mqtt_printf(MQTT_INFO, "AT command response length: %d\n", total_received);
	return total_received;
}

int atcmd_mqtt_init(void)
{
	if (!atcmd_mqtt_enabled) {
		response_stream = xStreamBufferCreate(ATCMD_MQTT_STREAM_SIZE, 1);
		if (response_stream == NULL) {
			mqtt_printf(MQTT_ERROR, "Failed to create stream buffer\n");
			return -1;  // Initialization failed, the enabled flag is not set
		}
		atcmd_mqtt_enabled = 1;
		mqtt_printf(MQTT_INFO, "AT command over MQTT service initialized\n");
	}
	return 0;
}

void atcmd_mqtt_deinit(void)
{
	atcmd_mqtt_enabled = 0;
	if (response_stream) {
		vStreamBufferDelete(response_stream);
		response_stream = NULL;
	}
}
