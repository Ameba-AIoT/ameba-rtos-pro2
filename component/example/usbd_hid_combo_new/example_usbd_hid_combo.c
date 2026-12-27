/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Combo HID demo for AmebaPro2 (RTL8735B / BW21-CBV-Kit).
 *
 * One HID interface enumerates as a keyboard and a mouse at the same time:
 *   Report ID 1: 8-byte boot keyboard report + 1-byte LED output
 *   Report ID 2: 4-byte relative mouse report
 *
 * Console commands:
 *   KEY=<mod>,<k1>[,<k2>...<k6>]   press keys, then release
 *   TYPE=<text>                    type ASCII letters/digits/basic symbols
 *   MOUSE=<l>,<r>,<m>,<x>,<y>,<w>  send one mouse report
 *   LED                            print the last keyboard LED report
 *
 * The USB core is the ported component/usb/usb_stack/v1.0.0 stack; this
 * example only uses FreeRTOS primitives available in the Pro2 SDK.
 */

/* Includes ------------------------------------------------------------------ */

#include "usbd_hid_combo.h"
#include "FreeRTOS.h"
#include "task.h"
#include "log_service.h"
#include <stdlib.h>
#include <string.h>

/* Private defines ----------------------------------------------------------- */

#define CONFIG_USBD_HID_COMBO_HOTPLUG           1

#define HID_TX_BUF_LEN                          USBD_HID_COMBO_INTR_IN_BUF_SIZE

#define HID_INIT_THREAD_STACK_SIZE              1024U
#define HID_INIT_THREAD_PRIORITY                (tskIDLE_PRIORITY + 5)
#define HID_HOTPLUG_THREAD_STACK_SIZE           1024U
#define HID_HOTPLUG_THREAD_PRIORITY             (tskIDLE_PRIORITY + 6)

#define HID_KEY_REPORT_LEN                      8U
#define HID_MOUSE_REPORT_LEN                    4U
#define HID_TYPE_MAX_LEN                        64U

/* Private function prototypes ----------------------------------------------- */

static void hid_cb_init(void);
static void hid_cb_deinit(void);
static void hid_cb_setup(void);
static void hid_cb_transmitted(u8 status);
static void hid_cb_received(u8 report_id, u8 *buf, u32 len);
static void hid_cb_status_changed(u8 old_status, u8 status);

static int hid_send_keyboard(const u8 *report8);
static int hid_send_mouse(const u8 *report4);
static void hid_send_key(u8 modifier, u8 key);
static u8 hid_ascii_to_key(char c, u8 *modifier);

/* Private variables --------------------------------------------------------- */

static const char *const TAG = "HIDC";

static const usbd_config_t hid_cfg = {
	.speed = USB_SPEED_HIGH,
	/* 4U matches component/example/usbd_cdc_acm_new's validated value. */
	.isr_priority = 4U,
	/* DFIFO total 2232 DWORD, resv 8 DWORD for DMA addr and EP0 fixed 256 DWORD. */
	.rx_fifo_depth = 1680U,
	.ptx_fifo_depth = {256U, 16U, 16U},
};

static const usbd_hid_combo_usr_cb_t hid_usr_cb = {
	.init = hid_cb_init,
	.deinit = hid_cb_deinit,
	.setup = hid_cb_setup,
	.transmitted = hid_cb_transmitted,
	.received = hid_cb_received,
	.status_changed = hid_cb_status_changed,
};

static u8 hid_led_state;
static volatile u8 hid_restarting;

#if CONFIG_USBD_HID_COMBO_HOTPLUG
static u8 hid_attach_status;
static SemaphoreHandle_t hid_attach_status_changed_sema;
#endif

/* Private functions --------------------------------------------------------- */

static void hid_cb_init(void)
{
	RTK_LOGS(TAG, RTK_LOG_INFO, "INIT\n");
}

static void hid_cb_deinit(void)
{
	RTK_LOGS(TAG, RTK_LOG_INFO, "DEINIT\n");
}

/**
  * @note   Called in ISR context - no malloc/blocking calls.
  */
static void hid_cb_setup(void)
{
}

/**
  * @note   Called in ISR context - no malloc/blocking calls.
  */
static void hid_cb_transmitted(u8 status)
{
	UNUSED(status);
}

/**
  * @brief  Host -> device output report (keyboard LEDs).
  * @note   Called in ISR context. Report layout: [0x01, led_bitmap].
  */
static void hid_cb_received(u8 report_id, u8 *buf, u32 len)
{
	if ((report_id == USBD_HID_COMBO_REPORT_ID_KEYBOARD) &&
		(buf != NULL) && (len >= 2U)) {
		hid_led_state = buf[1];
	}
}

/**
  * @note   Called in ISR context - no malloc/blocking calls.
  */
static void hid_cb_status_changed(u8 old_status, u8 status)
{
	UNUSED(old_status);
#if CONFIG_USBD_HID_COMBO_HOTPLUG
	BaseType_t woken = pdFALSE;

	hid_attach_status = status;
	xSemaphoreGiveFromISR(hid_attach_status_changed_sema, &woken);
	portYIELD_FROM_ISR(woken);
#else
	UNUSED(status);
#endif
}

/**
  * @brief  Send one keyboard report, retrying briefly while the endpoint is busy.
  */
static int hid_send_keyboard(const u8 *report8)
{
	int ret = HAL_BUSY;
	u32 retry;

	for (retry = 0U; retry < 20U; retry++) {
		ret = usbd_hid_combo_send_keyboard(report8);
		if (ret == HAL_OK) {
			break;
		}
		vTaskDelay(pdMS_TO_TICKS(5));
	}

	return ret;
}

/**
  * @brief  Send one mouse report, retrying briefly while the endpoint is busy.
  */
static int hid_send_mouse(const u8 *report4)
{
	int ret = HAL_BUSY;
	u32 retry;

	for (retry = 0U; retry < 20U; retry++) {
		ret = usbd_hid_combo_send_mouse(report4);
		if (ret == HAL_OK) {
			break;
		}
		vTaskDelay(pdMS_TO_TICKS(5));
	}

	return ret;
}

/**
  * @brief  Press a key (with optional modifier), then release it.
  */
static void hid_send_key(u8 modifier, u8 key)
{
	u8 report[HID_KEY_REPORT_LEN] = {0};
	int ret;

	report[0] = modifier;
	report[2] = key;

	ret = hid_send_keyboard(report);
	if (ret != HAL_OK) {
		RTK_LOGS(TAG, RTK_LOG_WARN, "key 0x%02x press ret=%d\n", key, ret);
	}

	vTaskDelay(pdMS_TO_TICKS(20));

	memset(report, 0, sizeof(report));
	ret = hid_send_keyboard(report);
	if (ret != HAL_OK) {
		RTK_LOGS(TAG, RTK_LOG_WARN, "key release ret=%d\n", ret);
	}

	vTaskDelay(pdMS_TO_TICKS(20));
}

/**
  * @brief  Minimal US-layout ASCII -> HID keycode mapping.
  * @return HID keycode, or 0 when the character is not mapped.
  */
static u8 hid_ascii_to_key(char c, u8 *modifier)
{
	*modifier = 0U;

	if ((c >= 'a') && (c <= 'z')) {
		return (u8)(0x04 + (c - 'a'));
	}
	if ((c >= 'A') && (c <= 'Z')) {
		*modifier = 0x02U; /* Left Shift */
		return (u8)(0x04 + (c - 'A'));
	}
	if ((c >= '1') && (c <= '9')) {
		return (u8)(0x1E + (c - '1'));
	}
	if (c == '0') {
		return 0x27U;
	}

	switch (c) {
	case ' ':
		return 0x2CU;
	case '\n':
	case '\r':
		return 0x28U;
	case '\t':
		return 0x2BU;
	case '-':
		return 0x2DU;
	case '=':
		return 0x2EU;
	case '[':
		return 0x2FU;
	case ']':
		return 0x30U;
	case '\\':
		return 0x31U;
	case ';':
		return 0x33U;
	case '\'':
		return 0x34U;
	case '`':
		return 0x35U;
	case ',':
		return 0x36U;
	case '.':
		return 0x37U;
	case '/':
		return 0x38U;
	/* Shifted symbols (US layout). */
	case '_':
		*modifier = 0x02U;
		return 0x2DU;
	case '!':
		*modifier = 0x02U;
		return 0x1EU;
	case '@':
		*modifier = 0x02U;
		return 0x1FU;
	case '#':
		*modifier = 0x02U;
		return 0x20U;
	case '$':
		*modifier = 0x02U;
		return 0x21U;
	case '%':
		*modifier = 0x02U;
		return 0x22U;
	case '^':
		*modifier = 0x02U;
		return 0x23U;
	case '&':
		*modifier = 0x02U;
		return 0x24U;
	case '*':
		*modifier = 0x02U;
		return 0x25U;
	case '(':
		*modifier = 0x02U;
		return 0x26U;
	case ')':
		*modifier = 0x02U;
		return 0x27U;
	case '+':
		*modifier = 0x02U;
		return 0x2EU;
	case '{':
		*modifier = 0x02U;
		return 0x2FU;
	case '}':
		*modifier = 0x02U;
		return 0x30U;
	case '|':
		*modifier = 0x02U;
		return 0x31U;
	case ':':
		*modifier = 0x02U;
		return 0x33U;
	case '"':
		*modifier = 0x02U;
		return 0x34U;
	case '~':
		*modifier = 0x02U;
		return 0x35U;
	case '<':
		*modifier = 0x02U;
		return 0x36U;
	case '>':
		*modifier = 0x02U;
		return 0x37U;
	case '?':
		*modifier = 0x02U;
		return 0x38U;
	default:
		return 0U;
	}
}

/**
  * @brief  KEY=<mod>,<k1>[,<k2>...<k6>]
  */
static void KEY(void *arg)
{
	int argc;
	char *argv[MAX_ARGC] = {0};
	u8 report[HID_KEY_REPORT_LEN] = {0};
	int i;
	int ret;

	argc = parse_param((char *)arg, argv);
	if (argc < 3) {
		RTK_LOGS(TAG, RTK_LOG_ERROR,
				 "Usage: KEY=<modifier>,<key1>[,<key2>...<key6>]\n");
		return;
	}

	report[0] = (u8)strtoul(argv[1], NULL, 0);
	for (i = 2; (i < argc) && (i < 8); i++) {
		report[i] = (u8)strtoul(argv[i], NULL, 0);
	}

	ret = hid_send_keyboard(report);
	RTK_LOGS(TAG, RTK_LOG_INFO, "KEY: mod=0x%02x key=0x%02x ret=%d\n",
			 report[0], report[2], ret);

	vTaskDelay(pdMS_TO_TICKS(30));

	memset(report, 0, sizeof(report));
	ret = hid_send_keyboard(report);
	if (ret != HAL_OK) {
		RTK_LOGS(TAG, RTK_LOG_WARN, "KEY release ret=%d\n", ret);
	}
}

/**
  * @brief  TYPE=<text>
  */
static void TYPE(void *arg)
{
	int argc;
	char *argv[MAX_ARGC] = {0};
	const char *text;
	u32 len;
	u32 i;

	argc = parse_param((char *)arg, argv);
	if (argc < 2) {
		RTK_LOGS(TAG, RTK_LOG_ERROR, "Usage: TYPE=<text>\n");
		return;
	}

	text = argv[1];
	len = strlen(text);
	if (len > HID_TYPE_MAX_LEN) {
		len = HID_TYPE_MAX_LEN;
	}

	RTK_LOGS(TAG, RTK_LOG_INFO, "TYPE: %u chars\n", (unsigned int)len);

	for (i = 0U; i < len; i++) {
		u8 modifier = 0U;
		u8 key = hid_ascii_to_key(text[i], &modifier);

		if (key != 0U) {
			hid_send_key(modifier, key);
		}
	}

	RTK_LOGS(TAG, RTK_LOG_INFO, "TYPE done\n");
}

/**
  * @brief  MOUSE=<left>,<right>,<middle>,<x>,<y>,<wheel>
  *         left/right/middle: 0=release, non-zero=press.
  *         x/y/wheel: signed, -127..127.
  */
static void MOUSE(void *arg)
{
	int argc;
	char *argv[MAX_ARGC] = {0};
	u8 report[HID_MOUSE_REPORT_LEN] = {0};
	int ret;

	argc = parse_param((char *)arg, argv);
	if (argc < 2) {
		RTK_LOGS(TAG, RTK_LOG_ERROR,
				 "Usage: MOUSE=<left>[,<right>,<middle>,<x>,<y>,<wheel>]\n");
		return;
	}

	if (strtoul(argv[1], NULL, 10) != 0U) {
		report[0] |= USBD_HID_COMBO_MOUSE_BUTTON_LEFT;
	}
	if ((argc > 2) && (strtoul(argv[2], NULL, 10) != 0U)) {
		report[0] |= USBD_HID_COMBO_MOUSE_BUTTON_RIGHT;
	}
	if ((argc > 3) && (strtoul(argv[3], NULL, 10) != 0U)) {
		report[0] |= USBD_HID_COMBO_MOUSE_BUTTON_MIDDLE;
	}
	if (argc > 4) {
		report[1] = (u8)strtol(argv[4], NULL, 10);
	}
	if (argc > 5) {
		report[2] = (u8)strtol(argv[5], NULL, 10);
	}
	if (argc > 6) {
		report[3] = (u8)strtol(argv[6], NULL, 10);
	}

	ret = hid_send_mouse(report);
	RTK_LOGS(TAG, RTK_LOG_INFO, "MOUSE: buttons=%02x x=%d y=%d wheel=%d, ret=%d\n",
			 report[0], (s8)report[1], (s8)report[2], (s8)report[3], ret);
}

/**
  * @brief  LED: print the last keyboard LED report.
  */
static void LED(void *arg)
{
	UNUSED(arg);
	RTK_LOGS(TAG, RTK_LOG_INFO, "LED: 0x%02x\n", hid_led_state);
}

/**
  * @brief  Restart the USB device after changing the identity.
  */
static int hid_restart(void)
{
	int ret;

	hid_restarting = 1;
	usbd_hid_combo_deinit();
	usbd_deinit();
	vTaskDelay(pdMS_TO_TICKS(100));

	ret = usbd_init(&hid_cfg);
	if (ret == HAL_OK) {
		ret = usbd_hid_combo_init(HID_TX_BUF_LEN, &hid_usr_cb);
	}
	if (ret != HAL_OK) {
		usbd_deinit();
	}
#if CONFIG_USBD_HID_COMBO_HOTPLUG
	while (xSemaphoreTake(hid_attach_status_changed_sema, 0) == pdTRUE) {
	}
#endif
	hid_restarting = 0;

	return ret;
}

/**
  * @brief  IDENT: print or change the identity presented to the host.
  * @note   IDENT=<vid>,<pid> changes VID/PID at runtime and restarts USB.
  *         Strings and the report descriptor are build-time settings in
  *         usbd_hid_combo_config.h.
  */
static void IDENT(void *arg)
{
	int argc;
	char *argv[MAX_ARGC] = {0};
	usbd_hid_combo_identity_t id;

	argc = parse_param((char *)arg, argv);
	usbd_hid_combo_get_identity(&id);

	if (argc < 3) {
		RTK_LOGS(TAG, RTK_LOG_INFO,
				 "IDENT: %04x:%04x mfg=\"%s\" product_hs=\"%s\" product_fs=\"%s\" sn=\"%s\"\n",
				 id.vid, id.pid,
				 id.manufacturer ? id.manufacturer : "",
				 id.product_hs ? id.product_hs : "",
				 id.product_fs ? id.product_fs : "",
				 id.serial ? id.serial : "");
		RTK_LOGS(TAG, RTK_LOG_INFO, "Usage: IDENT=<vid>,<pid> (restarts USB)\n");
		return;
	}

	id.vid = (u16)strtoul(argv[1], NULL, 0);
	id.pid = (u16)strtoul(argv[2], NULL, 0);
	usbd_hid_combo_set_identity(&id);
	RTK_LOGS(TAG, RTK_LOG_INFO, "IDENT: restart USB as %04x:%04x\n", id.vid, id.pid);
	if (hid_restart() != HAL_OK) {
		RTK_LOGS(TAG, RTK_LOG_ERROR, "IDENT: USB restart fail\n");
	}
}

static log_item_t hid_cmd_items[] = {
	{"KEY", KEY,},
	{"TYPE", TYPE,},
	{"MOUSE", MOUSE,},
	{"LED", LED,},
	{"IDENT", IDENT,},
};

#if CONFIG_USBD_HID_COMBO_HOTPLUG
static void hid_hotplug_thread(void *param)
{
	int ret;

	UNUSED(param);

	for (;;) {
		if (hid_restarting) {
			vTaskDelay(pdMS_TO_TICKS(20));
			continue;
		}
		if (xSemaphoreTake(hid_attach_status_changed_sema, portMAX_DELAY) == pdTRUE) {
			if (hid_restarting) {
				continue;
			}
			if (hid_attach_status == USBD_ATTACH_STATUS_DETACHED) {
				RTK_LOGS(TAG, RTK_LOG_INFO, "DETACHED\n");
				usbd_hid_combo_deinit();
				ret = usbd_deinit();
				if (ret != HAL_OK) {
					break;
				}
				ret = usbd_init(&hid_cfg);
				if (ret != HAL_OK) {
					break;
				}
				ret = usbd_hid_combo_init(HID_TX_BUF_LEN, &hid_usr_cb);
				if (ret != HAL_OK) {
					usbd_deinit();
					break;
				}
			} else if (hid_attach_status == USBD_ATTACH_STATUS_ATTACHED) {
				RTK_LOGS(TAG, RTK_LOG_INFO, "ATTACHED\n");
			} else {
				RTK_LOGS(TAG, RTK_LOG_INFO, "INIT\n");
			}
		}
	}

	RTK_LOGS(TAG, RTK_LOG_INFO, "Hotplug thread exit\n");
	vTaskDelete(NULL);
}
#endif

static void example_usbd_hid_combo_thread(void *param)
{
	int ret;
#if CONFIG_USBD_HID_COMBO_HOTPLUG
	TaskHandle_t check_task;
#endif

	UNUSED(param);

#if CONFIG_USBD_HID_COMBO_HOTPLUG
	hid_attach_status_changed_sema = xSemaphoreCreateBinary();
#endif

	ret = usbd_init(&hid_cfg);
	if (ret != HAL_OK) {
		RTK_LOGS(TAG, RTK_LOG_ERROR, "usbd_init fail\n");
		goto exit_usbd_init_fail;
	}

	ret = usbd_hid_combo_init(HID_TX_BUF_LEN, &hid_usr_cb);
	if (ret != HAL_OK) {
		RTK_LOGS(TAG, RTK_LOG_ERROR, "usbd_hid_combo_init fail\n");
		goto exit_usbd_hid_init_fail;
	}

#if CONFIG_USBD_HID_COMBO_HOTPLUG
	if (xTaskCreate(hid_hotplug_thread, "hid_hotplug", HID_HOTPLUG_THREAD_STACK_SIZE, NULL,
					HID_HOTPLUG_THREAD_PRIORITY, &check_task) != pdPASS) {
		RTK_LOGS(TAG, RTK_LOG_ERROR, "Create hotplug thread fail\n");
		goto exit_create_check_task_fail;
	}
#endif

	log_service_add_table(hid_cmd_items, sizeof(hid_cmd_items) / sizeof(hid_cmd_items[0]));

	RTK_LOGS(TAG, RTK_LOG_INFO, "USBD HID combo demo start\n");
	vTaskDelete(NULL);
	return;

#if CONFIG_USBD_HID_COMBO_HOTPLUG
exit_create_check_task_fail:
	usbd_hid_combo_deinit();
#endif
exit_usbd_hid_init_fail:
	usbd_deinit();
exit_usbd_init_fail:
	RTK_LOGS(TAG, RTK_LOG_INFO, "USBD HID combo demo stop\n");
#if CONFIG_USBD_HID_COMBO_HOTPLUG
	vSemaphoreDelete(hid_attach_status_changed_sema);
#endif
	vTaskDelete(NULL);
}

/* Exported functions -------------------------------------------------------- */

void example_usbd_hid_combo(void)
{
	if (xTaskCreate(example_usbd_hid_combo_thread, "usbd_hid_combo_init",
					HID_INIT_THREAD_STACK_SIZE, NULL, HID_INIT_THREAD_PRIORITY,
					NULL) != pdPASS) {
		RTK_LOGS(TAG, RTK_LOG_ERROR, "Create USBD HID combo thread fail\n");
	}
}
