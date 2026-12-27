/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef USBD_HID_COMBO_H
#define USBD_HID_COMBO_H

/* Includes ------------------------------------------------------------------*/

#include "usbd.h"
#include "usbd_hid_combo_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Exported defines ----------------------------------------------------------*/

/* HID strings */
#define USBD_HID_COMBO_LANGID_STRING                0x0409U

/* Transfer buffers */
#define USBD_HID_COMBO_CTRL_BUF_SIZE                512U
#define USBD_HID_COMBO_INTR_IN_BUF_SIZE             512U
#define USBD_HID_COMBO_INTR_OUT_BUF_SIZE            1024U

/* String index */
#define USBD_HID_COMBO_STRING_MANUFACTURER          1
#define USBD_HID_COMBO_STRING_PRODUCT               2
#define USBD_HID_COMBO_STRING_SERIALNUMBER          3
#define USBD_HID_COMBO_STRING_STRING_INTERFACE      4

/* Endpoint address */
#define USBD_HID_COMBO_INTR_IN_EP_ADDRESS           0x81U
#define USBD_HID_COMBO_INTR_OUT_EP_ADDRESS          0x02U

/* Endpoint packet size and polling interval */
#define USBD_HID_COMBO_HS_INT_MAX_PACKET_SIZE       64U
#define USBD_HID_COMBO_FS_INT_MAX_PACKET_SIZE       64U
#define USBD_HID_COMBO_HS_BINTERVAL                 4U
#define USBD_HID_COMBO_FS_BINTERVAL                 10U

/* HID descriptor sizes/offsets */
#define USBD_HID_COMBO_DESC_SIZE                    9U
#define USBD_HID_COMBO_DESC_ITEM_LENGTH_OFFSET      7U
#define USBD_HID_COMBO_CFG_DESC_ITEM_LENGTH_OFFSET  25U

/* Report IDs and report lengths (without the Report ID byte) */
#define USBD_HID_COMBO_REPORT_ID_KEYBOARD           1U
#define USBD_HID_COMBO_REPORT_ID_MOUSE              2U
#define USBD_HID_COMBO_KEYBOARD_REPORT_LEN          8U
#define USBD_HID_COMBO_MOUSE_REPORT_LEN             4U
#define USBD_HID_COMBO_KEYBOARD_INPUT_LEN           (1U + USBD_HID_COMBO_KEYBOARD_REPORT_LEN)
#define USBD_HID_COMBO_MOUSE_INPUT_LEN              (1U + USBD_HID_COMBO_MOUSE_REPORT_LEN)
#define USBD_HID_COMBO_LED_OUTPUT_LEN               2U

/* Mouse button bits, matching the report descriptor */
#define USBD_HID_COMBO_MOUSE_BUTTON_LEFT            0x01U
#define USBD_HID_COMBO_MOUSE_BUTTON_RIGHT           0x02U
#define USBD_HID_COMBO_MOUSE_BUTTON_MIDDLE          0x04U
#define USBD_HID_COMBO_MOUSE_BUTTON_RESERVED        0xF8U

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Callbacks for the combo HID class.
 * @note  All callbacks run in ISR context except init/deinit.
 */
typedef struct {
	void (*init)(void);
	void (*deinit)(void);
	void (*setup)(void);
	void (*transmitted)(u8 status);
	/**
	 * @param[in] report_id Report ID of the received Output/Feature report.
	 * @param[in] buf       Report data, including the Report ID byte.
	 * @param[in] len       Report length in bytes.
	 */
	void (*received)(u8 report_id, u8 *buf, u32 len);
	void (*status_changed)(u8 old_status, u8 status);
} usbd_hid_combo_usr_cb_t;

/**
 * @brief Device identity presented to the host.
 * @note  Strings must stay valid while the class is initialized; passing NULL
 *        to usbd_hid_combo_set_identity() restores the build-time defaults.
 */
typedef struct {
	u16 vid;
	u16 pid;
	const char *manufacturer;
	const char *product_hs;
	const char *product_fs;
	const char *serial;
} usbd_hid_combo_identity_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  Initialize the combo HID class (keyboard + mouse).
 * @param  tx_buf_len Interrupt-IN transfer buffer size; 0 uses the default.
 * @param  cb         User callbacks, must not be NULL.
 * @return 0 on success, non-zero on failure.
 */
int usbd_hid_combo_init(u32 tx_buf_len, const usbd_hid_combo_usr_cb_t *cb);

/**
 * @brief  Get the identity currently used by the class.
 */
void usbd_hid_combo_get_identity(usbd_hid_combo_identity_t *id);

/**
 * @brief  Override VID/PID/strings before the next init.
 * @param  id Identity to copy; NULL restores the build-time defaults.
 * @return 0 on success, non-zero on invalid argument.
 */
int usbd_hid_combo_set_identity(const usbd_hid_combo_identity_t *id);

/**
 * @brief  Use a custom HID report descriptor before the next init.
 * @param  desc Report descriptor; NULL or len 0 restores the built-in one.
 * @param  len  Descriptor length in bytes.
 * @return 0 on success, non-zero on invalid argument.
 */
int usbd_hid_combo_set_report_desc(const u8 *desc, u16 len);

/**
 * @brief  Deinitialize the combo HID class.
 */
int usbd_hid_combo_deinit(void);

/**
 * @brief  Send a complete report, including the Report ID byte.
 */
int usbd_hid_combo_send_raw(const u8 *report, u32 len);

/**
 * @brief  Send a keyboard report.
 * @param  report8 8 bytes: modifier, reserved, key1..key6.
 */
int usbd_hid_combo_send_keyboard(const u8 *report8);

/**
 * @brief  Send a mouse report.
 * @param  report4 4 bytes: buttons, x, y, wheel.
 */
int usbd_hid_combo_send_mouse(const u8 *report4);

#ifdef __cplusplus
}
#endif

#endif /* USBD_HID_COMBO_H */
