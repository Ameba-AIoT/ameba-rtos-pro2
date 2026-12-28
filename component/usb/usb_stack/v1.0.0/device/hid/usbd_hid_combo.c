/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Combo HID device: one HID interface that exposes a boot keyboard
 * (Report ID 1) and a relative mouse (Report ID 2).
 *
 * Report layout
 *   Keyboard input : [0x01, modifier, reserved, key1..key6]  (9 bytes)
 *   Keyboard output: [0x01, led_bitmap]                      (2 bytes)
 *   Mouse input    : [0x02, buttons, x, y, wheel]            (5 bytes)
 *
 * The single interrupt-IN endpoint carries reports for both collections;
 * the host dispatches them by Report ID. A second interrupt-OUT endpoint
 * is provided for keyboard LED output reports.
 */

/* Includes ------------------------------------------------------------------*/

#include "usbd_hid_combo.h"

/* Private defines -----------------------------------------------------------*/

/* HID class requests */
#define USBD_HID_GET_REPORT						0x01
#define USBD_HID_GET_IDLE						0x02
#define USBD_HID_GET_PROTOCOL					0x03
#define USBD_HID_SET_REPORT						0x09
#define USBD_HID_SET_IDLE						0x0A
#define USBD_HID_SET_PROTOCOL					0x0B

/* wValue high byte of HID descriptor requests */
#define USBD_HID_DESC							0x21
#define USBD_HID_REPORT_DESC					0x22

/* Private types -------------------------------------------------------------*/

typedef struct {
	usb_setup_req_t ctrl_req;
	usbd_ep_t ep_intr_in;
	usbd_ep_t ep_intr_out;
	const usbd_hid_combo_usr_cb_t *cb;
	usb_dev_t *dev;
	u8 protocol;
	u8 idle_rate;
} usbd_hid_combo_t;

/* Private function prototypes -----------------------------------------------*/

static int hid_setup(usb_dev_t *dev, usb_setup_req_t *req);
static int hid_set_config(usb_dev_t *dev, u8 config);
static int hid_clear_config(usb_dev_t *dev, u8 config);
static int hid_handle_ep_data_in(usb_dev_t *dev, u8 ep_addr, u8 status);
static int hid_handle_ep_data_out(usb_dev_t *dev, u8 ep_addr, u32 len);
static int hid_handle_ep0_data_out(usb_dev_t *dev);
static u16 hid_get_descriptor(usb_dev_t *dev, usb_setup_req_t *req, u8 *buf);
static void hid_status_changed(usb_dev_t *dev, u8 old_status, u8 status);

/* Private variables ---------------------------------------------------------*/

static const char *const TAG = "HIDC";

/* Identity presented to the host; can be overridden before init. */
static const usbd_hid_combo_identity_t hid_identity_default = {
	USBD_HID_COMBO_VID,
	USBD_HID_COMBO_PID,
	USBD_HID_COMBO_MFG_STRING,
	USBD_HID_COMBO_PROD_HS_STRING,
	USBD_HID_COMBO_PROD_FS_STRING,
	USBD_HID_COMBO_SN_STRING,
};

static usbd_hid_combo_identity_t hid_identity = {
	USBD_HID_COMBO_VID,
	USBD_HID_COMBO_PID,
	USBD_HID_COMBO_MFG_STRING,
	USBD_HID_COMBO_PROD_HS_STRING,
	USBD_HID_COMBO_PROD_FS_STRING,
	USBD_HID_COMBO_SN_STRING,
};

/* Optional user-supplied report descriptor. */
static const u8 *hid_report_desc_user;
static u16 hid_report_desc_user_len;

/* USB Standard Device Descriptor */
static const u8 hid_dev_desc[USB_LEN_DEV_DESC] = {
	USB_LEN_DEV_DESC,								/* bLength */
	USB_DESC_TYPE_DEVICE,							/* bDescriptorType */
	0x00,											/* bcdUSB */
	0x02,
	0x00,											/* bDeviceClass */
	0x00,											/* bDeviceSubClass */
	0x00,											/* bDeviceProtocol */
	USB_MAX_EP0_SIZE,								/* bMaxPacketSize0 */
	0x00,											/* idVendor, patched at runtime */
	0x00,
	0x00,											/* idProduct, patched at runtime */
	0x00,
	0x00,											/* bcdDevice */
	0x02,
	USBD_HID_COMBO_STRING_MANUFACTURER,				/* iManufacturer */
	USBD_HID_COMBO_STRING_PRODUCT,					/* iProduct */
	USBD_HID_COMBO_STRING_SERIALNUMBER,				/* iSerialNumber */
	0x01											/* bNumConfigurations */
};

/* USB Standard String Descriptor 0 */
static const u8 hid_lang_id_desc[USB_LEN_LANGID_STR_DESC] = {
	USB_LEN_LANGID_STR_DESC,
	USB_DESC_TYPE_STRING,
	USB_LOW_BYTE(USBD_HID_COMBO_LANGID_STRING),
	USB_HIGH_BYTE(USBD_HID_COMBO_LANGID_STRING),
};

#ifndef CONFIG_USB_FS
/* USB Standard Device Qualifier Descriptor */
static const u8 hid_device_qualifier_desc[USB_LEN_DEV_QUALIFIER_DESC] = {
	USB_LEN_DEV_QUALIFIER_DESC,
	USB_DESC_TYPE_DEVICE_QUALIFIER,
	0x00,
	0x02,
	0x00,
	0x00,
	0x00,
	0x40,
	0x01,
	0x00,
};
#endif

/* Full-speed configuration: 1 interface, interrupt IN + interrupt OUT. */
static const u8 hid_fs_config_desc[] = {
	/* Configuration descriptor */
	USB_LEN_CFG_DESC,
	USB_DESC_TYPE_CONFIGURATION,
	0x00,											/* wTotalLength, runtime assigned */
	0x00,
	0x01,											/* bNumInterfaces */
	0x01,											/* bConfigurationValue */
	0x00,											/* iConfiguration */
	0xC0,											/* bmAttributes: self-powered */
	0x32,											/* MaxPower 100 mA */

	/* Interface descriptor */
	USB_LEN_IF_DESC,
	USB_DESC_TYPE_INTERFACE,
	0x00,											/* bInterfaceNumber */
	0x00,											/* bAlternateSetting */
	0x02,											/* bNumEndpoints */
	0x03,											/* bInterfaceClass: HID */
	0x00,											/* bInterfaceSubClass: no boot */
	0x00,											/* bInterfaceProtocol: none */
	0x00,											/* iInterface */

	/* HID descriptor */
	USBD_HID_COMBO_DESC_SIZE,
	USBD_HID_DESC,
	0x11,											/* bcdHID 1.11 */
	0x01,
	0x00,											/* bCountryCode */
	0x01,											/* bNumDescriptors */
	USBD_HID_REPORT_DESC,
	0x00,											/* wItemLength, runtime assigned */
	0x00,

	/* Interrupt IN endpoint */
	USB_LEN_EP_DESC,
	USB_DESC_TYPE_ENDPOINT,
	USBD_HID_COMBO_INTR_IN_EP_ADDRESS,
	0x03,											/* bmAttributes: interrupt */
	USB_LOW_BYTE(USBD_HID_COMBO_FS_INT_MAX_PACKET_SIZE),
	USB_HIGH_BYTE(USBD_HID_COMBO_FS_INT_MAX_PACKET_SIZE),
	USBD_HID_COMBO_FS_BINTERVAL,

	/* Interrupt OUT endpoint (keyboard LEDs) */
	USB_LEN_EP_DESC,
	USB_DESC_TYPE_ENDPOINT,
	USBD_HID_COMBO_INTR_OUT_EP_ADDRESS,
	0x03,
	USB_LOW_BYTE(USBD_HID_COMBO_FS_INT_MAX_PACKET_SIZE),
	USB_HIGH_BYTE(USBD_HID_COMBO_FS_INT_MAX_PACKET_SIZE),
	USBD_HID_COMBO_FS_BINTERVAL,
};

/* High-speed configuration: same layout, HS polling interval. */
static const u8 hid_hs_config_desc[] = {
	USB_LEN_CFG_DESC,
	USB_DESC_TYPE_CONFIGURATION,
	0x00,
	0x00,
	0x01,
	0x01,
	0x00,
	0xC0,
	0x32,

	USB_LEN_IF_DESC,
	USB_DESC_TYPE_INTERFACE,
	0x00,
	0x00,
	0x02,
	0x03,
	0x00,
	0x00,
	0x00,

	USBD_HID_COMBO_DESC_SIZE,
	USBD_HID_DESC,
	0x11,
	0x01,
	0x00,
	0x01,
	USBD_HID_REPORT_DESC,
	0x00,
	0x00,

	USB_LEN_EP_DESC,
	USB_DESC_TYPE_ENDPOINT,
	USBD_HID_COMBO_INTR_IN_EP_ADDRESS,
	0x03,
	USB_LOW_BYTE(USBD_HID_COMBO_HS_INT_MAX_PACKET_SIZE),
	USB_HIGH_BYTE(USBD_HID_COMBO_HS_INT_MAX_PACKET_SIZE),
	USBD_HID_COMBO_HS_BINTERVAL,

	USB_LEN_EP_DESC,
	USB_DESC_TYPE_ENDPOINT,
	USBD_HID_COMBO_INTR_OUT_EP_ADDRESS,
	0x03,
	USB_LOW_BYTE(USBD_HID_COMBO_HS_INT_MAX_PACKET_SIZE),
	USB_HIGH_BYTE(USBD_HID_COMBO_HS_INT_MAX_PACKET_SIZE),
	USBD_HID_COMBO_HS_BINTERVAL,
};

/* USB HID descriptor */
static const u8 hid_desc[USBD_HID_COMBO_DESC_SIZE] = {
	USBD_HID_COMBO_DESC_SIZE,
	USBD_HID_DESC,
	0x11,
	0x01,
	0x00,
	0x01,
	USBD_HID_REPORT_DESC,
	0x00,
	0x00,
};

/*
 * HID Report Descriptor: keyboard collection (Report ID 1) followed by a
 * relative mouse collection (Report ID 2).
 */
static const u8 hid_report_desc[] = {
	/* Keyboard */
	0x05, 0x01,			/* Usage Page (Generic Desktop) */
	0x09, 0x06,			/* Usage (Keyboard) */
	0xA1, 0x01,			/* Collection (Application) */
	0x85, 0x01,			/*   Report ID (1) */

	0x05, 0x07,			/*   Usage Page (Keyboard/Keypad) */
	0x19, 0xE0,			/*   Usage Minimum (224) */
	0x29, 0xE7,			/*   Usage Maximum (231) */
	0x15, 0x00,			/*   Logical Minimum (0) */
	0x25, 0x01,			/*   Logical Maximum (1) */
	0x95, 0x08,			/*   Report Count (8) */
	0x75, 0x01,			/*   Report Size (1) */
	0x81, 0x02,			/*   Input (Data,Var,Abs): modifiers */

	0x95, 0x01,			/*   Report Count (1) */
	0x75, 0x08,			/*   Report Size (8) */
	0x81, 0x03,			/*   Input (Const,Var,Abs): reserved */

	0x05, 0x08,			/*   Usage Page (LEDs) */
	0x19, 0x01,			/*   Usage Minimum (1) */
	0x29, 0x05,			/*   Usage Maximum (5) */
	0x95, 0x05,			/*   Report Count (5) */
	0x75, 0x01,			/*   Report Size (1) */
	0x91, 0x02,			/*   Output (Data,Var,Abs): LED bits */

	0x95, 0x01,			/*   Report Count (1) */
	0x75, 0x03,			/*   Report Size (3) */
	0x91, 0x03,			/*   Output (Const,Var,Abs): LED padding */

	0x05, 0x07,			/*   Usage Page (Keyboard/Keypad) */
	0x19, 0x00,			/*   Usage Minimum (0) */
	0x29, 0xFF,			/*   Usage Maximum (255) */
	0x15, 0x00,			/*   Logical Minimum (0) */
	0x26, 0xFF, 0x00,	/*   Logical Maximum (255) */
	0x95, 0x06,			/*   Report Count (6) */
	0x75, 0x08,			/*   Report Size (8) */
	0x81, 0x00,			/*   Input (Data,Array,Abs): 6 key codes */
	0xC0,				/* End Collection */

	/* Mouse */
	0x05, 0x01,			/* Usage Page (Generic Desktop) */
	0x09, 0x02,			/* Usage (Mouse) */
	0xA1, 0x01,			/* Collection (Application) */
	0x85, 0x02,			/*   Report ID (2) */
	0x09, 0x01,			/*   Usage (Pointer) */
	0xA1, 0x00,			/*   Collection (Physical) */

	0x05, 0x09,			/*     Usage Page (Button) */
	0x19, 0x01,			/*     Usage Minimum (1) */
	0x29, 0x03,			/*     Usage Maximum (3) */
	0x15, 0x00,			/*     Logical Minimum (0) */
	0x25, 0x01,			/*     Logical Maximum (1) */
	0x95, 0x03,			/*     Report Count (3) */
	0x75, 0x01,			/*     Report Size (1) */
	0x81, 0x02,			/*     Input (Data,Var,Abs): buttons */

	0x95, 0x01,			/*     Report Count (1) */
	0x75, 0x05,			/*     Report Size (5) */
	0x81, 0x03,			/*     Input (Const,Var,Abs): padding */

	0x05, 0x01,			/*     Usage Page (Generic Desktop) */
	0x09, 0x30,			/*     Usage (X) */
	0x09, 0x31,			/*     Usage (Y) */
	0x09, 0x38,			/*     Usage (Wheel) */
	0x15, 0x81,			/*     Logical Minimum (-127) */
	0x25, 0x7F,			/*     Logical Maximum (127) */
	0x95, 0x03,			/*     Report Count (3) */
	0x75, 0x08,			/*     Report Size (8) */
	0x81, 0x06,			/*     Input (Data,Var,Rel) */
	0xC0,				/*   End Collection */
	0xC0				/* End Collection */
};

static const u8 *hid_report_ptr(void)
{
	return hid_report_desc_user ? hid_report_desc_user : hid_report_desc;
}

static u16 hid_report_length(void)
{
	return hid_report_desc_user ? hid_report_desc_user_len : (u16)sizeof(hid_report_desc);
}

static const usbd_class_driver_t hid_driver = {
	.get_descriptor = hid_get_descriptor,
	.set_config = hid_set_config,
	.clear_config = hid_clear_config,
	.setup = hid_setup,
	.ep_data_in = hid_handle_ep_data_in,
	.ep0_data_out = hid_handle_ep0_data_out,
	.ep_data_out = hid_handle_ep_data_out,
	.status_changed = hid_status_changed,
};

static usbd_hid_combo_t hid_device;

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Build/copy a standard descriptor.
  * @note   Called from the USB core ISR context.
  */
static u16 hid_get_descriptor(usb_dev_t *dev, usb_setup_req_t *req, u8 *buf)
{
	u8 *desc = NULL;
	usb_speed_type_t speed = dev->dev_speed;
	u16 len = 0;
	u16 report_len = hid_report_length();

	dev->self_powered = USBD_HID_COMBO_SELF_POWERED;

	switch (USB_HIGH_BYTE(req->wValue)) {
	case USB_DESC_TYPE_DEVICE:
		len = sizeof(hid_dev_desc);
		usb_os_memcpy((void *)buf, (void *)hid_dev_desc, len);
		buf[8] = USB_LOW_BYTE(hid_identity.vid);
		buf[9] = USB_HIGH_BYTE(hid_identity.vid);
		buf[10] = USB_LOW_BYTE(hid_identity.pid);
		buf[11] = USB_HIGH_BYTE(hid_identity.pid);
		break;

	case USB_DESC_TYPE_CONFIGURATION:
#ifndef CONFIG_USB_FS
		if (speed == USB_SPEED_HIGH) {
			desc = (u8 *)hid_hs_config_desc;
			len = sizeof(hid_hs_config_desc);
		} else
#endif
		{
			desc = (u8 *)hid_fs_config_desc;
			len = sizeof(hid_fs_config_desc);
		}
		usb_os_memcpy((void *)buf, (void *)desc, len);
		buf[USB_CFG_DESC_OFFSET_TOTAL_LEN] = USB_LOW_BYTE(len);
		buf[USB_CFG_DESC_OFFSET_TOTAL_LEN + 1] = USB_HIGH_BYTE(len);
		buf[USBD_HID_COMBO_CFG_DESC_ITEM_LENGTH_OFFSET] = USB_LOW_BYTE(report_len);
		buf[USBD_HID_COMBO_CFG_DESC_ITEM_LENGTH_OFFSET + 1] = USB_HIGH_BYTE(report_len);
		break;

#ifndef CONFIG_USB_FS
	case USB_DESC_TYPE_DEVICE_QUALIFIER:
		len = sizeof(hid_device_qualifier_desc);
		usb_os_memcpy((void *)buf, (void *)hid_device_qualifier_desc, len);
		break;

	case USB_DESC_TYPE_OTHER_SPEED_CONFIGURATION:
		if (speed == USB_SPEED_HIGH) {
			desc = (u8 *)hid_fs_config_desc;
			len = sizeof(hid_fs_config_desc);
		} else {
			desc = (u8 *)hid_hs_config_desc;
			len = sizeof(hid_hs_config_desc);
		}
		usb_os_memcpy((void *)buf, (void *)desc, len);
		buf[USB_CFG_DESC_OFFSET_TOTAL_LEN] = USB_LOW_BYTE(len);
		buf[USB_CFG_DESC_OFFSET_TOTAL_LEN + 1] = USB_HIGH_BYTE(len);
		buf[USB_CFG_DESC_OFFSET_TYPE] = USB_DESC_TYPE_OTHER_SPEED_CONFIGURATION;
		buf[USBD_HID_COMBO_CFG_DESC_ITEM_LENGTH_OFFSET] = USB_LOW_BYTE(report_len);
		buf[USBD_HID_COMBO_CFG_DESC_ITEM_LENGTH_OFFSET + 1] = USB_HIGH_BYTE(report_len);
		break;
#endif

	case USB_DESC_TYPE_STRING:
		switch (USB_LOW_BYTE(req->wValue)) {
		case USBD_IDX_LANGID_STR:
			len = sizeof(hid_lang_id_desc);
			usb_os_memcpy((void *)buf, (void *)hid_lang_id_desc, len);
			break;
		case USBD_IDX_MFC_STR:
			len = usbd_get_str_desc(hid_identity.manufacturer ?
									hid_identity.manufacturer : USBD_HID_COMBO_MFG_STRING, buf);
			break;
		case USBD_IDX_PRODUCT_STR:
			if (speed == USB_SPEED_HIGH) {
				len = usbd_get_str_desc(hid_identity.product_hs ?
										hid_identity.product_hs : USBD_HID_COMBO_PROD_HS_STRING, buf);
			} else {
				len = usbd_get_str_desc(hid_identity.product_fs ?
										hid_identity.product_fs : USBD_HID_COMBO_PROD_FS_STRING, buf);
			}
			break;
		case USBD_IDX_SERIAL_STR:
			len = usbd_get_str_desc(hid_identity.serial ?
									hid_identity.serial : USBD_HID_COMBO_SN_STRING, buf);
			break;
		case USBD_IDX_MS_OS_STR:
			break;
		default:
			break;
		}
		break;

	default:
		break;
	}

	return len;
}

/**
  * @brief  Handle standard interface requests and HID class requests.
  * @note   Called from the USB core ISR context.
  */
static int hid_setup(usb_dev_t *dev, usb_setup_req_t *req)
{
	usbd_hid_combo_t *hid = &hid_device;
	usbd_ep_t *ep0_in = &dev->ep0_in;
	usbd_ep_t *ep0_out = &dev->ep0_out;
	int ret = HAL_OK;
	u16 len = 0;
	u16 report_len = 0;
	u8 *buf = NULL;

	switch (req->bmRequestType & USB_REQ_TYPE_MASK) {
	case USB_REQ_TYPE_STANDARD:
		switch (req->bRequest) {
		case USB_REQ_SET_INTERFACE:
			if (dev->dev_state != USBD_STATE_CONFIGURED) {
				ret = HAL_ERR_PARA;
			}
			break;

		case USB_REQ_GET_INTERFACE:
			if (dev->dev_state == USBD_STATE_CONFIGURED) {
				ep0_in->xfer_buf[0] = 0U;
				ep0_in->xfer_len = 1U;
				usbd_ep_transmit(dev, ep0_in);
			} else {
				ret = HAL_ERR_PARA;
			}
			break;

		case USB_REQ_GET_STATUS:
			if (dev->dev_state == USBD_STATE_CONFIGURED) {
				ep0_in->xfer_buf[0] = 0U;
				ep0_in->xfer_buf[1] = 0U;
				ep0_in->xfer_len = 2U;
				usbd_ep_transmit(dev, ep0_in);
			} else {
				ret = HAL_ERR_PARA;
			}
			break;

		case USB_REQ_GET_DESCRIPTOR:
			report_len = hid_report_length();
			if (USB_HIGH_BYTE(req->wValue) == USBD_HID_REPORT_DESC) {
				/* HID Report Descriptor */
				buf = (u8 *)hid_report_ptr();
				ep0_in->xfer_len = MIN(report_len, req->wLength);
				usb_os_memcpy((void *)ep0_in->xfer_buf, (void *)buf, ep0_in->xfer_len);
			} else if (USB_HIGH_BYTE(req->wValue) == USBD_HID_DESC) {
				/* HID Descriptor */
				len = USBD_HID_COMBO_DESC_SIZE;
				buf = ep0_in->xfer_buf;
				usb_os_memcpy((void *)buf, (void *)hid_desc, len);
				buf[USBD_HID_COMBO_DESC_ITEM_LENGTH_OFFSET] = USB_LOW_BYTE(report_len);
				buf[USBD_HID_COMBO_DESC_ITEM_LENGTH_OFFSET + 1] = USB_HIGH_BYTE(report_len);
				ep0_in->xfer_len = MIN(len, req->wLength);
			} else {
				ret = HAL_ERR_PARA;
				break;
			}

			usbd_ep_transmit(dev, ep0_in);
			if (hid->cb->setup) {
				hid->cb->setup();
			}
			break;

		default:
			ret = HAL_ERR_PARA;
			break;
		}
		break;

	case USB_REQ_TYPE_CLASS:
		switch (req->bRequest) {
		case USBD_HID_SET_PROTOCOL:
			hid->protocol = USB_LOW_BYTE(req->wValue);
			break;

		case USBD_HID_GET_PROTOCOL:
			ep0_in->xfer_buf[0] = hid->protocol;
			ep0_in->xfer_len = 1U;
			usbd_ep_transmit(dev, ep0_in);
			break;

		case USBD_HID_GET_REPORT:
			/* The combo driver keeps no input history; return a zero report. */
			ep0_in->xfer_len = MIN(req->wLength, ep0_in->xfer_buf_len);
			usb_os_memset(ep0_in->xfer_buf, 0x0, ep0_in->xfer_len);
			usbd_ep_transmit(dev, ep0_in);
			break;

		case USBD_HID_SET_REPORT:
			if ((req->wLength) && (!(req->bmRequestType & 0x80U))) {
				if (req->wLength > ep0_out->xfer_buf_len) {
					ret = HAL_ERR_PARA;
					break;
				}
				usb_os_memcpy((void *)&hid->ctrl_req, (void *)req, sizeof(usb_setup_req_t));
				ep0_out->xfer_len = req->wLength;
				ret = usbd_ep_receive(dev, ep0_out);
			}
			break;

		case USBD_HID_SET_IDLE:
			hid->idle_rate = USB_HIGH_BYTE(req->wValue);
			break;

		case USBD_HID_GET_IDLE:
			ep0_in->xfer_buf[0] = hid->idle_rate;
			ep0_in->xfer_len = 1U;
			usbd_ep_transmit(dev, ep0_in);
			break;

		default:
			ret = HAL_ERR_PARA;
			break;
		}
		break;

	default:
		ret = HAL_ERR_PARA;
		break;
	}

	return ret;
}

/**
  * @brief  Configure both interrupt endpoints.
  * @note   Called from the USB core ISR context on SET_CONFIGURATION.
  */
static int hid_set_config(usb_dev_t *dev, u8 config)
{
	int ret = HAL_OK;
	usbd_hid_combo_t *hid = &hid_device;
	usb_ep_info_t *info;

	UNUSED(config);

	hid->dev = dev;

	/* Interrupt IN: keyboard and mouse input reports. */
	info = &hid->ep_intr_in.info;
	hid->ep_intr_in.xfer_state = 0U;
	hid->ep_intr_in.is_busy = 0U;
	info->mps = (dev->dev_speed == USB_SPEED_HIGH) ?
				USBD_HID_COMBO_HS_INT_MAX_PACKET_SIZE : USBD_HID_COMBO_FS_INT_MAX_PACKET_SIZE;
	info->binterval = (dev->dev_speed == USB_SPEED_HIGH) ?
					  USBD_HID_COMBO_HS_BINTERVAL : USBD_HID_COMBO_FS_BINTERVAL;
	ret = usbd_ep_init(dev, &hid->ep_intr_in);
	if (ret != HAL_OK) {
		return ret;
	}

	/* Interrupt OUT: keyboard LED output reports. */
	info = &hid->ep_intr_out.info;
	info->mps = (dev->dev_speed == USB_SPEED_HIGH) ?
				USBD_HID_COMBO_HS_INT_MAX_PACKET_SIZE : USBD_HID_COMBO_FS_INT_MAX_PACKET_SIZE;
	info->binterval = (dev->dev_speed == USB_SPEED_HIGH) ?
					  USBD_HID_COMBO_HS_BINTERVAL : USBD_HID_COMBO_FS_BINTERVAL;
	ret = usbd_ep_init(dev, &hid->ep_intr_out);
	if (ret != HAL_OK) {
		return ret;
	}

	return usbd_ep_receive(dev, &hid->ep_intr_out);
}

/**
  * @brief  Deinitialize both interrupt endpoints.
  */
static int hid_clear_config(usb_dev_t *dev, u8 config)
{
	usbd_hid_combo_t *hid = &hid_device;

	UNUSED(config);

	usbd_ep_deinit(dev, &hid->ep_intr_in);
	usbd_ep_deinit(dev, &hid->ep_intr_out);

	return HAL_OK;
}

/**
  * @brief  IN transfer complete.
  */
static int hid_handle_ep_data_in(usb_dev_t *dev, u8 ep_addr, u8 status)
{
	usbd_hid_combo_t *hid = &hid_device;

	UNUSED(dev);
	UNUSED(ep_addr);

	if (status != HAL_OK) {
		USB_DIAG(USB_LAYER_CLASS, USB_EVT_ERR_XFER, ep_addr);
	}

	hid->ep_intr_in.xfer_state = 0U;
	if (hid->cb->transmitted) {
		hid->cb->transmitted(status);
	}

	return HAL_OK;
}

/**
  * @brief  OUT transfer complete: deliver a keyboard LED report.
  */
static int hid_handle_ep_data_out(usb_dev_t *dev, u8 ep_addr, u32 len)
{
	usbd_hid_combo_t *hid = &hid_device;

	UNUSED(ep_addr);

	if ((len > 0U) && (hid->cb->received)) {
		hid->cb->received(hid->ep_intr_out.xfer_buf[0], hid->ep_intr_out.xfer_buf, len);
	}

	/* Re-arm for the next output report. */
	return usbd_ep_receive(dev, &hid->ep_intr_out);
}

/**
  * @brief  Control-OUT data stage for SET_REPORT.
  */
static int hid_handle_ep0_data_out(usb_dev_t *dev)
{
	int ret = HAL_ERR_HW;
	usbd_hid_combo_t *hid = &hid_device;

	if (hid->ctrl_req.bRequest != 0xFFU) {
		if (hid->cb->received) {
			hid->cb->received(dev->ep0_out.xfer_buf[0], dev->ep0_out.xfer_buf, hid->ctrl_req.wLength);
		}
		hid->ctrl_req.bRequest = 0xFFU;
		ret = HAL_OK;
	}

	return ret;
}

/**
  * @brief  USB attach status changed.
  */
static void hid_status_changed(usb_dev_t *dev, u8 old_status, u8 status)
{
	usbd_hid_combo_t *hid = &hid_device;

	UNUSED(dev);

	if (hid->cb->status_changed) {
		hid->cb->status_changed(old_status, status);
	}
}

/* Exported functions --------------------------------------------------------*/

void usbd_hid_combo_get_identity(usbd_hid_combo_identity_t *id)
{
	if (id != NULL) {
		*id = hid_identity;
	}
}

int usbd_hid_combo_set_identity(const usbd_hid_combo_identity_t *id)
{
	if (id == NULL) {
		hid_identity = hid_identity_default;
	} else {
		hid_identity = *id;
	}

	return HAL_OK;
}

int usbd_hid_combo_set_report_desc(const u8 *desc, u16 len)
{
	if ((desc == NULL) || (len == 0U)) {
		hid_report_desc_user = NULL;
		hid_report_desc_user_len = 0U;
	} else {
		hid_report_desc_user = desc;
		hid_report_desc_user_len = len;
	}

	return HAL_OK;
}

int usbd_hid_combo_init(u32 tx_buf_len, const usbd_hid_combo_usr_cb_t *cb)
{
	int ret = HAL_OK;
	usbd_hid_combo_t *hid = &hid_device;
	usb_ep_info_t *info;

	if (cb == NULL) {
		RTK_LOGS(TAG, RTK_LOG_ERROR, "Invalid user CB\n");
		return HAL_ERR_PARA;
	}

	if (tx_buf_len == 0U) {
		tx_buf_len = USBD_HID_COMBO_INTR_IN_BUF_SIZE;
	}

	info = &hid->ep_intr_in.info;
	info->addr = USBD_HID_COMBO_INTR_IN_EP_ADDRESS;
	info->type = USB_CH_EP_TYPE_INTR;
	hid->ep_intr_in.xfer_buf_len = tx_buf_len;
	hid->ep_intr_in.xfer_buf = (u8 *)usb_os_malloc(tx_buf_len);
	if (hid->ep_intr_in.xfer_buf == NULL) {
		ret = HAL_ERR_MEM;
		goto exit;
	}

	info = &hid->ep_intr_out.info;
	info->addr = USBD_HID_COMBO_INTR_OUT_EP_ADDRESS;
	info->type = USB_CH_EP_TYPE_INTR;
	hid->ep_intr_out.xfer_buf_len = USBD_HID_COMBO_INTR_OUT_BUF_SIZE;
	hid->ep_intr_out.xfer_buf = (u8 *)usb_os_malloc(hid->ep_intr_out.xfer_buf_len);
	if (hid->ep_intr_out.xfer_buf == NULL) {
		ret = HAL_ERR_MEM;
		goto free_in;
	}
	hid->ep_intr_out.xfer_len = hid->ep_intr_out.xfer_buf_len;

	hid->cb = cb;
	hid->protocol = 1U;
	hid->idle_rate = 0U;
	hid->ctrl_req.bRequest = 0xFFU;

	if (cb->init) {
		cb->init();
	}

	ret = usbd_register_class(&hid_driver);
	if (ret != HAL_OK) {
		if (cb->deinit) {
			cb->deinit();
		}
		usb_os_mfree(hid->ep_intr_out.xfer_buf);
		hid->ep_intr_out.xfer_buf = NULL;
		goto free_in;
	}

	return ret;

free_in:
	usb_os_mfree(hid->ep_intr_in.xfer_buf);
	hid->ep_intr_in.xfer_buf = NULL;
exit:
	return ret;
}

int usbd_hid_combo_deinit(void)
{
	usbd_hid_combo_t *hid = &hid_device;
	u32 wait = 0U;

	/* Wait for an in-flight INTR IN transfer before freeing its buffer. */
	while (hid->ep_intr_in.xfer_state && (wait < 1000U)) {
		usb_os_delay_us(100);
		wait++;
	}

	usbd_unregister_class();

	if ((hid->cb != NULL) && (hid->cb->deinit != NULL)) {
		hid->cb->deinit();
	}

	if (hid->ep_intr_in.xfer_buf != NULL) {
		usb_os_mfree(hid->ep_intr_in.xfer_buf);
		hid->ep_intr_in.xfer_buf = NULL;
	}
	if (hid->ep_intr_out.xfer_buf != NULL) {
		usb_os_mfree(hid->ep_intr_out.xfer_buf);
		hid->ep_intr_out.xfer_buf = NULL;
	}

	return HAL_OK;
}

int usbd_hid_combo_send_raw(const u8 *report, u32 len)
{
	int ret = HAL_ERR_HW;
	usbd_hid_combo_t *hid = &hid_device;
	usb_dev_t *dev = hid->dev;
	usbd_ep_t *ep = &hid->ep_intr_in;

	if ((report == NULL) || (len == 0U)) {
		return HAL_ERR_PARA;
	}

	if ((dev == NULL) || !dev->is_ready) {
		RTK_LOGS(TAG, RTK_LOG_ERROR, "EP%02x TX not ready\n", USBD_HID_COMBO_INTR_IN_EP_ADDRESS);
		return ret;
	}

	if (len > ep->xfer_buf_len) {
		RTK_LOGS(TAG, RTK_LOG_WARN, "len %u > buf %u, truncated\n",
				 (unsigned int)len, (unsigned int)ep->xfer_buf_len);
		len = ep->xfer_buf_len;
	}

	if (!ep->xfer_state) {
		if (dev->is_ready) {
			ep->is_busy = 1U;
			ep->xfer_state = 1U;
			usb_os_memcpy((void *)ep->xfer_buf, (void *)report, len);
			if (dev->is_ready) {
				ep->xfer_len = len;
				ret = usbd_ep_transmit(dev, ep);
			} else {
				ep->xfer_state = 0U;
			}
			ep->is_busy = 0U;
		}
	} else {
		ret = HAL_BUSY;
	}

	return ret;
}

int usbd_hid_combo_send_keyboard(const u8 *report8)
{
	u8 report[USBD_HID_COMBO_KEYBOARD_INPUT_LEN];

	if (report8 == NULL) {
		return HAL_ERR_PARA;
	}

	report[0] = USBD_HID_COMBO_REPORT_ID_KEYBOARD;
	usb_os_memcpy((void *)&report[1], (void *)report8, USBD_HID_COMBO_KEYBOARD_REPORT_LEN);

	return usbd_hid_combo_send_raw(report, sizeof(report));
}

int usbd_hid_combo_send_mouse(const u8 *report4)
{
	u8 report[USBD_HID_COMBO_MOUSE_INPUT_LEN];

	if (report4 == NULL) {
		return HAL_ERR_PARA;
	}

	report[0] = USBD_HID_COMBO_REPORT_ID_MOUSE;
	usb_os_memcpy((void *)&report[1], (void *)report4, USBD_HID_COMBO_MOUSE_REPORT_LEN);

	return usbd_hid_combo_send_raw(report, sizeof(report));
}
