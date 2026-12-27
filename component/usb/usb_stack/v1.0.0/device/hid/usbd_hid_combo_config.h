/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Build-time identity for the combo HID device.
 *
 * Override any of these with -D... on the compiler command line, or edit the
 * defaults here. Only use a VID/PID that you own or are authorized to use;
 * presenting another vendor's VID/PID in a product is not allowed by USB-IF
 * policy and may be illegal.
 */

#ifndef USBD_HID_COMBO_CONFIG_H
#define USBD_HID_COMBO_CONFIG_H

/* USB vendor/product ID. Defaults come from the selected usb_stack hal. */
#ifndef USBD_HID_COMBO_VID
#define USBD_HID_COMBO_VID                          USB_VID
#endif

#ifndef USBD_HID_COMBO_PID
#define USBD_HID_COMBO_PID                          USB_PID
#endif

/* String descriptors. Keep each string short enough for the 255-byte limit. */
#ifndef USBD_HID_COMBO_MFG_STRING
#define USBD_HID_COMBO_MFG_STRING                   "Realtek"
#endif

#ifndef USBD_HID_COMBO_PROD_HS_STRING
#define USBD_HID_COMBO_PROD_HS_STRING               "Realtek HID Combo (HS)"
#endif

#ifndef USBD_HID_COMBO_PROD_FS_STRING
#define USBD_HID_COMBO_PROD_FS_STRING               "Realtek HID Combo (FS)"
#endif

#ifndef USBD_HID_COMBO_SN_STRING
#define USBD_HID_COMBO_SN_STRING                    "1234567890"
#endif

/* 1 = self-powered, 0 = bus-powered. */
#ifndef USBD_HID_COMBO_SELF_POWERED
#define USBD_HID_COMBO_SELF_POWERED                 1U
#endif

#endif /* USBD_HID_COMBO_CONFIG_H */
