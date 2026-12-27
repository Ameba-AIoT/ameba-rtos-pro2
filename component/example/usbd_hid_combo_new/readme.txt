##################################################################################
#                                                                                #
#                        Example example_usbd_hid_combo_new                         #
#                                                                                #
##################################################################################

Description
~~~~~~~~~~~
        AmebaPro2 (RTL8735B / BW21-CBV-Kit) enumerates as one HID interface
        that exposes both a keyboard and a mouse:

            Report ID 1: keyboard
                input : [0x01, modifier, reserved, key1..key6]  (9 bytes)
                output: [0x01, led_bitmap]                      (2 bytes)
            Report ID 2: mouse
                input : [0x02, buttons, x, y, wheel]            (5 bytes)

        One interrupt-IN endpoint carries both report types; the host
        dispatches them by Report ID. One interrupt-OUT endpoint receives
        the keyboard LED output report.

Setup Guide
~~~~~~~~~~~
        1. Connect the BW21-CBV-Kit USB2.0 OTG Type-C port (not the Debug
           UART port) to the host PC.
        2. Build and flash:
               cd project/realtek_amebapro2_v0_example/GCC-RELEASE
               mkdir build
               cd build
               cmake .. -G"Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=../toolchain.cmake \
                   -Dusb_stack=new -DEXAMPLE=usbd_hid_combo_new
               cmake --build . --target flash

Parameter Setting and Configuration
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        No menuconfig option is needed. CONFIG_USBD_HID_COMBO is set by
        usbd_hid_combo_new.cmake for application code that wants to detect the
        selected example.

        Console commands after enumeration:
            KEY=<mod>,<k1>[,<k2>...<k6>]
                KEY=0,0x04          -> 'a'
                KEY=0x02,0x04       -> 'A'
                KEY=0x01,0x06       -> Ctrl+C

            TYPE=<text>
                TYPE=Hello_World

            MOUSE=<left>,<right>,<middle>,<x>,<y>,<wheel>
                MOUSE=0,0,0,50,0,0   -> move right 50
                MOUSE=1,0,0,0,0,0    -> left button press
                MOUSE=0,0,0,0,0,0    -> release all

            LED
                Print the last keyboard LED report.

            IDENT
                Print the current VID/PID and strings.
            IDENT=<vid>,<pid>
                Change VID/PID at runtime and restart USB; the host re-enumerates.

Result description
~~~~~~~~~~~~~~~~~~
        Serial log:
            [HIDC-I] INIT
            [HIDC-I] USBD HID combo demo start
            [HIDC-I] ATTACHED

        Windows device manager shows both "HID Keyboard Device" and
        "HID-compliant mouse" for the same USB device (VID 0BDA, PID 8006).
        Linux binds hid-generic and creates input/hidraw nodes; evtest
        shows KEY_* and REL_X/REL_Y events from the same interface.

Supported List
~~~~~~~~~~~~~~
[Supported List]
        Supported : Ameba-Pro2 (RTL8735B)
        Not supported : HID host mode
