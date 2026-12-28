##################################################################################
#                                                                                #
#                       Example example_usbd_hid_keyboard_new                        #
#                                                                                #
##################################################################################

Description
~~~~~~~~~~~
        AmebaPro2 (RTL8735B / BW21-CBV-Kit) enumerates as a standard USB HID
        boot keyboard. The 8-byte input report is:

            byte 0 : modifier bitmap (Left Ctrl/Shift/Alt/GUI, Right ...)
            byte 1 : reserved (0)
            byte 2..7 : up to six simultaneous HID key codes

        The interrupt-OUT endpoint receives the host LED report
        (Caps Lock / Num Lock / Scroll Lock / Compose / Kana).

        This example uses the ported component/usb/usb_stack/v1.0.0 HID
        driver (originally ported from AmebaPro3) and the same Pro2 USB
        configuration as usbd_hid_new.

Setup Guide
~~~~~~~~~~~
        1. Connect the BW21-CBV-Kit USB2.0 OTG Type-C port (the one labelled
           USB, not the Debug UART port) to the host PC.
        2. Build and flash:
               cd project/realtek_amebapro2_v0_example/GCC-RELEASE
               mkdir build
               cd build
               cmake .. -G"Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=../toolchain.cmake \
                   -Dusb_stack=new -DEXAMPLE=usbd_hid_keyboard_new
               cmake --build . --target flash

Parameter Setting and Configuration
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        CONFIG_USBD_HID_KEYBOARD is set by usbd_hid_keyboard_new.cmake; do not
        also set CONFIG_USBD_HID_MOUSE in the same build.

        Console commands after enumeration:
            KEY=<mod>,<k1>[,<k2>...<k6>]
                Send a key report, hold 30 ms, then release.
                KEY=0,0x04          -> 'a'
                KEY=0x02,0x04       -> 'A' (Left Shift + a)
                KEY=0x01,0x06       -> Ctrl+C

            TYPE=<text>
                Type ASCII letters, digits and basic punctuation.
                TYPE=Hello_World

            LED
                Print the last LED report received from the host.

Result description
~~~~~~~~~~~~~~~~~~
        Serial log:
            [HIDKBD-I] INIT
            [HIDKBD-I] USBD HID keyboard demo start

        Host device manager shows "HID Keyboard Device" (Windows) or
        /dev/hidrawN bound to hid-generic (Linux). Focus a text editor and
        run TYPE=Hello to verify the input path. Toggle Caps Lock on the
        host and run LED; bit 1 (0x02) should follow the host state.

Supported List
~~~~~~~~~~~~~~
[Supported List]
        Supported : Ameba-Pro2 (RTL8735B)
        Not supported : HID host mode (see docs/02-代码与构建核查.md)
