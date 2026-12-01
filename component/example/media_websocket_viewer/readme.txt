1. Supported formats & Example selection:
    - Video format: Only supports H.264 format.
    - Audio format: PCM (16kHz) (for AV viewer).
    - Select the mode in app_example.c:
        - Video only (Default): example_websocket_viewer();
        - Video + Audio:        example_websocket_av_viewer();

2. Load the websocket viewer file. There are two choices:
2.1. Use the array to load the data from header file. (Default)
    - Video only:    htdocs.h
    - Video + Audio: htdocs_av.h
2.2. Enable the websocket macro and copy the bin file (htdocs.bin for video only, or htdocs_av.bin for video + audio) to the root directory of the SD card.
    Format the SD card as FAT32 using Windows OS.
    #define WEBSOCKET_FROM_SD

3. Apply patch and build SDK
    - cmake ../ -G"Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=../toolchain.cmake -DEXAMPLE=media_websocket_viewer
    - make -j4 flash

4. Please upgrade flash_ntz.bin
    - Regarding how to upgrade firmware, please refer to 'AN0700 Realtek AmebaPro2 application note.en.pdf'

5. Please insert SD card before boot (Required if WEBSOCKET_FROM_SD is enabled)

6. Connect to your AP
    - ATW0=SSID
    - ATW1=PASS
    - ATWC
    - ATW? (Find your IP)

7. Connect to AmebaPro2 with Google Chrome
    - http://your_ip_address/

Note: If you want to change the websocket source file, please reference the websocket viewer source file (websocket_viewer_web_source.zip).
	
