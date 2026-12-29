# AI Glass Master (`ai_glass_master`) & Slave (`ai_glass`) User Guide

## 1. System Overview

- **Master (`scenario/ai_glass_master`)**: Simulates the Bluetooth/Host MCU on an AmebaPro2 EVB. Accepts `AT+...` commands from the PC console (TeraTerm), controls the Slave's power via `CHIP_EN` (`PD_18`), sends UART opcode packets to the Slave, and receives responses/files back over UART.
- **Slave (`scenario/ai_glass`)**: Runs on the target AI Glass AmebaPro2 board. Handles camera capture (12M Lifetime Snapshot, AI Snapshot, MP4 Video Recording, Audio Recording, RTSP/Live Streaming), G-sensor/IMU, eMMC/RAM filesystem, Wi-Fi SoftAP/STA HTTPS file server, and OTA upgrades.

---

## 2. Hardware Pin & UART Setup

### Wiring Between Master EVB and Slave EVB

| Function | Master EVB (`ai_glass_master`) | Slave EVB (`ai_glass`) | Notes |
|---|---|---|---|
| **Data UART TX** | **`PA_2`** | **`PA_3` (RX)** | Cross-connect Master TX to Slave RX |
| **Data UART RX** | **`PA_3`** | **`PA_2` (TX)** | Cross-connect Master RX to Slave TX |
| **Slave Power Enable** | **`PD_18` (GPIO Output)** | **`CHIP_EN`** | Master sets HIGH (`1`) to boot Slave, LOW (`0`) to power off |
| **Ground** | **`GND`** | **`GND`** | Common ground required |

![2-Board Connection](./2board_connection.jpg)

### Baudrate Configuration

| Port | Baudrate | Data / Parity / Stop | Config Location |
|---|---|---|---|
| **Log UART (TeraTerm Console)** | **`3000000` (3 Mbps)** | `8-N-1` | `main.c` (`UART_LOG_BAUDRATE`) |
| **Inter-Board Data UART (`PA_2` / `PA_3`)** | **`2000000` (2 Mbps)** | `8-N-1` | `ai_glass_initialize.c` (`UART_BAUDRATE`) |

---

## 3. Build Commands

In `ameba-rtos-pro2/project/realtek_amebapro2_v0_example/GCC-RELEASE/build`:

### Build Master (`ai_glass_master`)
```bash
cmake .. -G"Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=../toolchain.cmake -DSCENARIO=ai_glass_master
make flash -j8
```

### Build Slave (`ai_glass`)
```bash
cmake .. -G"Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=../toolchain.cmake -DSCENARIO=ai_glass -DVERSION=0.0.0.1
make flash -j8
```

---

## 4. Power & Boot Handshake Flow (`PD_18` Auto Power Management)

1. **Master Initial Boot / Reset**:
   - Master boots, mounts SD card (`sd:/`), initializes Data UART (`PA_2`/`PA_3` @ 2 Mbps), and sets `PD_18 = HIGH` to boot Slave.
   - Slave boots and sends `UART_TX_OPC_RESP_POWER_ON` (`0x8401`).
   - Master automatically sends `AT+QINFO` (`0x8400`) to sync buffer size, firmware version, and ISP exposure/gain parameters.
   - Once `0x8400` response is received, Master automatically sends `AT+POWERDOWN` (`0x8402`).
   - When Slave replies `0x00` (`AI_GLASS_CMD_COMPLETE`), Master sets `PD_18 = LOW` to save power.

2. **When User Sends Any `AT+...` Command on Master**:
   - Every command calls `slave_chip_enable_high()`.
   - If Slave was powered off (`PD_18 == 0`), Master drives `PD_18 = HIGH`, waits for Slave to send `POWER_ON` (`0x8401`) $\rightarrow$ auto-runs `QUERY_INFO` (`0x8400`), and then immediately executes your command.
   - If Slave was already on (`PD_18 == 1`), Master keeps `PD_18 = HIGH` and sends the command immediately.

---

## 5. Master AT Command Reference (`atcmd_single_cmd.c`)

| Master AT Command | UART Opcode | Description & Parameters |
|---|---|---|
| `AT+QINFO` | `0x8400` | Query Slave buffer size, FW version, and ISP exposure/gain *(Auto-called on Slave boot)* |
| `AT+POWERDOWN` | `0x8402` | Request Slave power down; sets `PD_18 = LOW` when Slave replies `0x00` *(Auto-retried after 5s if Slave replies `0x04` BUSY)* |
| `AT+POWERSTAT` | `0x8403` | Get Slave power & Wi-Fi status (`UART_PWR_NORMAL`, `UART_PWR_APON`, `UART_PWR_HTTP_CONN`) |
| `AT+WLSOCINFO=<type>,...` | `0x8404` | Update default media params (`1`=Snapshot, `2`=Record, `3`=Record duration) |
| `AT+SETGPS` | `0x8405` | Sync GPS UTC timestamp & coordinates to Slave |
| `AT+SNAP=0` | `0x8406` | **Lifetime Snapshot (12M High-Res)**: Saves `PICTURE_...jpg` to Slave eMMC, then auto-powers down Slave |
| `AT+SNAP=1` | `0x8406` | **AI Snapshot**: Takes snapshot to Slave RAM disk $\rightarrow$ auto gets filename/size (`0x8407`) $\rightarrow$ auto downloads via sliding window (`0x8413`) to Master `sd:/ai_snapshot_<ts>_<idx>.jpg` $\rightarrow$ auto stops transfer (`0x8409`) $\rightarrow$ auto powers down Slave (`0x8402`) |
| `AT+GETPICINFO` | `0x8407` | Get AI snapshot filename and size from Slave *(Auto-called in `AT+SNAP=1`)* |
| `AT+GETPICDATA` | `0x8413` | Download AI snapshot via sliding window *(Auto-called in `AT+SNAP=1`)* |
| `AT+STOPPICDATA` | `0x8409` | Stop picture data transfer *(Auto-called in `AT+SNAP=1`)* |
| `AT+RECSTART` | `0x840A` | Start MP4 video recording on Slave eMMC |
| `AT+RECSTOP` | `0x840D` | Stop MP4 video recording $\rightarrow$ auto-powers down Slave after save completes |
| `AT+ARECSTART` | `0x841C` | Start audio-only recording on Slave |
| `AT+ARECSTOP` | `0x841D` | Stop audio-only recording on Slave |
| `AT+FILENUM` | `0x840E` | Query total `.jpg` and `.mp4` file counts on Slave eMMC |
| `AT+DISKINFO` | `0x8411` | Query Slave eMMC used / total storage space (in KB) |
| `AT+DELETEFILE=<filename>` | `0x840F` | Delete a specific file on Slave (e.g. `AT+DELETEFILE=PICTURE_0_0_19800106_000146.jpg`) |
| `AT+DELETEALL` | `0x8410` | Format / delete all media files on Slave eMMC |
| `AT+SETAPMODE=<mode>` | `0x8412` | Set Slave Wi-Fi SoftAP mode (`1`=AP On, `3`=AP RTSP On, `0`=AP Off) |
| `AT+SETSTAMODE=<mode>,<ssid_len>,<ssid>,<sec>,<ch>,<pwd_len>,<pwd>` | `0x8416` | Set Slave Wi-Fi STA mode (`1`=STA On, `4`=STA RTSP On, `0`=STA Off) |
| `AT+RTSPLIVESTART=<type>,<res>,<w>,<h>,<fps>,<bps>,<minQp>,<maxQp>,<rot>,<rc>,<aud>` | `0x841A` | Start Wi-Fi RTSP live streaming on Slave |
| `AT+RTSPLIVESTOP` | `0x841B` | Stop Wi-Fi RTSP live streaming on Slave |
| `AT+BTLIVESTART=<type>,<res>,<w>,<h>,<fps>,<bps>,<minQp>,<maxQp>,<rot>,<rc>,<aud>` | `0x8417` | Start UART live streaming from Slave to Master |
| `AT+BTLIVESTOP` | `0x8418` | Stop UART live streaming |
| `AT+OTAUPGRADE=<type>,<v0>,<v1>,<v2>,<v3>` | `0x8430` | Trigger OTA upgrade on Slave (e.g. `AT+OTAUPGRADE=2,0,0,0,1` for Wi-Fi OTA) |
| `AT+OTACANCEL` | `0x0636` | Cancel ongoing OTA upgrade on Slave |
| `AT+OTAROLLBACK` | `0x8415` | Clear OTA signature and rollback Slave to previous Wi-Fi firmware |
| `AT+BTOTAUPGRADE` | `0x0631` | Start BT SoC firmware upgrade transfer from Slave to Master |
| `AT+GSENSORCFG=<mode>` | `0x841F` | Query Slave hardware parameters (`1`=CameraConfig/IMU, `2`=Wi-Fi MAC, `3`=Sensor/Storage status bitmask) |

---

## 6. Step-by-Step Workflow Examples

### Example 1: Lifetime Snapshot (12M Photo Saved to Slave eMMC)
```text
AT+SNAP=0
```
**Flow**:
1. Master sets `PD_18 = HIGH` $\rightarrow$ Slave boots & syncs `QUERY_INFO` (`0x8400`).
2. Master sends `0x8406` (`mode = 0`).
3. Slave captures 12M photo, saves `PICTURE_0_0_...jpg` to eMMC, updates `FileExtensionCount.json`, and replies `0x8406` (`result = 0x00`).
4. Master automatically sends `AT+POWERDOWN` (`0x8402`) and sets `PD_18 = LOW`.

---

### Example 2: AI Snapshot (Auto-Downloaded Over UART to Master SD Card)
```text
AT+SNAP=1
```
**Flow**:
1. Master wakes Slave (`PD_18 = HIGH`) and sends `0x8406` (`mode = 1`).
2. Slave captures AI snapshot (`ai_snapshot.jpg`) to RAM disk and replies `0x8406` (`result = 0x00`).
3. Master automatically sends `0x8407` (`fCMDGETFNAME`) $\rightarrow$ Slave returns file size (e.g., `38154` bytes).
4. Master automatically sends `0x8413` (`fCMDGETPICDATASL`) $\rightarrow$ Slave streams packets via sliding window, Master ACKs (`0x8414`) and saves to `sd:/ai_snapshot_<timestamp>_<idx>.jpg`.
5. On final packet (`FIN`), Master automatically sends `0x8409` (`fCMDSTOPPIC`) $\rightarrow$ `0x8402` (`fCMDPOWERDOWN`) and sets `PD_18 = LOW`.

---

### Example 3: Video Recording to Slave eMMC
```text
# 1. Start recording
AT+RECSTART

# 2. Stop recording (after desired duration)
AT+RECSTOP
```
**Flow**:
- Slave records H.264 + AAC + Gyro metadata into `.mp4` on eMMC.
- When `AT+RECSTOP` completes (`0x840D` response), Master automatically powers down Slave (`0x8402` $\rightarrow$ `PD_18 = LOW`).

---

### Example 4: Wi-Fi (SoftAP or STA Mode) + HTTPS Media Download & Wi-Fi OTA
```text
# 1. Enable Slave Wi-Fi (SoftAP mode OR STA mode)
# Option A (SoftAP mode, Slave IP is 192.168.43.1):
AT+SETAPMODE=1

# Option B (STA mode, connects to <SSID> with <PASSWORD>):
AT+SETSTAMODE=1,<ssid_len>,<SSID>,0x00400004,0,<pwd_len>,<PASSWORD>
```
Once Slave Wi-Fi is active (`<SLAVE_IP>`, e.g. `192.168.43.1` in SoftAP mode or DHCP IP in STA mode):
- **Get file list (Browser / curl)**:
  ```bash
  curl.exe -k "https://<SLAVE_IP>:8080/media-list"
  ```
- **Download photo or MP4 (Browser / curl)**:
  Open `https://<SLAVE_IP>:8080/media/VIDEO_0_0_19800106_000001.mp4` in browser, or:
  ```bash
  curl.exe -k -O "https://<SLAVE_IP>:8080/media/VIDEO_0_0_19800106_000001.mp4"
  ```
- **Upload Wi-Fi OTA image to Slave Heap & Trigger Upgrade**:
  ```bash
  curl.exe -k -v -X POST -F "wifi_version=wifi_ota_vx.x.x.x.bin" -F "file=@wifi_ota_vx.x.x.x.bin;type=application/octet-stream" "https://<SLAVE_IP>:8080/save-wifi-ota"
  ```
  Then on Master TeraTerm, start the OTA flash (`type=2` for Wi-Fi OTA, version `x.x.x.x`):
  ```text
  AT+OTAUPGRADE=2,x,x,x,x
  ```
  *(For other OTA modes such as Bootloader, BT, NN, and ISP_IQ, refer to the [AI Glass OTA Documentation](https://ameba-doc-ai-glass-doc.readthedocs-hosted.com/en/latest/AI%20glass%20applications/AI%20glass%20applications.html#over-the-air-ota-firmware-update).)*
- **Disable Slave Wi-Fi (SoftAP or STA mode)**:
  ```text
  # Option A (Disable SoftAP mode):
  AT+SETAPMODE=0

  # Option B (Disable STA mode):
  AT+SETSTAMODE=0
  ```

---

### Example 5: Check Slave Hardware & Sensor Status (`AT+GSENSORCFG`)
```text
# Mode 1: Dump CameraConfig & Fisheye/IMU calibration parameters
AT+GSENSORCFG=1

# Mode 2: Read Slave Wi-Fi MAC address from eFuse (0x11A)
AT+GSENSORCFG=2

# Mode 3: Read combined sensor status bitmask
# Bit 0 (0x01) = Camera, Bit 1 (0x02) = G-Sensor, Bit 2 (0x04) = Storage (e.g. 0x07 = all 3 OK)
AT+GSENSORCFG=3
```

---

### Example 6: Wi-Fi RTSP Live Streaming
```text
# 1. Enable Slave Wi-Fi RTSP mode (SoftAP mode = 3, or STA mode = 4)
# Option A (SoftAP RTSP mode):
AT+SETAPMODE=3

# Option B (STA RTSP mode):
AT+SETSTAMODE=4,<ssid_len>,<SSID>,0x00400004,0,<pwd_len>,<PASSWORD>

# 2. Start RTSP live streaming on Slave
# Format: AT+RTSPLIVESTART=<type>,<res>,<w>,<h>,<fps>,<bps>,<minQp>,<maxQp>,<rot>,<rc>,<aud>
# Example (H264=1, res=5, 1280x720, 30fps, 2Mbps, minQp=25, maxQp=42, rot=0, rc=2, AAC=0):
AT+RTSPLIVESTART=1,5,1280,720,30,2097152,25,42,0,2,0

# 3. Open RTSP stream in VLC / FFplay on PC or Phone:
#    rtsp://<SLAVE_IP>:554

# 4. Stop RTSP live streaming
AT+RTSPLIVESTOP
```

---

### Example 7: BT / UART Live Streaming (`AT+BTLIVESTART` / `AT+BTLIVESTOP`)
```text
# 1. Start UART/BT live streaming from Slave to Master
# Format: AT+BTLIVESTART=<type>,<res>,<w>,<h>,<fps>,<bps>,<minQp>,<maxQp>,<rot>,<rc>,<aud>
# Example (H264=1, res=5, 1280x720, 30fps, 2Mbps, minQp=25, maxQp=42, rot=0, rc=2, Opus=1):
AT+BTLIVESTART=1,5,1280,720,30,2097152,25,42,0,2,1

# 2. Stop UART/BT live streaming
AT+BTLIVESTOP
```
> **Note**: In BT / UART live streaming (`0x8417`), video and audio chunks are sent over the 2 Mbps UART link to the BT/Master chip (`0x8419`). To maintain good streaming quality without frame drops or latency, the BT chip must forward/push the received packets quickly to the endpoint (phone/app). For higher-bitrate or higher-resolution streaming, use **Wi-Fi RTSP Live Streaming (`AT+RTSPLIVESTART`)** instead.

---

### Example 8: BT Firmware OTA Upgrade (`type=4`)
1. Enable Wi-Fi on Slave (`AT+SETAPMODE=1` or `AT+SETSTAMODE=1,...`) and upload the BT OTA binary to the Slave's `/save-bt-ota` endpoint:
   ```bash
   curl.exe -k -v -X POST -F "bt_version=x.x.x.x" -F "file=@bt_ota_vx.x.x.x.bin;type=application/octet-stream" "https://<SLAVE_IP>:8080/save-bt-ota"
   ```
2. On Master TeraTerm, trigger BT OTA (`type=4`, version `x.x.x.x`):
   ```text
   AT+OTAUPGRADE=4,x,x,x,x
   ```
**Flow**:
- Master sends `0x8430` (`type=4`).
- Slave replies `0x8430` (`0x00`), then sends `0x0631` (`UART_TX_OPC_CMD_START_BT_SOC_FW_UPGRADE`) to Master.
- Master automatically replies `0x0631` (`ai_glass_get_bt_ota_start_resp`) and opens `sd:/bt_ota_v1.0.0.0.bin`.
- Slave turns off Wi-Fi and transfers the BT firmware over UART in 960-byte packets (`0x0632`) with progress updates (`0x0635`).
- When transfer completes, Slave sends `0x0633` (`UART_TX_OPC_CMD_FINISH_BT_SOC_FW_UPGRADE`), and Master closes the file and automatically powers down Slave (`0x8402` $\rightarrow$ `PD_18 = LOW`).

---

## 7. UART Binary Wire Protocol Specification (For Porting Master to Other BT Chips)

*(Reference: [AI Glass Documentation - Transfer Data Format](https://ameba-doc-ai-glass-doc.readthedocs-hosted.com/en/latest/AI%20glass%20applications/AI%20glass%20applications.html#transfer-data-format))*

If you are implementing the Master on an external MCU / Bluetooth SoC (e.g. ESP32, Nordic nRF52/nRF53, RTL8773, STM32) without using `libcommonbasics.a`, follow these 4 wire protocol rules:

### Rule 1: Command & Response Packet Format (Little-Endian)
Every UART frame sent between Master and Slave has the following binary structure:

```text
+------------+------------+--------------------+----------------+-------------------+------------+
| Byte 0     | Byte 1     | Byte 2..3 (LE)     | Byte 4..5 (LE) | Byte 6..(N-2)     | Byte N-1   |
+------------+------------+--------------------+----------------+-------------------+------------+
| sync_word  | seq_number | length             | opcode         | payload           | checksum   |
| 0xAA       | 0x01~0xFF  | 2 + payload_len    | e.g. 0x8406    | data_buf[...]     | 2's compl. |
+------------+------------+--------------------+----------------+-------------------+------------+
```
- **`sync_word` (1B)**: Always **`0xAA`**.
- **`seq_number` (1B)**: Incrementing sequence counter (`1` ~ `255`).
- **`length` (2B, Little-Endian)**: `2 + payload_len` (total length of `opcode` + `payload` combined).
- **`opcode` (2B, Little-Endian)**: Command or response opcode (e.g. `0x8406` is sent on wire as `0x06 0x84`).
- **`payload` (`length - 2` Bytes)**: Command parameters or response data (see `atcmd_single_cmd.c` and `ai_glass_initialize.c` for payload fields of each opcode).
- **`checksum` (1B)**: Two's complement checksum calculated **starting from `seq_number` (`Byte 1`) through the end of `payload`** (excluding `sync_word` `0xAA`).

### Rule 2: Checksum Calculation Formula (`app_util_calc_checksum`)
Sum all bytes **starting from `seq_number` (`Byte 1`, excluding `0xAA`)** through the last byte of `payload`, then take the 8-bit two's complement (`~sum + 1`):

```c
// Pass pointer starting at Byte 1 (&pkt[1], i.e. seq_number) and length = (3 + pkt_length)
uint8_t calc_uart_checksum(const uint8_t *pkt_from_seq, size_t len_from_seq)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < len_from_seq; i++) {
        sum += pkt_from_seq[i];
    }
    return (uint8_t)(~sum + 1);
}
```
*(Example: For `0xAA 0x17 0x02 0x00 0x15 0x84`, sum from `seq_number` = `0x17 + 0x02 + 0x00 + 0x15 + 0x84 = 0xB2`, checksum = `~0xB2 + 1 = 0x4E`.)*

### Rule 3: Two-Stage Handshake & 10-Byte ACK Frame (`opcode = 0x0000`)
For normal commands (`is_no_ack == false`):
1. When **Master sends a Command (`0x84xx`)**, Slave immediately replies with a **10-byte ACK frame (`opcode = 0x0000`)**, and then sends the **Response frame (`0x84xx`)** after executing the command.
2. When **Slave sends a Response frame (`0x84xx` / `0x063x`)**, **Master MUST immediately reply with a 10-byte ACK frame (`opcode = 0x0000`)** within 500ms (otherwise Slave will retry sending the response up to 3 times).

**10-Byte ACK Frame Layout (`opcode = 0x0000`)**:
```text
+--------+---------+-----------+-----------+--------+-------------------+----------+
| Byte 0 | Byte 1  | Byte 2..3 | Byte 4..5 | Byte 6 | Byte 7..8 (LE)    | Byte 9   |
+--------+---------+-----------+-----------+--------+-------------------+----------+
| 0xAA   | seq_num | 0x05 0x00 | 0x00 0x00 | status | recv_opcode       | checksum |
+--------+---------+-----------+-----------+--------+-------------------+----------+
```
- **`Byte 2..3` (`length`)**: `0x05 0x00` (`5` bytes = 2B opcode `0x0000` + 1B `status` + 2B `recv_opcode`).
- **`Byte 4..5` (`opcode`)**: `0x00 0x00` (`UART_OPC_ACK`).
- **`Byte 6` (`status`)**: `0x00` (`AI_GLASS_CMD_COMPLETE` = OK).
- **`Byte 7..8` (`recv_opcode`, Little-Endian)**: The opcode being acknowledged (e.g., `0x06 0x84` when acknowledging `0x8406`).
- **`Byte 9` (`checksum`)**: `calc_uart_checksum(&ack_pkt[1], 8)` (from `seq_num` through `recv_opcode`).

### Rule 4: AI Snapshot Sliding Window Transfer (`0x8413` & `0x8414`)
Sliding window packets (`0x8413` Data and `0x8414` SACK) have `is_no_ack = true` (they do **not** use the `0x0000` ACK frame; they use `0x8414` directly):

1. **Master Requests Picture Data (`opcode = 0x8413`, 14-byte payload)**:
   - `foffset` (`uint32_t`, 4B LE): `0`
   - `flength` (`uint32_t`, 4B LE): Image byte size from `0x8407`
   - `start_seq` (`uint32_t`, 4B LE): `0`
   - `window_size` (`uint16_t`, 2B LE): e.g. `8`
2. **Slave Sends Picture Data Chunks (`opcode = 0x8413`)**:
   - `seq_num` (`uint32_t`, 4B LE): Packet sequence number (`0, 1, 2, ...`)
   - `packet_label` (`uint8_t`, 1B): Bit 0 (`0x01`) is set to `1` on the **final packet** of the image
   - `reserve` (3B): `0x00 0x00 0x00`
   - `data_length` (`uint16_t`, 2B LE): Number of JPEG bytes in this chunk
   - `jpeg_data` (`data_length` Bytes): Raw JPEG chunk bytes
3. **Master Replies with Sliding Window ACK (`opcode = 0x8414`, 7-byte payload)**:
   - `expected_next_seq_num` (`uint32_t`, 4B LE): `seq_num + 1`
   - `window_size` (`uint16_t`, 2B LE): e.g. `8`
   - `ack_label` (`uint8_t`, 1B): Same as `packet_label`, or `packet_label | 0x02` (`FIN = 1`) when acknowledging the final packet (`packet_label & 0x01`)




