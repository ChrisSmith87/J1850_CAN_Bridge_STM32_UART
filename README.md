# J1850_CAN_Bridge_STM32_UART

Firmware for an STM32C0 that acts as a **bidirectional J1850 VPW ↔ UART bridge**.

The C0 is not a USB device. It bit-bangs SAE J1850 VPW on GPIO and talks to a host (ESP32, PC, another MCU) over USART1 at 115200 baud. The same firmware is used on the USB-kit board, the 99–02 swap box J1850 VPW side, and the CAN-to-J1850 VPW bridge.

Built with STM32CubeMX, pure C, HAL-based. Open the folder in VS Code with the STM32Cube extension. Based on [garnerm91/J1850VPW_USB](https://github.com/garnerm91/J1850VPW_USB) and [redheadedrod/j1850](https://github.com/redheadedrod/j1850/tree/master/M2_J1850_VPW).

```
Host (ESP32 / PC)
        ▲
        │  USART1  115200 8N1
        │  PB6 TX  /  PB7 RX
        ▼
     STM32C0
        ▲
        │  bit-banged VPW
        │  PB3 TX  /  PB4 RX
        ▼
   J1850 VPW bus
```

## How the bridge works

The firmware is a translator, not a protocol stack. It does not interpret PID, source, or destination. It moves **complete J1850 frames** in both directions and wraps them in a small UART framing protocol so a host can send, receive, and enable listening.

RX forwarding is **off at boot**. Until the host enables RX mode, VPW traffic is still decoded (and CRC-checked) but is not sent out UART. TX is always available: any valid Send command is put on the bus.

### Software layers

| Layer | File | Role |
|-------|------|------|
| UART ISR + ring buffers | `serial.c` | Bytes in/out of USART1 without blocking the main loop |
| STX/ETX parser | `protocol.c` | Assembles host commands, replies with ACK/NACK |
| VPW bit-bang | `j1850vpw.c` | Pulse-width TX/RX on PB3/PB4, CRC append/check |
| Main loop | `main.c` | Drain UART, then listen on VPW |

UART RX/TX run in interrupt context into 256-byte ring buffers. VPW is **polled and blocking** in the main loop: there is no VPW interrupt. The main loop therefore looks like:

```
while (1) {
    Protocol_process();   // consume any UART commands (may transmit on VPW)
    J1850_accept();       // wait for a VPW frame or time out, maybe forward it
}
```

`J1850_accept()` waits up to ~100 µs for a Start-Of-Frame. If nothing is on the bus it returns and UART is processed again. If a frame starts, it stays in the receive path until End-Of-Data or a 20 ms frame watchdog. That means a host command (and its ACK) can sit in the UART RX buffer until the current VPW receive attempt finishes.

### UART → VPW (host transmits a J1850 frame)

This is how the STM32 puts a frame on the vehicle bus.

```
Host                    STM32                         VPW bus
 │                        │                              │
 │  02 LEN 02 <data> 03   │                              │
 │ ─────────────────────► │ USART1 RX IRQ                │
 │                        │  → RX ring buffer            │
 │                        │ Protocol_process             │
 │                        │  → CMD_SEND (0x02)           │
 │                        │ J1850_send                   │
 │                        │  append CRC                  │
 │                        │  wait IFS (~280 µs quiet)    │
 │                        │  SOF + bits + EOF on PB3     │
 │                        │ ────────────────────────────►│
 │  02 01 06 03  (ACK)    │                              │
 │ ◄───────────────────── │                              │
```

1. Host sends a framed **Send** command: J1850 payload **without** CRC, max 11 bytes.
2. USART1 RX interrupt stores each byte in the serial RX ring.
3. `Protocol_process()` parses `[STX | LEN | CMD | data… | ETX]` and dispatches `CMD_SEND`.
4. `J1850_send()` copies the payload, appends the SAE J1850 CRC, waits for inter-frame silence, then bit-bangs:
   - SOF (~200 µs active)
   - each bit as a short (64 µs) or long (128 µs) pulse on **PB3**
   - EOF (~280 µs passive)
5. On success the STM32 replies with a framed ACK. On empty payload, over-length, or TX failure it replies NACK.

Transmit is **blind** — there is no arbitration, IFR, 4X, or break. If another node is talking, this firmware still drives the bus.

### VPW → UART (bus traffic to the host)

This is how the STM32 reports frames it hears. It only happens after the host has enabled RX mode (`CMD 0x01`, data `0x01`).

```
VPW bus                   STM32                         Host
 │                          │                             │
 │  SOF + bits + EOD        │                             │
 │ ────────────────────────►│ PB4 pulse-width decode      │
 │                          │ CRC check                   │
 │                          │ if rxEnabled:               │
 │                          │  02 LEN 10 <frame+CRC> 03   │
 │                          │ USART1 TX IRQ               │
 │                          │ ───────────────────────────►│
```

1. `J1850_accept()` watches **PB4** for an active SOF pulse, then measures short/long pulses to recover bits until EOD.
2. With `check_crc = true` (as in `main.c`), a bad CRC is dropped and **not** forwarded.
3. A good frame is still sitting in the RX buffer **including the CRC byte**.
4. If `rxEnabled`, `send_to_serial()` wraps it as an unsolicited **CMD 0x10** UART frame and queues it on the TX ring. The host does not ACK these; they just appear on the UART.

Disable RX mode (`data 0x00`) to stop forwarding. The VPW receiver still runs; it just stops talking to the host.

### Control path (no VPW involved)

| Host command | STM32 action | Reply |
|--------------|--------------|-------|
| Identify `0x49` | none | `[02 02 06 4A 03]` (ACK + device id `0x4A`) |
| RX mode `0x01` | `J1850_setRxEnabled()` | framed ACK |
| Unknown / bad LEN / missing ETX | none | framed NACK |

ACK and NACK are themselves STX/ETX frames, not raw `0x06` / `0x15` bytes.

## Hardware

- STM32C0 @ 24 MHz
- USART1 @ 115200 8N1
  - **PB6** USART1_TX (to host RX)
  - **PB7** USART1_RX (from host TX)
- **PB0** LED
- **PB1** 7 V power enable for the VPW transceiver (driven high at startup)
- **PB3** J1850 VPW TX
- **PB4** J1850 VPW RX

3.3 V logic on the UART. The VPW pins go through the board’s transceiver / level shifter, not directly onto the vehicle bus.

## Serial protocol

Every message in **both** directions is binary (not ASCII):

```
[ 0x02 STX | LEN | CMD | data... | 0x03 ETX ]
```

`LEN` is the number of bytes that follow it **except** ETX: `1` (the CMD) + data bytes. There is no UART checksum; framing is STX/LEN/ETX only.

| Dir | CMD | Description | Data |
|-----|-----|-------------|------|
| → STM32 | `0x01` | RX mode | `0x01` enable, `0x00` disable. Default is off. |
| → STM32 | `0x02` | Send frame | J1850 bytes **without** CRC (1–11 bytes). CRC is appended on the wire. |
| → STM32 | `0x49` | Identify | none |
| ← STM32 | `0x06` | ACK | none, or `0x4A` after Identify |
| ← STM32 | `0x15` | NACK | none |
| ← STM32 | `0x10` | Received VPW frame | J1850 bytes **including** CRC. Unsolicited; only while RX mode is on. |

ACK example: `02 01 06 03`  
NACK example: `02 01 15 03`  
Identify reply: `02 02 06 4A 03`  
RX-mode on: `02 02 01 01 03` → `02 01 06 03`  
Send (5 payload bytes): `02 06 02 aa bb cc dd ee 03` → ACK after it is on the bus  
Bus frame to host (6 bytes incl. CRC): `02 07 10 ...crc 03`

Limits vs. the SPI v4 firmware: no arbitration, no IFR, no filters, no 4X, no break, max 11 TX data bytes / 12 RX bytes including CRC.

## Examples for an external host

Example of how to put in and out of RX mode
```c
 uint8_t BuildRxModeFrame(uint8_t *dst, uint8_t enable)
{
    dst[0] = S_STX;
    dst[1] = 0x02u;          /* LEN: CMD(1) + data(1) */
    dst[2] = CMD_RX_MODE;
    dst[3] = enable ? 0x01u : 0x00u;
    dst[4] = S_ETX;
    return 5u;
}
```
Example of a parser for a received frame
```c
void ParseRxBuffer(uint8_t *buf, uint16_t len)
{
    uint16_t i = 0;

    while (i + 3u < len)   /* need at least STX+LEN+CMD+ETX */
    {
        /* Scan for STX */
        if (buf[i] != S_STX) { i++; continue; }

        uint8_t  frameLen  = buf[i + 1u];          /* LEN field            */
        uint16_t etx_pos   = i + 2u + frameLen;    /* expected ETX offset  */

        /* Bounds check */
        if (etx_pos >= len) return;                 /* incomplete, wait     */

        /* ETX check */
        if (buf[etx_pos] != S_ETX) { i++; continue; }

        /* LEN=0 is invalid (C0 rejects it too) */
        if (frameLen == 0u) { i++; continue; }

        /* Extract CMD and data */
        uint8_t  cmd      = buf[i + 2u];
        uint8_t *data     = &buf[i + 3u];
        uint8_t  data_len = frameLen - 1u;          /* LEN minus CMD byte   */

        HandleFrame(cmd, data, data_len);           /* Do something useful with the frame   */

        i = etx_pos + 1u;   /* advance past the ETX */
    }
}
```
Example of how to transmit
```c
uint8_t CalCmd_BuildSendFrame(uint8_t *dst, const uint8_t *j1850_data, uint8_t data_len)
{
    uint8_t i = 0;
    dst[i++] = S_STX;
    dst[i++] = 1u + data_len;   /* LEN: CMD(1) + data */
    dst[i++] = CMD_SEND;
    for (uint8_t d = 0; d < data_len; d++) dst[i++] = j1850_data[d];
    dst[i++] = S_ETX;
    return i;
}

```

On the host, `HandleFrame` should treat `cmd == 0x10` as a VPW frame (data includes CRC), `0x06` as ACK, and `0x15` as NACK. A ready-made ESP32 driver is in `esp32/`.

## Credit
A significant amount of the code is based on redheadedrod's J1850VPW firmware: https://github.com/redheadedrod/j1850/tree/master/M2_J1850_VPW

## Repository layout
```
Core/                       firmware source (serial.c, protocol.c, j1850vpw.c, CubeMX files)
CMakeLists.txt              VS Code / CMake build (user sources live here)
CMakePresets.json           Debug / Release presets
cmake/                      CubeMX-style toolchain and generated source lists
J1850VPW_STM32_UART.ioc     CubeMX configuration (USART1 115200 8N1, 24 MHz)
esp32/                      ESP32 driver (J1850Uart), example sketch and PC test: see esp32/README.md
```

## Setting up the project in VS Code (STM32Cube extension)
1. Install the **STM32Cube** extension pack (and its CMake / Ninja / GNU tools bundles if it asks).
2. **File → Open Folder…** and pick this repository root. The folder must contain `CMakeLists.txt`.
3. Select the **Debug** (or **Release**) CMake preset when prompted.
4. If the extension offers **Set Up STM32Cube project(s)**, accept it. Target device is `STM32C031K6Ux`.
5. Build from the STM32Cube / CMake view. Output is `build/Debug/J1850VPW_STM32_UART.elf`.

Add new `.c` files under **Add user sources here** in the root `CMakeLists.txt`. Do not put them only in `cmake/stm32cubemx/CMakeLists.txt`; CubeMX overwrites that file on regenerate.

To change pins or clocks, open `J1850VPW_STM32_UART.ioc` in standalone **STM32CubeMX**, keep **Project Manager → Toolchain/IDE** set to **CMake**, and click **GENERATE CODE**. Check that USART1 is still **115200** baud. Generation keeps `USER CODE` in `main.c` and does not touch `serial.c`, `protocol.c` or `j1850vpw.c`. After regenerating, confirm those three files are still listed in the root `CMakeLists.txt`.

The rev C/D PCBs don't wire the STM32's UART to the ESP32 (they use the SPI firmware). This firmware suits rev A/B boards or a devkit wired by hand.
