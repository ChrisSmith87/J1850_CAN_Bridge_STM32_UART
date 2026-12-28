# J1850_CAN_Bridge_STM32_UART

Firmware for an STM32C031 or STM32G030/G031/G041 that acts as a **bidirectional J1850 VPW ↔ UART bridge**.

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

RX forwarding is **on at boot**. VPW traffic is decoded, CRC-checked, and sent out UART without a host enable command. TX is always available: any valid Send command is put on the bus. While RX mode is on, a successful transmit is also echoed back to the host as an RX frame. The host can still send RX mode `0x00` to stop forwarding.

The STM32 runs at **48 MHz** so 4X pulse widths can be measured reliably. Receive speed is detected from the SOF pulse on every frame, so a node that powers up on a bus already at 4X can still decode.

### Software layers

| Layer | File | Role |
|-------|------|------|
| UART ISR + ring buffers | `serial.c` | Bytes in/out of USART1 without blocking the main loop |
| STX/ETX parser | `protocol.c` | Assembles host commands, replies with ACK/NACK |
| VPW timing | `j1850vpw.c` | TIM3 capture RX on PB4, TIM1 compare TX on PB3, CRC append/check |
| Main loop | `main.c` | Drain UART, then listen on VPW |

UART RX/TX run in a thin USART ISR into 256-byte ring buffers. VPW edges are timestamped in hardware: TIM3 captures both edges on PB4, and TIM1 output-compare drives PB3. Decode and the main-loop API stay blocking. The main loop therefore looks like:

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
 │  02 LEN 02 flags<data> 03 │                           │
 │ ─────────────────────► │ USART1 RX IRQ                │
 │                        │  → RX ring buffer            │
 │                        │ Protocol_process             │
 │                        │  → CMD_SEND (0x02)           │
 │                        │ J1850_send                   │
 │                        │  append CRC                  │
 │                        │  wait IFS                    │
 │                        │  SOF + bits + EOF on PB3     │
 │                        │ ────────────────────────────►│
 │  02 LEN 10 flags<frame+CRC> 03   (echo, if RX on)     │
 │ ◄───────────────────── │                              │
 │  02 01 06 03  (ACK)    │                              │
 │ ◄───────────────────── │                              │
```

1. Host sends a framed **Send** command: flags byte, then J1850 payload **without** CRC, max 11 bytes.
2. USART1 RX interrupt stores each byte in the serial RX ring.
3. `Protocol_process()` parses `[STX | LEN | CMD | data… | ETX]` and dispatches `CMD_SEND`.
4. `J1850_send()` reads the speed from the flags, copies the payload, appends the SAE J1850 CRC, waits for inter-frame silence, then drives PB3 from TIM1 compare at 1X or 4X:
   - 1X: SOF 200 µs, short 64 µs, long 128 µs, EOF 280 µs
   - 4X: SOF 50 µs, short 16 µs, long 32 µs, EOF 70 µs
5. If RX mode is on, the STM32 echoes the transmitted frame (data + CRC) as `CMD 0x10` with the `OWN` flag set.
6. On success the STM32 replies with a framed ACK. On missing flags, empty payload, over-length, or TX failure it replies NACK.

Transmit waits for IFS, then arbitrates bit by bit. A `0` is dominant. If this node releases the bus and another node is still driving, it stops, waits for the bus to go idle, and retries for up to 100 ms. A missing echo is retried a few times. If arbitration or the bus still fails, the host gets NACK. There is no IFR or break.

### VPW → UART (bus traffic to the host)

This is how the STM32 reports frames it hears. RX mode is on by default. The host can turn it off with `CMD 0x01`, data `0x00`, and back on with data `0x01`.

```
VPW bus                   STM32                         Host
 │                          │                             │
 │  SOF + bits + EOD        │                             │
 │ ────────────────────────►│ PB4 pulse-width decode      │
 │                          │ CRC check                   │
 │                          │ if rxEnabled:               │
 │                          │  02 LEN 10 flags<frame+CRC> 03 │
 │                          │ USART1 TX IRQ               │
 │                          │ ───────────────────────────►│
```

1. TIM3 captures both edges on **PB4** and stores 1 µs timestamps. `J1850_accept()` classifies speed from the SOF width: 1X SOF is 163–239 µs, 4X SOF is 41–61 µs.
2. It then measures short/long pulses from those captured timestamps with the matching 1X or 4X windows until EOD. UART interrupts cannot stretch the measured width.
3. With `check_crc = true` (as in `main.c`), a bad CRC is dropped and **not** forwarded.
4. A good frame is still sitting in the RX buffer **including the CRC byte**.
5. If `rxEnabled`, `send_to_serial()` wraps it as an unsolicited **CMD 0x10** UART frame: flags byte, then the J1850 bytes including CRC. The host does not ACK these; they just appear on the UART.

Disable RX mode (`data 0x00`) to stop forwarding, including TX echoes. The VPW receiver still runs; it just stops talking to the host.

### Control path (no VPW involved)

| Host command | STM32 action | Reply |
|--------------|--------------|-------|
| Identify `0x49` | none | `[02 02 06 4B 03]` (ACK + device id `0x4B`) |
| RX mode `0x01` | `J1850_setRxEnabled()` | framed ACK |
| Unknown / bad LEN / missing ETX | none | framed NACK |

Identify is the host’s startup check. It does not touch the VPW bus. The host sends `02 01 49 03` and expects `02 02 06 4B 03`. That reply means the STM32 is running, the UART link works, and the device is this firmware. The id `0x4B` is specific to the current protocol, which puts a flags byte on every Send and RX frame. An older build answered `0x4A` and did not use that flags byte, so a host can refuse a mismatched STM32 before it enables RX or sends frames.

ACK and NACK are themselves STX/ETX frames, not raw `0x06` / `0x15` bytes.

## Hardware

- STM32C031x6, or STM32G030x8 / G031x8 / G041x8 (same pinout), @ 48 MHz
- USART1 @ 115200 8N1
  - **PB6** `STM_TX` USART1_TX (to host RX)
  - **PB7** `STM_RX` USART1_RX (from host TX)
- **PB0** `LED_J1850_Activity`, on while VPW traffic is seen, off after 50 ms idle
- **PB1** `BUS_WAKE` input with pull-down, idle low. Wake from VPW or CAN is not implemented yet
- **PB5** `PWR_EN`, driven high while the STM32 is running so the J1850 transceiver is powered
- **PB3** `VPW_TX` (`TIM1_CH2` output compare)
- **PB4** `VPW_RX` (`TIM3_CH1` input capture)
- Unused pins are inputs with pull-down: PB2, PB8, PB9, PC6, PC14, PC15, PA0–PA3, PA5–PA12, PA15. SWD PA13/PA14 and NRST are left alone.

3.3 V logic on the UART. The VPW pins go through the board’s transceiver / level shifter, not directly onto the vehicle bus.

## Serial protocol

Every message in **both** directions is binary (not ASCII):

```
[ 0x02 STX | LEN | CMD | data... | 0x03 ETX ]
```

`LEN` is the number of bytes that follow it **except** ETX: `1` (the CMD) + data bytes. There is no UART checksum; framing is STX/LEN/ETX only.

| Dir | CMD | Description | Data |
|-----|-----|-------------|------|
| → STM32 | `0x01` | RX mode | `0x01` enable, `0x00` disable. Default is on. |
| → STM32 | `0x02` | Send frame | flags byte, then J1850 bytes **without** CRC (1–11 bytes). CRC is appended on the wire. |
| → STM32 | `0x49` | Identify | none. Startup check: confirms the STM32 is present and is this firmware. Reply is ACK + `0x4B`. |
| ← STM32 | `0x06` | ACK | none, or `0x4B` after Identify |
| ← STM32 | `0x15` | NACK | none |
| ← STM32 | `0x10` | Received VPW frame | flags byte, then J1850 bytes **including** CRC. Unsolicited; only while RX mode is on. Also used to echo a successful transmit. |

### Flags byte

Every Send and every `0x10` RX report starts with one flags byte. The J1850 payload follows it. The flags never go on the VPW bus.

| Bit | Mask | RX / echo | TX |
|-----|------|-----------|----|
| 0 | `0x01` | CRC OK | unused, send `0` |
| 1 | `0x02` | reserved (IFR) | unused |
| 4 | `0x10` | own transmit echo | unused |
| 5 | `0x20` | received at 4X | transmit at 4X |
| 6 | `0x40` | speed detected from SOF | follow last confirmed bus speed |
| 7 | `0x80` | reserved (decode error) | unused |

`0x20` clear means 1X. On TX, `0x40` sends at the last speed confirmed by a good RX or a successful TX; if none yet, 1X is used. `0x40` overrides `0x20`.

### TX path

Host → STM32 Send:

```
02 LEN 02 FLAGS <J1850 bytes without CRC> 03
```

`LEN` = 1 (CMD) + 1 (FLAGS) + payload length.

STM32 → host, in this order, after the frame is on the bus:

1. If RX mode is on: `02 LEN 10 FLAGS <J1850 bytes including CRC> 03` with `OWN` (`0x10`) set, plus `CRC_OK` and the speed actually used.
2. ACK: `02 01 06 03`

If RX mode is off, only the ACK is sent.

### RX path

VPW frame heard on the bus, RX mode on:

```
02 LEN 10 FLAGS <J1850 bytes including CRC> 03
```

`LEN` = 1 (CMD) + 1 (FLAGS) + frame length including CRC. A normal heard frame has `CRC_OK` and `DETECT` set. `4X` is set when the SOF was a 4X SOF. `OWN` is clear.

ACK example: `02 01 06 03`  
NACK example: `02 01 15 03`  
Identify reply: `02 02 06 4B 03`  
RX-mode on: `02 02 01 01 03` → `02 01 06 03`  
Send 1X (5 payload bytes): `02 07 02 00 aa bb cc dd ee 03` → optional echo, then ACK  
Send 4X: `02 07 02 20 aa bb cc dd ee 03`  
Send follow last bus speed: `02 07 02 40 aa bb cc dd ee 03`  
Heard 1X frame (6 bytes incl. CRC): `02 08 10 41 <6 bytes including CRC> 03`  
Heard 4X frame: `02 08 10 61 <6 bytes including CRC> 03`  
TX echo of a 1X send: `02 08 10 11 <payload + CRC> 03`

Limits vs. the SPI v4 firmware: no IFR, no filters, no break, max 11 TX data bytes / 12 RX bytes including CRC. 1X and 4X are supported, with IFS wait, bitwise arbitration, and retry.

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
uint8_t CalCmd_BuildSendFrame(uint8_t *dst, uint8_t flags, const uint8_t *j1850_data, uint8_t data_len)
{
    uint8_t i = 0;
    dst[i++] = S_STX;
    dst[i++] = 2u + data_len;   /* LEN: CMD(1) + flags(1) + data */
    dst[i++] = CMD_SEND;
    dst[i++] = flags;           /* 0 = 1X, 0x20 = 4X, 0x40 = follow bus */
    for (uint8_t d = 0; d < data_len; d++) dst[i++] = j1850_data[d];
    dst[i++] = S_ETX;
    return i;
}

```

On the host, `HandleFrame` should treat `cmd == 0x10` as a VPW frame: `data[0]` is the flags byte, `data[1..]` is the J1850 frame including CRC. `0x06` is ACK and `0x15` is NACK.

## Credit
A significant amount of the code is based on redheadedrod's J1850VPW firmware: https://github.com/redheadedrod/j1850/tree/master/M2_J1850_VPW

## Repository layout
```
Core/                       firmware source (serial.c, protocol.c, j1850vpw.c, CubeMX files)
CMakeLists.txt              VS Code / CMake build (user sources live here)
CMakePresets.json           Debug / Release presets
cmake/                      CubeMX-style toolchain and generated source lists
J1850VPW_STM32_UART.ioc     CubeMX configuration (USART1 115200 8N1, 48 MHz)
```

## Setting up the project in VS Code (STM32Cube extension)
1. Install the **STM32Cube** extension pack (and its CMake / Ninja / GNU tools bundles if it asks).
2. **File → Open Folder…** and pick this repository root. The folder must contain `CMakeLists.txt`.
3. Select the **Debug** (or **Release**) CMake preset when prompted.
4. If the extension offers **Set Up STM32Cube project(s)**, accept it. Target device is `STM32C031K6Ux`.
5. Build from the STM32Cube / CMake view. Output is `build/Debug/J1850VPW_STM32_UART.elf`.

### Choosing the MCU

| Chip | Presets | Device ID |
|------|---------|-----------|
| STM32C031x6 | `Debug`, `Release` | `0x453` |
| STM32G030x8 / G031x8 / G041x8 | `G0-Debug`, `G0-Release` | `0x466` |

The pins and application code are the same for both. The G0 build uses `cmake/stm32g0/`, `STM32G030X8_FLASH.ld` and the `STM32G030xx` branch of `SystemClock_Config()`. The `.ioc` covers the C031 only: if you regenerate from CubeMX, check that `main.h` still includes `stm32_hal.h` and that the G0 clock branch in `main.c` is still there.

Add new `.c` files under **Add user sources here** in the root `CMakeLists.txt`. Do not put them only in `cmake/stm32cubemx/CMakeLists.txt`; CubeMX overwrites that file on regenerate.

To change pins or clocks, open `J1850VPW_STM32_UART.ioc` in standalone **STM32CubeMX**, keep **Project Manager → Toolchain/IDE** set to **CMake**, and click **GENERATE CODE**. Check that USART1 is still **115200** baud. Generation keeps `USER CODE` in `main.c` and does not touch `serial.c`, `protocol.c` or `j1850vpw.c`. After regenerating, confirm those three files are still listed in the root `CMakeLists.txt`.