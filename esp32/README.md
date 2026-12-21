# ESP32 driver for the J1850VPW_STM32_UART firmware

Host side for the UART firmware in `../Core`, laid out like the SPI driver (`J1850Spi`):
a portable protocol class plus a thin ESP32 transport.

| File | What |
|---|---|
| `J1850Uart.h/.cpp` | protocol: framing, IDENTIFY, RX mode, SEND with ACK/NACK, frame queue, `request()` |
| `J1850UartEsp32.h` | Arduino-ESP32 `HardwareSerial` transport (Serial2, RX IO16, TX IO17, NRST IO4) |
| `J1850UartExample/` | sketch: identify, poll RPM 10x/s, print other frames |
| `test/` | PC test against the firmware's real `protocol.c` |

## Wiring
- ESP32 TX (IO17) → STM32 PB7 (USART1_RX)
- ESP32 RX (IO16) ← STM32 PB6 (USART1_TX)
- 115200 baud, 8N1, 3.3 V on both sides

Pass other pins to `port.begin(rx, tx, rst)` if your board differs. The rev C/D PCBs don't
wire the UART (they use the SPI firmware), so this suits rev A/B or a devkit + module.

## Use
```cpp
J1850UartEsp32 port(Serial2);
J1850Uart dev(port);
port.begin();               // RX IO16, TX IO17, NRST IO4
port.resetDevice();
dev.begin();                // IDENTIFY (expects 4A), then RX mode on
J1850Uart::Frame rsp[2];
int n = dev.request(req, len, 100, rsp, 2);   // send + collect replies
dev.service(onFrame, nullptr);                // everything else
```
`send()` returns `OK` once the STM32 has put the frame on the bus, `NACK` if it failed,
`TIMEOUT` if nothing answered, `BAD_ARG` for 0 or more than 11 bytes.

## Protocol (from the firmware)
`02 LEN CMD DATA 03`, LEN = 1 + data bytes, no checksum on the UART.

| Direction | CMD | Meaning |
|---|---|---|
| → STM32 | 01 | RX mode, data 01 on / 00 off → ACK |
| → STM32 | 02 | send J1850 bytes (CRC added by the STM32, max 11) → ACK after it's on the bus, NACK on failure |
| → STM32 | 49 | identify → `02 02 06 4A 03` |
| ← STM32 | 06 / 15 | ACK / NACK |
| ← STM32 | 10 | received J1850 frame incl. CRC (only good-CRC frames, only while RX mode is on) |

## Limits of this firmware (vs. the SPI v4 firmware)
- Transmits without arbitration; no IFR, filters, 4X or break.
- The STM32 only reads its UART between blocking receive attempts, so an ACK can
  take ~20 ms plus the frame time. `send()` waits up to 150 ms.
- No link checksum. The driver only accepts byte runs where STX, LEN and ETX line
  up and rescans after a false start, and `Frame::crcOk()` re-checks the J1850 CRC.

## PC test
```
cd test
cp ../../Core/Src/protocol.c ../../Core/Inc/protocol.h . && cp stub/*.h .
gcc -std=c99 -O2 -c protocol.c -o protocol.o
g++ -std=c++11 -O2 -I . -I .. uart_driver_test.cpp ../J1850Uart.cpp protocol.o -o t && ./t
```
14 checks: identify, RX mode, RPM request, 200 physical requests with other traffic
between them, NACK, length limit, garbage resync, RX off, 2,000 frames with random
noise between them (all recovered), dead device. Not yet run on hardware.
