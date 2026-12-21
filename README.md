# J1850_CAN_Bridge_STM32_UART

Firmware for STM32 bidirectional J1850VPW to UART.

Based on [garnerm91/J1850VPW_USB](https://github.com/garnerm91/J1850VPW_USB).

STM32C0 firmware that acts as a serial-to-J1850 VPW bridge. While this is used on the USB devkit, it's the same firmware on the 99-02 swap box J1850VPW side and the CAN-to-J1850VPW bridge. The C0 isn't used as a USB device; it's just a serial port. 
Built with STM32 CubeIDE, pure C, HAL-based. Based on Redheadedrod's

## Hardware
- STM32C0 @ 24 MHz
- USART1 @ 115200 baud (TX/RX)
- PB0 - LED
- PB1 - Power Enable for 7v
- PB3 - J1850 bus TX
- PB4 - J1850 bus RX

## Serial Protocol
Frames use STX(0x02)/ETX(0x03) framing: `[ 0x02 | LEN | CMD | data... | 0x03 ]`
LEN includes the CMD byte.
The device will respond with an ACK = `0x06` or NACK = `0x15`.

| CMD  | Description | Data |
|------|-------------|------|
| 0x01 | RX Mode     | `0x01` = enable, `0x00` = disable |
| 0x02 | Send frame  | J1850 bytes (CRC appended automatically) |

This is all in hex not ascii

## Examples for external device interfacing with this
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
Example of a Parser for a received frame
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

## Credit
A significant amount of the code is based on redheadedrod's J1850VPW firmware: https://github.com/redheadedrod/j1850/tree/master/M2_J1850_VPW

## Repository layout
```
Core/                       firmware source (serial.c, protocol.c, j1850vpw.c, CubeMX files)
J1850VPW_STM32_UART.ioc     CubeMX configuration (USART1 115200 8N1, 24 MHz)
esp32/                      ESP32 driver (J1850Uart), example sketch and PC test: see esp32/README.md
```

## Setting up the project (STM32CubeMX + STM32CubeIDE 2.x)
STM32CubeIDE 2.x no longer opens `.ioc` files itself, so the project is generated in the standalone STM32CubeMX.

1. Open `J1850VPW_STM32_UART.ioc` in **STM32CubeMX**. Check that **Project Manager → Toolchain/IDE** is STM32CubeIDE and that USART1 is **115200** baud, then click **GENERATE CODE**. Let it download the STM32C0 package if it asks.
   - Generation adds `Drivers/`, the startup file and the CubeIDE project files. It keeps everything between `USER CODE` markers in `main.c`, and it doesn't touch `serial.c`, `protocol.c` or `j1850vpw.c`.
2. In **STM32CubeIDE**: **File → STM32 Project Create/Import → STM32CubeMX/STM32CubeIDE Project → Next**, pick this folder, then **Finish**.
3. Check `git status`: only generated files should be new. If a file of ours changed, `git checkout -- <file>` restores it. Then build, and flash with an ST-LINK (**Run → Debug As → STM32 C/C++ Application**).

The rev C/D PCBs don't wire the STM32's UART to the ESP32 (they use the SPI firmware). This firmware suits rev A/B boards or a devkit wired by hand.
