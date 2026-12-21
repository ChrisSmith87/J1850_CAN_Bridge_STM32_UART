# J1850\_CAN\_Bridge\_STM32\_UART

Firmware for STM32 bidirectional J1850VPW to UART.



\# J1850VPW\_USB

STM32C0 firmware that acts as a serial-to-J1850 VPW bridge. While this is used on the USB devkit, it's the same firmware on the 99-02 swap box J1850VPW side and the CAN-to-J1850VPW bridge. The C0 isn't used as a USB device; it's just a serial port. 

Built with STM32 CubeIDE, pure C, HAL-based. Based on Redheadedrod's



\## Hardware

\- STM32C0 @ 24 MHz

\- USART1 @ 115200 baud (TX/RX)

\- PB0 - LED

\- PB1 - Power Enable for 7v

\- PB3 - J1850 bus TX

\- PB4 - J1850 bus RX



\## Serial Protocol

Frames use STX(0x02)/ETX(0x03) framing: `\[ 0x02 | LEN | CMD | data... | 0x03 ]`

LEN includes the CMD byte.

The device will respond with an ACK = `0x06` or NACK = `0x15`.



| CMD  | Description | Data |

|------|-------------|------|

| 0x01 | RX Mode     | `0x01` = enable, `0x00` = disable |

| 0x02 | Send frame  | J1850 bytes (CRC appended automatically) |



This is all in hex not ascii



\## Examples for external device interfacing with this

Example of how to put in and out of RX mode

```c

&#x20;uint8\_t BuildRxModeFrame(uint8\_t \*dst, uint8\_t enable)

{

&#x20;   dst\[0] = S\_STX;

&#x20;   dst\[1] = 0x02u;          /\* LEN: CMD(1) + data(1) \*/

&#x20;   dst\[2] = CMD\_RX\_MODE;

&#x20;   dst\[3] = enable ? 0x01u : 0x00u;

&#x20;   dst\[4] = S\_ETX;

&#x20;   return 5u;

}

```

Example of a Parser for a received frame

```c

void ParseRxBuffer(uint8\_t \*buf, uint16\_t len)

{

&#x20;   uint16\_t i = 0;



&#x20;   while (i + 3u < len)   /\* need at least STX+LEN+CMD+ETX \*/

&#x20;   {

&#x20;       /\* Scan for STX \*/

&#x20;       if (buf\[i] != S\_STX) { i++; continue; }



&#x20;       uint8\_t  frameLen  = buf\[i + 1u];          /\* LEN field            \*/

&#x20;       uint16\_t etx\_pos   = i + 2u + frameLen;    /\* expected ETX offset  \*/



&#x20;       /\* Bounds check \*/

&#x20;       if (etx\_pos >= len) return;                 /\* incomplete, wait     \*/



&#x20;       /\* ETX check \*/

&#x20;       if (buf\[etx\_pos] != S\_ETX) { i++; continue; }



&#x20;       /\* LEN=0 is invalid (C0 rejects it too) \*/

&#x20;       if (frameLen == 0u) { i++; continue; }



&#x20;       /\* Extract CMD and data \*/

&#x20;       uint8\_t  cmd      = buf\[i + 2u];

&#x20;       uint8\_t \*data     = \&buf\[i + 3u];

&#x20;       uint8\_t  data\_len = frameLen - 1u;          /\* LEN minus CMD byte   \*/



&#x20;       HandleFrame(cmd, data, data\_len);           /\* Do something useful with the frame   \*/



&#x20;       i = etx\_pos + 1u;   /\* advance past the ETX \*/

&#x20;   }

}

```

Example of how to transmit

```c

uint8\_t CalCmd\_BuildSendFrame(uint8\_t \*dst, const uint8\_t \*j1850\_data, uint8\_t data\_len)

{

&#x20;   uint8\_t i = 0;

&#x20;   dst\[i++] = S\_STX;

&#x20;   dst\[i++] = 1u + data\_len;   /\* LEN: CMD(1) + data \*/

&#x20;   dst\[i++] = CMD\_SEND;

&#x20;   for (uint8\_t d = 0; d < data\_len; d++) dst\[i++] = j1850\_data\[d];

&#x20;   dst\[i++] = S\_ETX;

&#x20;   return i;

}



```



\## Credit

A significant amount of the code is based on redheadedrod's J1850VPW firmware: https://github.com/redheadedrod/j1850/tree/master/M2\_J1850\_VPW



