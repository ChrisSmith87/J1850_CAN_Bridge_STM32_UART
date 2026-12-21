/*
 * J1850UartExample - minimal use of the STM32 J1850 VPW UART firmware
 *
 * Copy J1850Uart.h, J1850Uart.cpp and J1850UartEsp32.h into this sketch
 * folder. Serial 115200: identifies the STM32, polls engine RPM (OBD mode 01
 * PID 0C) 10 times a second and prints every other J1850 frame it hears.
 */
#include "J1850Uart.h"
#include "J1850UartEsp32.h"

static J1850UartEsp32 port(Serial2);
static J1850Uart dev(port);

static void onFrame(const J1850Uart::Frame &f, void *)
{
    Serial.printf("RX %8lu %c:", (unsigned long)f.time_ms, f.crcOk() ? ' ' : '!');
    for (int i = 0; i < f.len; i++) Serial.printf(" %02X", f.data[i]);
    Serial.println();
}

void setup()
{
    Serial.begin(115200);
    port.begin();                      /* RX IO16, TX IO17, NRST IO4 */
    port.resetDevice();
    while (!dev.begin()) { Serial.println("no J1850 device, retrying"); delay(500); }
    Serial.println("J1850 VPW UART device ready");
}

void loop()
{
    static uint32_t next;
    if ((int32_t)(millis() - next) >= 0) {
        next = millis() + 100;
        static const uint8_t req[] = { 0x68, 0x6A, 0xF1, 0x01, 0x0C };
        J1850Uart::Frame rsp[2];
        int n = dev.request(req, sizeof req, 100, rsp, 2, onFrame, nullptr);
        for (int i = 0; i < n; i++) {
            if (rsp[i].len >= 7 && rsp[i].data[3] == 0x41 && rsp[i].data[4] == 0x0C)
                Serial.printf("RPM %u (ECU %02X)\n", (rsp[i].data[5] << 8 | rsp[i].data[6]) / 4, rsp[i].data[2]);
        }
        if (n == J1850Uart::NACK)    Serial.println("request NACKed (bus error)");
        if (n == J1850Uart::TIMEOUT) Serial.println("no answer from STM32");
    }
    dev.service(onFrame, nullptr);
}
