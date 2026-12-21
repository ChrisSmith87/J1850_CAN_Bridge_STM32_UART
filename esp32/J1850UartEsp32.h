/*
 * J1850UartEsp32.h - Arduino-ESP32 HardwareSerial transport for J1850Uart
 *
 * Defaults: Serial2, RX IO16, TX IO17, 115200 8N1, STM32 NRST on IO4 (open drain).
 * Wiring: ESP32 TX (IO17) -> STM32 PB7 (USART1_RX)
 *         ESP32 RX (IO16) <- STM32 PB6 (USART1_TX)
 * Check these against your board; pass other pins to begin() if they differ.
 * (The rev C/D boards don't connect the UART: they use the SPI firmware.)
 */
#ifndef J1850UART_ESP32_H
#define J1850UART_ESP32_H

#include <Arduino.h>
#include "J1850Uart.h"

class J1850UartEsp32 : public J1850Uart::Transport {
public:
    explicit J1850UartEsp32(HardwareSerial &s = Serial2) : s_(s) {}

    void begin(int rx_pin = 16, int tx_pin = 17, int rst_pin = 4, uint32_t baud = 115200)
    {
        rst_ = rst_pin;
        s_.setRxBufferSize(1024);                 /* before begin() */
        s_.begin(baud, SERIAL_8N1, rx_pin, tx_pin);
        if (rst_ >= 0) {
            digitalWrite(rst_, HIGH);
            pinMode(rst_, OUTPUT_OPEN_DRAIN);     /* never drive NRST high */
        }
    }

    void     write(const uint8_t *p, size_t n) override { s_.write(p, n); }
    int      read() override { return s_.available() ? s_.read() : -1; }
    uint32_t millis() override { return ::millis(); }
    void     idle() override { delay(1); }

    void resetDevice() override
    {
        if (rst_ < 0) return;
        digitalWrite(rst_, LOW);
        delay(2);
        digitalWrite(rst_, HIGH);
        delay(50);                                /* STM32 boot + HAL init */
        while (s_.available()) s_.read();         /* drop boot noise */
    }

private:
    HardwareSerial &s_;
    int rst_ = -1;
};

#endif
