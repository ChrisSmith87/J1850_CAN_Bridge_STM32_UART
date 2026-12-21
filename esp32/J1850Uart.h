/*
 * J1850Uart.h - ESP32 driver for the STM32 J1850 VPW UART firmware
 *               (J1850VPW_STM32_UART, based on garnerm91/J1850VPW_USB)
 *
 * Link: USART, 115200 baud, 8N1, no flow control.
 * Every message in both directions: 02 LEN CMD DATA... 03   (LEN = 1 + data bytes)
 *
 *   ESP32 -> STM32                          STM32 -> ESP32
 *   01 RX_MODE  data 01 on / 00 off         06 ACK      (02 01 06 03)
 *   02 SEND     J1850 bytes, no CRC (<=11)  15 NACK     (02 01 15 03)
 *   49 IDENTIFY                             06 4A       identify answer (02 02 06 4A 03)
 *                                           10 RX       J1850 frame incl. CRC (CRC-checked)
 *
 * API mirrors J1850Spi where the firmware allows it:
 *
 *   J1850UartEsp32 port;  J1850Uart dev(port);
 *   port.begin();                       // Serial2: RX IO16, TX IO17, 115200
 *   dev.begin();                        // IDENTIFY, then RX mode on
 *   uint8_t req[] = {0x68, 0x6A, 0xF1, 0x01, 0x0C};
 *   J1850Uart::Frame rsp[2];
 *   int n = dev.request(req, sizeof req, 100, rsp, 2);
 *   dev.service(onFrame, nullptr);      // call often: hands out received frames
 *
 * What the UART firmware does NOT do (unlike the SPI v4 firmware): no
 * arbitration (it transmits blind), no IFR, no filters, no 4X, no transmit
 * status beyond ACK/NACK, no checksum on the UART link, max 11 data bytes per
 * frame, and it only reads the UART between blocking receive attempts, so an
 * ACK can take up to ~20 ms (one J1850_accept timeout) plus the frame time.
 */
#ifndef J1850UART_H
#define J1850UART_H

#include <stdint.h>
#include <stddef.h>

#define J1850UART_STX        0x02
#define J1850UART_ETX        0x03
#define J1850UART_ACK        0x06
#define J1850UART_NACK       0x15
#define J1850UART_CMD_RXMODE 0x01
#define J1850UART_CMD_SEND   0x02
#define J1850UART_CMD_ID     0x49
#define J1850UART_EV_RX      0x10
#define J1850UART_DEVICE_ID  0x4A
#define J1850UART_MAX_SEND   11     /* firmware: nbytes < 12 */
#define J1850UART_MAX_FRAME  12     /* received bytes incl. CRC */

class J1850Uart {
public:
    struct Transport {
        virtual void     write(const uint8_t *p, size_t n) = 0;
        virtual int      read() = 0;              /* -1 if nothing waiting */
        virtual uint32_t millis() = 0;
        virtual void     idle() {}                /* nothing to do: yield */
        virtual void     resetDevice() {}         /* pulse STM32 NRST */
        virtual ~Transport() {}
    };

    struct Frame {
        uint32_t time_ms;          /* ESP32 time when it arrived */
        uint8_t  len;              /* incl. CRC */
        uint8_t  data[J1850UART_MAX_FRAME];
        bool     crcOk() const;    /* firmware only forwards good frames; double-checked here */
    };

    typedef void (*FrameHandler)(const Frame &f, void *user);

    /* result codes */
    enum { OK = 0, NACK = -1, TIMEOUT = -2, BAD_ARG = -3 };

    explicit J1850Uart(Transport &t) : t_(t) {}

    /* IDENTIFY (retried), then RX mode on. false if no device answered. */
    bool begin(bool rx_on = true, uint32_t timeout_ms = 500);

    bool identify(uint32_t timeout_ms = 200);
    int  setRxMode(bool on, uint32_t timeout_ms = 200);

    /* send J1850 bytes (no CRC, 1..11). OK once the STM32 put it on the bus,
     * NACK if it failed (bus error / too long), TIMEOUT if no answer. */
    int  send(const uint8_t *data, uint8_t len, uint32_t timeout_ms = 150);

    /* next received J1850 frame, if any (non-blocking) */
    bool readFrame(Frame &f);

    /* hand all waiting frames to h; returns how many */
    int  service(FrameHandler h, void *user, int max = 32);

    /*
     * Polling helper, same rules as J1850Spi::request(): send 'req', collect
     * replies for timeout_ms. Physical: reply comes from target back to source
     * (6C 10 F1 .. -> 6C F1 10 ..). Functional: target+1 (68 6A -> 48 6B).
     * 1-byte headers: any frame counts. Other frames go to 'other'.
     * Returns the number of replies, or a negative result code.
     */
    int  request(const uint8_t *req, uint8_t len, uint32_t timeout_ms,
                 Frame *rsp, int max, FrameHandler other = 0, void *user = 0,
                 bool one_byte_headers = false);
    static bool isResponse(const uint8_t *req, const Frame &f, bool one_byte_headers);

    /* link diagnostics */
    uint32_t framingErrors() const { return framingErrors_; }   /* bytes dropped while resyncing */
    uint32_t framesDropped() const { return framesDropped_; }   /* RX queue full */
    uint32_t nacks() const { return nacks_; }

    static uint8_t crc(const uint8_t *p, int n);                 /* SAE J1850 CRC */

private:
    /* parsed message from the STM32 */
    struct Msg { uint8_t cmd, len; uint8_t data[16]; };

    void pump();                               /* read bytes, sort messages */
    bool parseByte(uint8_t b, Msg &m);
    void drop(int n);
    int  waitReply(uint32_t timeout_ms, Msg &m);
    void queueFrame(const Msg &m);

    Transport &t_;

    /* byte parser window */
    uint8_t pcnt_ = 0;
    uint8_t pbuf_[24];

    /* received J1850 frames */
    static const int QLEN = 32;
    Frame q_[QLEN];
    uint8_t qh_ = 0, qt_ = 0;

    /* ACK / NACK / ID replies, in order */
    static const int RLEN = 4;
    Msg r_[RLEN];
    uint8_t rh_ = 0, rt_ = 0;

    uint32_t framingErrors_ = 0, framesDropped_ = 0, nacks_ = 0;
};

#endif
