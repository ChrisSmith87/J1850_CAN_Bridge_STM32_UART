/*
 * J1850Uart.cpp - portable host side of the J1850VPW_STM32_UART protocol
 */
#include "J1850Uart.h"
#include <string.h>

uint8_t J1850Uart::crc(const uint8_t *p, int n)
{
    uint8_t c = 0xFF;
    while (n-- > 0) {
        c ^= *p++;
        for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x1D) : (uint8_t)(c << 1);
    }
    return (uint8_t)~c;
}

bool J1850Uart::Frame::crcOk() const
{
    return len >= 2 && J1850Uart::crc(data, len - 1) == data[len - 1];
}

/* ------------------------------------------------------- byte parser */
/*
 * Bytes collect in a small window. A frame is accepted only when STX, LEN,
 * LEN body bytes and ETX all line up. If they don't, only the leading STX is
 * dropped and the window is rescanned, so a stray 02 in line noise can't
 * swallow the real frame that follows it.
 */
bool J1850Uart::parseByte(uint8_t b, Msg &m)
{
    if (pcnt_ < sizeof pbuf_) pbuf_[pcnt_++] = b;
    for (;;) {
        if (pcnt_ == 0) return false;
        if (pbuf_[0] != J1850UART_STX) { drop(1); framingErrors_++; continue; }
        if (pcnt_ < 2) return false;
        uint8_t len = pbuf_[1];
        if (len == 0 || len + 3 > (int)sizeof pbuf_) { drop(1); framingErrors_++; continue; }
        if (pcnt_ < len + 3) return false;                 /* wait for more */
        if (pbuf_[len + 2] != J1850UART_ETX) { drop(1); framingErrors_++; continue; }
        m.cmd = pbuf_[2];
        m.len = (uint8_t)(len - 1);
        memcpy(m.data, pbuf_ + 3, m.len);
        drop(len + 3);
        return true;
    }
}

void J1850Uart::drop(int n)
{
    memmove(pbuf_, pbuf_ + n, (size_t)(pcnt_ - n));
    pcnt_ = (uint8_t)(pcnt_ - n);
}

void J1850Uart::queueFrame(const Msg &m)
{
    if ((uint8_t)(qh_ - qt_) >= QLEN) { framesDropped_++; return; }
    Frame &f = q_[qh_ % QLEN];
    f.time_ms = t_.millis();
    f.len = m.len > J1850UART_MAX_FRAME ? J1850UART_MAX_FRAME : m.len;
    memcpy(f.data, m.data, f.len);
    qh_++;
}

void J1850Uart::pump()
{
    int c;
    Msg m;
    while ((c = t_.read()) >= 0) {
        if (!parseByte((uint8_t)c, m)) continue;
        if (m.cmd == J1850UART_EV_RX) {
            if (m.len) queueFrame(m);
        } else if (m.cmd == J1850UART_ACK || m.cmd == J1850UART_NACK) {
            if ((uint8_t)(rh_ - rt_) < RLEN) r_[rh_++ % RLEN] = m;
        } else {
            framingErrors_++;
        }
    }
}

/* wait for the next ACK / NACK; returns OK, NACK or TIMEOUT */
int J1850Uart::waitReply(uint32_t timeout_ms, Msg &m)
{
    uint32_t t0 = t_.millis();
    for (;;) {
        pump();
        if (rt_ != rh_) {
            m = r_[rt_++ % RLEN];
            if (m.cmd == J1850UART_NACK) { nacks_++; return NACK; }
            return OK;
        }
        if ((uint32_t)(t_.millis() - t0) >= timeout_ms) return TIMEOUT;
        t_.idle();
    }
}

/* --------------------------------------------------------- commands */
bool J1850Uart::identify(uint32_t timeout_ms)
{
    pump();
    rt_ = rh_;                                   /* drop stale replies */
    const uint8_t f[] = { J1850UART_STX, 0x01, J1850UART_CMD_ID, J1850UART_ETX };
    t_.write(f, sizeof f);
    Msg m;
    return waitReply(timeout_ms, m) == OK && m.len == 1 && m.data[0] == J1850UART_DEVICE_ID;
}

int J1850Uart::setRxMode(bool on, uint32_t timeout_ms)
{
    pump();
    rt_ = rh_;
    const uint8_t f[] = { J1850UART_STX, 0x02, J1850UART_CMD_RXMODE, (uint8_t)(on ? 1 : 0), J1850UART_ETX };
    t_.write(f, sizeof f);
    Msg m;
    return waitReply(timeout_ms, m);
}

bool J1850Uart::begin(bool rx_on, uint32_t timeout_ms)
{
    uint32_t t0 = t_.millis();
    bool ok = false;
    while (!ok && (uint32_t)(t_.millis() - t0) < timeout_ms) ok = identify(100);
    if (!ok) return false;
    return setRxMode(rx_on) == OK;
}

int J1850Uart::send(const uint8_t *data, uint8_t len, uint32_t timeout_ms)
{
    if (len == 0 || len > J1850UART_MAX_SEND) return BAD_ARG;
    pump();
    rt_ = rh_;
    uint8_t f[J1850UART_MAX_SEND + 4];
    f[0] = J1850UART_STX;
    f[1] = (uint8_t)(1 + len);
    f[2] = J1850UART_CMD_SEND;
    memcpy(f + 3, data, len);
    f[3 + len] = J1850UART_ETX;
    t_.write(f, (size_t)len + 4);
    Msg m;
    return waitReply(timeout_ms, m);
}

/* ----------------------------------------------------------- frames */
bool J1850Uart::readFrame(Frame &f)
{
    pump();
    if (qt_ == qh_) return false;
    f = q_[qt_++ % QLEN];
    return true;
}

int J1850Uart::service(FrameHandler h, void *user, int max)
{
    int n = 0;
    Frame f;
    while (n < max && readFrame(f)) {
        if (h) h(f, user);
        n++;
    }
    return n;
}

bool J1850Uart::isResponse(const uint8_t *req, const Frame &f, bool one_byte)
{
    if (one_byte || (req[0] & 0x10)) return f.len >= 2;
    if (f.len < 4) return false;
    if (req[0] & 0x04)                                       /* physical */
        return f.data[1] == req[2] && f.data[2] == req[1];
    return f.data[1] == (uint8_t)(req[1] + 1);               /* functional */
}

int J1850Uart::request(const uint8_t *req, uint8_t len, uint32_t timeout_ms,
                       Frame *rsp, int max, FrameHandler other, void *user, bool one_byte)
{
    /* frames that were already waiting are not answers */
    Frame f;
    while (readFrame(f)) if (other) other(f, user);

    int r = send(req, len);
    if (r != OK) return r;

    /* the ACK comes after the frame is on the bus; replies may already be queued */
    uint32_t t0 = t_.millis();
    int got = 0;
    while (got < max) {
        if (readFrame(f)) {
            if (isResponse(req, f, one_byte)) rsp[got++] = f;
            else if (other) other(f, user);
            continue;
        }
        if ((uint32_t)(t_.millis() - t0) >= timeout_ms) break;
        t_.idle();
    }
    return got;
}
