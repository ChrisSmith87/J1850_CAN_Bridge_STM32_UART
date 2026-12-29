/**
 * @file j1850vpw.c
 * @brief J1850 VPW driver: TIM3 capture RX, TIM1 compare TX
 */
#include "protocol.h"
#include "j1850vpw.h"
#include "main.h"
#include <string.h>

#define J1850_EDGE_RING     64u
#define J1850_TIM_PSC_1MHZ  47u     /* 48 MHz / 48 = 1 MHz */

#define TIM1_OC2M_ACTIVE_ON_MATCH    (TIM_CCMR1_OC2M_0)
#define TIM1_OC2M_INACTIVE_ON_MATCH  (TIM_CCMR1_OC2M_1)
#define TIM1_OC2M_FORCE_ACTIVE       (TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_0)
#define TIM1_OC2M_FORCE_INACTIVE     (TIM_CCMR1_OC2M_2)

typedef struct {
    uint16_t tick;
    uint8_t  level;     /* pin level after the edge: 1 = active */
} J1850_Edge;

static const J1850_Timing k_timing_1x = {
    J1850_TX_SHORT, J1850_TX_LONG, J1850_TX_SOF, J1850_TX_EOF, J1850_RX_IFS_MIN,
    J1850_RX_SHORT_MIN, J1850_RX_SHORT_MAX,
    J1850_RX_LONG_MIN, J1850_RX_LONG_MAX,
    J1850_RX_SOF_MIN, J1850_RX_SOF_MAX,
    J1850_RX_EOD_MIN, J1850_RX_IFS_MIN,
    24u, 50u, 50u     /* arb_tol, echo_tmo, rel_tmo: echo may lag up to 50 us, as in the board test */
};

static const J1850_Timing k_timing_4x = {
    J1850_4X_TX_SHORT, J1850_4X_TX_LONG, J1850_4X_TX_SOF, J1850_4X_TX_EOF, J1850_4X_RX_IFS_MIN,
    J1850_4X_RX_SHORT_MIN, J1850_4X_RX_SHORT_MAX,
    J1850_4X_RX_LONG_MIN, J1850_4X_RX_LONG_MAX,
    J1850_4X_RX_SOF_MIN, J1850_4X_RX_SOF_MAX,
    J1850_4X_RX_EOD_MIN, J1850_4X_RX_IFS_MIN,
    6u, 12u, 8u
};

#define J1850_ARB_TIMEOUT_MS   100u
#define J1850_BUS_MAX_RETRIES  3u

static volatile J1850_Edge s_edge[J1850_EDGE_RING];
static volatile uint8_t    s_edge_head;
static volatile uint8_t    s_edge_tail;
static volatile uint8_t    s_overcapture;

enum { TX_IDLE = 0, TX_SOF, TX_DATA, TX_EOF };

static struct {
    volatile uint8_t  phase;
    volatile uint8_t  done;
    const uint8_t    *buf;
    uint8_t           nbytes;
    uint8_t           byte_i;
    uint8_t           bit_i;
    uint16_t          ccr;
    J1850_Timing      tm;
} s_tx;

static uint16_t tim3_now(void)
{
    return (uint16_t)TIM3->CNT;
}

static uint16_t tim_delta(uint16_t now, uint16_t start)
{
    return (uint16_t)(now - start);
}

static bool bus_is_active(J1850 *bus)
{
    return (bus->in_port->IDR & bus->in_pin) != 0u;
}

static void apply_timing(J1850 *bus, bool use_4x)
{
    bus->tm = use_4x ? k_timing_4x : k_timing_1x;
}

static void edge_flush(void)
{
    s_edge_tail = s_edge_head;
    s_overcapture = 0;
    TIM3->SR = (uint16_t)~TIM_SR_CC1OF;
}

static bool edge_pop(J1850_Edge *out)
{
    uint8_t tail = s_edge_tail;
    if (tail == s_edge_head) return false;
    out->tick  = s_edge[tail].tick;
    out->level = s_edge[tail].level;
    s_edge_tail = (uint8_t)((tail + 1u) % J1850_EDGE_RING);
    return true;
}

static void tim1_set_oc2m(uint32_t oc2m)
{
    TIM1->CCMR1 = (TIM1->CCMR1 & ~TIM_CCMR1_OC2M) | oc2m;
}

static uint16_t tx_bit_duration(void)
{
    uint8_t bit = (uint8_t)((s_tx.buf[s_tx.byte_i] >> (7u - s_tx.bit_i)) & 1u);
    /* Bit 0 of each byte is passive, bit 1 is active — same order as the old bit-bang. */
    if ((s_tx.bit_i & 1u) == 0u)
        return bit ? s_tx.tm.tx_long : s_tx.tm.tx_short;
    return bit ? s_tx.tm.tx_short : s_tx.tm.tx_long;
}

static bool tx_bit_level_active(void)
{
    return (s_tx.bit_i & 1u) != 0u;
}

static void tx_advance_bit(void)
{
    s_tx.bit_i++;
    if (s_tx.bit_i >= 8u) {
        s_tx.bit_i = 0;
        s_tx.byte_i++;
    }
}

/* ------------------------------------------------------------------ */
/*  Hardware init / IRQs                                               */
/* ------------------------------------------------------------------ */

void J1850_hw_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();

    gpio.Pin       = BUS_IN_Pin;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF1_TIM3;
    HAL_GPIO_Init(BUS_IN_GPIO_Port, &gpio);

    gpio.Pin       = BUS_OUT_Pin;
    gpio.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(BUS_OUT_GPIO_Port, &gpio);

    /* TIM3: 1 MHz free-run, CH1 capture on both PB4 edges. */
    TIM3->CR1   = 0;
    TIM3->PSC   = J1850_TIM_PSC_1MHZ;
    TIM3->ARR   = 0xFFFFu;
    TIM3->CCMR1 = TIM_CCMR1_CC1S_0;                         /* IC1 on TI1 */
    TIM3->CCER  = TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP;
    TIM3->DIER  = TIM_DIER_CC1IE;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->SR    = 0;
    TIM3->CR1   = TIM_CR1_CEN;

    /* TIM1: 1 MHz, CH2 compare drives PB3. Idle passive. */
    TIM1->CR1   = 0;
    TIM1->PSC   = J1850_TIM_PSC_1MHZ;
    TIM1->ARR   = 0xFFFFu;
    TIM1->CCMR1 = TIM1_OC2M_FORCE_INACTIVE;
    TIM1->CCER  = TIM_CCER_CC2E;
    TIM1->BDTR  = TIM_BDTR_MOE;
    TIM1->EGR   = TIM_EGR_UG;
    TIM1->SR    = 0;
    TIM1->CR1   = TIM_CR1_CEN;

    s_edge_head = 0;
    s_edge_tail = 0;
    s_overcapture = 0;
    s_tx.phase = TX_IDLE;
    s_tx.done = 1;

    HAL_NVIC_SetPriority(TIM3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    HAL_NVIC_SetPriority(TIM1_CC_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
}

void J1850_tim3_irq(void)
{
    uint32_t sr = TIM3->SR;
    if (sr & TIM_SR_CC1OF) {
        s_overcapture = 1;
        TIM3->SR = (uint16_t)~TIM_SR_CC1OF;
    }
    if (sr & TIM_SR_CC1IF) {
        uint16_t tick = (uint16_t)TIM3->CCR1;
        uint8_t  level = (BUS_IN_GPIO_Port->IDR & BUS_IN_Pin) ? 1u : 0u;
        uint8_t  next = (uint8_t)((s_edge_head + 1u) % J1850_EDGE_RING);
        if (next != s_edge_tail) {
            s_edge[s_edge_head].tick  = tick;
            s_edge[s_edge_head].level = level;
            s_edge_head = next;
        } else {
            s_overcapture = 1;
        }
        TIM3->SR = (uint16_t)~TIM_SR_CC1IF;
        vpwActivity = 1;
        BUS_IN_GPIO_Port->BSRR = LEDpin;   /* PB0 activity LED on */
    }
}

void J1850_tim1_cc_irq(void)
{
    if ((TIM1->SR & TIM_SR_CC2IF) == 0u) return;
    TIM1->SR = (uint16_t)~TIM_SR_CC2IF;

    if (s_tx.phase == TX_SOF) {
        /* SOF just ended; first data bit starts now and is passive. */
        s_tx.phase = TX_DATA;
        s_tx.byte_i = 0;
        s_tx.bit_i = 0;
        s_tx.ccr = (uint16_t)(s_tx.ccr + tx_bit_duration());
        TIM1->CCR2 = s_tx.ccr;
        tx_advance_bit();
        if (s_tx.byte_i >= s_tx.nbytes) {
            s_tx.phase = TX_EOF;
            tim1_set_oc2m(TIM1_OC2M_INACTIVE_ON_MATCH);
        } else {
            tim1_set_oc2m(tx_bit_level_active() ? TIM1_OC2M_ACTIVE_ON_MATCH
                                                : TIM1_OC2M_INACTIVE_ON_MATCH);
        }
        return;
    }

    if (s_tx.phase == TX_DATA) {
        s_tx.ccr = (uint16_t)(s_tx.ccr + tx_bit_duration());
        TIM1->CCR2 = s_tx.ccr;
        tx_advance_bit();
        if (s_tx.byte_i >= s_tx.nbytes) {
            s_tx.phase = TX_EOF;
            tim1_set_oc2m(TIM1_OC2M_INACTIVE_ON_MATCH);
        } else {
            tim1_set_oc2m(tx_bit_level_active() ? TIM1_OC2M_ACTIVE_ON_MATCH
                                                : TIM1_OC2M_INACTIVE_ON_MATCH);
        }
        return;
    }

    if (s_tx.phase == TX_EOF) {
        /* Last data bit just ended and EOF has started passive. Hold EOF, then finish. */
        if (s_tx.bit_i != 0xFFu) {
            s_tx.bit_i = 0xFFu;
            s_tx.ccr = (uint16_t)(s_tx.ccr + s_tx.tm.tx_eof);
            TIM1->CCR2 = s_tx.ccr;
            tim1_set_oc2m(TIM1_OC2M_INACTIVE_ON_MATCH);
            return;
        }
        tim1_set_oc2m(TIM1_OC2M_FORCE_INACTIVE);
        TIM1->DIER &= ~TIM_DIER_CC2IE;
        s_tx.phase = TX_IDLE;
        s_tx.done = 1;
    }
}

/* ------------------------------------------------------------------ */
/*  CRC                                                                */
/* ------------------------------------------------------------------ */

uint8_t J1850_crc(uint8_t *msg_buf, int nbytes)
{
    uint8_t crc_val = 0xFFu;
    while (nbytes--) {
        crc_val ^= *msg_buf++;
        for (int i = 0; i < 8; i++)
            crc_val = (crc_val & 0x80u) ? (uint8_t)((crc_val << 1u) ^ 0x1Du)
                                        : (uint8_t)(crc_val << 1u);
    }
    crc_val ^= 0xFFu;
    return crc_val;
}

/* ------------------------------------------------------------------ */
/*  Monitor / serial output                                            */
/* ------------------------------------------------------------------ */

static void send_to_serial(J1850 *bus, uint8_t flags, int nbytes, uint8_t *buf)
{
    if (!bus->serial || nbytes <= 0) return;

    uint8_t header[4] = { S_STX, (uint8_t)(2u + nbytes), 0x10, flags };
    Serial_write(bus->serial, header, 4u);
    Serial_write(bus->serial, buf, (size_t)nbytes);
    uint8_t etx = S_ETX;
    Serial_write(bus->serial, &etx, 1u);
}

static void monitor(J1850 *bus)
{
    if (!bus->rxEnabled) return;

    if (bus->message == J1850_MSG_SEND_OK)
        send_to_serial(bus, bus->rx_flags, bus->tx_nbyte, bus->tx_buf);

    if (bus->message == J1850_MSG_ACCEPT_OK)
        send_to_serial(bus, bus->rx_flags, bus->rx_nbyte, bus->rx_msg_buf);
}

/* ------------------------------------------------------------------ */
/*  Low-level receive                                                  */
/* ------------------------------------------------------------------ */

static bool classify_sof(uint32_t width, bool *use_4x)
{
    if (width >= J1850_RX_SOF_MIN && width <= J1850_RX_SOF_MAX) {
        *use_4x = false;
        return true;
    }
    if (width >= J1850_4X_RX_SOF_MIN && width <= J1850_4X_RX_SOF_MAX) {
        *use_4x = true;
        return true;
    }
    return false;
}

static bool wait_edge(J1850 *bus, J1850_Edge *edge, uint16_t start, uint16_t timeout_us)
{
    for (;;) {
        if (s_overcapture) {
            bus->message = J1850_ERR_OVERCAPTURE;
            return false;
        }
        if (edge_pop(edge)) return true;
        if (tim_delta(tim3_now(), start) > timeout_us) return false;
    }
}

static bool recv_msg(J1850 *bus, uint8_t *msg_buf)
{
    int        nbits, nbytes;
    bool       use_4x = false;
    bool       pulse_active;
    uint16_t   frame_start;
    uint16_t   last_tick;
    uint16_t   sof_width;
    J1850_Edge edge;

    bus->rx_msg_buf = msg_buf;
    bus->rx_flags   = 0;
    frame_start     = tim3_now();

    /* Wait for a rising SOF edge. Pending edges captured before this call are kept. */
    for (;;) {
        if (s_overcapture) {
            bus->message = J1850_ERR_OVERCAPTURE;
            edge_flush();
            return false;
        }
        if (edge_pop(&edge)) {
            if (edge.level) break;          /* rising: SOF start */
            continue;                       /* ignore falling leftovers */
        }
        if (tim_delta(tim3_now(), frame_start) > J1850_WAIT_100US) {
            bus->message = J1850_ERR_NO_RESPONSE_100US;
            return false;
        }
    }

    last_tick = edge.tick;

    /* SOF ends on the falling edge. */
    if (!wait_edge(bus, &edge, last_tick, J1850_RX_SOF_MAX)) {
        if (bus->message != J1850_ERR_OVERCAPTURE)
            bus->message = J1850_ERR_SOF_TIMEOUT;
        edge_flush();
        return false;
    }
    if (edge.level) {
        bus->message = J1850_ERR_NOT_SOF;
        edge_flush();
        return false;
    }

    sof_width = tim_delta(edge.tick, last_tick);
    if (!classify_sof(sof_width, &use_4x)) {
        bus->message = J1850_ERR_NOT_SOF;
        edge_flush();
        return false;
    }

    apply_timing(bus, use_4x);
    bus->rx_flags = (uint8_t)(J1850_F_DETECT | (use_4x ? J1850_F_4X : 0u));
    last_tick = edge.tick;
    pulse_active = false;   /* first data pulse after SOF is passive */

    if (tim_delta(tim3_now(), frame_start) > J1850_FRAME_MAX_US) {
        bus->message = J1850_ERR_FRAME_TIMEOUT;
        edge_flush();
        return false;
    }

    for (nbytes = 0; nbytes < J1850_MAX_MSG_SIZE; ++nbytes) {
        nbits = 8;
        do {
            *msg_buf <<= 1;

            for (;;) {
                if (s_overcapture) {
                    bus->message = J1850_ERR_OVERCAPTURE;
                    edge_flush();
                    return false;
                }
                if (edge_pop(&edge)) break;
                if (tim_delta(tim3_now(), last_tick) > bus->tm.rx_eod_min) {
                    bus->rx_nbyte = nbytes;
                    bus->message  = J1850_MSG_ACCEPT_OK;
                    return true;
                }
                if (tim_delta(tim3_now(), frame_start) > J1850_FRAME_MAX_US) {
                    bus->message = J1850_ERR_FRAME_TIMEOUT;
                    edge_flush();
                    return false;
                }
            }

            {
                uint16_t pulse_width = tim_delta(edge.tick, last_tick);
                last_tick = edge.tick;

                if (pulse_width < bus->tm.rx_short_min) {
                    bus->message = J1850_ERR_NOT_SHORT;
                    edge_flush();
                    return false;
                }

                /* SAE VPW: short active = 1, long passive = 1. 0 is dominant. */
                if ((pulse_width < bus->tm.rx_short_max) && pulse_active)
                    *msg_buf |= 1u;

                if ((pulse_width > bus->tm.rx_long_min) &&
                    (pulse_width < bus->tm.rx_long_max) &&
                    !pulse_active)
                    *msg_buf |= 1u;

                pulse_active = edge.level;  /* next pulse starts at the new level */
            }

            if (tim_delta(tim3_now(), frame_start) > J1850_FRAME_MAX_US) {
                bus->message = J1850_ERR_FRAME_TIMEOUT;
                edge_flush();
                return false;
            }
        } while (--nbits);
        ++msg_buf;
    }

    bus->rx_nbyte = nbytes;
    bus->message  = J1850_MSG_ACCEPT_OK;
    return true;
}

/* ------------------------------------------------------------------ */
/*  Low-level transmit                                                 */
/* ------------------------------------------------------------------ */

static void tx_abort(void)
{
    TIM1->DIER &= ~TIM_DIER_CC2IE;
    tim1_set_oc2m(TIM1_OC2M_FORCE_INACTIVE);
    s_tx.phase = TX_IDLE;
    s_tx.done = 1;
}

static bool wait_compare(uint16_t frame_start)
{
    while ((TIM1->SR & TIM_SR_CC2IF) == 0u) {
        if (tim_delta(tim3_now(), frame_start) > J1850_FRAME_MAX_US)
            return false;
    }
    TIM1->SR = (uint16_t)~TIM_SR_CC2IF;
    return true;
}

static bool wait_bus_level(J1850 *bus, bool active, uint16_t start, uint16_t timeout_us)
{
    while (bus_is_active(bus) != active) {
        if (tim_delta(tim3_now(), start) > timeout_us)
            return false;
    }
    return true;
}

/* Wait until the bus has been passive for IFS. Returns false on timeout. */
static bool wait_ifs(J1850 *bus, uint16_t timeout_ms)
{
    uint16_t idle_start = tim3_now();
    uint32_t t0 = HAL_GetTick();

    while (tim_delta(tim3_now(), idle_start) < bus->tm.tx_ifs) {
        if (bus_is_active(bus))
            idle_start = tim3_now();
        if ((HAL_GetTick() - t0) > timeout_ms)
            return false;
    }
    return true;
}

static bool send_msg(J1850 *bus, uint8_t *msg_buf, int nbytes)
{
    uint16_t frame_start;
    uint16_t symbol_start;
    uint8_t  byte_i;
    uint8_t  bit_i;
    bool     active;
    uint16_t duration;

    bus->tx_msg_buf = msg_buf;
    bus->tx_nbyte   = nbytes;

    if (nbytes > J1850_MAX_MSG_SIZE) {
        bus->message = J1850_ERR_MSG_TOO_LONG;
        return false;
    }

    if (!wait_ifs(bus, J1850_ARB_TIMEOUT_MS)) {
        bus->message = J1850_ERR_ARB_LOST;
        return false;
    }

    /* Drop stale edges from earlier traffic; this transmit owns the bus now. */
    edge_flush();

    TIM1->DIER &= ~TIM_DIER_CC2IE;
    frame_start = tim3_now();

    /* SOF: drive active and require an echo. */
    tim1_set_oc2m(TIM1_OC2M_FORCE_ACTIVE);
    symbol_start = tim3_now();
    if (!wait_bus_level(bus, true, symbol_start, bus->tm.echo_tmo)) {
        tx_abort();
        bus->message = J1850_ERR_BUS;
        return false;
    }

    TIM1->CCR2 = (uint16_t)(TIM1->CNT + bus->tm.tx_sof);
    TIM1->SR = (uint16_t)~TIM_SR_CC2IF;
    tim1_set_oc2m(TIM1_OC2M_INACTIVE_ON_MATCH);
    if (!wait_compare(frame_start)) {
        tx_abort();
        bus->message = J1850_ERR_FRAME_TIMEOUT;
        return false;
    }

    /* After SOF the first data bit is passive. Symbols are timed from our own TX edges. */
    active = false;
    symbol_start = tim3_now();
    for (byte_i = 0; byte_i < (uint8_t)nbytes; ++byte_i) {
        for (bit_i = 0; bit_i < 8u; ++bit_i) {
            uint8_t bit = (uint8_t)((msg_buf[byte_i] >> (7u - bit_i)) & 1u);
            bool recessive;

            if (active)
                duration = bit ? bus->tm.tx_short : bus->tm.tx_long;
            else
                duration = bit ? bus->tm.tx_long : bus->tm.tx_short;

            /* Recessive symbols are the long ones: passive-long or active-short. */
            recessive = bit ? true : false;

            if (active) {
                if (!wait_bus_level(bus, true, tim3_now(), bus->tm.echo_tmo)) {
                    tx_abort();
                    bus->message = J1850_ERR_BUS;
                    return false;
                }
            }

            /* Time the symbol from its start, not from the echo. */
            {
                uint16_t elapsed = tim_delta(tim3_now(), symbol_start);
                uint16_t remain = (elapsed < duration) ? (uint16_t)(duration - elapsed) : 1u;
                TIM1->CCR2 = (uint16_t)(TIM1->CNT + remain);
            }
            TIM1->SR = (uint16_t)~TIM_SR_CC2IF;
            tim1_set_oc2m(active ? TIM1_OC2M_INACTIVE_ON_MATCH
                                 : TIM1_OC2M_ACTIVE_ON_MATCH);

            if (recessive) {
                /* A dominant peer ends this symbol early or holds the bus active.
                 * Our own previous active symbol takes a few us to fall on the bus:
                 * that tail is not a peer, so wait for passive (or rel_tmo) first. */
                bool released = false;
                while ((TIM1->SR & TIM_SR_CC2IF) == 0u) {
                    if (!active) {
                        uint16_t t = tim_delta(tim3_now(), symbol_start);
                        if (!bus_is_active(bus)) {
                            released = true;
                        } else if ((released || t > bus->tm.rel_tmo) &&
                                   t + bus->tm.arb_tol < duration) {
                            tx_abort();
                            bus->message = J1850_ERR_ARB_LOST;
                            return false;
                        }
                    }
                    if (tim_delta(tim3_now(), frame_start) > J1850_FRAME_MAX_US) {
                        tx_abort();
                        bus->message = J1850_ERR_FRAME_TIMEOUT;
                        return false;
                    }
                }
                TIM1->SR = (uint16_t)~TIM_SR_CC2IF;
                symbol_start = tim3_now();      /* next symbol starts at this edge */

                if (active) {
                    /* We released a short active 1. If the bus stays active, we lost. */
                    if (!wait_bus_level(bus, false, tim3_now(), bus->tm.rel_tmo)) {
                        tx_abort();
                        bus->message = J1850_ERR_ARB_LOST;
                        return false;
                    }
                }
            } else if (!wait_compare(frame_start)) {
                tx_abort();
                bus->message = J1850_ERR_FRAME_TIMEOUT;
                return false;
            } else {
                symbol_start = tim3_now();
            }

            active = !active;
        }
    }

    /* EOF passive. */
    tim1_set_oc2m(TIM1_OC2M_FORCE_INACTIVE);
    symbol_start = tim3_now();
    while (tim_delta(tim3_now(), symbol_start) < bus->tm.tx_eof) {
        if (tim_delta(tim3_now(), frame_start) > J1850_FRAME_MAX_US) {
            bus->message = J1850_ERR_FRAME_TIMEOUT;
            return false;
        }
    }

    edge_flush();   /* our own echo must not be decoded as a received frame */
    bus->message = J1850_MSG_SEND_OK;
    return true;
}

/* ------------------------------------------------------------------ */
/*  Public API                                                         */
/* ------------------------------------------------------------------ */

void J1850_init(J1850       *bus,
                GPIO_TypeDef *in_port,  uint16_t in_pin,
                GPIO_TypeDef *out_port, uint16_t out_pin,
                SerialPort   *serial)
{
    memset(bus, 0, sizeof(J1850));
    bus->in_port  = in_port;
    bus->in_pin   = in_pin;
    bus->out_port = out_port;
    bus->out_pin  = out_pin;
    bus->serial   = serial;
    bus->rxEnabled = 1;   /* RX forwarding on by default */
    apply_timing(bus, false);
    tim1_set_oc2m(TIM1_OC2M_FORCE_INACTIVE);
}

bool J1850_accept(J1850 *bus, uint8_t *msg_buf, bool check_crc)
{
    bool ok = recv_msg(bus, msg_buf);

    if (check_crc && ok) {
        if (bus->rx_nbyte < 1) {
            ok = false;
            bus->message = J1850_ERR_MSG_TOO_SHORT;
        } else if (msg_buf[bus->rx_nbyte - 1] != J1850_crc(msg_buf, bus->rx_nbyte - 1)) {
            ok = false;
            bus->message = J1850_ERR_CRC;
        }
    }

    if (ok) {
        bus->rx_flags |= J1850_F_CRC_OK;
        bus->last_4x = (bus->rx_flags & J1850_F_4X) ? 1u : 0u;
    }

    monitor(bus);
    return ok;
}

bool J1850_send(J1850 *bus, uint8_t *msg_buf, int nbytes, uint8_t flags)
{
    bool use_4x;

    if (nbytes <= 0 || nbytes >= J1850_MAX_MSG_SIZE) {
        bus->message = J1850_ERR_MSG_TOO_LONG;
        return false;
    }

    if (flags & J1850_F_DETECT)
        use_4x = bus->last_4x != 0u;
    else
        use_4x = (flags & J1850_F_4X) != 0u;

    apply_timing(bus, use_4x);
    bus->tx_flags = (uint8_t)((flags & (J1850_F_4X | J1850_F_DETECT)) |
                              (use_4x ? J1850_F_4X : 0u));

    memcpy(bus->tx_buf, msg_buf, (size_t)nbytes);
    bus->tx_buf[nbytes] = J1850_crc(bus->tx_buf, nbytes);
    nbytes++;

    {
        uint32_t t0 = HAL_GetTick();
        uint8_t  bus_tries = 0;
        bool     ok = false;

        for (;;) {
            ok = send_msg(bus, bus->tx_buf, nbytes);
            if (ok) break;

            if (bus->message == J1850_ERR_ARB_LOST) {
                if ((HAL_GetTick() - t0) > J1850_ARB_TIMEOUT_MS)
                    break;
                continue;   /* wait IFS inside send_msg and try again */
            }

            if (bus->message == J1850_ERR_BUS) {
                if (++bus_tries > J1850_BUS_MAX_RETRIES)
                    break;
                continue;
            }

            break;
        }

        if (ok) {
            bus->last_4x = use_4x ? 1u : 0u;
            bus->rx_flags = (uint8_t)(J1850_F_CRC_OK | J1850_F_OWN |
                                      (use_4x ? J1850_F_4X : 0u) |
                                      ((flags & J1850_F_DETECT) ? J1850_F_DETECT : 0u));
        }
        monitor(bus);
        return ok;
    }
}

void J1850_setRxEnabled(J1850 *bus, int enabled)
{
    bus->rxEnabled = enabled;
}
