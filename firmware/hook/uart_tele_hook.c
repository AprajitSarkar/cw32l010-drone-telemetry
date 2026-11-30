#include "cw32l010.h"

/*
 * Bidirectional Real-Time Telemetry + Control Hook v4 (Linked at 0x0000C800)
 * Called from 0xA64E whenever CW32L010 active flag [0x20000BDB] != 0.
 * - Restart-safe: auto-verifies UART1 clocks/AF/CR1 every pass and masks IRQ 0x3964.
 * - 460800 baud 102B packet @ 50 Hz (26-byte burst drain -> < 450 us/loop).
 * - Adds SPL06 Baro Temp (0.01 C), raw Traw, chip ID, LED PWM, cmd ACK, + 4-Dir IR OAS!
 * - Parses 4-byte UART1 RX commands (0xAA 0x55 <cmd> <val>):
 *     'L', 255   -> LED AUTO (stock blink)
 *     'L', 0..100-> LED MANUAL 0..100% via PA02 / ATIM CH1N hardware PWM
 *     'P', 0     -> Soft Standby OFF (motors=0, disarmed, LEDs=0, UART active)
 *     'P', 1     -> Wake / Turn ON
 *     'O', 0/1   -> OAS flight-avoidance mode OFF/ON
 */

typedef struct __attribute__((packed)) {
    uint8_t  sync0;           /* 0xAA */
    uint8_t  sync1;           /* 0x55 */
    uint8_t  type;            /* 0x54 ('T') */
    uint8_t  len;             /* 96 (0x60) payload bytes */

    uint32_t seq;             /* +00..+03 */
    uint32_t uptime_us;       /* +04..+07 (stock 0xB9D8 microsecond timer) */

    uint32_t gx, gy, gz;      /* +08..+19: deg/s float @ 0x200005CC..5D4 */
    uint32_t ax, ay, az;      /* +20..+31: m/s^2 float @ 0x200005B0..5B8 */
    uint32_t roll, pitch, yaw;/* +32..+43: deg float @ 0x200004C4..4CC */

    uint32_t baro_pa;         /* +44..+47: float Pa @ 0x200003D0 */
    uint32_t alt_m;           /* +48..+51: float m @ 0x20000518 */
    uint32_t vbat_v;          /* +52..+55: float V @ 0x200001F0 */
    uint16_t adc_raw;         /* +56..+57: u16 @ 0x200001EE */

    uint16_t m1, m2, m3, m4;              /* +58..+65: CW_GTIM1->CCR1..CCR4 */
    uint8_t  rc_thr, rc_yaw, rc_pit, rc_rol; /* +66..+69: 0x20000A38 */
    uint16_t btn_now;         /* +70..+71: 16 RF buttons @ 0x20000A68[0..15] */
    uint16_t btn_latch;       /* +72..+73: fast-tap button latch */
    uint8_t  flags;           /* +74: Armed|Flying|RF|IMU|Baro|LowBat|Headless|FlipRdy */
    uint8_t  flags2;          /* +75: Speed[2:0]|AltHold|OptFlow|Takeoff|EStop|Calib */
    uint8_t  power_st;        /* +76: 0=Stdby, 1=ON, 2=SoftStandby */
    uint8_t  imu_type;        /* +77: bc4[0x33] */
    uint8_t  aux_mode;        /* +78: *(0x20000209) */
    uint8_t  flow_st;         /* +79: *(0x2000021B) */

    int16_t  baro_temp_x100;  /* +80..+81: Celsius * 100 */
    int32_t  baro_traw;       /* +82..+85: raw barometer temp ADC */
    uint8_t  baro_chip;       /* +86: *(0x20000A34) */
    uint8_t  led_mode;        /* +87: 0=AUTO, 1=MANUAL */
    uint8_t  led_pct;         /* +88: 0..100 % */
    uint8_t  cmd_ack;         /* +89: increments per valid UART RX command */

    uint8_t  oas_status;      /* +90: bit0=conn, bit1=avoid_en, bit2=pb07_lvl, bit3=alive_hb */
    uint8_t  oas_dirs;        /* +91: [3:0]=live raw bits, [7:4]=latched avoid bits (0xBF3) */
    uint8_t  oas_raw0;        /* +92: 0x200003DA (Pit+) */
    uint8_t  oas_raw1;        /* +93: 0x200003DB (Pit-) */
    uint8_t  oas_raw2;        /* +94: 0x200003DC (Roll+ / Left) */
    uint8_t  oas_raw3;        /* +95: 0x200003DD (Roll- / Right) */

    uint16_t crc16;           /* +96..+97 payload end (+100..+101 total) */
} DroneUartPktV4_t;

_Static_assert(sizeof(DroneUartPktV4_t) == 102U, "DroneUartPktV4_t must be 102 bytes");

typedef struct {
    uint32_t magic;       /* 0x484F4F34 ("HOO4") */
    uint32_t last_us;
    uint32_t seq;
    uint32_t oas_last_us;
    uint16_t oas_prev_tick;
    uint16_t btn_latch;
    uint8_t  prev_pwr;
    uint8_t  tx_idx;
    uint8_t  tx_len;
    uint8_t  led_mode;    /* 0=AUTO, 1=MANUAL */
    uint8_t  led_pct;     /* 0..100 */
    uint8_t  soft_off;    /* 0=Active, 1=Soft Standby */
    uint8_t  cmd_ack;
    uint8_t  rx_state;
    uint8_t  rx_cmd;
    uint8_t  oas_alive;
    uint8_t  tx_buf[108];
} HookStateV4_t;

#define HOOK_STATE ((HookStateV4_t *)0x20000F00UL)

static uint16_t read_btn_mask(void)
{
    volatile uint8_t *btns = (volatile uint8_t *)0x20000A68UL;
    uint16_t m = 0U;
    for (int i = 0; i < 16; i++) {
        if (btns[i]) {
            m |= (uint16_t)(1U << i);
        }
    }
    return m;
}

static void ensure_uart1(HookStateV4_t *s)
{
    uint32_t apb1 = CW_SYSCTRL->APBEN1;
    uint32_t afrl = CW_GPIOA->AFRL;
    uint32_t afrh = CW_GPIOA->AFRH;
    uint32_t cr1  = CW_UART1->CR1;

    if (!s->prev_pwr ||
        !(apb1 & SYSCTRL_APBEN1_UART1_Msk) ||
        ((afrl >> 28) & 0x7UL) != 1UL ||
        (afrh & 0x7UL) != 1UL ||
        (cr1 & 0x3UL) != 0x3UL) {
        ((void (*)(uint32_t))(0x0000BD14UL | 1UL))(460800UL);
        CW_GPIOA->PUR |= (1UL << 7);
        CW_UART1->IER &= ~(1UL << 2);
        CW_UART1->ICR &= ~((1UL << 2) | (1UL << 8) | (1UL << 10) | (1UL << 11));
        NVIC->ICER[0] = (1UL << 27);
        if (!s->prev_pwr) {
            s->tx_idx   = 0U;
            s->tx_len   = 0U;
            s->rx_state = 0U;
            s->prev_pwr = 1U;
        }
    }
}

static void poll_uart1_rx(HookStateV4_t *s)
{
    uint32_t isr = CW_UART1->ISR;
    if (isr & ((1UL << 8) | (1UL << 10) | (1UL << 11))) {
        CW_UART1->ICR &= ~((1UL << 8) | (1UL << 10) | (1UL << 11));
    }

    uint8_t limit = 16U;
    while ((CW_UART1->ISR & (1UL << 2)) && limit--) {
        uint8_t b = (uint8_t)(CW_UART1->RDR & 0xFFU);
        CW_UART1->ICR &= ~(1UL << 2);

        switch (s->rx_state) {
        case 0U:
            if (b == 0xAAU) {
                s->rx_state = 1U;
            }
            break;
        case 1U:
            if (b == 0x55U) {
                s->rx_state = 2U;
            } else if (b != 0xAAU) {
                s->rx_state = 0U;
            }
            break;
        case 2U:
            s->rx_cmd   = b;
            s->rx_state = 3U;
            break;
        default:
            if (s->rx_cmd == 0x4CU) { /* 'L' LED control */
                if (b == 255U) {
                    s->led_mode = 0U;
                } else {
                    s->led_mode = 1U;
                    s->led_pct  = (b > 100U) ? 100U : b;
                }
                s->cmd_ack++;
            } else if (s->rx_cmd == 0x50U) { /* 'P' Power control */
                if (b == 0U) {
                    s->soft_off = 1U;
                } else if (b == 1U) {
                    s->soft_off = 0U;
                }
                s->cmd_ack++;
            } else if (s->rx_cmd == 0x4FU) { /* 'O' OAS flight avoid enable/disable */
                if (b == 0U) {
                    *(volatile uint8_t *)0x20000BF0UL = 0U;
                    *(volatile uint8_t *)0x20000BF3UL = 0U;
                } else if (b == 1U && *(volatile uint8_t *)0x20000BF5UL) {
                    *(volatile uint8_t *)0x20000BF0UL = 1U;
                }
                s->cmd_ack++;
            }
            s->rx_state = 0U;
            break;
        }
    }
}

static void apply_led_and_power(HookStateV4_t *s)
{
    if (s->soft_off) {
        volatile uint8_t *bc4 = (volatile uint8_t *)0x20000BC4UL;
        bc4[0] = 0U; /* disarmed */
        bc4[4] = 0U; /* grounded */
        CW_GTIM1->CCR1 = 0U;
        CW_GTIM1->CCR2 = 0U;
        CW_GTIM1->CCR3 = 0U;
        CW_GTIM1->CCR4 = 0U;
        CW_GPIOA->ANALOG &= ~(1UL << 2);
        CW_GPIOA->DIR    &= ~(1UL << 2);
        CW_GPIOA->AFRL_f.AFR2 = 0U;
        CW_GPIOA->BRR = (1UL << 2);
        return;
    }

    if (s->led_mode == 0U) {
        CW_GPIOA->AFRL_f.AFR2 = 0U;
        return;
    }

    CW_GPIOA->ANALOG &= ~(1UL << 2);
    CW_GPIOA->DIR    &= ~(1UL << 2);

    if (s->led_pct == 0U) {
        CW_GPIOA->AFRL_f.AFR2 = 0U;
        CW_GPIOA->BRR = (1UL << 2);
    } else if (s->led_pct >= 100U) {
        CW_GPIOA->AFRL_f.AFR2 = 0U;
        CW_GPIOA->BSRR = (1UL << 2);
    } else {
        if (!(CW_SYSCTRL->APBEN1 & SYSCTRL_APBEN1_ATIM_Msk) || CW_ATIM->ARR != 99U) {
            CW_SYSCTRL->APBEN1 = (CW_SYSCTRL->APBEN1 & 0xFFFFU) | 0x5A5A0000UL | SYSCTRL_APBEN1_ATIM_Msk;
            CW_ATIM->CR1      = 0U;
            CW_ATIM->PSC      = 239U;
            CW_ATIM->ARR      = 99U;
            CW_ATIM->CCMR1CMP = (7UL << 4) | (1UL << 3); /* PWM2 + OC1PE */
            CW_ATIM->CCER     = (1UL << 2);              /* CC1NE=1 -> active HIGH on CH1N */
            CW_ATIM->BDTR     = (1UL << 15) | (1UL << 14);
            CW_ATIM->CCR1     = s->led_pct;
            CW_ATIM->EGR      = 1U;
            CW_ATIM->CR1      = (1UL << 7) | 1U;
        } else {
            CW_ATIM->CCR1 = s->led_pct;
        }
        CW_GPIOA->AFRL_f.AFR2 = 7U; /* PA02_AFx_ATIMCH1N */
    }
}

static int16_t compute_baro_temp_x100(int32_t *out_traw, uint8_t *out_chip)
{
    uint8_t chip = *(volatile uint8_t *)0x20000A34UL;
    int32_t traw = *(volatile int32_t *)(0x200009BCUL + 32UL);
    int32_t kt   = *(volatile int32_t *)(0x200009BCUL + 40UL);
    *out_traw = traw;
    *out_chip = chip;

    if (chip == 0U && kt != 0) {
        int16_t c0 = *(volatile int16_t *)0x200009BCUL;
        int16_t c1 = *(volatile int16_t *)0x200009BEUL;
        int32_t t  = (int32_t)c0 * 50 + (int32_t)(((int64_t)c1 * (int64_t)traw * 100LL) / (int64_t)kt);
        if (t < -5000) t = -5000;
        if (t > 12500) t = 12500;
        return (int16_t)t;
    }
    return 0;
}

static void build_packet(HookStateV4_t *s, uint32_t now_us, uint16_t cur_btn)
{
    DroneUartPktV4_t *p = (DroneUartPktV4_t *)s->tx_buf;
    volatile uint32_t *acc_f  = (volatile uint32_t *)0x200005B0UL;
    volatile uint32_t *gyr_f  = (volatile uint32_t *)0x200005CCUL;
    volatile uint32_t *euler  = (volatile uint32_t *)0x200004C4UL;
    volatile uint8_t  *bc4    = (volatile uint8_t  *)0x20000BC4UL;
    volatile uint8_t  *rcbase = (volatile uint8_t  *)0x20000A38UL;

    p->sync0     = 0xAAU;
    p->sync1     = 0x55U;
    p->type      = 0x54U;
    p->len       = 96U;
    p->seq       = ++s->seq;
    p->uptime_us = now_us;

    p->gx = gyr_f[0];
    p->gy = gyr_f[1];
    p->gz = gyr_f[2];

    p->ax = acc_f[0];
    p->ay = acc_f[1];
    p->az = acc_f[2];

    p->roll  = euler[0];
    p->pitch = euler[1];
    p->yaw   = euler[2];

    p->baro_pa = *(volatile uint32_t *)0x200003D0UL;
    p->alt_m   = *(volatile uint32_t *)0x20000518UL;
    p->vbat_v  = *(volatile uint32_t *)0x200001F0UL;
    p->adc_raw = *(volatile uint16_t *)0x200001EEUL;

    p->m1 = (uint16_t)(CW_GTIM1->CCR1 & 0xFFFFU);
    p->m2 = (uint16_t)(CW_GTIM1->CCR2 & 0xFFFFU);
    p->m3 = (uint16_t)(CW_GTIM1->CCR3 & 0xFFFFU);
    p->m4 = (uint16_t)(CW_GTIM1->CCR4 & 0xFFFFU);

    p->rc_thr = (uint8_t)(*(volatile uint16_t *)(rcbase + 0x00U) & 0xFFU);
    p->rc_yaw = (uint8_t)(*(volatile uint16_t *)(rcbase + 0x0CU) & 0xFFU);
    p->rc_pit = (uint8_t)(*(volatile uint16_t *)(rcbase + 0x18U) & 0xFFU);
    p->rc_rol = (uint8_t)(*(volatile uint16_t *)(rcbase + 0x24U) & 0xFFU);

    p->btn_now   = cur_btn;
    p->btn_latch = s->btn_latch | cur_btn;
    s->btn_latch = 0U;

    uint8_t f = 0U;
    if (bc4[0])    f |= 0x01U;
    if (bc4[4])    f |= 0x02U;
    if (bc4[7])    f |= 0x04U;
    if (bc4[0x14]) f |= 0x08U;
    if (bc4[0x15]) f |= 0x10U;
    if (bc4[0x1E]) f |= 0x20U;
    if (bc4[0x2C]) f |= 0x40U;
    if (bc4[0x23]) f |= 0x80U;
    p->flags = f;

    uint8_t f2 = (uint8_t)(bc4[0x30] & 0x07U);
    if (bc4[0x1F]) f2 |= 0x08U;
    if (bc4[0x19]) f2 |= 0x10U;
    if (bc4[0x0A]) f2 |= 0x20U;
    if (bc4[0x01]) f2 |= 0x40U;
    if (bc4[0x18]) f2 |= 0x80U;
    p->flags2 = f2;

    p->power_st = s->soft_off ? 2U : bc4[0x17];
    p->imu_type = bc4[0x33];
    p->aux_mode = *(volatile uint8_t *)0x20000209UL;
    p->flow_st  = *(volatile uint8_t *)0x2000021BUL;

    int32_t traw = 0;
    uint8_t bchip = 0U;
    p->baro_temp_x100 = compute_baro_temp_x100(&traw, &bchip);
    p->baro_traw = traw;
    p->baro_chip = bchip;
    p->led_mode  = s->led_mode;
    p->led_pct   = s->soft_off ? 0U : s->led_pct;
    p->cmd_ack   = s->cmd_ack;

    volatile uint8_t *oas_bytes = (volatile uint8_t *)0x200003DAUL;
    uint8_t conn = (*(volatile uint8_t *)0x20000BF5UL) ? 1U : 0U;
    uint8_t en   = (*(volatile uint8_t *)0x20000BF0UL) ? 1U : 0U;
    uint8_t pb7  = (CW_GPIOB->IDR & (1UL << 7)) ? 1U : 0U;
    uint8_t rbits = 0U;
    if (conn) {
        for (uint8_t k = 0; k < 4U; k++) {
            int8_t v = (int8_t)oas_bytes[k];
            if (v >= 15 && v <= 22) {
                rbits |= (uint8_t)(1U << k);
            }
        }
    }
    uint8_t lbits = conn ? ((*(volatile uint8_t *)0x20000BF3UL) & 0x0FU) : 0U;
    p->oas_status = (uint8_t)(conn | (en << 1) | (pb7 << 2) | (s->oas_alive ? 8U : 0U));
    p->oas_dirs   = (uint8_t)(rbits | (lbits << 4));
    p->oas_raw0   = oas_bytes[0];
    p->oas_raw1   = oas_bytes[1];
    p->oas_raw2   = oas_bytes[2];
    p->oas_raw3   = oas_bytes[3];

    uint16_t crc = 0xFFFFU;
    for (int i = 2; i < 100; i++) {
        crc ^= (uint16_t)s->tx_buf[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1U) ? ((crc >> 1) ^ 0xA001U) : (crc >> 1);
        }
    }
    p->crc16  = crc;
    s->tx_idx = 0U;
    s->tx_len = 102U;
}

__attribute__((section(".text.entry")))
void tele_hook_entry(void)
{
    /* 1. Call original stock housekeeping (0x8898) */
    ((void (*)(void))(0x00008898UL | 1UL))();

    HookStateV4_t *s = HOOK_STATE;
    if (s->magic != 0x484F4F34UL) {
        s->magic         = 0x484F4F34UL;
        s->last_us       = 0UL;
        s->seq           = 0UL;
        s->oas_last_us   = 0UL;
        s->oas_prev_tick = 0U;
        s->btn_latch     = 0U;
        s->prev_pwr      = 0U;
        s->tx_idx        = 0U;
        s->tx_len        = 0U;
        s->led_mode      = 0U;
        s->led_pct       = 100U;
        s->soft_off      = 0U;
        s->cmd_ack       = 0U;
        s->rx_state      = 0U;
        s->rx_cmd        = 0U;
        s->oas_alive     = 0U;
    }

    /* 2. Auto-verify & repair UART1 clocks / PA07+PA08 AF1 / mask stock IRQ */
    ensure_uart1(s);

    /* 3. Process incoming bidirectional UART1 commands (LED / Power / OAS) */
    poll_uart1_rx(s);

    /* 4. Apply LED brightness / mode & Soft-Standby safety */
    apply_led_and_power(s);

    /* 5. Latch any short button press across every fast main-loop tick */
    uint16_t cur_btn = read_btn_mask();
    s->btn_latch |= cur_btn;

    /* 6. Monitor PB07 OAS pulse counter (0x200003D8) to detect live connect/unplug */
    uint32_t now_us = ((uint32_t (*)(void))(0x0000B9D8UL | 1UL))();
    uint16_t oas_tick = *(volatile uint16_t *)0x200003D8UL;
    if (oas_tick < s->oas_prev_tick) {
        s->oas_last_us = now_us;
        s->oas_alive   = 1U;
    } else if (s->oas_alive && (uint32_t)(now_us - s->oas_last_us) > 2500000UL) {
        s->oas_alive = 0U;
        *(volatile uint8_t *)0x20000BF5UL = 0U;
        *(volatile uint8_t *)0x20000BF3UL = 0U;
        *(volatile uint32_t *)0x200003DAUL = 0UL;
    }
    s->oas_prev_tick = oas_tick;

    /* 7. Snapshot full telemetry at 50 Hz (20,000 us) */
    if (s->tx_idx >= s->tx_len && (uint32_t)(now_us - s->last_us) >= 20000UL) {
        s->last_us = now_us;
        build_packet(s, now_us, cur_btn);
    }

    /* 8. Fast 26-byte burst TX drain (~4 loop passes -> true 50.0 Hz) */
    uint8_t burst = 26U;
    while (s->tx_idx < s->tx_len && burst--) {
        uint32_t spin = 1200U;
        while (!(CW_UART1->ISR & 1UL) && --spin) {
        }
        if (!(CW_UART1->ISR & 1UL)) {
            break;
        }
        CW_UART1->TDR = s->tx_buf[s->tx_idx++];
    }
}
