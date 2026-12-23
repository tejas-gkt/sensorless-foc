/* NUCLEO-F411RE with an X-NUCLEO-IHM07M1 motor board (L6230), set to three shunts.
 *
 *   PA8 PA9 PA10     TIM1 channels 1 to 3, to the three half bridges
 *   PC10 PC11 PC12   enable the half bridges
 *   PA11             low when the L6230 has switched itself off
 *   PA0 PC1 PC0      currents of the phases U, V, W
 *   PA1              supply voltage        PB1  potentiometer on the motor board
 *   PC13             blue button           PA2  messages, 115200 baud, over USB
 *
 * The potentiometer sets the speed; below 5 % the motor stops. The button measures the
 * motor, or clears a fault. Runs at 100 MHz from the internal clock.
 *
 * TIM1 counts up and down. A half bridge is high while the counter is below its
 * compare value, so around the peak all three are low, and the motor currents flow
 * through the shunts. That is when the ADC samples them. Its interrupt runs the
 * controller, and the new duty cycles are taken over at the next peak: exactly the
 * delay of one period that foc.c expects. */
#include "../../core/ident.h"
#include "motor.h"

#define REG(a) (*(volatile uint32_t *)(a))
#define RCC 0x40023800u
#define FLASH_ACR REG(0x40023C00u)
#define GPIOA 0x40020000u
#define GPIOB 0x40020400u
#define GPIOC 0x40020800u
#define TIM1 0x40010000u
#define ADC1 0x40012000u
#define USART2 0x40004400u
#define SYST 0xE000E010u
#define HALF (100000000u / 20000u / 2u) /* counter peak */
#define BRIDGES (7u << 10)

/* 0.33 ohm shunts and an amplifier of 1.53, which inverts. 12 bits over 3.3 V. */
#define AMP_PER_LSB (3.3f / 4096.0f / (1.53f * 0.33f))
#define VOLT_PER_LSB (3.3f / 4096.0f * (169.0f + 9.31f) / 9.31f)

enum { DO_ZERO, DO_RUN, DO_IDENT };
static volatile int mode = DO_ZERO;
static foc drive;
static ident meter;
static drive_config config;
static motor_params motor;
static float zero[3];
static volatile uint32_t samples, busiest;
static volatile float speed_wanted;
static volatile bool clear_wanted;

static void bridges(bool on) { REG(GPIOC + 0x18u) = on ? BRIDGES : BRIDGES << 16; }
void port_panic(void) { bridges(false); }

void ADC_IRQHandler(void)
{
    const uint32_t start = REG(SYST + 8u);
    REG(ADC1) = ~(1u << 2); /* JEOC */
    const float raw[3] = {(float)REG(ADC1 + 0x3Cu), (float)REG(ADC1 + 0x40u), (float)REG(ADC1 + 0x44u)};
    if (mode == DO_ZERO) { /* bridges are off, no current flows */
        if (samples < 4096u) for (int k = 0; k < 3; k++) zero[k] += raw[k] / 4096.0f;
        samples = samples + 1u;
        return;
    }
    const foc_input in = {(zero[0] - raw[0]) * AMP_PER_LSB, (zero[1] - raw[1]) * AMP_PER_LSB,
                          (zero[2] - raw[2]) * AMP_PER_LSB, (float)REG(ADC1 + 0x48u) * VOLT_PER_LSB};
    foc_output out;
    /* The L6230 pulls this low when it is too hot or its current is too high. */
    const bool tripped = !(REG(GPIOA + 0x10u) & (1u << 11));
    if (mode == DO_IDENT) {
        if (tripped) meter.state = IDENT_FAILED;
        ident_step(&meter, &in, &out);
    } else {
        if (tripped && drive.state != FOC_FAULT) foc_trip(&drive, FAULT_CURRENT);
        if (clear_wanted) {
            foc_clear_fault(&drive);
            clear_wanted = false;
        }
        foc_set_speed(&drive, speed_wanted);
        foc_step(&drive, &in, &out);
    }
    for (uint32_t k = 0; k < 3u; k++) REG(TIM1 + 0x34u + 4u * k) = (uint32_t)(out.duty[k] * (float)HALF + 0.5f);
    bridges(out.enable);
    const uint32_t used = (start - REG(SYST + 8u)) & 0xFFFFFFu; /* counts down */
    if (used > busiest) busiest = used;
}

static void wait_for(uint32_t reg, uint32_t mask, uint32_t want)
{
    while ((REG(reg) & mask) != want) {}
}
static void setup_clock(void)
{
    REG(RCC + 0x40u) |= 1u << 28; /* PWR: the highest voltage scale, for 100 MHz */
    (void)REG(RCC + 0x40u);
    REG(0x40007000u) |= 3u << 14;
    FLASH_ACR = 3u | (7u << 8);                             /* 3 wait states, caches on */
    REG(RCC + 0x04u) = 16u | (200u << 6) | (4u << 24);      /* 16 MHz / 16 * 200 / 2 */
    REG(RCC) |= 1u << 24;
    wait_for(RCC, 1u << 25, 1u << 25);
    REG(RCC + 0x08u) = (4u << 10) | 2u; /* APB1 50 MHz, APB2 100 MHz */
    wait_for(RCC + 0x08u, 3u << 2, 2u << 2);
    REG(SYST + 4u) = 0xFFFFFFu; /* free-running, for time measurements */
    REG(SYST + 8u) = 0;
    REG(SYST) = 5;
}
static void delay_ms(uint32_t ms)
{
    for (; ms; ms--) {
        const uint32_t t0 = REG(SYST + 8u);
        while (((t0 - REG(SYST + 8u)) & 0xFFFFFFu) < 100000u) {}
    }
}
static void setup_pins(void)
{
    REG(RCC + 0x30u) |= 7u;                             /* GPIOA to GPIOC */
    REG(RCC + 0x40u) |= 1u << 17;                       /* USART2 */
    REG(RCC + 0x44u) |= (1u << 0) | (1u << 8);          /* TIM1, ADC1 */
    (void)REG(RCC + 0x44u);
    bridges(false);
    REG(GPIOC) = (REG(GPIOC) & ~0x03F0000Fu) | 0x0150000Fu; /* PC10-12 output, PC0-1 analog */
    /* PA0, PA1 analog; PA2, PA8, PA9, PA10 alternate function; PA11 input with pull-up */
    REG(GPIOA) = (REG(GPIOA) & ~0x00FF003Fu) | 0x002A002Fu;
    REG(GPIOA + 0x0Cu) = (REG(GPIOA + 0x0Cu) & ~(3u << 22)) | (1u << 22);
    REG(GPIOA + 0x20u) = (REG(GPIOA + 0x20u) & ~0xF00u) | 0x700u;
    REG(GPIOA + 0x24u) = (REG(GPIOA + 0x24u) & ~0xFFFu) | 0x111u;
    REG(GPIOB) |= 3u << 2; /* PB1 analog */
    REG(USART2 + 0x08u) = 434; /* 50 MHz / 115200 */
    REG(USART2 + 0x0Cu) = (1u << 13) | (1u << 3);
}
static void setup_adc(void)
{
    REG(ADC1 + 0x304u) = 1u << 16;               /* 25 MHz */
    REG(ADC1 + 0x0Cu) = 0;                       /* 3 cycles for channels 10, 11 */
    REG(ADC1 + 0x10u) = (1u << 3) | (4u << 27);  /* 15 for the supply, 84 for the potentiometer */
    REG(ADC1 + 0x38u) = (3u << 20) | (1u << 15) | (10u << 10) | (11u << 5) | 0u; /* U, V, W, supply */
    REG(ADC1 + 0x34u) = 9;
    REG(ADC1 + 0x04u) = (1u << 8) | (1u << 7);   /* scan, interrupt after the injected group */
    REG(ADC1 + 0x08u) = (1u << 20) | (1u << 16) | 1u; /* injected group on the rising edge of TIM1 TRGO */
    REG(0xE000E100u) = 1u << 18;
}
static void setup_pwm(void)
{
    REG(TIM1) = (3u << 5) | (1u << 7);
    REG(TIM1 + 0x2Cu) = HALF;
    for (uint32_t k = 0; k < 3u; k++) REG(TIM1 + 0x34u + 4u * k) = HALF / 2u;
    /* Channel 4 starts the ADC 0.9 us before the peak, so that the three currents are
     * sampled around it. */
    REG(TIM1 + 0x40u) = HALF - 90u;
    REG(TIM1 + 0x18u) = 0x6868u;             /* channels 1 and 2: high below the compare value */
    REG(TIM1 + 0x1Cu) = 0x7868u;             /* channel 3 likewise, channel 4 inverted */
    REG(TIM1 + 0x20u) = 0x1111u;
    REG(TIM1 + 0x04u) = 7u << 4;             /* TRGO is channel 4 */
    REG(TIM1 + 0x30u) = 1;                   /* new values every second turning point ... */
    REG(TIM1 + 0x14u) = 1;
    REG(TIM1) |= 1;
    /* ... and that must be the peak. Whether it is depends on how the timer was
     * started, on which the manuals of this family contradict each other. So look, and
     * if it is the wrong one, shift by one. After the peak, the counter runs down. */
    for (;;) {
        REG(TIM1 + 0x10u) = 0;
        wait_for(TIM1 + 0x10u, 1, 1);
        if (REG(TIM1) & (1u << 4)) break;
        REG(TIM1 + 0x30u) = 0; /* loaded at the next update, and counts for one turn */
        REG(TIM1 + 0x10u) = 0;
        wait_for(TIM1 + 0x10u, 1, 1);
        REG(TIM1 + 0x30u) = 1;
    }
    REG(TIM1 + 0x44u) = 1u << 15; /* outputs on */
}

static void put(char c)
{
    while (!(REG(USART2) & (1u << 7))) {}
    REG(USART2 + 4u) = (uint8_t)c;
}
static void text(const char *s) { while (*s) put(*s++); }
static void number(float x, int digits) /* with that many digits after the point */
{
    if (x < 0.0f) { put('-'); x = -x; }
    float unit = 1.0f;
    for (int k = 0; k < digits; k++) unit *= 10.0f;
    uint32_t n = (uint32_t)(x * unit + 0.5f), size = 1;
    while (n / size >= 10u || size < (uint32_t)unit) size *= 10u;
    for (; size; size /= 10u) {
        put((char)('0' + n / size));
        n %= size;
        if (digits && size == (uint32_t)unit) put('.');
    }
}
static float potentiometer(void)
{
    REG(ADC1 + 0x08u) |= 1u << 30;
    wait_for(ADC1, 1u << 1, 1u << 1);
    return (float)REG(ADC1 + 0x4Cu) / 4095.0f;
}
static bool pressed(void)
{
    static bool last;
    const bool now = !(REG(GPIOC + 0x10u) & (1u << 13)), edge = now && !last;
    last = now;
    return edge;
}
/* The interrupt writes these all the time; take a copy of one moment. */
static foc snapshot(void)
{
    __asm volatile("cpsid i" ::: "memory");
    const foc f = drive;
    __asm volatile("cpsie i" ::: "memory");
    return f;
}
static void measure_motor(void)
{
    text("measuring, the motor will turn\r\n");
    ident_init(&meter, &motor, &config, 0.25f * motor.max_speed);
    mode = DO_IDENT;
    while (*(volatile ident_state *)&meter.state < IDENT_DONE) {}
    __asm volatile("" ::: "memory");
    mode = DO_RUN;
    if (meter.state == IDENT_FAILED) {
        text("failed: is the motor connected, and free to turn?\r\n");
        return;
    }
    text("R ");
    number(meter.m.r * 1e3f, 1);
    text(" mohm, Ld ");
    number(meter.m.ld * 1e6f, 1);
    text(" uH, Lq ");
    number(meter.m.lq * 1e6f, 1);
    text(" uH, flux ");
    number(meter.m.flux * 1e3f, 4);
    text(" mWb. Used until the next reset; copy them to motor.h\r\n");
    __asm volatile("cpsid i" ::: "memory");
    motor = meter.m;
    foc_init(&drive, &motor, &config);
    __asm volatile("cpsie i" ::: "memory");
}
int main(void)
{
    static const char *const state[] = {"idle", "catch", "align", "ramp", "run", "FAULT"};
    static const char *const fault[] = {"", " current", " supply low", " supply high", " start", " stall", " sensor"};
    setup_clock();
    setup_pins();
    motor = (motor_params){MOTOR_R, MOTOR_LD, MOTOR_LQ, MOTOR_FLUX, MOTOR_INERTIA, MOTOR_MAX_A, MOTOR_MAX_SPEED, MOTOR_POLE_PAIRS};
    config = foc_default_config();
    config.max_duty = 0.92f;      /* 4 us with all low sides on, for the measurement */
    config.dead_time = 1.0e-6f;   /* inside the L6230, typical */
    config.trip_current = 2.8f;   /* the amplifiers reach 3.2 A */
    config.vbus_min = 7.0f;
    config.vbus_regen = 20.0f;
    config.vbus_max = 28.0f;
    foc_init(&drive, &motor, &config);
    setup_pwm();
    delay_ms(10);
    setup_adc();
    while (samples < 4096u) {}
    __asm volatile("" ::: "memory");
    for (int k = 0; k < 3; k++)
        if (zero[k] < 1600.0f || zero[k] > 2500.0f) {
            text("current sensors do not read zero: motor board missing, or jumpers J5 and J6 not set to three shunts?\r\n");
            for (;;) {}
        }
    mode = DO_RUN;
    for (uint32_t n = 0;; n++) {
        delay_ms(20);
        const float p = potentiometer();
        speed_wanted = p < 0.05f ? 0.0f : p * motor.max_speed;
        const foc now = snapshot();
        if (pressed()) {
            if (now.state == FOC_FAULT) clear_wanted = true;
            else if (now.state == FOC_IDLE) measure_motor();
        }
        if (n % 25u == 0) {
            text(state[now.state]);
            text(fault[now.fault]);
            text(" speed ");
            number(now.obs.speed / motor.pole_pairs * 9.5493f, 0);
            text(" rpm, current ");
            number(now.i.b, 2);
            text(" A, R ");
            number(now.m.r, 3);
            text(" ohm, longest step ");
            number((float)busiest / 100.0f, 1);
            text(" us\r\n");
        }
    }
}
