/* The same controller and the same simulated motors, on the PC and as a Cortex-M4F
 * program. Prints numbers for test_qemu.py to compare, as integers since the small C
 * library prints no floats. On the target it also measures the time of each step. */
#include "../core/ident.h"
#include "../sim/plant.h"
#include <stdio.h>

#ifdef TARGET
uint32_t port_ticks(void); /* counts up */
#else
static uint32_t port_ticks(void) { return 0; }
#endif
static uint32_t longest[FOC_FAULT + 1], overhead;
static double total[FOC_FAULT + 1];
static uint32_t count[FOC_FAULT + 1];

static void drive(int k)
{
    static plant s;
    static foc f;
    const motor_params m = plant_known(k);
    const drive_config c = plant_config(k);
    foc_input in;
    foc_output out;
    plant_init(&s, &plant_motors[k], 3);
    s.theta = 2;
    foc_init(&f, &m, &c);
    foc_set_speed(&f, 0.5f * m.max_speed);
    for (int n = 0; n < 25000; n++) {
        if (n == 15000) s.load = 0.4 * 1.5 * s.p.pole_pairs * s.p.flux * (double)m.max_current;
        if (n == 19000) foc_set_speed(&f, 1.3f * m.max_speed);
        plant_sample(&s, &in);
        const double theta = s.theta;
        const uint32_t t0 = port_ticks();
        foc_step(&f, &in, &out);
        const uint32_t t = port_ticks() - t0 - overhead;
        if (t > longest[f.state]) longest[f.state] = t;
        total[f.state] += t;
        count[f.state]++;
        plant_step(&s, &out, (double)c.pwm_hz);
        if (n % 1000 == 999)
            printf("motor %d t %d state %d speed %d angle %d iq %d r %d\n", k, (n + 1) / 20, (int)f.state,
                   (int)lround(s.wm * s.p.pole_pairs), (int)lround(remainder((double)f.obs.angle - theta, 6.283185307) * 5729.578),
                   (int)lround(s.iq * 1000), (int)lroundf(f.m.r * 100000.0f));
    }
}
static void measure(int k)
{
    static plant s;
    static ident d;
    const motor_params m = plant_known(k);
    const drive_config c = plant_config(k);
    motor_params rough = m;
    rough.r = rough.ld = rough.lq = rough.flux = 0.0f;
    foc_input in;
    foc_output out;
    plant_init(&s, &plant_motors[k], 9);
    ident_init(&d, &rough, &c, 0.25f * m.max_speed);
    for (int n = 0; n < 100000 && d.state < IDENT_DONE; n++) {
        plant_sample(&s, &in);
        ident_step(&d, &in, &out);
        plant_step(&s, &out, (double)c.pwm_hz);
    }
    printf("ident %d state %d r %d ld %d lq %d flux %d\n", k, (int)d.state, (int)lroundf(d.m.r * 1e6f),
           (int)lroundf(d.m.ld * 1e9f), (int)lroundf(d.m.lq * 1e9f), (int)lroundf(d.m.flux * 1e8f));
}
int main(void)
{
    const uint32_t t0 = port_ticks();
    overhead = port_ticks() - t0;
#ifdef MOTOR /* one motor per program, to let several emulators share the work */
    drive(MOTOR);
    measure(MOTOR);
#else
    for (int k = 0; k < 3; k++) {
        drive(k);
        measure(k);
    }
#endif
    for (int s = FOC_CATCH; s <= FOC_RUN; s++)
        printf("time state %d mean %d longest %d\n", s, count[s] ? (int)lround(total[s] / count[s]) : 0, (int)longest[s]);
    puts("end");
    return 0;
}
