/* Unit tests: the arithmetic, the modulation, the protection, and nonsense inputs. */
#include "../core/ident.h"
#include "../sim/plant.h"
#include "check.h"

static unsigned rng = 1;
static double uniform(double lo, double hi)
{
    rng = rng * 1664525u + 1013904223u;
    return lo + (hi - lo) * (double)(rng >> 8) / 16777216.0;
}

static void test_math(void)
{
    double worst_sin = 0, worst_atan = 0;
    for (int n = 0; n <= 1000000; n++) {
        const float x = clampf((float)(-M_PI + 2 * M_PI * n / 1000000), -PI_F, PI_F);
        const vec2 cs = cos_sin(x);
        worst_sin = fmax(worst_sin, fmax(fabs((double)cs.b - sin((double)x)), fabs((double)cs.a - cos((double)x))));
        const double r = uniform(1e-6, 1e3);
        const float a = fast_atan2((float)(r * sin((double)x)), (float)(r * cos((double)x)));
        worst_atan = fmax(worst_atan, fabs(remainder((double)a - (double)x, 2 * M_PI)));
    }
    printf("largest error: sine %.1e, angle %.1e rad\n", worst_sin, worst_atan);
    CHECK(worst_sin < 5e-7);
    CHECK(worst_atan < 5e-6);
    CHECK(fast_atan2(0, 0) == 0.0f);
    for (int n = 0; n < 10000; n++) {
        const double x = uniform(-20, 20);
        const float w = wrap((float)x);
        CHECK(w >= -PI_F && w < PI_F && fabs(remainder((double)w - x, 2 * M_PI)) < 1e-5);
        const vec2 v = {(float)uniform(-9, 9), (float)uniform(-9, 9)}, cs = cos_sin(w);
        const vec2 back = unpark(park(v, cs), cs);
        CHECK(fabsf(back.a - v.a) < 2e-5f && fabsf(back.b - v.b) < 2e-5f);
    }
}

static void test_modulation(void)
{
    drive_config c = foc_default_config();
    for (int n = 0; n < 100000; n++) {
        const float vbus = (float)uniform(10, 32), angle = (float)uniform(-M_PI, M_PI);
        const float len = foc_voltage_limit(&c, vbus) * (float)uniform(0, 1);
        const vec2 cs = cos_sin(wrap(angle)), v = {len * cs.a, len * cs.b};
        float d[3];
        /* without dead time: the motor gets exactly the voltage asked for */
        c.dead_time = 0;
        foc_modulate(&c, v, 1, -1, 0, vbus, d);
        const vec2 got = clarke(d[0] * vbus, d[1] * vbus, d[2] * vbus);
        CHECK(fabsf(got.a - v.a) < 1e-4f * vbus && fabsf(got.b - v.b) < 1e-4f * vbus);
        const float hi = fmaxf(d[0], fmaxf(d[1], d[2])), lo = fminf(d[0], fminf(d[1], d[2]));
        CHECK(hi <= c.max_duty + 1e-5f && fabsf(hi + lo - 1.0f) < 1e-5f);
        /* with it: each phase gets back what it loses. Not at the limit, where there is no room. */
        c.dead_time = 0.5e-6f;
        const float i[3] = {3, -2, -1}, lost = c.dead_time * c.pwm_hz;
        const vec2 w = {0.9f * v.a, 0.9f * v.b};
        foc_modulate(&c, w, i[0], i[1], i[2], vbus, d);
        float p[3];
        for (int k = 0; k < 3; k++) p[k] = (d[k] - lost * signf(i[k])) * vbus;
        const vec2 real = clarke(p[0], p[1], p[2]);
        CHECK(fabsf(real.a - w.a) < 1e-4f * vbus && fabsf(real.b - w.b) < 1e-4f * vbus);
    }
    float d[3]; /* far too much: still within the limits */
    foc_modulate(&c, (vec2){1e6f, -1e6f}, 0, 0, 0, 24, d);
    for (int k = 0; k < 3; k++) CHECK(d[k] >= 1 - c.max_duty && d[k] <= c.max_duty);
}

static foc running(plant *s, foc_input *in, foc_output *out)
{
    foc f;
    const motor_params m = plant_known(0);
    const drive_config c = plant_config(0);
    plant_init(s, &plant_motors[0], 1);
    foc_init(&f, &m, &c);
    foc_set_speed(&f, 0.5f * m.max_speed);
    for (int n = 0; n < 20000; n++) {
        plant_sample(s, in);
        foc_step(&f, in, out);
        plant_step(s, out, 20000);
    }
    CHECK(f.state == FOC_RUN && out->enable);
    return f;
}
static void test_protection(void)
{
    plant s;
    foc_input in;
    foc_output out;
    const foc good = running(&s, &in, &out);
    const struct { foc_input in; foc_fault why; int steps; } bad[] = {
        {{0, -17.5f, 17.5f, 24}, FAULT_NONE, 1}, /* the limit is 0.9 * 20 A = 18 A */
        {{0, -18.5f, 18.5f, 24}, FAULT_CURRENT, 1},
        {{18.5f, -10, -8.5f, 24}, FAULT_CURRENT, 1},
        {{0, 0, 0, 14.0f}, FAULT_VBUS_LOW, 1},
        {{0, 0, 0, 34.0f}, FAULT_VBUS_HIGH, 1},
        {{4, 0, 0, 24}, FAULT_SENSOR, 11}, /* the sum must be zero */
        {{4, 0, 0, 24}, FAULT_NONE, 10},   /* but a short disturbance is accepted */
    };
    for (unsigned k = 0; k < sizeof bad / sizeof *bad; k++) {
        foc f = good;
        for (int n = 0; n < bad[k].steps; n++) foc_step(&f, &bad[k].in, &out);
        CHECK(f.fault == bad[k].why);
        CHECK(out.enable == (bad[k].why == FAULT_NONE));
        if (bad[k].why == FAULT_NONE) continue;
        foc_step(&f, &in, &out); /* healthy again: must stay off */
        CHECK(!out.enable);
        foc_set_speed(&f, 100);
        foc_step(&f, &in, &out);
        CHECK(!out.enable);
        foc_clear_fault(&f);
        foc_step(&f, &in, &out);
        CHECK(!out.enable && f.state == FOC_IDLE);
        foc_set_speed(&f, 100);
        foc_step(&f, &in, &out);
        CHECK(out.enable);
    }
    foc f = good;
    foc_trip(&f, FAULT_CURRENT);
    foc_step(&f, &in, &out);
    CHECK(!out.enable && f.fault == FAULT_CURRENT);
}

/* Whatever is measured, and in whatever order commands come: no endless loop, no
 * undefined behaviour, duty cycles within their limits. */
static void test_nonsense(void)
{
    int seen[6] = {0};
    for (int run = 0; run < 300; run++) {
        const int k = run % 3;
        const motor_params m = plant_known(k);
        const drive_config c = plant_config(k);
        foc f;
        ident d;
        foc_init(&f, &m, &c);
        ident_init(&d, &m, &c, 0.25f * m.max_speed);
        const double size = pow(10, uniform(-2, 0.3)) * (double)c.trip_current;
        for (int n = 0; n < 15000; n++) {
            if (n % 1500 == 0) {
                foc_clear_fault(&f);
                foc_set_speed(&f, (float)uniform(-2, 2) * m.max_speed);
            }
            if (uniform(0, 1) < 1e-4) { /* also from the middle of any state */
                f.state = FOC_RUN;
                f.fault = FAULT_NONE;
            }
            const double ia = uniform(-size, size), ib = uniform(-size, size);
            const double swing = run % 2 ? 0.0 : 0.41;
            const foc_input in = {(float)ia, (float)ib, (float)(-ia - ib),
                                  (float)(uniform(1 - swing, 1 + swing) * plant_motors[k].vbus)};
            foc_output o[2];
            foc_step(&f, &in, &o[0]);
            ident_step(&d, &in, &o[1]);
            seen[f.state]++;
            for (int j = 0; j < 2; j++)
                for (int p = 0; p < 3; p++) CHECK(o[j].duty[p] >= 1 - c.max_duty && o[j].duty[p] <= c.max_duty);
        }
    }
    printf("steps with random inputs, by state:");
    for (int k = 0; k < 6; k++) printf(" %d", seen[k]);
    puts("");
    CHECK(seen[FOC_CATCH] > 1000 && seen[FOC_ALIGN] > 1000 && seen[FOC_RUN] > 1000 && seen[FOC_FAULT] > 1000);
}
int main(void)
{
    test_math();
    test_modulation();
    test_protection();
    test_nonsense();
    printf("%d checks, %d failed\n", g_checks, g_fails);
    return g_fails != 0;
}
