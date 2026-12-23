#include "ident.h"

#include <string.h>

#define SETTLE 0.4f  /* s, before averaging */
#define AVERAGE 0.1f
#define HALF 2u      /* periods per half wave of the inductance measurement */

void ident_init(ident *d, const motor_params *known, const drive_config *c, float spin_speed)
{
    memset(d, 0, sizeof *d);
    d->c = *c;
    d->m = *known;
    d->dt = 1.0f / c->pwm_hz;
    d->current = 0.6f * known->max_current;
    d->spin_speed = spin_speed;
}
static void next(ident *d, ident_state s)
{
    d->state = s;
    d->t = d->n = 0;
    d->v_sum = d->i_sum = 0.0f;
    d->e_sum = (vec2){0};
}
/* Integral-only control: it is stable without knowing the winding. */
static vec2 slow_control(ident *d, vec2 i, vec2 ref, float v_max)
{
    const float g = 40.0f * d->dt;
    d->integ.a = clampf(d->integ.a + g * (ref.a - i.a), -v_max, v_max);
    d->integ.b = clampf(d->integ.b + g * (ref.b - i.b), -v_max, v_max);
    return d->integ;
}
void ident_step(ident *d, const foc_input *in, foc_output *out)
{
    out->enable = false;
    out->duty[0] = out->duty[1] = out->duty[2] = 0.5f;
    if (d->state >= IDENT_DONE) return;
    const float trip = d->c.trip_current;
    if (fabsf(in->ia) > trip || fabsf(in->ib) > trip || fabsf(in->ic) > trip ||
        in->vbus < d->c.vbus_min || in->vbus > d->c.vbus_max) {
        d->state = IDENT_FAILED;
        return;
    }
    const float v_max = foc_voltage_limit(&d->c, in->vbus), time = (float)d->t++ * d->dt;
    const vec2 i_ab = clarke(in->ia, in->ib, in->ic);
    vec2 cs = cos_sin(d->angle);
    const vec2 i = park(i_ab, cs);
    vec2 v = {0};

    switch (d->state) {
    case IDENT_LOW:
    case IDENT_HIGH: {
        /* R from the difference of two currents, so that constant losses cancel. The
         * rotor aligns with the current; first across, to get off a dead point. */
        const bool low = d->state == IDENT_LOW;
        if (low) d->angle = time < 0.2f ? 0.5f * PI_F : 0.0f;
        v = slow_control(d, i, (vec2){low ? 0.5f * d->current : d->current, 0.0f}, v_max);
        if (time > SETTLE + (low ? 0.2f : 0.0f)) {
            d->v_sum += v.a;
            d->i_sum += i.a;
            if ((float)++d->n * d->dt >= AVERAGE) {
                const float vm = d->v_sum / (float)d->n, im = d->i_sum / (float)d->n;
                if (low) {
                    d->v_low = vm;
                    d->i_low = im;
                    next(d, IDENT_HIGH);
                } else {
                    d->m.r = (vm - d->v_low) / (im - d->i_low);
                    if (im < 0.8f * d->current || !(d->m.r > 0.0f)) { d->state = IDENT_FAILED; return; }
                    d->hf = 0.02f * v_max;
                    next(d, IDENT_LD);
                }
            }
        }
        break;
    }
    case IDENT_LD:
    case IDENT_LQ: {
        /* A square wave on top of the holding voltage, along or across the magnet, too
         * fast for the rotor. The current rises by V T / L in each half wave. */
        const bool along = d->state == IDENT_LD;
        const uint32_t phase = d->t % (2u * HALF);
        const float wave = phase < HALF ? d->hf : -d->hf;
        v = d->integ;
        *(along ? &v.a : &v.b) += wave;
        /* Set now, the voltage acts between the next two samples: the full swing shows
         * two samples after the last period of a half wave was set. */
        const float x = along ? i.a : i.b;
        if (phase == HALF + 1u) d->i_last.a = x; /* top */
        if (phase == 1u && d->t > 40u) {         /* bottom */
            const float swing = d->i_last.a - x, want = 0.25f * d->current;
            if (d->n == 0 && swing < want && d->hf < 0.5f * v_max) {
                d->hf *= 1.1f;                   /* find a swing that can be measured well */
                break;
            }
            d->n++;
            if (d->n > 50u) d->i_sum += swing;
            if (d->n == 450u) {
                const float swing_mean = d->i_sum / 400.0f, half = (float)HALF * d->dt;
                /* Resistance bends the ramps a little: with x = R T / L of a half wave,
                 * the swing is 2 V / R * tanh(x / 2). */
                const float th = clampf(swing_mean * d->m.r / (2.0f * d->hf), 0.0f, 0.95f);
                const float l = d->m.r * half / logf((1.0f + th) / (1.0f - th));
                *(along ? &d->m.ld : &d->m.lq) = l;
                d->hf = 0.02f * v_max;
                next(d, along ? IDENT_LQ : IDENT_SPIN);
                if (!along) d->i_last = i_ab;
            }
        }
        break;
    }
    case IDENT_SPIN: {
        /* Drag the rotor along and see how much voltage it adds: with the current and
         * the winding known, the rest comes from the magnet. */
        const float slope = d->spin_speed / 0.8f;
        d->speed = clampf(d->speed + slope * d->dt, 0.0f, d->spin_speed);
        d->angle = wrap(d->angle + d->dt * d->speed);
        cs = cos_sin(d->angle);
        const vec2 i_now = park(i_ab, cs), acted = park(d->v_now, cs);
        const float kp = 2.0f * PI_F * 300.0f;
        const vec2 e = {d->current - i_now.a, -i_now.b};
        d->integ.a += d->dt * kp * d->m.r * e.a;
        d->integ.b += d->dt * kp * d->m.r * e.b;
        v = (vec2){clampf(kp * d->m.ld * e.a + d->integ.a, -v_max, v_max),
                   clampf(kp * d->m.ld * e.b + d->integ.b, -v_max, v_max)};
        if (time > 1.3f) {
            d->e_sum.a += acted.a - d->m.r * i_now.a + d->speed * d->m.lq * i_now.b;
            d->e_sum.b += acted.b - d->m.r * i_now.b - d->speed * d->m.lq * i_now.a;
            if (++d->n == 10000u) {
                /* The voltage points along the rotor's q axis, which shows how the
                 * current lies in the rotor. Its d part adds (Ld - Lq) id to the flux. */
                const float e_mag = mag(d->e_sum), id = d->current * d->e_sum.b / e_mag;
                d->m.flux = e_mag / 10000.0f / d->speed + (d->m.lq - d->m.ld) * id;
                next(d, IDENT_DONE);
                return;
            }
        }
        cs = cos_sin(wrap(d->angle + 1.5f * d->dt * d->speed));
        break;
    }
    default: return;
    }
    const vec2 ab = unpark(v, cs);
    d->v_now = d->v_wait;
    d->v_wait = ab;
    foc_modulate(&d->c, ab, in->ia, in->ib, in->ic, in->vbus, out->duty);
    out->enable = true;
}
