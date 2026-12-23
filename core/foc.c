#include "foc.h"

#include <string.h>

#define SPEED_DIVIDER 20u /* current loops per speed loop */

drive_config foc_default_config(void)
{
    return (drive_config){
        .pwm_hz = 20000.0f, .max_duty = 0.95f, .dead_time = 0.5e-6f,
        .trip_current = 15.0f, .vbus_min = 10.0f, .vbus_max = 32.0f, .vbus_regen = 27.0f,
        .current_bandwidth = 2.0f * PI_F * 800.0f, .speed_bandwidth = 2.0f * PI_F * 15.0f,
        .observer_gain = 300.0f, .pll_bandwidth = 2.0f * PI_F * 80.0f,
        .start_current = 0.6f, .handover_speed = 0.12f, .min_speed = 0.08f,
    };
}
void foc_init(foc *f, const motor_params *m, const drive_config *c)
{
    memset(f, 0, sizeof *f);
    f->m = *m;
    f->r_told = m->r;
    f->c = *c;
    f->dt = 1.0f / c->pwm_hz;
    /* The controller's zero cancels the winding's pole. */
    f->kp_d = c->current_bandwidth * m->ld;
    f->kp_q = c->current_bandwidth * m->lq;
    f->ki = c->current_bandwidth * m->r;
    f->kp_w = c->speed_bandwidth * m->inertia / (1.5f * m->pole_pairs * m->pole_pairs * m->flux);
    f->ki_w = f->kp_w * c->speed_bandwidth / 4.0f;
    f->kp_pll = 2.0f * 0.8f * c->pll_bandwidth;
    f->ki_pll = sq(c->pll_bandwidth);
    f->gamma = c->observer_gain / sq(m->flux);
    f->brake_scale = 1.0f;
    f->direction = 1.0f;
}

/* ---- modulation ---- */
float foc_voltage_limit(const drive_config *c, float vbus)
{
    return vbus / SQRT3_F * (2.0f * c->max_duty - 1.0f);
}
void foc_modulate(const drive_config *c, vec2 v, float ia, float ib, float ic, float vbus, float duty[3])
{
    float p[3] = {v.a, -0.5f * v.a + 0.5f * SQRT3_F * v.b, -0.5f * v.a - 0.5f * SQRT3_F * v.b};
    const float i[3] = {ia, ib, ic};
    /* During the dead time the current decides the voltage. Add what is lost; around
     * zero current, where its sign is uncertain, only a part. */
    const float lost = c->dead_time * c->pwm_hz * vbus, soft = 0.02f * c->trip_current;
    for (int k = 0; k < 3; k++) p[k] += lost * clampf(i[k] / soft, -1.0f, 1.0f);
    float hi = p[0], lo = p[0];
    for (int k = 1; k < 3; k++) {
        if (p[k] > hi) hi = p[k];
        if (p[k] < lo) lo = p[k];
    }
    /* Centre the three phases between the rails: 15 % more range than plain sine. */
    const float mid = 0.5f * (hi + lo);
    for (int k = 0; k < 3; k++)
        duty[k] = clampf(0.5f + (p[k] - mid) / vbus, 1.0f - c->max_duty, c->max_duty);
}

/* ---- observer ---- */
/* Integrates v - R i to the stator flux. Without Lq i, that is a vector along the
 * magnet, whose length is known; a cubic term pulls it there and removes the drift
 * of the integral (Lee, Hong, Nam, Ortega, Praly, Astolfi, IEEE TPEL 2010). With
 * Ld != Lq the length is flux + (Ld - Lq) id, the "active flux". */
static void observe(foc *f, vec2 i)
{
    observer *o = &f->obs;
    const motor_params *m = &f->m;
    const vec2 mean = {0.5f * (i.a + o->i_last.a), 0.5f * (i.b + o->i_last.b)};
    const float id = park(i, cos_sin(o->angle)).a;
    const float length = m->flux + (m->ld - m->lq) * id;
    vec2 rotor = {o->x.a - m->lq * o->i_last.a, o->x.b - m->lq * o->i_last.b};
    const float pull = 0.5f * f->gamma * (sq(length) - sq(rotor.a) - sq(rotor.b));
    o->x.a += f->dt * (f->v_now.a - m->r * mean.a + pull * rotor.a);
    o->x.b += f->dt * (f->v_now.b - m->r * mean.b + pull * rotor.b);
    o->i_last = i;
    rotor.a = o->x.a - m->lq * i.a;
    rotor.b = o->x.b - m->lq * i.b;
    o->raw_angle = fast_atan2(rotor.b, rotor.a);
    /* phase-locked loop: a smooth angle, and the speed */
    o->angle = wrap(o->angle + f->dt * o->speed);
    const float e = wrap(o->raw_angle - o->angle);
    o->speed += f->dt * f->ki_pll * e;
    o->angle = wrap(o->angle + f->dt * f->kp_pll * e);
}
/* Copper gains 30 % of resistance over 80 K, enough to lose the angle at low speed.
 * Each start measures it; this follows it while the motor runs. Power tells the present value: what goes in, less what the magnet turns into
 * torque, is lost in the winding. An angle error hardly matters here, since it enters
 * only through its cosine. Near full speed, though, a small error in the flux would
 * outweigh the loss, so there the value is kept. */
static void track_resistance(foc *f, vec2 i_ab)
{
    const vec2 i = park(i_ab, cos_sin(f->obs.angle));
    const float i2 = sq(i.a) + sq(i.b), w = f->obs.speed;
    const float top = f->m.max_speed;
    /* Only at a steady speed: while it changes, the estimate lags a little behind, and
     * the power that this leaves unexplained would be taken for resistance. */
    const bool steady = fabsf(f->ramped - f->target * f->direction) < 0.01f * top && fabsf(f->ramped - w * f->direction) < 0.04f * top;
    f->steady = steady ? f->steady + 1 : 0;
    if (f->steady < 200 || i2 < sq(0.2f * f->m.max_current) || fabsf(w) < 0.03f * top || fabsf(w) > 0.35f * top) return;
    const float in = f->v_now.a * i_ab.a + f->v_now.b * i_ab.b;
    const float magnet = w * i.b * (f->m.flux + (f->m.ld - f->m.lq) * i.a);
    const float r = clampf((in - magnet) / i2, 0.0f, 3.0f * f->r_told);
    f->m.r = clampf(f->m.r + f->dt * 12.0f * (r - f->m.r), 0.5f * f->r_told, 2.0f * f->r_told);
}
/* Is the voltage there that a magnet turning at the estimated speed would induce?
 * A stalled rotor gives itself away here, although the observer still reports a
 * plausible angle. */
static void watch_emf(foc *f, vec2 i_ab)
{
    const vec2 cs = cos_sin(f->obs.angle);
    const vec2 i = park(i_ab, cs), v = park(f->v_now, cs);
    const float w = f->obs.speed, expect = fabsf(w) * f->m.flux + 1e-6f;
    const float eq = v.b - f->m.r * i.b - w * f->m.ld * i.a;
    const float missing = 1.0f - eq * signf(w) / expect;
    f->emf_error += f->dt * 100.0f * (clampf(missing, -2.0f, 2.0f) - f->emf_error);
}
static bool emf_is_plausible(const foc *f, float speed_share)
{
    return fabsf(f->obs.speed) > speed_share * f->m.max_speed && fabsf(f->emf_error) < 0.4f;
}

/* ---- current control in the frame given by f->angle ---- */
static void control_current(foc *f, vec2 cs, bool turning)
{
    const float w = turning ? f->speed : 0.0f;
    const vec2 e = {f->i_ref.a - f->i.a, f->i_ref.b - f->i.b};
    vec2 v = {f->kp_d * e.a + f->integ.a - w * f->m.lq * f->i.b,
              f->kp_q * e.b + f->integ.b + w * f->m.ld * f->i.a};
    const vec2 want = v;
    /* The d axis goes first: weakening the field is what makes room for the q axis. */
    v.a = clampf(v.a, -f->v_max, f->v_max);
    const float left = sqrtf(sq(f->v_max) - sq(v.a));
    v.b = clampf(v.b, -left, left);
    f->v_used = mag(want);
    f->integ.a += f->dt * f->ki * (e.a + (v.a - want.a) / f->kp_d);
    f->integ.b += f->dt * f->ki * (e.b + (v.b - want.b) / f->kp_q);
    /* The voltage acts one period from now, for one period: aim at its middle. */
    const float ahead = 1.5f * f->dt * f->speed;
    f->v_next = unpark(v, turning ? cos_sin(wrap(f->angle + ahead)) : cs);
}

/* A rotor held by a magnetic field swings around its direction like a pendulum, with
 * hardly any friction. The voltage it induces tells how fast it moves relative to the
 * field; a cross current against that motion brings it to rest. */
static float damping_current(foc *f, vec2 i_ab, vec2 cs, float hold)
{
    const vec2 v = park(f->v_now, cs), i = park(i_ab, cs);
    const float eq = v.b - f->m.r * i.b - f->speed * f->m.lq * i.a;
    /* What the inductance takes, L di/dt, must not count as motion, or the damping
     * current would react to itself. Low-pass filtering that term turns it into a
     * difference, so nothing noisy has to be differentiated. */
    const float a = 1500.0f, linked = a * f->m.lq * i.b;
    f->swing_sum += f->dt * a * (eq + linked - f->swing_sum);
    const float swing = (f->swing_sum - linked) / f->m.flux - f->speed;
    const float k = 1.5f * sq(f->m.pole_pairs) * f->m.flux / f->m.inertia;
    return clampf(-1.2f * sqrtf(hold / k) * swing, -0.6f * hold, 0.6f * hold);
}

/* ---- speed control ---- */
static void control_speed(foc *f)
{
    const float t = f->dt * SPEED_DIVIDER, limit = f->m.max_current, dir = f->direction;
    /* The commanded speed changes no faster than about 70 % of the torque allows. */
    const float slope = 0.7f * 1.5f * sq(f->m.pole_pairs) * f->m.flux * limit / f->m.inertia;
    const float goal = clampf(f->target * dir, f->c.min_speed * f->m.max_speed, f->m.max_speed);
    const float step = clampf(goal - f->ramped, -slope * t, slope * t);
    f->ramped += step;
    const float torque_current = step / t / (slope / (0.7f * limit)); /* what this change needs */
    /* Field weakening: when the voltage runs out, move current to the negative d axis. */
    f->id_weak = clampf(f->id_weak + t * 60.0f * limit / f->v_max * (0.95f * f->v_max - f->v_used), -0.8f * limit, 0.0f);

    const float e = f->ramped - f->obs.speed * dir;
    const float room = sqrtf(sq(limit) - sq(f->id_weak));
    /* Braking returns energy to the supply; hold back when its voltage rises. */
    const float lo = -room * f->brake_scale;
    const float want = f->kp_w * e + f->speed_i + torque_current, is = clampf(want, lo, room);
    f->speed_i += t * f->ki_w * (e + (is - want) / f->kp_w);
    float id = 0.0f, iq = is;
    const float salient = f->m.lq - f->m.ld;
    if (salient > 0.02f * f->m.lq) { /* most torque per ampere uses some reluctance torque */
        id = (f->m.flux - sqrtf(sq(f->m.flux) + 8.0f * sq(salient * is))) / (4.0f * salient);
        iq = signf(is) * sqrtf(sq(is) - sq(id));
    }
    if (f->id_weak < id) id = f->id_weak;
    f->handover_id *= 1.0f - t / 0.05f; /* let the start current fade out */
    f->i_ref = (vec2){id + f->handover_id, dir * iq};
}

/* ---- state machine ---- */
static void enter(foc *f, foc_state s)
{
    f->state = s;
    f->t = 0;
    f->bad = 0;
    f->r_sum = 0.0f;
    f->r_count = 0;
    if (s == FOC_CATCH) {
        f->integ = f->i_ref = f->v_now = f->v_next = f->v_wait = (vec2){0};
        f->obs = (observer){0};
        f->obs.x.a = f->m.flux;
        f->angle = f->speed = 0.0f;
        f->emf_error = 1.0f;
        f->swing_sum = f->emf_speed = 0.0f;
        f->emf = f->emf_sum = (vec2){0};
        f->direction = signf(f->target);
    }
}
static void fail(foc *f, foc_fault why)
{
    f->fault = why;
    enter(f, FOC_FAULT);
}
static void run_from_here(foc *f)
{
    f->ramped = f->obs.speed * f->direction;
    f->id_weak = 0.0f;
    f->divider = 0;
    f->emf_error = 0.0f;
    enter(f, FOC_RUN);
}
void foc_set_speed(foc *f, float speed)
{
    f->target = clampf(speed, -f->m.max_speed, f->m.max_speed);
    if (f->state == FOC_IDLE && f->target != 0.0f) {
        f->tries = 0;
        enter(f, FOC_CATCH);
    }
}
void foc_clear_fault(foc *f)
{
    if (f->state != FOC_FAULT) return;
    f->fault = FAULT_NONE;
    f->target = 0.0f;
    enter(f, FOC_IDLE);
}
void foc_trip(foc *f, foc_fault why) { fail(f, why); }
static void retry(foc *f)
{
    if (++f->tries >= 3) fail(f, FAULT_START);
    else enter(f, FOC_CATCH);
}
static bool check_faults(foc *f, const foc_input *in)
{
    const float trip = f->c.trip_current;
    if (fabsf(in->ia) > trip || fabsf(in->ib) > trip || fabsf(in->ic) > trip) fail(f, FAULT_CURRENT);
    else if (in->vbus < f->c.vbus_min) fail(f, FAULT_VBUS_LOW);
    else if (in->vbus > f->c.vbus_max) fail(f, FAULT_VBUS_HIGH);
    else if (fabsf(in->ia + in->ib + in->ic) > 0.25f * f->m.max_current) {
        if (++f->odd > 10) fail(f, FAULT_SENSOR); /* the three must add up to nothing */
    } else f->odd = 0;
    return f->state != FOC_FAULT;
}
/* A rotor that turns fast must be caught within milliseconds: the current control
 * cannot follow its voltage, so a braking current flows and pumps up the supply. The
 * voltage it induces is a rotating vector. Its rotation is the speed, its direction
 * gives the angle, and its length must fit the magnet. */
static bool catch_fast(foc *f, vec2 i)
{
    const float a = 8000.0f, l = f->m.lq, w_min = 0.2f * f->m.max_speed;
    const vec2 old = f->emf;
    f->emf_sum.a += f->dt * a * (f->v_now.a - f->m.r * i.a + a * l * i.a - f->emf_sum.a);
    f->emf_sum.b += f->dt * a * (f->v_now.b - f->m.r * i.b + a * l * i.b - f->emf_sum.b);
    f->emf = (vec2){f->emf_sum.a - a * l * i.a, f->emf_sum.b - a * l * i.b};
    const float turn = fast_atan2(old.a * f->emf.b - old.b * f->emf.a, old.a * f->emf.a + old.b * f->emf.b);
    f->emf_speed += f->dt * 4000.0f * (turn / f->dt - f->emf_speed);
    const float w = f->emf_speed, damp = sqrtf(1.0f + sq(w / a)); /* the filter weakens and delays */
    const bool fits = fabsf(w) > w_min && fabsf(damp * mag(f->emf) / (fabsf(w) * f->m.flux) - 1.0f) < 0.3f;
    f->bad = fits ? f->bad + 1 : 0;
    if ((float)f->bad * f->dt < 0.0005f || w * f->direction < 0.0f) return false;
    const float angle = wrap(fast_atan2(f->emf.b, f->emf.a) - signf(w) * 0.5f * PI_F + fast_atan2(w, a) + 0.5f * f->dt * w);
    const vec2 cs = cos_sin(angle);
    f->obs.angle = f->angle = angle;
    f->obs.speed = f->speed = w;
    f->obs.x = (vec2){f->m.flux * cs.a + l * i.a, f->m.flux * cs.b + l * i.b};
    f->integ = (vec2){0.0f, w * f->m.flux};
    f->speed_i = f->handover_id = 0.0f;
    f->tries = 0;
    return true;
}
void foc_step(foc *f, const foc_input *in, foc_output *out)
{
    out->enable = false;
    out->duty[0] = out->duty[1] = out->duty[2] = 0.5f;
    if (f->state == FOC_IDLE || f->state == FOC_FAULT || !check_faults(f, in)) return;

    const vec2 i_ab = clarke(in->ia, in->ib, in->ic);
    const float time = (float)f->t++ * f->dt, limit = f->m.max_current;
    f->v_max = foc_voltage_limit(&f->c, in->vbus);
    f->v_now = f->v_wait; /* what acted on the motor since the last call */
    f->v_wait = f->v_next;
    f->brake_scale = clampf(1.0f - (in->vbus - f->c.vbus_regen) / (0.5f * (f->c.vbus_max - f->c.vbus_regen)), 0.0f, 1.0f);
    observe(f, i_ab);
    watch_emf(f, i_ab);

    bool turning = true;
    const float start = f->c.start_current * limit;
    const float handover = f->c.handover_speed * f->m.max_speed;
    switch (f->state) {
    case FOC_CATCH:
        /* Hold the current at zero. If the rotor is already turning, the observer
         * sees its voltage and finds the angle. */
        turning = false;
        f->i_ref = (vec2){0};
        if (catch_fast(f, i_ab)) {
            run_from_here(f);
            break;
        }
        if (time > 0.08f) {
            if (emf_is_plausible(f, 0.7f * f->c.min_speed)) {
                if (f->obs.speed * f->direction > 0.0f) {
                    f->integ = park(f->integ, cos_sin(f->obs.angle));
                    f->speed_i = f->handover_id = 0.0f;
                    f->angle = f->obs.angle;
                    f->speed = f->obs.speed;
                    f->tries = 0;
                    run_from_here(f);
                } /* turning the other way: wait until friction has stopped it */
            } else if (time > 0.1f) {
                enter(f, FOC_ALIGN);
            }
        }
        break;
    case FOC_ALIGN: {
        /* Pull the rotor to a known place. From two directions in turn, since exactly
         * opposite to one of them there would be no torque. */
        turning = false;
        const bool first = time < 0.15f;
        f->angle = first ? 0.5f * PI_F : 0.0f;
        f->speed = 0.0f;
        f->i_ref = (vec2){start * clampf(first ? time / 0.1f : 1.0f, 0.0f, 1.0f), 0.0f};
        if (time > 0.35f) { /* at rest by now: voltage over current is the resistance */
            const float i2 = sq(i_ab.a) + sq(i_ab.b);
            if (i2 > 0.25f * sq(start)) {
                f->r_sum += (f->v_now.a * i_ab.a + f->v_now.b * i_ab.b) / i2;
                f->r_count++;
            }
        }
        if (time > 0.45f) {
            if (f->r_count > 0) f->m.r = clampf(f->r_sum / (float)f->r_count, 0.5f * f->r_told, 2.0f * f->r_told);
            enter(f, FOC_RAMP);
        }
        break;
    }
    case FOC_RAMP: {
        /* Turn the current vector ever faster; the rotor follows like a compass. */
        const float accel = 0.25f * 1.5f * sq(f->m.pole_pairs) * f->m.flux * start / f->m.inertia;
        f->speed += clampf(f->direction * handover - f->speed, -accel * f->dt, accel * f->dt);
        f->angle = wrap(f->angle + f->dt * f->speed);
        f->i_ref = (vec2){start, 0.0f};
        if (f->speed != f->direction * handover) {
            f->t = 0;
            break;
        }
        const bool locked = emf_is_plausible(f, 0.7f * f->c.handover_speed) &&
                            fabsf(f->obs.speed - f->speed) < 0.25f * handover;
        f->bad = locked ? f->bad + 1 : 0;
        if ((float)f->bad * f->dt > 0.05f) {
            /* Take over: the same current and voltage, seen from the rotor. */
            const vec2 turn = cos_sin(wrap(f->obs.angle - f->angle));
            f->integ = park(f->integ, turn);
            const vec2 i = park(f->i_ref, turn);
            f->handover_id = i.a;
            f->speed_i = i.b * f->direction;
            f->i_ref = i;
            f->angle = f->obs.angle;
            f->speed = f->obs.speed;
            run_from_here(f);
        } else if (time > 0.6f) {
            retry(f);
        }
        break;
    }
    case FOC_RUN: {
        track_resistance(f, i_ab);
        f->angle = f->obs.angle;
        f->speed = f->obs.speed;
        if (f->divider++ % SPEED_DIVIDER == 0) {
            const bool stop = f->target * f->direction <= 0.0f;
            if (stop && f->obs.speed * f->direction < 1.3f * f->c.min_speed * f->m.max_speed) {
                if (f->target == 0.0f) { enter(f, FOC_IDLE); return; }
                enter(f, FOC_CATCH);
                return;
            }
            control_speed(f);
        }
        if (time > 1.0f) f->tries = 0;
        /* A small capacitor fills up within a speed loop period, so check each time. */
        const float most = limit * f->brake_scale;
        if (f->i_ref.b * f->direction < -most) f->i_ref.b = -most * f->direction;
        const bool lost = fabsf(f->emf_error) > 0.5f || f->obs.speed * f->direction < 0.3f * f->c.min_speed * f->m.max_speed;
        f->bad = lost ? f->bad + 1 : 0;
        if ((float)f->bad * f->dt > 0.05f) { fail(f, FAULT_STALL); return; }
        break;
    }
    default: break;
    }
    if (f->state == FOC_FAULT) return;
    const vec2 cs = cos_sin(f->angle);
    if (f->state == FOC_ALIGN || f->state == FOC_RAMP) f->i_ref.b = damping_current(f, i_ab, cs, start);
    f->i = park(i_ab, cs);
    control_current(f, cs, turning);
    foc_modulate(&f->c, f->v_next, in->ia, in->ib, in->ic, in->vbus, out->duty);
    out->enable = true;
}
