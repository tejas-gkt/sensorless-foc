#include "plant.h"

#define TAU 6.283185307179586

const char *const plant_names[3] = {"industrial 24 V", "small drone", "buried magnets"};
const plant_params plant_motors[3] = {
    {.r = 0.50, .ld = 0.60e-3, .lq = 0.60e-3, .flux = 0.0075, .inertia = 2.4e-5, .pole_pairs = 4,
     .viscous = 1e-5, .coulomb = 4e-3, .cogging = 4e-3, .flux_harmonic = 0.02,
     .vbus = 24, .supply_r = 0.05, .bus_cap = 1000e-6, .dead_time = 0.5e-6, .r_fet = 0.02,
     .adc_range = 20, .noise_lsb = 2, .gain_error = 0.01, .offset_lsb = 3},
    {.r = 0.11, .ld = 0.030e-3, .lq = 0.030e-3, .flux = 0.00115, .inertia = 5e-6, .pole_pairs = 7,
     .viscous = 1e-6, .coulomb = 1e-3, .cogging = 2e-3, .flux_harmonic = 0.03,
     .vbus = 12, .supply_r = 0.03, .bus_cap = 1000e-6, .dead_time = 0.3e-6, .r_fet = 0.005,
     .adc_range = 30, .noise_lsb = 2, .gain_error = 0.01, .offset_lsb = 3},
    {.r = 0.30, .ld = 0.35e-3, .lq = 0.70e-3, .flux = 0.0090, .inertia = 6e-5, .pole_pairs = 4,
     .viscous = 2e-5, .coulomb = 6e-3, .cogging = 6e-3, .flux_harmonic = 0.03,
     .vbus = 36, .supply_r = 0.05, .bus_cap = 1500e-6, .dead_time = 0.5e-6, .r_fet = 0.01,
     .adc_range = 30, .noise_lsb = 2, .gain_error = 0.01, .offset_lsb = 3},
};
motor_params plant_known(int k)
{
    static const float amps[3] = {6.0f, 10.0f, 12.0f}, rad_s[3] = {1500.0f, 4500.0f, 1800.0f};
    const plant_params *p = &plant_motors[k];
    return (motor_params){.r = (float)(p->r + p->r_fet), .ld = (float)p->ld, .lq = (float)p->lq,
                          .flux = (float)p->flux, .inertia = (float)p->inertia,
                          .max_current = amps[k], .max_speed = rad_s[k], .pole_pairs = (float)p->pole_pairs};
}
drive_config plant_config(int k)
{
    drive_config c = foc_default_config();
    const plant_params *p = &plant_motors[k];
    c.dead_time = (float)p->dead_time;
    c.trip_current = 0.9f * (float)p->adc_range;
    c.vbus_min = 0.6f * (float)p->vbus;
    c.vbus_regen = 1.15f * (float)p->vbus;
    c.vbus_max = 1.4f * (float)p->vbus;
    return c;
}

static double uniform(plant *s)
{
    s->rng = s->rng * 1664525u + 1013904223u;
    return (double)(s->rng >> 8) / 16777216.0;
}
static double noise(plant *s) /* close enough to normal, deviation 1 */
{
    return (uniform(s) + uniform(s) + uniform(s) + uniform(s) - 2.0) * 1.732;
}
void plant_init(plant *s, const plant_params *p, unsigned seed)
{
    *s = (plant){.p = *p, .vbus = p->vbus, .rng = seed * 2654435761u + 1u, .duty = {0.5, 0.5, 0.5}};
}
static void phase_currents(plant *s)
{
    const double a = s->id * cos(s->theta) - s->iq * sin(s->theta), b = s->id * sin(s->theta) + s->iq * cos(s->theta);
    s->ia = a;
    s->ib = -0.5 * a + 0.8660254 * b;
    s->ic = -0.5 * a - 0.8660254 * b;
}
void plant_sample(plant *s, foc_input *in)
{
    const double lsb = s->p.adc_range / 2048.0, sign[3] = {1.0, -1.0, 0.4};
    double i[3];
    phase_currents(s);
    i[0] = s->ia;
    i[1] = s->ib;
    i[2] = s->ic;
    for (int k = 0; k < 3; k++) {
        const double x = i[k] * (1.0 + sign[k] * s->p.gain_error) / lsb + sign[k] * s->p.offset_lsb + s->p.noise_lsb * noise(s);
        i[k] = fmin(fmax(floor(x + 0.5), -2048.0), 2047.0) * lsb;
    }
    *in = (foc_input){(float)i[0], (float)i[1], (float)i[2], (float)(s->vbus + 0.02 * noise(s))};
}
static double smooth_sign(double x, double width) { return x / sqrt(x * x + width * width); }

void plant_step(plant *s, const foc_output *out, double pwm_hz)
{
    enum { SUB = 10 };
    const plant_params *p = &s->p;
    const double h = 1.0 / pwm_hz / SUB, we_per_wm = p->pole_pairs;
    for (int n = 0; n < SUB; n++) {
        const double we = s->wm * we_per_wm, c = cos(s->theta), sn = sin(s->theta);
        double vd = 0, vq = 0, supply = 0;
        const double ripple = 1.0 + p->flux_harmonic * cos(6.0 * s->theta);
        phase_currents(s);
        if (s->enable) {
            const double i[3] = {s->ia, s->ib, s->ic};
            double v[3];
            for (int k = 0; k < 3; k++) {
                v[k] = s->duty[k] * s->vbus - p->dead_time * pwm_hz * s->vbus * smooth_sign(i[k], 0.05) - p->r_fet * i[k];
                supply += s->duty[k] * i[k];
            }
            const double a = (2.0 * v[0] - v[1] - v[2]) / 3.0, b = (v[1] - v[2]) / 1.7320508;
            vd = a * c + b * sn;
            vq = b * c - a * sn;
            const double did = (vd - p->r * s->id + we * p->lq * s->iq) / p->ld;
            const double diq = (vq - p->r * s->iq - we * (p->ld * s->id + p->flux * ripple)) / p->lq;
            s->id += h * did;
            s->iq += h * diq;
        } else { /* all transistors off: the diodes end the current quickly */
            s->id *= 0.5;
            s->iq *= 0.5;
        }
        /* supply through a diode into the capacitor */
        const double in = s->vbus < p->vbus ? (p->vbus - s->vbus) / p->supply_r : 0.0;
        s->vbus += h * (in - supply) / p->bus_cap;

        s->torque = 1.5 * p->pole_pairs * (p->flux * ripple + (p->ld - p->lq) * s->id) * s->iq;
        const double drive = s->torque - (s->load_is_friction ? 0.0 : s->load) - p->cogging * sin(6.0 * s->theta);
        const double rub = p->coulomb + (s->load_is_friction ? s->load : 0.0);
        if (s->locked) {
            s->wm = 0;
        } else {
            const double free = s->wm + h * (drive - p->viscous * s->wm) / p->inertia, stop = h * rub / p->inertia;
            s->wm = free > stop ? free - stop : free < -stop ? free + stop : 0.0;
        }
        s->theta = remainder(s->theta + h * s->wm * we_per_wm, TAU);
    }
    for (int k = 0; k < 3; k++) s->duty[k] = (double)out->duty[k];
    s->enable = out->enable;
}
