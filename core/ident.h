/* Measures a motor's resistance, inductances and magnet flux with the drive itself.
 * Takes about 3 s; the rotor turns, so it must be free. Same calling scheme as
 * foc_step(). */
#ifndef IDENT_H
#define IDENT_H
#include "foc.h"

typedef enum { IDENT_LOW, IDENT_HIGH, IDENT_LD, IDENT_LQ, IDENT_SPIN, IDENT_DONE, IDENT_FAILED } ident_state;

typedef struct {
    drive_config c;
    motor_params m;       /* the result. Fields not measured keep what they were */
    ident_state state;
    float dt, current, spin_speed;
    uint32_t t, n;
    float angle, speed, hf, gain;
    vec2 v, integ, i_last, v_now, v_wait;
    float v_sum, i_sum, v_low, i_low;
    vec2 e_sum;
} ident;

/* known: pole_pairs, inertia and the limits. spin_speed: electrical rad/s for the flux
 * measurement, about a quarter of the rated speed. */
void ident_init(ident *d, const motor_params *known, const drive_config *c, float spin_speed);
void ident_step(ident *d, const foc_input *in, foc_output *out);
#endif
