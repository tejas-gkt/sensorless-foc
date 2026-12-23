/* Sensorless field-oriented control of a permanent-magnet motor.
 *
 * Call foc_step() once per PWM period with the phase currents measured in it; the
 * duty cycles it returns take effect in the next period. No hardware access, no
 * dynamic memory, single precision only. Speeds are electrical, in rad/s. */
#ifndef FOC_H
#define FOC_H
#include "foc_math.h"
#include <stdint.h>

typedef struct {
    float r, ld, lq;   /* phase resistance in ohm, inductances in henry */
    float flux;        /* magnet flux linkage in weber (peak, per phase) */
    float inertia;     /* of rotor and load, kg m2 */
    float max_current; /* peak phase current, A */
    float max_speed;   /* electrical rad/s */
    float pole_pairs;
} motor_params;

typedef struct {
    float pwm_hz;
    float max_duty;         /* below 1 leaves time to measure on low-side shunts */
    float dead_time;        /* s */
    float trip_current;     /* switch off at once above this, A */
    float vbus_min, vbus_max;
    float vbus_regen;       /* braking is reduced from here on, V */
    float current_bandwidth, speed_bandwidth; /* rad/s */
    float observer_gain;    /* rad/s: how fast the flux magnitude is corrected */
    float pll_bandwidth;    /* rad/s */
    float start_current;    /* share of max_current for the start */
    float handover_speed;   /* share of max_speed at which the observer takes over */
    float min_speed;        /* share of max_speed, the slowest closed-loop speed */
} drive_config;

typedef enum { FOC_IDLE, FOC_CATCH, FOC_ALIGN, FOC_RAMP, FOC_RUN, FOC_FAULT } foc_state;
typedef enum {
    FAULT_NONE, FAULT_CURRENT, FAULT_VBUS_LOW, FAULT_VBUS_HIGH, FAULT_START, FAULT_STALL, FAULT_SENSOR
} foc_fault;

typedef struct { float ia, ib, ic, vbus; } foc_input;
typedef struct { float duty[3]; bool enable; } foc_output;

typedef struct {
    vec2 x;             /* estimated stator flux */
    vec2 i_last;
    float angle, speed; /* of the phase-locked loop */
    float raw_angle;
} observer;

typedef struct {
    motor_params m;       /* m.r follows the temperature of the winding */
    float r_told, r_sum;   /* resistance given to foc_init; sum for the measurement */
    vec2 emf, emf_sum;     /* voltage of a rotor that is already turning */
    float emf_speed;
    drive_config c;
    foc_state state;
    foc_fault fault;
    float dt;
    /* gains worked out by foc_init */
    float kp_d, kp_q, ki, kp_w, ki_w, kp_pll, ki_pll, gamma;
    observer obs;
    vec2 v_now, v_wait, v_next; /* alpha-beta voltage of the last, this and the next period */
    vec2 i, i_ref, integ;  /* dq */
    float angle, speed;    /* of the frame the currents are controlled in */
    float target, ramped;  /* speed commanded, and after the ramp */
    float speed_i, id_weak, v_max, v_used, handover_id;
    float emf_error;       /* share of the expected back-EMF that is missing, filtered */
    float swing_sum;       /* for the motion of the rotor against the field, at the start */
    float brake_scale;
    uint32_t r_count, t, bad, odd, steady, tries, divider;
    float direction;
} foc;

drive_config foc_default_config(void);
void foc_init(foc *f, const motor_params *m, const drive_config *c);
/* Target speed; 0 stops. The sign is the direction; a reversal goes through a stop. */
void foc_set_speed(foc *f, float speed);
void foc_clear_fault(foc *f);
/* Switch off now; for faults found outside, such as by the power stage itself. */
void foc_trip(foc *f, foc_fault why);
void foc_step(foc *f, const foc_input *in, foc_output *out);

/* Shared with ident.c. */
float foc_voltage_limit(const drive_config *c, float vbus);
void foc_modulate(const drive_config *c, vec2 v, float ia, float ib, float ic, float vbus, float duty[3]);
#endif
