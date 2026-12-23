/* Motor, inverter, supply and current sensing, for testing the controller.
 *
 * The motor is a two-axis model with saliency, uneven magnet flux and cogging. The
 * inverter loses voltage to dead time and transistors. The sensors have offset, gain
 * errors, noise and 12-bit steps. Duty cycles act one period after they are set. */
#ifndef PLANT_H
#define PLANT_H
#include "../core/foc.h"

typedef struct {
    double r, ld, lq, flux, inertia, pole_pairs;
    double viscous, coulomb;       /* friction: N m s, N m */
    double cogging;                /* peak, N m */
    double flux_harmonic;          /* share of a sixth harmonic in the back-EMF */
    double vbus, supply_r, bus_cap; /* the supply cannot take current back */
    double dead_time, r_fet;
    double adc_range;              /* +- A */
    double noise_lsb, gain_error, offset_lsb;
} plant_params;

typedef struct {
    plant_params p;
    double id, iq, wm, theta;      /* theta: electrical angle */
    double vbus;
    double load;                   /* torque against positive rotation, N m */
    bool load_is_friction;         /* against any rotation */
    bool locked;                   /* rotor held */
    double duty[3];
    bool enable;
    double torque, ia, ib, ic;
    unsigned rng;
} plant;

void plant_init(plant *s, const plant_params *p, unsigned seed);
void plant_sample(plant *s, foc_input *in);
/* One PWM period with the duty cycles given in the previous call. */
void plant_step(plant *s, const foc_output *out, double pwm_hz);

/* Three motors of different kinds. Typical values, not measured ones. */
extern const plant_params plant_motors[3];
extern const char *const plant_names[3];
/* What the controller is told about them. */
motor_params plant_known(int motor);
drive_config plant_config(int motor);
#endif
