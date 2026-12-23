/* Your motor. The values below are a guess for a small 11 V to 14 V drone motor.
 * Press the blue button while the motor stands still to have resistance, inductances
 * and flux measured, and put the printed values here. */
#ifndef MOTOR_H
#define MOTOR_H
#define MOTOR_R          0.20f     /* ohm, one phase, including the transistors */
#define MOTOR_LD         50e-6f    /* H */
#define MOTOR_LQ         50e-6f
#define MOTOR_FLUX       0.8e-3f   /* Wb, peak, one phase: 5.51 / (KV * pole pairs) */
#define MOTOR_INERTIA    3e-6f     /* kg m2, rotor and load */
#define MOTOR_POLE_PAIRS 7.0f
#define MOTOR_MAX_A      1.8f      /* peak. The board is made for 2.8 A at most */
#define MOTOR_MAX_SPEED  3500.0f   /* electrical rad/s: rpm * pole pairs * 0.1047 */
#endif
