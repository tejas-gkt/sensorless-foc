/* Runs the controller on the simulated motors through everything it must cope with.
 * Prints the results and fails if one of them is out of bounds.
 * campaign              all tests
 * campaign trace <k>    one run of motor k as CSV, for tools/plot.py */
#include "../core/ident.h"
#include "plant.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HZ 20000
#define DEG 57.29577951
static int failures;
static void require(bool ok, const char *what)
{
    if (ok) return;
    failures++;
    printf("  OUT OF BOUNDS: %s\n", what);
}
static unsigned rng = 12345;
static double rnd(double lo, double hi)
{
    rng = rng * 1664525u + 1013904223u;
    return lo + (hi - lo) * (double)(rng >> 8) / 16777216.0;
}

/* ---- one drive with its motor ---- */
typedef struct {
    plant p;
    foc f;
    foc_input in;
    foc_output out;
    int k;
    double angle_error; /* degrees, estimate against truth at the moment of sampling */
    double peak, vbus_peak;
    long steps;
    int cut_sensor;
} rig;
static double rated_torque(int k)
{
    const motor_params m = plant_known(k);
    return 1.5 * (double)(m.pole_pairs * m.flux * m.max_current);
}
static double we(const rig *r) { return r->p.wm * r->p.p.pole_pairs; }
static void setup(rig *r, int k, const motor_params *told, const drive_config *c, unsigned seed)
{
    const motor_params m = plant_known(k);
    const drive_config d = plant_config(k);
    memset(r, 0, sizeof *r);
    r->k = k;
    plant_init(&r->p, &plant_motors[k], seed);
    foc_init(&r->f, told ? told : &m, c ? c : &d);
}
static void step(rig *r)
{
    plant_sample(&r->p, &r->in);
    const double theta = r->p.theta;
    if (r->cut_sensor) r->in.ia = 0.0f;
    foc_step(&r->f, &r->in, &r->out);
    r->angle_error = remainder((double)r->f.obs.angle - theta, 6.283185307179586) * DEG;
    plant_step(&r->p, &r->out, HZ);
    const double i = hypot(r->p.id, r->p.iq);
    if (i > r->peak) r->peak = i;
    if (r->p.vbus > r->vbus_peak) r->vbus_peak = r->p.vbus;
    r->steps++;
}
static void run(rig *r, double seconds)
{
    for (long n = (long)(seconds * HZ); n > 0; n--) step(r);
}
/* Start and wait until the speed is within 5 % of the target. Seconds, or -1. */
static double start(rig *r, float speed, double limit)
{
    foc_set_speed(&r->f, speed);
    for (long n = 0; n < (long)(limit * HZ); n++) {
        step(r);
        if (r->f.state == FOC_FAULT) return -1;
        if (r->f.state == FOC_RUN && fabs(we(r) - (double)speed) < 0.05 * fabs((double)speed)) return (double)n / HZ;
    }
    return -1;
}

/* ---- tests ---- */
static void test_ident(void)
{
    puts("\nSelf-measurement: largest error over 10 runs with random rotor position");
    puts("| motor | R | Ld | Lq | flux |\n|---|---|---|---|---|");
    for (int k = 0; k < 3; k++) {
        const motor_params m = plant_known(k);
        const drive_config c = plant_config(k);
        double worst[4] = {0};
        for (unsigned s = 0; s < 10; s++) {
            plant p;
            ident d;
            foc_input in;
            foc_output out;
            motor_params told = m;
            told.r = told.ld = told.lq = told.flux = 0.0f;
            plant_init(&p, &plant_motors[k], s + 1);
            p.theta = rnd(-3.1, 3.1);
            ident_init(&d, &told, &c, 0.25f * m.max_speed);
            for (long n = 0; n < 6 * HZ && d.state < IDENT_DONE; n++) {
                plant_sample(&p, &in);
                ident_step(&d, &in, &out);
                plant_step(&p, &out, HZ);
            }
            require(d.state == IDENT_DONE, "measurement did not finish");
            const float got[4] = {d.m.r, d.m.ld, d.m.lq, d.m.flux}, want[4] = {m.r, m.ld, m.lq, m.flux};
            for (int q = 0; q < 4; q++) worst[q] = fmax(worst[q], fabs((double)(got[q] / want[q]) - 1.0));
        }
        printf("| %s | %.1f %% | %.1f %% | %.1f %% | %.1f %% |\n", plant_names[k], 100 * worst[0], 100 * worst[1],
               100 * worst[2], 100 * worst[3]);
        for (int q = 0; q < 4; q++) require(worst[q] < 0.05, "measured parameter");
    }
}
static void test_start(int runs)
{
    puts("\nStarts from a random rotor position, with friction of 0 to 30 % of rated torque and wrong");
    puts("parameters: R +-30 %, L +-20 %, flux +-10 %, inertia +-40 %");
    puts("| motor | starts | reached speed | second try needed | typical time | longest | largest current / limit |\n|---|---|---|---|---|---|---|");
    for (int k = 0; k < 3; k++) {
        int good = 0, again = 0;
        double sum = 0, longest = 0, peak = 0;
        for (int n = 0; n < runs; n++) {
            rig r;
            motor_params m = plant_known(k);
            m.r *= (float)rnd(0.7, 1.3);
            const float l = (float)rnd(0.8, 1.2);
            m.ld *= l;
            m.lq *= l;
            m.flux *= (float)rnd(0.9, 1.1);
            m.inertia *= (float)rnd(0.6, 1.4);
            setup(&r, k, &m, NULL, (unsigned)n + 1);
            r.p.theta = rnd(-3.1, 3.1);
            r.p.load = rnd(0, 0.3) * rated_torque(k);
            r.p.load_is_friction = true;
            const double t = start(&r, (n % 2 ? 0.4f : -0.4f) * m.max_speed, 6);
            peak = fmax(peak, r.peak / (double)m.max_current);
            if (t < 0) continue;
            good++;
            again += r.f.tries > 0 || t > 1.8;
            sum += t;
            longest = fmax(longest, t);
        }
        printf("| %s | %d | %d | %d | %.2f s | %.2f s | %.2f |\n", plant_names[k], runs, good, again, sum / good, longest, peak);
        require(good == runs, "a start failed");
    }
}
static void test_accuracy(void)
{
    static const char *const name[4] = {"exact", "winding 80 K hotter from the start", "R and L 15 % too high", "winding heats up by 80 K in 4 s"};
    static const double share[5] = {0.08, 0.1, 0.25, 0.5, 1.0};
    puts("\nAngle error in degrees (mean, and RMS around it) at 50 % torque, by share of rated speed");
    puts("| motor | parameters | 8 % | 10 % | 25 % | 50 % | 100 % |\n|---|---|---|---|---|---|---|");
    for (int k = 0; k < 3; k++)
        for (int wrong = 0; wrong < 4; wrong++) {
            printf("| %s | %s |", plant_names[k], name[wrong]);
            for (int s = 0; s < 5; s++) {
                rig r;
                motor_params m = plant_known(k);
                const float goal = (float)share[s] * m.max_speed;
                if (wrong == 2) { m.r *= 1.15f; m.ld *= 1.15f; m.lq *= 1.15f; }
                setup(&r, k, &m, NULL, 7);
                if (wrong == 1) r.p.p.r *= 1.31; /* copper: 0.39 % per kelvin */
                const bool ok = start(&r, 0.4f * m.max_speed, 6) > 0;
                foc_set_speed(&r.f, goal);
                run(&r, 0.8);
                for (int n = 0; n < HZ / 5; n++) { r.p.load = 0.5 * rated_torque(k) * n / (HZ / 5); step(&r); }
                run(&r, 0.8);
                const double cold = r.p.p.r;
                if (wrong == 3) for (int n = 1; n <= 4 * HZ; n++) { r.p.p.r = cold * (1.0 + 0.31 * n / (4 * HZ)); step(&r); }
                double sum = 0, sq2 = 0;
                for (int n = 0; n < HZ; n++) { step(&r); sum += r.angle_error; sq2 += r.angle_error * r.angle_error; }
                const double mean = sum / HZ, dev = sqrt(fmax(sq2 / HZ - mean * mean, 0));
                if (ok && r.f.state == FOC_RUN && fabs(mean) < 60) printf(" %.1f / %.1f |", mean, dev);
                else printf(" lost |");
                if (k < 2 || wrong != 2 || s > 0) require(r.f.state == FOC_RUN && fabs(mean) < 8 && dev < 4, "angle error");
            }
            puts("");
        }
}
static void test_dynamics(void)
{
    puts("\nStep of 50 % rated torque at half speed; reversal from +50 % to -50 % speed; top speed");
    puts("| motor | speed dip | back within 2 % | reversal | voltage alone allows | reached with field weakening | current saved at 85 % torque |\n|---|---|---|---|---|---|---|");
    for (int k = 0; k < 3; k++) {
        const motor_params m = plant_known(k);
        const drive_config c = plant_config(k);
        const double goal = 0.5 * (double)m.max_speed;
        rig r;
        setup(&r, k, NULL, NULL, 3);
        require(start(&r, (float)goal, 6) > 0, "start");
        run(&r, 0.6);
        r.p.load = 0.5 * rated_torque(k);
        double low = goal, back = 0;
        for (int n = 0; n < HZ; n++) {
            step(&r);
            low = fmin(low, we(&r));
            if (fabs(we(&r) - goal) > 0.02 * goal) back = (double)n / HZ;
        }
        require(r.f.state == FOC_RUN && back < 0.3, "load step");
        r.p.load = 0;
        run(&r, 0.4);
        const double rev = start(&r, (float)-goal, 6);
        require(rev > 0, "reversal");
        /* Current for a high torque, against the current without a d part. */
        rig h;
        setup(&h, k, NULL, NULL, 3);
        require(start(&h, (float)goal, 6) > 0, "start");
        for (int n = 0; n < HZ / 2; n++) { h.p.load = 0.85 * rated_torque(k) * n / (HZ / 2); step(&h); }
        run(&h, 0.5);
        double torque = 0, amps = 0;
        for (int n = 0; n < HZ / 2; n++) { step(&h); torque += h.p.torque; amps += hypot(h.p.id, h.p.iq); }
        const double saved = 1 - amps / (torque / (1.5 * h.p.p.pole_pairs * h.p.p.flux));
        require(h.f.state == FOC_RUN && saved > (m.lq > 1.5f * m.ld ? 0.05 : -0.01), "torque per ampere");
        /* Top speed: ask for more than there is voltage for. */
        rig t;
        motor_params fast = m;
        fast.max_speed = m.max_speed * 1.6f;
        drive_config fc = c;
        fc.handover_speed /= 1.6f;
        fc.min_speed /= 1.6f;
        setup(&t, k, &fast, &fc, 3);
        foc_set_speed(&t.f, fast.max_speed);
        run(&t, 4);
        const double base = (double)(foc_voltage_limit(&c, c.vbus_regen / 1.15f) / m.flux);
        require(t.f.state == FOC_RUN && we(&t) > 1.15 * base, "top speed");
        printf("| %s | %.0f %% | %.0f ms | %.2f s | %.0f rad/s | %.0f rad/s | %.0f %% |\n", plant_names[k], 100 * (1 - low / goal),
               1000 * back, rev, base, we(&t), 100 * saved);
    }
}
static void test_trouble(void)
{
    static const double left[4] = {0.8, 0.6, 0.4, 0.25};
    puts("\nTrouble");
    puts("| motor | rotor blocked: noticed after | current until then / limit | restarts afterwards | restart while still turning | braking with 5x inertia: supply rises to | without the brake limit |\n|---|---|---|---|---|---|---|");
    for (int k = 0; k < 3; k++) {
        const motor_params m = plant_known(k);
        rig r;
        double worst = 0, peak = 0;
        int restarted = 0;
        for (int n = 0; n < 10; n++) {
            setup(&r, k, NULL, NULL, 40u + (unsigned)n);
            require(start(&r, (float)(0.15 + 0.08 * n) * m.max_speed, 6) > 0, "start");
            run(&r, 0.3);
            r.peak = 0;
            r.p.locked = true;
            const long n0 = r.steps;
            while (r.f.state == FOC_RUN && r.steps < n0 + 2 * HZ) step(&r);
            worst = fmax(worst, (double)(r.steps - n0) / HZ);
            peak = fmax(peak, r.peak / (double)m.max_current);
            require(r.f.state == FOC_FAULT, "blocked rotor not noticed");
            r.p.locked = false;
            foc_clear_fault(&r.f);
            restarted += start(&r, 0.4f * m.max_speed, 6) > 0;
        }
        require(restarted == 10, "restart after a block");
        int flying = 0;
        for (int n = 0; n < 4; n++) { /* switch off, let it coast, switch on */
            setup(&r, k, NULL, NULL, 60u + (unsigned)n);
            require(start(&r, 0.9f * m.max_speed, 6) > 0, "start");
            r.f.state = FOC_IDLE;
            while (we(&r) > left[n] * (double)m.max_speed) step(&r);
            foc_set_speed(&r.f, 0.5f * m.max_speed);
            bool aligned = false;
            for (int q = 0; q < HZ / 2; q++) { step(&r); aligned |= r.f.state == FOC_ALIGN; }
            flying += r.f.state == FOC_RUN && !aligned;
        }
        require(flying == 4, "restart while turning");
        double volts[2];
        for (int off = 0; off < 2; off++) {
            drive_config c = plant_config(k);
            if (off) { c.vbus_max = 1000; c.vbus_regen = 900; }
            motor_params heavy = m;
            heavy.inertia *= 5;
            setup(&r, k, &heavy, &c, 5);
            r.p.p.inertia *= 5;
            require(start(&r, 0.9f * m.max_speed, 10) > 0, "start with 5x inertia");
            foc_set_speed(&r.f, 0.2f * m.max_speed);
            run(&r, 2);
            volts[off] = r.vbus_peak;
            if (!off) require(r.f.state == FOC_RUN && r.vbus_peak < (double)c.vbus_max, "braking");
        }
        printf("| %s | %.0f ms | %.2f | %d of 10 | %d of 4 | %.1f V | %.1f V |\n", plant_names[k], 1000 * worst, peak,
               restarted, flying, volts[0], volts[1]);
        /* a dead current sensor, and a supply that goes away */
        setup(&r, k, NULL, NULL, 5);
        r.p.load = 0.3 * rated_torque(k);
        r.p.load_is_friction = true;
        require(start(&r, 0.4f * m.max_speed, 6) > 0, "start under load");
        r.cut_sensor = 1;
        run(&r, 0.1);
        require(r.f.state == FOC_FAULT && !r.out.enable, "dead sensor");
        setup(&r, k, NULL, NULL, 5);
        start(&r, 0.4f * m.max_speed, 6);
        r.p.vbus = r.p.p.vbus = 0.4 * r.p.p.vbus;
        step(&r);
        require(r.f.fault == FAULT_VBUS_LOW, "supply failure");
    }
}
static void trace(int k)
{
    const motor_params m = plant_known(k);
    rig r;
    setup(&r, k, NULL, NULL, 3);
    r.p.theta = 2;
    puts("t,speed,estimate,command,angle_error,id,iq,state");
    for (int n = 0; n < 5 * HZ / 2; n++) {
        const double t = (double)n / HZ;
        if (n == 0) foc_set_speed(&r.f, 0.5f * m.max_speed);
        if (n == HZ) r.p.load = 0.5 * rated_torque(k);
        if (n == 3 * HZ / 2) foc_set_speed(&r.f, m.max_speed);
        if (n == 2 * HZ) foc_set_speed(&r.f, 0.1f * m.max_speed);
        step(&r);
        if (n % 20 == 0)
            printf("%.4f,%.1f,%.1f,%.1f,%.2f,%.3f,%.3f,%d\n", t, we(&r), (double)r.f.obs.speed, (double)r.f.target,
                   r.angle_error, r.p.id, r.p.iq, r.f.state);
    }
}
int main(int argc, char **argv)
{
    if (argc > 2 && !strcmp(argv[1], "trace")) {
        trace(atoi(argv[2]) % 3);
        return 0;
    }
    const char *only = argc > 1 ? argv[1] : "";
    if (!*only || !strcmp(only, "ident")) test_ident();
    if (!*only || !strcmp(only, "start")) test_start(200);
    if (!*only || !strcmp(only, "accuracy")) test_accuracy();
    if (!*only || !strcmp(only, "dynamics")) test_dynamics();
    if (!*only || !strcmp(only, "trouble")) test_trouble();
    printf("\n%s\n", failures ? "FAILED" : "ok");
    return failures != 0;
}
