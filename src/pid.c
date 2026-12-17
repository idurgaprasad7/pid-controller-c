#include "pid.h"

static double clamp(double x, double lo, double hi) {
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

void pid_init(pid_t *p, double kp, double ki, double kd,
              double out_min, double out_max, double dt) {
    p->kp = kp; p->ki = ki; p->kd = kd;
    p->out_min = out_min; p->out_max = out_max; p->dt = dt;
    p->integ = 0.0; p->prev_meas = 0.0; p->first = 1;
}

void pid_preload(pid_t *p, double output) {
    p->integ = clamp(output, p->out_min, p->out_max);
}

double pid_step(pid_t *p, double setpoint, double measurement) {
    double err = setpoint - measurement;
    double deriv = 0.0;
    if (!p->first) {
        /* derivative on measurement avoids a kick when the setpoint changes */
        deriv = -(measurement - p->prev_meas) / p->dt;
    }
    p->first = 0;
    p->prev_meas = measurement;

    double unsat = p->kp * err + p->integ + p->kd * deriv;
    double out = clamp(unsat, p->out_min, p->out_max);

    /* anti-windup: only integrate when not saturated, or when the error drives out of saturation */
    int sat_hi = (unsat > p->out_max) && (err > 0.0);
    int sat_lo = (unsat < p->out_min) && (err < 0.0);
    if (!sat_hi && !sat_lo) {
        p->integ += p->ki * err * p->dt;
        p->integ = clamp(p->integ, p->out_min, p->out_max);
    }
    return out;
}
