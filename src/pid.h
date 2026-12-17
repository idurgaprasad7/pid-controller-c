#ifndef PID_H
#define PID_H
/* Discrete PID controller with output clamping and anti-windup (conditional integration). */
typedef struct {
    double kp, ki, kd;     /* gains */
    double out_min, out_max; /* actuator limits, e.g. 0..100 % throttle */
    double dt;             /* sample time [s] */
    double integ;          /* integrator state */
    double prev_meas;      /* previous measurement (derivative on measurement) */
    int first;             /* first-sample flag */
} pid_t;

void pid_init(pid_t *p, double kp, double ki, double kd,
              double out_min, double out_max, double dt);
/* Bumpless start: preload the integrator with a known steady-state output. */
void pid_preload(pid_t *p, double output);
double pid_step(pid_t *p, double setpoint, double measurement);
#endif
