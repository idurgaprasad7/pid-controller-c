#ifndef PLANT_H
#define PLANT_H
/* First-order engine idle-speed model:
 *   tau * d(rpm)/dt = -(rpm - rpm_base) + gain * throttle - load_gain * load
 * Simple, explainable plant for controller verification. */
typedef struct {
    double rpm, rpm_base, tau, gain, load_gain, dt;
} plant_t;

void plant_init(plant_t *e, double rpm0, double dt);
double plant_step(plant_t *e, double throttle_pct, double load_nm);
#endif
