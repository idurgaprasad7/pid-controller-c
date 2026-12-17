#include "plant.h"

void plant_init(plant_t *e, double rpm0, double dt) {
    e->rpm = rpm0; e->rpm_base = 400.0; e->tau = 0.35;
    e->gain = 12.0; e->load_gain = 1.2; e->dt = dt;
}

double plant_step(plant_t *e, double throttle_pct, double load_nm) {
    double drpm = (-(e->rpm - e->rpm_base) + e->gain * throttle_pct - e->load_gain * load_nm) / e->tau;
    e->rpm += drpm * e->dt; /* forward Euler */
    return e->rpm;
}
