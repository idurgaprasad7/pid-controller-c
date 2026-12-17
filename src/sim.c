/* Closed-loop simulation: writes time, setpoint, rpm, throttle, load as CSV to stdout. */
#include <stdio.h>
#include "pid.h"
#include "plant.h"
#include "config.h"

int main(void) {
    pid_t c; plant_t e;
    pid_init(&c, KP, KI, KD, 0.0, 100.0, DT);
    plant_init(&e, 600.0, DT);
    pid_preload(&c, (600.0 - 400.0) / 12.0); /* steady-state throttle at 600 rpm */
    printf("t,setpoint,rpm,throttle,load\n");
    double rpm = e.rpm;
    for (int k = 0; k <= (int)(SIM_T / DT); ++k) {
        double t = k * DT;
        double sp = (t < 0.5) ? 600.0 : 700.0;     /* idle target step at 0.5 s */
        double load = (t >= 4.0) ? 50.0 : 0.0;     /* accessory load step at 4 s */
        double u = pid_step(&c, sp, rpm);
        printf("%.3f,%.1f,%.4f,%.4f,%.1f\n", t, sp, rpm, u, load);
        rpm = plant_step(&e, u, load);
    }
    return 0;
}
