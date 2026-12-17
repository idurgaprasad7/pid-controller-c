/* Requirements-based tests. Each test names the requirement it verifies (see docs/requirements.md). */
#include <stdio.h>
#include <math.h>
#include "pid.h"
#include "plant.h"
#include "config.h"

static int fails = 0, passes = 0;
#define CHECK(req, cond, fmt, ...) do { if (cond) { passes++; printf("PASS %s: " fmt "\n", req, __VA_ARGS__); } \
    else { fails++; printf("FAIL %s: " fmt "\n", req, __VA_ARGS__); } } while (0)

typedef struct { double settle, overshoot, umin, umax, dip, recover; } metrics_t;

/* Run closed loop: setpoint step 600->700 at 0.5 s, 50 Nm load at 4 s. */
static metrics_t run(void) {
    pid_t c; plant_t e; metrics_t m = {0, 0, 1e9, -1e9, 0, 0};
    pid_init(&c, KP, KI, KD, 0.0, 100.0, DT); plant_init(&e, 600.0, DT);
    pid_preload(&c, (600.0 - 400.0) / 12.0);
    double rpm = e.rpm, peak = 0, minload = 1e9, last_out = 0.5, last_out_load = 4.0;
    for (int k = 0; k <= (int)(SIM_T / DT); ++k) {
        double t = k * DT, sp = t < 0.5 ? 600.0 : 700.0, load = t >= 4.0 ? 50.0 : 0.0;
        double u = pid_step(&c, sp, rpm);
        if (u < m.umin) m.umin = u;
        if (u > m.umax) m.umax = u;
        if (t >= 0.5 && t < 4.0) { if (rpm > peak) peak = rpm; if (fabs(rpm - 700) > 7) last_out = t; }
        if (t >= 4.0) { if (rpm < minload) minload = rpm; if (fabs(rpm - 700) > 7) last_out_load = t; }
        rpm = plant_step(&e, u, load);
    }
    m.settle = last_out - 0.5; m.overshoot = (peak - 700.0) / 100.0 * 100.0;
    m.dip = 700.0 - minload; m.recover = last_out_load - 4.0;
    return m;
}

/* Anti-windup scenario: a 900 Nm load from 1-3 s pins throttle at 100% (700 rpm unreachable), then is released. */
static double windup_overshoot(int antiwindup, double *settle) {
    pid_t c; plant_t e; pid_init(&c, KP, KI, KD, 0.0, 100.0, DT); plant_init(&e, 700.0, DT);
    pid_preload(&c, (700.0 - 400.0) / 12.0);
    double rpm = e.rpm, peak = 0, last_out = 3.0;
    for (int k = 0; k <= (int)(8.0 / DT); ++k) {
        double t = k * DT, sp = 700.0, load = (t >= 1.0 && t < 3.0) ? 900.0 : 0.0;
        double u;
        if (antiwindup) u = pid_step(&c, sp, rpm);
        else { /* naive PI for comparison: always integrates */
            double err = sp - rpm; c.integ += KI * err * DT;
            u = KP * err + c.integ; u = u < 0 ? 0 : (u > 100 ? 100 : u);
        }
        if (t >= 3.0) { if (rpm > peak) peak = rpm; if (fabs(rpm - 700) > 7) last_out = t; }
        rpm = plant_step(&e, u, load);
    }
    *settle = last_out - 3.0;
    return (peak - 700.0) / 700.0 * 100.0;
}

int main(void) {
    metrics_t m = run();
    CHECK("REQ-001", m.settle <= 1.0, "settles to +/-1%% of 700 rpm in %.2f s (limit 1.0 s)", m.settle);
    CHECK("REQ-002", m.overshoot <= 5.0, "overshoot %.1f%% of step (limit 5%%)", m.overshoot);
    CHECK("REQ-003", m.umin >= 0.0 && m.umax <= 100.0, "throttle stays in [%.1f, %.1f] %%", m.umin, m.umax);
    CHECK("REQ-004a", m.dip <= 30.0, "50 Nm load step dip %.1f rpm (limit 30 rpm)", m.dip);
    CHECK("REQ-004b", m.recover <= 1.0, "recovers within +/-1%% in %.2f s (limit 1.0 s)", m.recover);
    double s_aw, s_naive;
    double os_aw = windup_overshoot(1, &s_aw), os_naive = windup_overshoot(0, &s_naive);
    CHECK("REQ-005", os_aw <= 20.0 && s_aw <= 1.5 && os_naive >= 4.0 * os_aw,
          "after 2 s saturated load: overshoot %.1f%%, settle %.2f s (naive PI: %.1f%%, %.2f s)", os_aw, s_aw, os_naive, s_naive);
    printf("\n%d passed, %d failed\n", passes, fails);
    return fails ? 1 : 0;
}
