# PID Speed Controller in C with Model-Based Verification

*Example application: holding an engine at idle speed under changing load.*

A small embedded-style controller project: a discrete PID controller in C99 that holds engine idle speed,
verified against written requirements, an independent reference model and static analysis.

![Closed-loop response](docs/response.png)

## Why I built this
I wanted to understand how engine control software keeps a diesel engine idling smoothly when a load like the
A/C compressor or an alternator suddenly kicks in, and how teams prove that control code is correct before it
ships. So I wrote the controller in C the way embedded code is written (fixed time step, actuator limits,
no surprises at saturation) and verified it the way product software is verified: written requirements,
tests traced to each requirement, an independent model to compare against, and static analysis on every build.

## What it does
- **Controller (`src/pid.c`)**: discrete PID at 100 Hz with output clamping (0–100% throttle), bumpless start,
  derivative on measurement, and anti-windup (conditional integration).
- **Plant model (`src/plant.c`)**: first-order engine idle-speed model with an accessory-load input.
- **Requirements tests (`tests/test_pid.c`)**: every test is tagged with the requirement it verifies.
- **Reference model (`model/reference_model.py`)**: an independent model of the same loop; the C output is
  compared sample by sample (back-to-back testing, as used in model-based design).
- **CI (`.github/workflows/ci.yml`)**: build with warnings as errors, `gcc -fanalyzer` static analysis,
  requirements tests and the back-to-back test on every push.

## Results (all measured by the tests)
| Metric | Result | Limit |
|---|---|---|
| Settling time after 100 rpm step (±1%) | **0.28 s** | ≤ 1.0 s |
| Overshoot | **3.3%** | ≤ 5% |
| Speed dip on 50 Nm load step | **13.0 rpm** | ≤ 30 rpm |
| Recovery after load step | **0.47 s** | ≤ 1.0 s |
| Overshoot after 2 s saturation: anti-windup vs plain PI | **16.4% vs 88.5%** | 4× better |
| C vs reference model (801 samples) | **0.0000 rpm** max error | ≤ 0.01 rpm |
| Compiler + static analysis warnings | **0** | 0 |

Full traceability matrix: [docs/requirements.md](docs/requirements.md).

## Run it
```bash
make all       # build (warnings are errors)
make test      # requirements tests + back-to-back test against the model
make analyze   # gcc static analyzer
python3 model/plot.py out.csv   # regenerate the plot
```

## Notes
The plant is a simplified, explainable first-order model meant for controller verification practice, not a
calibrated model of a real engine. Gains: Kp = 0.20, Ki = 0.80, Kd = 0 (chosen from a small gain sweep for
the best balance of settling time, overshoot and load rejection).
