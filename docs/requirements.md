# Requirements and traceability

| ID | Requirement | Verified by | Result |
|---|---|---|---|
| REQ-001 | After a 100 rpm idle-target step, engine speed settles within ±1% of target in ≤ 1.0 s | `tests/test_pid.c` | 0.28 s ✅ |
| REQ-002 | Overshoot on the target step ≤ 5% of the step | `tests/test_pid.c` | 3.3% ✅ |
| REQ-003 | Throttle command always stays within 0–100% | `tests/test_pid.c` | 16.7–36.7% ✅ |
| REQ-004a | A 50 Nm accessory load step causes a speed dip ≤ 30 rpm | `tests/test_pid.c` | 13.0 rpm ✅ |
| REQ-004b | After the load step, speed returns within ±1% in ≤ 1.0 s | `tests/test_pid.c` | 0.47 s ✅ |
| REQ-005 | After 2 s of actuator saturation, overshoot ≤ 20%, settling ≤ 1.5 s, and at least 4× lower overshoot than a PI without anti-windup | `tests/test_pid.c` | 16.4% vs 88.5%, 1.01 s ✅ |
| REQ-006 | C implementation matches the independent reference model within 0.01 rpm (back-to-back test) | `model/reference_model.py` | max error 0.0000 rpm over 801 samples ✅ |
| REQ-007 | Code builds with `-Wall -Wextra -Werror` and passes static analysis with zero findings | `make all`, `make analyze`, CI | 0 warnings ✅ |
