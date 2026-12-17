"""Reference (model) implementation of the idle-speed loop, written independently of the C code.

Model-based design workflow: the model defines expected behavior; the C implementation is checked
against it with back-to-back testing on the same scenario (REQ-006).
"""
import csv, sys

DT, SIM_T, KP, KI, KD = 0.01, 8.0, 0.20, 0.80, 0.0


def simulate():
    integ, prev, first = (600.0 - 400.0) / 12.0, 0.0, True  # bumpless start
    rpm, rows = 600.0, []
    for k in range(int(round(SIM_T / DT)) + 1):
        t = k * DT
        sp = 600.0 if t < 0.5 else 700.0
        load = 50.0 if t >= 4.0 else 0.0
        err = sp - rpm
        deriv = 0.0 if first else -(rpm - prev) / DT
        first, prev = False, rpm
        unsat = KP * err + integ + KD * deriv
        u = min(max(unsat, 0.0), 100.0)
        if not ((unsat > 100.0 and err > 0) or (unsat < 0.0 and err < 0)):
            integ = min(max(integ + KI * err * DT, 0.0), 100.0)
        rows.append((t, sp, rpm, u, load))
        rpm += (-(rpm - 400.0) + 12.0 * u - 1.2 * load) / 0.35 * DT
    return rows


def back_to_back(c_csv):
    model = simulate()
    with open(c_csv) as f:
        impl = [tuple(map(float, r.values())) for r in csv.DictReader(f)]
    assert len(impl) == len(model), f"length mismatch {len(impl)} vs {len(model)}"
    max_rpm = max(abs(a[2] - b[2]) for a, b in zip(model, impl))
    max_u = max(abs(a[3] - b[3]) for a, b in zip(model, impl))
    ok = max_rpm <= 0.01 and max_u <= 0.001
    print(f"{'PASS' if ok else 'FAIL'} REQ-006: C vs model max |d rpm| = {max_rpm:.4f} (limit 0.01), "
          f"max |d throttle| = {max_u:.5f} % (limit 0.001) over {len(model)} samples")
    return ok


if __name__ == "__main__":
    sys.exit(0 if back_to_back(sys.argv[1] if len(sys.argv) > 1 else "out.csv") else 1)
