"""Plot the closed-loop response from the C simulation output."""
import sys
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = pd.read_csv(sys.argv[1] if len(sys.argv) > 1 else "out.csv")
fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True)
a1.plot(d.t, d.setpoint, "--", color="#888", label="Idle speed target")
a1.plot(d.t, d.rpm, color="#1f5fa8", label="Engine speed (C implementation)")
a1.axvline(4.0, color="#c0392b", lw=0.8, ls=":")
a1.text(4.05, 610, "50 Nm load step", color="#c0392b", fontsize=9)
a1.set_ylabel("rpm"); a1.legend(loc="lower right", fontsize=9); a1.grid(alpha=0.3)
a2.plot(d.t, d.throttle, color="#2e8b57"); a2.set_ylabel("Throttle command (%)")
a2.set_xlabel("Time (s)"); a2.grid(alpha=0.3)
fig.suptitle("Engine idle-speed PID: 100 rpm step and load rejection")
fig.tight_layout(); fig.savefig("docs/response.png", dpi=120)
