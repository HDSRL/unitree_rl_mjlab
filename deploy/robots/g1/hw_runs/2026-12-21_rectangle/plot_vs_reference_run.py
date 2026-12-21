import sys, pandas as pd, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
f, fc, out, title = sys.argv[1:5]
ink, grid, cA, cB, cBox, cRef = "#3c4043", "#e8eaed", "#2a6fdb", "#e07b00", "#202124", "#9aa0a6"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#bdc1c6", "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": grid})
d = pd.read_csv(f); r = d[d.ok == 1].reset_index(drop=True); c = pd.read_csv(fc); c = c[c.ok == 1]
def comps(r):
    yaw = np.arctan2(r.ref4, r.ref3); ex, ey = r.x54 - r.ref0, r.x55 - r.ref1
    # travel direction from the reference velocity (works whichever robot leads); NaN while the reference is at rest
    vn = np.hypot(r.ref12, r.ref13); moving = vn > 0.01
    tx = np.where(moving, r.ref12 / np.maximum(vn, 1e-9), np.nan); ty = np.where(moving, r.ref13 / np.maximum(vn, 1e-9), np.nan)
    he = np.degrees(np.angle(np.exp(1j * (np.arctan2(r.x58, r.x57) - yaw))))
    return 100 * (ex * tx + ey * ty), 100 * (-ex * ty + ey * tx), he
al, cr, he = comps(r); alc, crc, hec = comps(c)
fig, ax = plt.subplots(5, 1, figsize=(13, 12), sharex=True)
ax[0].plot(c.t, 100 * np.hypot(c.x54 - c.ref0, c.x55 - c.ref1), color=cRef, lw=1, label="sim (same rectangle, right turns)"); ax[0].plot(r.t, 100 * np.hypot(r.x54 - r.ref0, r.x55 - r.ref1), color=cBox, lw=1.1, label="hardware")
ax[0].set_ylabel("box pos err [cm]"); ax[0].legend(frameon=False, loc="upper right"); ax[0].set_title("Box position error vs its reference: hardware and sim", loc="left", color=ink)
ax[1].axhline(0, color="#bdc1c6", lw=0.8); ax[1].plot(r.t, al, color="#7b3fbf", lw=1.1, label="along the path (- = behind)"); ax[1].plot(r.t, cr, color="#1a9e77", lw=1.1, label="across (+ = left of travel)")
ax[1].set_ylabel("[cm]"); ax[1].legend(frameon=False, loc="lower right", ncol=2); ax[1].set_title("Box error split along / across the path", loc="left", color=ink)
ax[2].plot(c.t, hec, color=cRef, lw=1, label="sim"); ax[2].plot(r.t, he, color=cBox, lw=1.1, label="hardware"); ax[2].set_ylabel("heading err [deg]")
ax[2].legend(frameon=False, loc="upper right"); ax[2].set_title("Box heading error", loc="left", color=ink)
ax[3].axhline(0, color="#c5221f", lw=0.9)
for k, lab, col, ls in (("h52", "A left hand workspace", cA, "-"), ("h53", "A right hand workspace", cA, "--"), ("h0", "A left hand-torso", "#1a9e77", "-"), ("h1", "A right hand-torso", "#1a9e77", "--")):
    ax[3].plot(r.t, r[k], color=col, ls=ls, lw=1.1, label=lab)
ax[3].set_ylim(-1.2, 1.05); ax[3].set_ylabel("barrier h"); ax[3].legend(frameon=False, loc="lower left", ncol=4, fontsize=8)
ax[3].set_title("Robot A's hand barriers (h < 0: outside the safe set; red line = 0)", loc="left", color=ink)
ax[4].axhline(100, color="#c5221f", lw=0.9); ax[4].plot(r.t, r.solve_ms, color=cBox, lw=0.9); ax[4].set_ylabel("solve [ms]"); ax[4].set_xlabel("time [s]")
ax[4].set_title("NMPC solve time (red = the 100 ms control period)", loc="left", color=ink)
fig.suptitle(title, x=0.01, ha="left", fontsize=12, color=ink); fig.tight_layout(); fig.savefig(out, dpi=105); print(out)
