import sys, pandas as pd, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
out = sys.argv[1]; runs = [(sys.argv[i], sys.argv[i + 1]) for i in range(2, len(sys.argv), 2)]   # (csv, label) pairs
ink, grid = "#3c4043", "#e8eaed"; cols = ["#2a6fdb", "#e07b00", "#1a9e77", "#7b3fbf"]
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#bdc1c6", "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": grid})
fig, ax = plt.subplots(5, 1, figsize=(13, 13), sharex=True)
rows = []
for (f, lab), col in zip(runs, cols):
    r = pd.read_csv(f); r = r[r.ok == 1].reset_index(drop=True); t = r.t.values
    ex, ey = r.x54 - r.ref0, r.x55 - r.ref1; vn = np.hypot(r.ref12, r.ref13); mv = vn > 0.01
    al = np.where(mv, (ex * r.ref12 + ey * r.ref13) / np.maximum(vn, 1e-9), np.nan) * 100
    cr = np.where(mv, (-ex * r.ref13 + ey * r.ref12) / np.maximum(vn, 1e-9), np.nan) * 100
    he = np.degrees(np.angle(np.exp(1j * (np.arctan2(r.x58, r.x57) - np.arctan2(r.ref4, r.ref3)))))
    k = np.ones(10) / 10; wa = np.convolve(np.gradient(np.unwrap(r.x2.values), t), k, "same")
    e = 100 * np.hypot(ex, ey); m = t > 4
    ax[0].plot(t, e, color=col, lw=1.1, label=lab)
    ax[1].plot(t, al, color=col, lw=1.1, label=lab)
    ax[2].plot(t, cr, color=col, lw=1.1, label=lab)
    ax[3].plot(t, he, color=col, lw=1.0, label=lab)
    ax[4].plot(t, r.ref17, color=col, lw=1.4, ls="--", alpha=0.7, label=lab + ": box reference")
    ax[4].plot(t, wa, color=col, lw=1.1, label=lab + ": robot A actual")
    rows.append(f"{lab}: |e| mean {e[m].mean():.1f} / max {e[m].max():.1f} cm; behind along path max {-np.nanmin(al):.1f} cm; off the path max {np.nanmax(np.abs(cr)):.1f} cm; heading max {np.abs(he[m]).max():.1f} deg; A turn actual max {np.abs(wa).max():.2f} (cmd max {np.abs(r.u2).max():.2f}) rad/s")
ax[0].set_ylabel("box pos err [cm]"); ax[0].set_title("Box position error vs the time-based reference", loc="left", color=ink)
ax[1].axhline(0, color="#bdc1c6"); ax[1].set_ylabel("[cm]"); ax[1].set_title("Along the path (- = behind the clock)", loc="left", color=ink)
ax[2].axhline(0, color="#bdc1c6"); ax[2].set_ylabel("[cm]"); ax[2].set_title("Across the path (distance off the shape; + = left of travel)", loc="left", color=ink)
ax[3].axhline(0, color="#bdc1c6"); ax[3].set_ylabel("[deg]"); ax[3].set_title("Box heading error", loc="left", color=ink)
ax[4].axhspan(-0.2, 0.2, color="#f1f3f4", zorder=0); ax[4].set_ylabel("[rad/s]"); ax[4].set_xlabel("time [s]")
ax[4].set_title("Turn rate: box reference (dashed) vs robot A's actual (solid); grey = turn dead zone", loc="left", color=ink)
for a in ax: a.legend(frameon=False, loc="upper right", fontsize=8, ncol=2)
fig.suptitle(sys.argv[0] and "Hardware runs compared", x=0.01, ha="left", fontsize=12, color=ink); fig.tight_layout(); fig.savefig(out, dpi=100)
print("\n".join(rows)); print(out)
