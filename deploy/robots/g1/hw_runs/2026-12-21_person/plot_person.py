import sys, pandas as pd, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
f, out, title = sys.argv[1:4]
ink, grid, cA, cB, cBox, cP = "#3c4043", "#e8eaed", "#2a6fdb", "#e07b00", "#202124", "#c5221f"
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": grid})
r = pd.read_csv(f); r = r[r.ok >= 1].reset_index(drop=True); t = r.t.values
px, py, rad = r.obs0_x.values, r.obs0_y.values, r.obs0_r.values[0]
fig = plt.figure(figsize=(15, 11)); g = fig.add_gridspec(5, 2, width_ratios=[1.0, 1.4], hspace=0.5)
ax = fig.add_subplot(g[:, 0])
sc = ax.scatter(px, py, c=t, cmap="Reds", s=6, label="person (Obstacle_4), colour = time")
ax.plot(r.x54, r.x55, color=cBox, lw=1.5, label="box"); ax.plot(r.x0, r.x1, color=cA, lw=1, label="robot A pelvis"); ax.plot(r.x3, r.x4, color=cB, lw=1, label="robot B pelvis")
for i in (0, len(r) - 1):
    ax.plot([r.x0[i], r.x3[i]], [r.x1[i], r.x4[i]], color=ink, lw=0.8, ls="-" if i == 0 else "--")
ax.add_patch(plt.Circle((px[-1], py[-1]), rad, fill=False, color=cP, lw=1.5)); ax.text(px[-1], py[-1] + rad + 0.05, "person at the stop", color=cP, ha="center", fontsize=8)
ax.set_aspect("equal"); ax.set_xlabel("room x [m]"); ax.set_ylabel("room y [m]"); plt.colorbar(sc, ax=ax, shrink=0.5, label="time [s]")
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=2, frameon=False, fontsize=8); ax.set_title("Top view (A-B line: solid at start, dashed at the stop)", loc="left", color=ink)
dbox = np.hypot(px - r.x54, py - r.x55); dA = np.hypot(px - r.x0, py - r.x1); dB = np.hypot(px - r.x3, py - r.x4)
a1 = fig.add_subplot(g[0, 1]); a1.plot(t, dbox, color=cBox, label="to box centre"); a1.plot(t, dA, color=cA, label="to robot A"); a1.plot(t, dB, color=cB, label="to robot B")
cb, cbase = 0.23 + rad + 0.05, 0.25 + rad + 0.05   # box (horizontal) and base clearances for this radius
a1.axhline(cb, color=cBox, ls=":", lw=1); a1.axhline(cbase, color=cA, ls=":", lw=1); a1.set_ylabel("[m]"); a1.legend(frameon=False, fontsize=8, ncol=3, loc="upper right")
a1.set_title(f"Person distance (dotted: box {cb:.2f} m / base {cbase:.2f} m clearances, r = {rad:.2f})", loc="left", color=ink)
k = np.ones(5) / 5; vp = np.convolve(np.hypot(np.gradient(px, t), np.gradient(py, t)), k, "same")
a2 = fig.add_subplot(g[1, 1]); a2.plot(t, vp, color=cP); a2.axhline(0.1, color=ink, ls=":", lw=1); a2.axhline(0.16, color=cA, ls="--", lw=1)
a2.set_ylabel("[m/s]"); a2.set_title("Person speed (dotted 0.1 = planned max; dashed 0.16 = robots' max retreat)", loc="left", color=ink)
hc = [c for c in r.columns if c[0] == "h" and c[1:].isdigit()]
a3 = fig.add_subplot(g[2, 1]); a3.plot(t, r[hc].min(axis=1), color=cBox); a3.axhline(0, color="#c5221f", lw=0.9); a3.set_ylabel("min h")
a3.set_title("Lowest barrier (h < 0: inside a safety zone)", loc="left", color=ink)
M = np.stack([np.array(v, float).reshape(3, 3, order="F") for v in r[[f"x{i}" for i in range(57, 66)]].values])
roll = np.degrees(np.arctan2(M[:, 2, 1], M[:, 2, 2]))
a5 = fig.add_subplot(g[3, 1]); a5.plot(t, roll, color=cBox, label="box roll [deg]"); a5.set_ylabel("roll [deg]")
a5b = a5.twinx(); a5b.plot(t, 100 * (r.x56 - r.ref2), color=cP, lw=1, label="box height vs reference [cm]"); a5b.set_ylabel("height [cm]", color=cP); a5b.grid(False); a5b.spines["right"].set_visible(True)
a5.set_title("Box roll (black) and height above its reference (red): the NMPC lifts / rolls the box to escape", loc="left", color=ink)
a4 = fig.add_subplot(g[4, 1]); a4.plot(t, r.u0, color=cA, label="A forward"); a4.plot(t, r.u15, color=cB, label="B forward"); a4.plot(t, r.u1, color=cA, ls="--", label="A sideways"); a4.plot(t, r.u16, color=cB, ls="--", label="B sideways")
a4.set_ylabel("[m/s]"); a4.set_xlabel("time [s]"); a4.legend(frameon=False, fontsize=8, ncol=4, loc="lower left"); a4.set_title("Walking commands (cap +-0.3 m/s)", loc="left", color=ink)
fig.suptitle(title, x=0.01, ha="left", fontsize=12, color=ink); fig.savefig(out, dpi=100, bbox_inches="tight"); print(out)
