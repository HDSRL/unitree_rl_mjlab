import sys, pandas as pd, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
f, out, title = sys.argv[1], sys.argv[2], sys.argv[3]
d = pd.read_csv(f); d = d[d.ok >= 0].reset_index(drop=True)
cA, cB, cRef, cBox, ink, grid = "#2a6fdb", "#e07b00", "#9aa0a6", "#202124", "#3c4043", "#e8eaed"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#bdc1c6", "axes.labelcolor": ink, "xtick.color": ink, "ytick.color": ink,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": grid})
fig = plt.figure(figsize=(15, 11)); g = fig.add_gridspec(5, 2, width_ratios=[1.35, 1.2], hspace=0.45, wspace=0.18)
# top view (room frame)
ax = fig.add_subplot(g[:, 0])
ax.plot(d.ref0, d.ref1, color=cRef, lw=2, ls="--", label="box reference")
ax.plot(d.x54, d.x55, color=cBox, lw=1.5, label="box (measured)" if "hw_" in f else "box (sim)")
ax.plot(d.x0, d.x1, color=cA, lw=1.2, label="robot A pelvis")
ax.plot(d.x3, d.x4, color=cB, lw=1.2, label="robot B pelvis")
for t in np.arange(4, d.t.max(), 8):
    i = (d.t - t).abs().idxmin()
    ax.plot([d.x0[i], d.x3[i]], [d.x1[i], d.x4[i]], color=ink, lw=0.8, alpha=0.6)
    for (x, y, yw, c) in ((d.x0[i], d.x1[i], d.x2[i], cA), (d.x3[i], d.x4[i], d.x5[i], cB)):
        ax.annotate("", (x + 0.12*np.cos(yw), y + 0.12*np.sin(yw)), (x, y), arrowprops=dict(arrowstyle="-|>", color=c, lw=1.2))
    ax.text(d.x54[i], d.x55[i], f" {t:.0f}s", fontsize=7, color=ink)
ax.plot(d.x54[0], d.x55[0], "o", color=cBox, ms=8); ax.text(d.x54[0], d.x55[0], "  start/end", color=ink)
ax.set_aspect("equal"); ax.set_xlabel("room x [m]"); ax.set_ylabel("room y [m]")
ax.set_title("Top view: A-B line + facing arrows every 8 s", color=ink, loc="left"); ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2, frameon=False, fontsize=9)
# errors
e = np.hypot(d.x54 - d.ref0, d.x55 - d.ref1) * 100
he = np.degrees(np.angle(np.exp(1j*(np.arctan2(d.x58, d.x57) - np.arctan2(d.ref4, d.ref3)))))
a1 = fig.add_subplot(g[0, 1]); a1.plot(d.t, e, color=cBox, lw=1.2); a1.set_ylabel("box pos err [cm]")
a1.set_title(f"Tracking: mean {e[d.t>4].mean():.1f} cm, max {e[d.t>4].max():.1f} cm;  heading max {np.abs(he[d.t>4]).max():.1f} deg", color=ink, loc="left")
a1b = a1.twinx(); a1b.plot(d.t, he, color=cRef, lw=1); a1b.set_ylabel("heading err [deg]", color="#80868b"); a1b.spines["right"].set_visible(True); a1b.grid(False)
def roll_of(cols):
    M = np.stack([np.array(r, float).reshape(3, 3, order="F") for r in d[cols].values])
    return np.degrees(np.arctan2(M[:, 2, 1], M[:, 2, 2]))
ar = fig.add_subplot(g[1, 1]); rr = roll_of([f"ref{i}" for i in range(3, 12)]); rb = roll_of([f"x{i}" for i in range(57, 66)])
ar.plot(d.t, rr, color=cRef, lw=1.5, ls="--", label="roll reference"); ar.plot(d.t, rb, color=cBox, lw=1.2, label="box roll")
ar.axhline(0, color="#bdc1c6", lw=0.8); ar.set_ylabel("roll [deg]"); ar.legend(loc="upper right", frameon=False, fontsize=8, ncol=2)
ar.set_title(f"Box roll about the A-B axis: reference {rr.min():.0f}..{rr.max():.0f} deg, box {rb.min():.1f}..{rb.max():.1f} deg", color=ink, loc="left")
def cmd(axn, k, lab, dz, ttl, ref=None):
    axn.axhspan(-dz, dz, color="#f1f3f4", zorder=0); axn.axhline(0, color="#bdc1c6", lw=0.8)
    if ref is not None: axn.plot(d.t, ref, color=cRef, lw=1.5, ls="--", label="reference turn rate")
    axn.plot(d.t, d[f"u{k}"], color=cA, lw=1.1, label="A"); axn.plot(d.t, d[f"u{15+k}"], color=cB, lw=1.1, label="B")
    axn.set_ylabel(lab); axn.set_title(ttl, color=ink, loc="left"); axn.legend(loc="upper right", frameon=False, fontsize=8, ncol=3)
cmd(fig.add_subplot(g[2, 1]), 0, "vx [m/s]", 0.1, "Forward command (A < 0: walking backward; B > 0: forward). Grey band = real-robot dead zone 0.1")
cmd(fig.add_subplot(g[3, 1]), 1, "vy [m/s]", 0.1, "Sideways command")
a4 = fig.add_subplot(g[4, 1]); cmd(a4, 2, "wz [rad/s]", 0.2, "Turn command. Grey band = real-robot turn dead zone 0.2", ref=d.ref17); a4.set_xlabel("time [s]")
fig.suptitle(title, x=0.01, ha="left", fontsize=12, color=ink); fig.savefig(out, dpi=110, bbox_inches="tight"); print(out)
