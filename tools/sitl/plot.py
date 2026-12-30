"""plot.py - figure of the stage 1 SITL flights (used by analyze.py).

One PNG with three panels sharing the variants' colours: top view (flown path
against the reference circle), 3D error over time with the criterion, and
altitude over time. Each row of `flights` is (meta, rows) with the ErrorRow
fields of analyze.py.
"""

LABELS = {"pos": "pos (3576)", "posvel": "pos+vel (3520)"}
# Categorical slots 1 and 2 of the reference palette (same as the bench
# tools/analyze.py). Colour follows the variant, never its order in the run.
COLORS = {"pos": "#2a78d6", "posvel": "#eb6834"}
SURFACE, INK, INK2, MUTED, GRID, AXIS = ("#fcfcfb", "#0b0b0b", "#52514e", "#898781",
                                         "#e1e0d9", "#c3c2b7")


def plot_tracking(out_path, flights, criterion_m):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(13, 7.5), dpi=110, facecolor=SURFACE)
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.35], hspace=0.38, wspace=0.22)
    top = fig.add_subplot(gs[:, 0])
    err_ax, alt_ax = fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])
    for ax in (top, err_ax, alt_ax):
        ax.set_facecolor(SURFACE)
        ax.grid(True, color=GRID, linewidth=0.6)
        ax.tick_params(colors=INK2, labelsize=9)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(AXIS)

    ref_rows = flights[0][1]
    lw = 1.5
    top.plot([r.ref_e for r in ref_rows], [r.ref_n for r in ref_rows], color=INK2, lw=1.0,
             ls=(0, (4, 3)), label="reference")
    alt_ax.plot([r.t for r in ref_rows], [r.ref_u for r in ref_rows], color=INK2, lw=1.0,
                ls=(0, (4, 3)), label="reference")
    for meta, rows in flights:
        v, c = meta["variant"], COLORS.get(meta["variant"], INK)
        t = [r.t for r in rows]
        top.plot([r.e for r in rows], [r.n for r in rows], color=c, lw=lw, label=LABELS.get(v, v))
        err_ax.plot(t, [r.err for r in rows], color=c, lw=lw, label=LABELS.get(v, v))
        alt_ax.plot(t, [r.u for r in rows], color=c, lw=lw, label=LABELS.get(v, v))
        peak = max(rows, key=lambda r: r.err)  # label only the peak
        err_ax.plot(peak.t, peak.err, "o", ms=6, color=c, mec=SURFACE, mew=1.5)
        err_ax.annotate(f"max {peak.err:.2f} m", (peak.t, peak.err), xytext=(6, 4),
                        textcoords="offset points", color=INK, fontsize=9)
    err_ax.axhline(criterion_m, color=MUTED, lw=1.0, ls=(0, (4, 3)))
    # label mid-axis: the flights cross the criterion only near the start and end
    err_ax.annotate(f"criterion {criterion_m:g} m", (0.5, criterion_m), xytext=(0, 3),
                    xycoords=("axes fraction", "data"), textcoords="offset points",
                    ha="center", color=INK2, fontsize=9)
    duration = flights[0][0]["trajectory"]["duration_s"]
    for ax in (err_ax, alt_ax):
        ax.axvline(duration, color=AXIS, lw=0.8)
        ax.set_xlabel("time since first setpoint [s] (vehicle clock)", color=INK2, fontsize=9)
    top.set_aspect("equal", adjustable="datalim")
    top.set_xlabel("east [m]", color=INK2, fontsize=9)
    top.set_ylabel("north [m]", color=INK2, fontsize=9)
    err_ax.set_ylabel("3D error [m]", color=INK2, fontsize=9)
    err_ax.set_ylim(bottom=0)
    alt_ax.set_ylabel("altitude above home [m]", color=INK2, fontsize=9)
    top.set_title("Top view", color=INK, fontsize=11, loc="left")
    err_ax.set_title("3D error at the same time_boot_ms (vertical line: end of trajectory, "
                     "then hold)", color=INK, fontsize=11, loc="left")
    alt_ax.set_title("Altitude", color=INK, fontsize=11, loc="left")
    for ax in (top, err_ax, alt_ax):
        ax.legend(frameon=False, fontsize=9, labelcolor=INK)
    fig.savefig(out_path, facecolor=SURFACE, bbox_inches="tight")
    plt.close(fig)
