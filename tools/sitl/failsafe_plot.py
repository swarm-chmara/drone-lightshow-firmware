"""failsafe_plot.py - figure of the stage 2 runs (used by failsafe_analyze.py).

One PNG of small multiples, one top view per item of the task (a-f). Every
run draws the true path of the copter from the failure to the touchdown over
the stage 1 circle; markers show the failure, the autopilot's reaction and the
touchdown. Colour follows the variant, as in plot.py; the third slot of the
same reference palette marks the extra GUID_TIMEOUT run. One legend for all.
"""

from plot import AXIS, COLORS, GRID, INK, INK2, MUTED, SURFACE

SERIES = {"pos": (COLORS["pos"], "pos (3576)"), "posvel": (COLORS["posvel"], "pos+vel (3520)"),
          "gt1": ("#1baf7a", "pos+vel, GUID_TIMEOUT 1 s")}  # categorical slot 3
PANELS = {"a": "a) board killed", "b": "b) setpoints stop, heartbeat continues",
          "c": "c) battery low", "d": "d) GPS lost", "e": "e) targets leave the geofence",
          "f": "f) motors stopped in flight"}
MARKS = (("inject_ms", "o", "failure"), ("react_ms", "s", "reaction of the autopilot"),
         ("touch_ms", "v", "touchdown"))
# the shorter paths on top of the longer ones; every marker above every path
ZORDER = {"posvel": 2.0, "gt1": 2.1, "pos": 2.2}
MARKER_ZORDER = 4


def series_of(run):
    return "gt1" if run["scenario"].endswith("-gt1") else run["variant"]


def nearest(track, ms):
    return min(track, key=lambda r: abs(r[0] - ms))


def plot_runs(out_path, runs, circle):
    """runs: dicts with task, scenario, variant, track [(ms, e, n, ...)], ekf,
    inject_ms, react_ms, touch_ms, fence_m; circle: [(e, n)] of the stage 1 path."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    # one scale for all panels, so that a metre looks the same everywhere
    fig, axes = plt.subplots(2, 3, figsize=(15, 10), dpi=110, facecolor=SURFACE,
                             layout="constrained", sharex=True, sharey=True)
    used = set()
    for ax, (task, title) in zip(axes.flat, PANELS.items(), strict=True):
        ax.set_facecolor(SURFACE)
        ax.grid(True, color=GRID, linewidth=0.6)
        ax.tick_params(colors=INK2, labelsize=9)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(AXIS)
        ax.plot(*zip(*circle, strict=True), color=AXIS, lw=1.0)
        for run in (r for r in runs if r["task"] == task):
            color = SERIES[series_of(run)][0]
            used.add(series_of(run))
            if run["fence_m"] and task == "e":  # add_artist: the fence does not set the scale
                ax.add_artist(plt.Circle((0, 0), run["fence_m"], fill=False, color=MUTED,
                                         lw=1.0, ls=(0, (4, 3))))
            end = run["touch_ms"] or run["track"][-1][0]
            way = [r for r in run["track"] if run["inject_ms"] <= r[0] <= end]
            z = ZORDER[series_of(run)]
            ax.plot([r[1] for r in way], [r[2] for r in way], color=color, lw=1.5, zorder=z)
            if task == "d":
                est = [r for r in run["ekf"] if run["inject_ms"] <= r[0] <= end]
                ax.plot([r[1] for r in est], [r[2] for r in est], color=color, lw=1.5,
                        ls=(0, (4, 3)), zorder=z)
            for key, marker, _ in MARKS:
                if run[key] is not None:
                    at = nearest(run["track"], run[key])
                    ax.plot(at[1], at[2], marker, ms=8, color=color, mec=SURFACE, mew=1.5,
                            zorder=MARKER_ZORDER)
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(title, color=INK, fontsize=11, loc="left")
        ax.set_xlabel("east of home [m]", color=INK2, fontsize=9)
        ax.set_ylabel("north of home [m]", color=INK2, fontsize=9)
        ax.label_outer()
    handles = [Line2D([], [], color=SERIES[s][0], lw=1.5, label=SERIES[s][1])
               for s in SERIES if s in used]
    handles += [Line2D([], [], color=AXIS, lw=1.0, label="stage 1 circle"),
                Line2D([], [], color=MUTED, lw=1.0, ls=(0, (4, 3)), label="geofence (SITL)"),
                Line2D([], [], color=INK2, lw=1.5, ls=(0, (4, 3)), label="EKF estimate (d)")]
    handles += [Line2D([], [], ls="", marker=m, ms=8, color=INK2, label=label)
                for _, m, label in MARKS]
    fig.legend(handles=handles, loc="outside lower center", ncol=5, frameon=False,
               fontsize=9, labelcolor=INK)
    fig.suptitle("True path from the failure to the touchdown (SITL, ArduCopter 4.7.3)",
                 color=INK, fontsize=12, x=0.01, ha="left")
    fig.savefig(out_path, facecolor=SURFACE)
    plt.close(fig)
