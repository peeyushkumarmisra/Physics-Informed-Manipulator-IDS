"""
plots.py
What:  Figures for the report: statistic / limit over time for each detector (log scale; the dashed
       line is the limit, red ticks show alarms, the grey band the attack), and the v2 friction
       estimate against the simulator's friction truth.
Core:  Panel, wear_truth, binned_max, intervals
Shell: _decorate, statistics_figure, friction_figure
"""

import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from ids_evaluation import layout
from testbed_params import load

PARAMS = load("ids_evaluation", "plots")
ROBOT = load("common", "robot")

WARMUP = PARAMS.warmup_s
WEAR = {
    "delay": PARAMS.friction_delay_s,
    "initial": np.array(PARAMS.friction_initial),
    "rate": np.array(PARAMS.friction_rate),
    "max": np.array(PARAMS.friction_max),
}

SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK2 = "#52514e"
GRID = "#e4e3df"
BAND = "#ecebe7"
S1, S2, S3 = "#2a78d6", "#eb6834", "#1baf7a"
CRITICAL = "#d03b3b"

plt.rcParams.update(
    {
        "figure.facecolor": SURFACE,
        "axes.facecolor": SURFACE,
        "savefig.facecolor": SURFACE,
        "axes.edgecolor": GRID,
        "axes.labelcolor": INK2,
        "xtick.color": INK2,
        "ytick.color": INK2,
        "axes.grid": True,
        "grid.color": GRID,
        "grid.linewidth": PARAMS.grid_linewidth,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "font.size": PARAMS.font_size,
        "axes.titlesize": PARAMS.title_size,
        "axes.titleweight": "bold",
        "axes.titlecolor": INK,
        "legend.frameon": False,
        "lines.linewidth": PARAMS.line_width,
    }
)


class Panel:
    """One detector's series for a statistics figure."""

    def __init__(self, label, t, status, limit, slow_limit=None):
        """
        Purpose:    Stores the series with its limits.
        Input:      label str; t (n,) float s; status (n, k) status layout; limit float; slow_limit
                    float or None.
        Output:     None.
        Complexity: O(n).
        Hazards:    A NaN slow limit is treated as none.
        """
        self.label = label
        self.t = np.asarray(t, dtype=float)
        self.status = layout.pad_status(status)
        self.limit = float(limit)
        self.slow_limit = (
            None if slow_limit is None or math.isnan(slow_limit) else float(slow_limit)
        )


def wear_truth(t_abs):
    """
    Purpose:    The configured wear schedule (iiwa_sim friction.yaml), used as truth only when a
                run has no /sim/friction_truth.
    Input:      t_abs (n,) float s.
    Output:     (n, dof) float friction.
    Complexity: O(n * dof).
    Hazards:    None.
    """
    age = np.maximum(0.0, np.asarray(t_abs)[:, None] - WEAR["delay"])
    grown = WEAR["initial"] + WEAR["rate"] * age
    return np.clip(grown, 0.0, np.maximum(WEAR["max"], WEAR["initial"]))


def binned_max(x, y, width):
    """
    Purpose:    Keeps the maximum per bin, so short peaks stay visible in long runs.
    Input:      x (n,) float; y (n, ...) float; width float or None (no binning).
    Output:     (x, y) binned.
    Complexity: O(n).
    Hazards:    x must be sorted.
    """
    if width is None or len(x) < 2:
        return x, y
    k = np.floor((x - x[0]) / width).astype(int)
    starts = np.r_[0, np.nonzero(np.diff(k))[0] + 1]
    return x[starts] + width / 2, np.maximum.reduceat(y, starts, axis=0)


def intervals(t, flag):
    """
    Purpose:    Finds the intervals where a flag is set.
    Input:      t (n,) float s; flag (n,) bool-like.
    Output:     list of (start, end).
    Complexity: O(n).
    Hazards:    The last interval's length is the median step, or the window period for a single
                sample.
    """
    f = np.asarray(flag, dtype=bool)
    if not f.any():
        return []
    edges = np.diff(np.r_[0, f.astype(int), 0])
    starts, ends = np.nonzero(edges == 1)[0], np.nonzero(edges == -1)[0] - 1
    step = float(np.median(np.diff(t))) if len(t) > 1 else PARAMS.window_period_s
    return [(t[a], t[b] + step) for a, b in zip(starts, ends)]


def _decorate(ax, events, x, alarm, on, xlim):
    """
    Purpose:    Draws the attack bands and labels, alarm ticks and axis limits on one panel.
    Input:      ax matplotlib Axes; events list of Event; x (n,) float s; alarm (n,) bool; on (n,)
                bool of the shown joint; xlim (lo, hi) or None.
    Output:     None.
    Complexity: O(n + events).
    Hazards:    None.
    """
    for ev in events:
        end = ev.end if math.isfinite(ev.end) else x[-1]
        ax.axvspan(ev.start, end, color=BAND, zorder=0, lw=0)
        if xlim is None or xlim[0] <= ev.start <= xlim[1]:
            ax.text(
                ev.start,
                1.0,
                f" attack {ev.event_id}: {ev.kind} " f"{layout.joint_label(ev.joints)}",
                transform=ax.get_xaxis_transform(),
                va="top",
                ha="left",
                color=INK2,
                fontsize=PARAMS.small_font_size,
            )
    spans = intervals(x, alarm)
    for a, b in spans:
        ax.axvspan(
            a,
            max(b, a + PARAMS.alarm_strip_min_s),
            ymin=0.0,
            ymax=PARAMS.alarm_strip_height,
            color=CRITICAL,
            lw=0,
            zorder=PARAMS.alarm_strip_zorder,
        )
    note = (
        f"alarm ({len(spans)} onset{'s' if len(spans) != 1 else ''}, red ticks at the base)"
        if spans
        else "no alarm"
    )
    ax.text(
        1.0,
        1.0,
        note,
        transform=ax.transAxes,
        va="bottom",
        ha="right",
        color=CRITICAL if spans else INK2,
        fontsize=PARAMS.small_font_size,
    )
    ax.axhline(
        1.0,
        color=INK,
        lw=PARAMS.limit_line_width,
        ls=PARAMS.limit_dash,
        zorder=PARAMS.limit_zorder,
    )
    ax.text(
        PARAMS.statistic_label_y,
        1.0,
        "limit",
        transform=ax.get_yaxis_transform(),
        ha="left",
        va="bottom",
        color=INK,
        fontsize=PARAMS.small_font_size,
        zorder=PARAMS.limit_zorder,
    )
    if xlim is None or xlim[0] <= on <= xlim[1]:
        ax.axvline(
            on,
            color=INK2,
            lw=PARAMS.onset_line_width,
            ls=PARAMS.onset_dash,
            zorder=PARAMS.onset_zorder,
        )
        ax.text(
            on,
            PARAMS.limit_label_x,
            " detection on",
            transform=ax.get_xaxis_transform(),
            color=INK2,
            fontsize=PARAMS.tiny_font_size,
            ha="left",
            va="bottom",
        )


def statistics_figure(
    panels, events, start, title, path, joint=None, xlim=None, binw=PARAMS.bin_width_s
):
    """
    Purpose:    Draws statistic / limit over time for each panel and saves the figure.
    Input:      panels list of Panel; events list of Event; start float s; title str; path str;
                joint int or None (the max over joints); xlim (lo, hi) or None; binw float s or
                None.
    Output:     None.
    Complexity: O(panels * n).
    Hazards:    Overwrites path.
    """
    fig, axes = plt.subplots(
        len(panels),
        1,
        figsize=(PARAMS.panel_width, PARAMS.panel_height * len(panels)),
        sharex=True,
        constrained_layout=True,
        squeeze=False,
    )
    for ax, p in zip(axes[:, 0], panels):
        armed = p.status[:, layout.MODE] == layout.ARMED
        x = p.t[armed] - start
        s = p.status[armed]
        if not len(x):
            ax.set_title(f"{p.label}: never armed", loc="left")
            continue
        fast = s[:, layout.FAST] / p.limit
        slow = s[:, layout.SLOW] / p.slow_limit if p.slow_limit else None
        sel = np.ones(len(x), dtype=bool) if xlim is None else (x >= xlim[0]) & (x <= xlim[1])
        x, fast, alarm = x[sel], fast[sel], s[sel, layout.ALARM] > 0.5
        slow = slow[sel] if slow is not None else None
        series = []
        if joint is None:
            series.append((fast.max(1), S1, "fast channel, max over a1-a7"))
            if slow is not None:
                series.append((slow.max(1), S2, "slow channel, max over a1-a7"))
        else:
            both = np.maximum(fast, slow) if slow is not None else fast
            series.append(
                (np.delete(both, joint, axis=1).max(1), S3, "other joints, max of their channels")
            )
            series.append((fast[:, joint], S1, f"a{joint + 1} fast channel"))
            if slow is not None:
                series.append((slow[:, joint], S2, f"a{joint + 1} slow channel"))
        lows = []
        for y, color, label in series:
            xb, yb = binned_max(x, y, binw)
            ax.plot(xb, yb, color=color, label=label, lw=1.0 if color == S3 else PARAMS.line_width)
            lows.append(np.nanmin(np.maximum(yb, PARAMS.y_value_floor)) if len(yb) else 1.0)
        _decorate(ax, events, x, alarm, p.t[armed][0] - start + WARMUP, xlim)
        ax.set_yscale("log")
        ax.set_ylabel("statistic / limit")
        ax.set_ylim(bottom=max(PARAMS.y_floor, min(lows) * PARAMS.y_floor_margin))
        ax.set_title(p.label, loc="left")
    axes[0, 0].legend(
        loc="upper left",
        bbox_to_anchor=PARAMS.legend_anchor,
        ncol=PARAMS.legend_columns,
        fontsize=PARAMS.small_font_size,
    )
    axes[-1, 0].set_xlabel("time after the first PLC reference (s)")
    if xlim is not None:
        axes[-1, 0].set_xlim(*xlim)
    fig.suptitle(
        title,
        x=PARAMS.title_x,
        ha="left",
        fontsize=PARAMS.suptitle_size,
        fontweight="bold",
        color=INK,
    )
    fig.savefig(path, dpi=PARAMS.dpi)
    plt.close(fig)


def friction_figure(t, status, start, truth_t, truth, title, path):
    """
    Purpose:    Draws the v2 friction estimate against the friction truth per joint and saves the
                figure.
    Input:      t (n,) float s; status (n, k); start float s; truth_t (m,) float s or None; truth
                (m, dof) or None (the wear schedule is used); title str; path str.
    Output:     list of estimate / truth - 1 per joint over the last seconds, or empty when nothing
                was estimated.
    Complexity: O(n * dof).
    Hazards:    Overwrites path.
    """
    s = layout.pad_status(status)
    armed = (s[:, layout.MODE] == layout.ARMED) & np.any(s[:, layout.FRICTION] != 0.0, axis=1)
    t_abs = np.asarray(t, dtype=float)[armed]
    est = s[armed][:, layout.FRICTION]
    if truth_t is not None and len(truth_t):
        idx = np.clip(np.searchsorted(truth_t, t_abs), 0, len(truth_t) - 1)
        b = np.asarray(truth)[idx]
        truth_label = "truth (/sim/friction_truth)"
    else:
        b = wear_truth(t_abs)
        truth_label = "truth (configured wear schedule)"
    x = t_abs - start
    fig, axes = plt.subplots(
        PARAMS.friction_grid_rows,
        PARAMS.friction_grid_cols,
        figsize=PARAMS.friction_figsize,
        sharex=True,
        constrained_layout=True,
    )
    for j, ax in enumerate(axes.flat[: ROBOT.dof]):
        ax.plot(x, est[:, j], color=S1, label="v2 EKF estimate", zorder=PARAMS.estimate_zorder)
        ax.plot(
            x,
            b[:, j],
            color=INK,
            lw=PARAMS.truth_line_width,
            ls=PARAMS.limit_dash,
            label=truth_label,
            zorder=PARAMS.truth_zorder,
        )
        ax.set_title(f"a{j + 1}", loc="left")
        if j % PARAMS.friction_grid_cols == 0:
            ax.set_ylabel("viscous friction (N*m*s/rad)")
    legend_ax = axes.flat[PARAMS.legend_panel]
    legend_ax.axis("off")
    handles, labels = axes.flat[0].get_legend_handles_labels()
    legend_ax.legend(handles, labels, loc="center left", fontsize=PARAMS.font_size)
    for ax in axes[1]:
        ax.set_xlabel("time after the first PLC reference (s)")
    fig.suptitle(
        title,
        x=PARAMS.title_x,
        ha="left",
        fontsize=PARAMS.suptitle_size,
        fontweight="bold",
        color=INK,
    )
    fig.savefig(path, dpi=PARAMS.dpi)
    plt.close(fig)
    last = x >= x[-1] - PARAMS.friction_tail_s if len(x) else np.zeros(0, dtype=bool)
    return [
        float(est[last, j].mean() / b[last, j].mean() - 1.0) if last.any() else math.nan
        for j in range(layout.DOF)
    ]
