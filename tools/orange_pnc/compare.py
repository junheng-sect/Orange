"""Recompute matched 1 cm station statistics only for complete, independent test6 laps."""

import argparse
import csv
import json
from pathlib import Path
import numpy as np
from field import project, track
from verify import reference_track


def load(folder, mode, leg, reference, route_id):
    data = json.loads((folder / "result.json").read_text())
    if not (
        data.get("raw_error", 1) <= 0.05
        and data["mode"] == mode
        and data["route"] == leg
        and data["speed"] == 0.15
        and data["site"] == route_id
        and not data.get("interrupted")
    ):
        raise ValueError(str(folder))
    np.testing.assert_allclose(data["reference"], reference, rtol=0, atol=1e-8)
    trace = np.loadtxt(folder / "trace.csv", delimiter=",", skiprows=1)
    a = trace[trace[:, 7] == 0]
    s = 0.0
    for row in a:
        s, d, h, total = project(reference, row[1:4], s)
        np.testing.assert_allclose([s, d, h], row[4:7], rtol=0, atol=1e-7)
    if total - s > 0.05 or not np.all(np.diff(a[:, 0]) > 0):
        raise ValueError("incomplete or non-monotonic trace: " + str(folder))
    return data, a


def analyze(base):
    route_id, points = reference_track(base)
    legs = {"PBCQ": points[:70], "QDAP": points[69:]}
    rows = []
    traces = {}
    for mode in ["vendor", "orange"]:
        for i in range(1, 4):
            for leg, ref in legs.items():
                folder = base / f"{mode}{i}main-{leg}"
                if not (folder / "result.json").is_file():
                    continue
                data = json.loads((folder / "result.json").read_text())
                if data.get("raw_error", 1) > 0.05:
                    continue
                traces[mode, i, leg] = load(folder, mode, leg, ref, route_id)
    stations = {}
    for leg in legs:
        bounds = [a[[0, -1], 4] for (mode, i, l), (_, a) in traces.items() if leg == l]
        if not bounds:
            raise ValueError("no completed legs")
        stations[leg] = np.arange(
            max(0.01, np.ceil(max(b[0] for b in bounds) * 100) / 100), min(b[1] for b in bounds), 0.01
        )
    profiles = {}
    for mode in ["vendor", "orange"]:
        for i in range(1, 4):
            if not all((mode, i, leg) in traces for leg in legs):
                continue
            ds = []
            raw = []
            errs = []
            yaws = []
            duration = 0
            corrections = 0
            complete = True
            for leg in legs:
                data, a = traces[mode, i, leg]
                s, idx = np.unique(a[:, 4], return_index=True)
                xy = np.array([np.interp(stations[leg], s, a[idx, j]) for j in [1, 2]]).T
                ref = legs[leg]
                length = np.r_[0, np.linalg.norm(np.diff(ref[:, :2], axis=0), axis=1).cumsum()]
                target = np.array([np.interp(stations[leg], length, ref[:, j]) for j in [0, 1]]).T
                ds.extend(np.linalg.norm(xy - target, axis=1) * 100)
                raw.extend(a[:, 5] * 100)
                if data["success"] and data["stopped"]:
                    errs.append(100 * data["error_m"])
                    yaws.append(abs(data["yaw_deg"]))
                    duration += data["duration_s"]
                    corrections += data["corrected"]
                else:
                    complete = False
            profiles[mode, i] = ds
            rows.append(
                dict(
                    backend=mode,
                    lap=i,
                    complete=complete,
                    p95_cm=np.percentile(ds, 95),
                    sample_p95_cm=np.percentile(raw, 95),
                    peak_cm=max(raw),
                    stop_max_cm=max(errs) if complete else None,
                    yaw_max_deg=max(yaws) if complete else None,
                    duration_s=duration if complete else None,
                    external_corrections=corrections,
                )
            )
    return rows, profiles, traces, stations


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("base", type=Path)
    args = p.parse_args()
    rows, profiles, traces, stations = analyze(args.base)
    if not rows:
        raise ValueError("no complete laps")
    with (args.base / "laps.csv").open("w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)
    summary = {}
    for mode in ("vendor", "orange"):
        group = [row for row in rows if row["backend"] == mode]
        valid = [r for r in group if r["complete"]]
        if not valid:
            continue
        summary[mode] = dict(
            completed=len(valid),
            median_p95_cm=np.median([r["p95_cm"] for r in group]),
            median_time_s=np.median([r["duration_s"] for r in valid]),
            worst_cross_cm=max(r["peak_cm"] for r in group),
            worst_stop_cm=max(r["stop_max_cm"] for r in valid),
            worst_yaw_deg=max(r["yaw_max_deg"] for r in valid),
            external_corrections=sum(r["external_corrections"] for r in group),
        )
    summary["stations_per_leg"] = {key: len(v) for key, v in stations.items()}
    if len(rows) == 6 and all(name in summary for name in ("orange", "vendor")):
        a, b = summary["vendor"], summary["orange"]
        summary["p95_improvement_pct"] = 100 * (1 - b["median_p95_cm"] / a["median_p95_cm"])
        paired = [
            r["lap"]
            for r in rows
            if r["backend"] == "vendor"
            and r["complete"]
            and any(q["lap"] == r["lap"] and q["backend"] == "orange" and q["complete"] for q in rows)
        ]
        summary["paired_complete_laps"] = paired
        if paired:
            values = {
                name: np.median([r["p95_cm"] for r in rows if r["backend"] == name and r["lap"] in paired])
                for name in ("orange", "vendor")
            }
            summary["paired_p95_improvement_pct"] = 100 * (1 - values["orange"] / values["vendor"])
        summary["time_saved_pct"] = 100 * (1 - b["median_time_s"] / a["median_time_s"])
        summary["passes_numeric_targets"] = bool(
            b["completed"] == 3
            and b["median_p95_cm"] <= 5
            and summary["p95_improvement_pct"] >= 30
            and summary["time_saved_pct"] >= -10
            and b["worst_cross_cm"] <= 10
            and b["worst_stop_cm"] <= 5
            and b["worst_yaw_deg"] <= 5
        )
    print(json.dumps(summary, indent=2))
    (args.base / "summary.json").write_text(json.dumps(summary, indent=2))
    plot(args.base, rows, profiles, traces, stations)


def plot(base, rows, profiles, traces, stations):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from plotly.subplots import make_subplots
    import plotly.graph_objects as go
    from plotly.offline import get_plotlyjs

    plt.rcParams.update(
        {
            "font.sans-serif": ["Noto Sans CJK JP", "DejaVu Sans"],
            "axes.unicode_minus": False,
            "font.size": 11,
            "axes.spines.right": False,
            "axes.spines.top": False,
            "axes.edgecolor": "#c4d1da",
        }
    )
    fig = plt.figure(figsize=(13, 6.3), layout="constrained")
    grid = fig.add_gridspec(2, 2, width_ratios=(1.05, 1))
    left = fig.add_subplot(grid[:, 0])
    middle = fig.add_subplot(grid[0, 1])
    bottom = fig.add_subplot(grid[1, 1])
    web = make_subplots(rows=1, cols=2, subplot_titles=["定位轨迹 · m", "横向误差 · cm"])
    _, xy = reference_track(base)
    web.add_trace(
        go.Scatter(x=xy[:, 0], y=xy[:, 1], line={"color": "#273d50", "dash": "dash"}, name="预设"), 1, 1
    )
    colors = {"vendor": "#cd6128", "orange": "#007f83"}
    names = {"vendor": "clean_pnc", "orange": "orange_pnc"}
    arc = np.r_[
        stations["PBCQ"], stations["QDAP"] + np.linalg.norm(np.diff(xy[:70, :2], axis=0), axis=1).sum()
    ]
    for (mode, i), errors in profiles.items():
        points = np.vstack([traces[mode, i, k][1] for k in stations])
        color = colors[mode]
        label = names[mode] if i == 1 else None
        left.plot(points[:, 1], points[:, 2], color=color, alpha=0.76, lw=1.5, label=label)
        middle.plot(arc, errors, color=color, lw=1.1, alpha=0.8)
        for col, x, y in [(1, points[:, 1], points[:, 2]), (2, arc, errors)]:
            web.add_trace(
                go.Scatter(
                    x=x,
                    y=y,
                    name=f"{names[mode]} / {i}",
                    legendgroup=f"{mode}{i}",
                    line={"color": color},
                    showlegend=col == 1,
                ),
                1,
                col,
            )
    left.plot(xy[:, 0], xy[:, 1], lw=1.2, color="#273d50", ls="--", label="预设路径")
    for j, label in zip(track.BREAKS[:-1], track.LABELS[:-1]):
        x, y = xy[j, :2]
        left.scatter(x, y, s=23, color="#273d50", zorder=4)
        left.annotate(label, (x, y), xytext=(5, 8), textcoords="offset points", weight="bold")
    left.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=3, frameon=False)
    left.set(aspect="equal", xlabel="地图 X (m)", ylabel="地图 Y (m)", title="P → Q → P  |  车载定位轨迹")
    middle.set(xlabel="沿路径的进度 (m)", ylabel="路径偏差 (cm)", ylim=(0, 11))
    middle.axhline(10, ls="--", lw=1, color="#aa3837")
    bottom.set(xticks=[1, 2, 3], xlabel="圈次", ylabel="整圈用时 (s)", ylim=(0, 65))
    for mode, offset in [("vendor", -0.17), ("orange", 0.17)]:
        for r in rows:
            if r["backend"] == mode:
                x = r["lap"] + offset
                y = r["duration_s"]
                if y is None:
                    bottom.text(x, 5, "中止", ha="center", color=colors[mode])
                    continue
                bottom.bar(x, y, width=0.30, color=colors[mode])
                bottom.text(x, y + 1.2, f"{y:.1f}", ha="center")
    for ax in (left, middle, bottom):
        ax.grid(alpha=0.2)
        ax.set_axisbelow(True)
    title = "M65   /   test6  空车实测对比"
    fig.suptitle(title, fontsize=18, weight="bold", color="#233849")
    fig.savefig(base / "comparison.png", dpi=160)
    web.update_yaxes(scaleanchor="x", scaleratio=1, row=1, col=1)
    web.update_layout(template="plotly_white", title=title)
    web.update_xaxes(title_text="地图 X (m)", row=1, col=1)
    web.update_xaxes(title_text="沿路径的进度 (m)", row=1, col=2)
    web.add_hline(y=10, line_dash="dash", line_color="#aa3837", row=1, col=2)
    web.write_html(str(base / "comparison.html"), include_plotlyjs="plotly.min.js")
    (base / "plotly.min.js").write_text(get_plotlyjs())


if __name__ == "__main__":
    main()
