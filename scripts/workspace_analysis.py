"""Offline absolute localization replay. Run from a checkout; ROS is not required."""
import argparse
from pathlib import Path
import sys
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lab21/src/aruco_throw_alignment"))
from aruco_throw_alignment import perception_eval as ev
from aruco_throw_alignment.perception_analysis import LAYOUTS, Progress, Study, write_csv


MAPS = ("none", "offset", "rigid", "affine", "quadratic")
BASE = "IPPE/recorded/none"


def replay(run, session, frames, truth, progress):
    """Share detections and the baseline center stop across camera and pose models."""
    study = Study(session, [], None, 2., progress)
    study.ids = sorted(truth)
    if not study.calibration:
        raise ValueError(f"{run}: camera or frame IDs incompatible with calibration-9x7")
    mid = len(study.pans) // 2
    for side, name in enumerate(("outbound", "return")):
        study.split = name
        progress.begin(f"{run.name} {name}")
        study.baseline([f for f in frames if f.stop // mid == side])
        for camera in ("IPPE", *study.calibration):
            if camera != "IPPE":
                study.calibrate(camera)
            study.constrained("horizontal", camera)
            for solver in ("IPPE", "horizontal"):
                views = study.views[camera if solver == "IPPE" else solver]
                model = solver + "/" + ("recorded" if camera == "IPPE" else camera)
                for tag in study.ids:
                    selected = study.selected(views, tag, LAYOUTS["current"])
                    point = np.median([v.point for v in selected], axis=0) if len(selected) == 3 else np.full(3, np.nan)
                    yield model, tag, name, len(selected), point


def features(xy, kind):
    x, y = xy.T
    cols = [np.ones(len(x)), x, y]
    if kind == "quadratic":
        cols.extend([x*x, x*y, y*y])
    return np.column_stack(cols)


def fit_map(kind, measured, truth):
    """Fit one XY map in meters. Collapse repeats before testing geometric rank."""
    if not len(truth):
        return None
    y, indices = np.unique(truth, axis=0, return_inverse=True)
    x = np.array([measured[indices.ravel() == i].mean(axis=0) for i in range(len(y))])
    if kind == "offset":
        return np.vstack([(y-x).mean(axis=0), np.eye(2)])
    if kind == "rigid":
        if len(y) < 2 or np.linalg.norm(x - x.mean(axis=0)) < 1e-6:
            return None
        u, _, vt = np.linalg.svd((x-x.mean(axis=0)).T @ (y-y.mean(axis=0)))
        rotation = u @ np.diag([1., np.linalg.det(u @ vt)]) @ vt
        return np.vstack([y.mean(axis=0) - x.mean(axis=0) @ rotation, rotation])
    a = features(x, kind)
    if len(x) < a.shape[1] or max(np.linalg.cond(a), np.linalg.cond(features(y, kind))) > 1e5:
        return None
    return np.linalg.lstsq(a, y, rcond=None)[0]


def cross_validate(kind, xyz, truth, locations):
    if kind == "none":
        return xyz.copy()
    result = np.full_like(xyz, np.nan)
    for location in np.unique(locations):
        test = locations == location
        train = ~test & np.isfinite(xyz).all(axis=1)
        weights = fit_map(kind, xyz[train, :2], truth[train, :2])
        if weights is not None:
            result[test, :2] = features(xyz[test, :2], kind) @ weights
            result[test, 2] = xyz[test, 2]
    return result


def metrics(method, points, truth):
    valid = np.isfinite(points).all(axis=1)
    delta = (points - truth) * 1000
    xy = np.linalg.norm(delta[:, :2], axis=1)
    row = dict(method=method, valid=int(valid.sum()), expected=len(points))
    if valid.any():
        e = xy[valid]
        repeat = np.linalg.norm(points[::2, :2] - points[1::2, :2], axis=1) * 1000
        row.update(mean_mm=e.mean(), median_mm=np.median(e), p95_mm=np.percentile(e, 95),
                   max_mm=e.max(), xyz_mean_mm=np.linalg.norm(delta[valid], axis=1).mean(),
                   repeat_mm=np.nanmean(repeat) if np.isfinite(repeat).any() else None)
        row.update(zip(("bias_x_mm", "bias_y_mm", "bias_z_mm"), delta[valid].mean(axis=0)))
        for threshold in (5, 10, 15, 26):
            row[f"within_{threshold}mm_pct"] = 100 * np.mean(xy <= threshold)
    return row, xy


def heatmap(path, truth, errors):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    xy, groups = np.unique(truth[:, :2], axis=0, return_inverse=True)
    fig, axes = plt.subplots(1, len(errors), squeeze=False, figsize=(6*len(errors), 5), layout="constrained")
    limit = max(1., max(np.nanmax(e) for e in errors.values() if np.isfinite(e).any()))
    for ax, (method, e) in zip(axes[0], errors.items()):
        means = [np.mean(e[groups.ravel() == i]) for i in range(len(xy))]
        plot = ax.scatter(*xy.T, c=means, cmap="inferno", s=180, vmin=0, vmax=limit, edgecolors="black")
        missing = ~np.isfinite(means)
        if missing.any():
            ax.scatter(*xy[missing].T, marker="x", color="gray", s=100)
        ax.set(title=method, xlabel="base_link X (m)", ylabel="base_link Y (m)", aspect="equal")
        ax.margins(.12)
    fig.colorbar(plot, ax=list(axes[0]), label="Mean XY error (mm)")
    fig.savefig(path, dpi=160)
    plt.close(fig)


def compare(out, samples, predictions):
    locations = np.array([s["location"] for s in samples])
    anchors = np.array([s["tag"] in (5, 2) for s in samples])
    truth = np.array([[s[k] for k in ("x_m", "y_m", "z_m")] for s in samples])
    scores, details, errors = [], [], {}
    for model, rows in predictions.items():
        xyz = np.array([p for _, p in rows])
        for kind in MAPS:
            method = f"{model}/{kind}"
            points = cross_validate(kind, xyz, truth, locations)
            score, errors[method] = metrics(method, points, truth)
            direct = errors[method][anchors]
            if len(direct) and np.isfinite(direct).all():
                score["anchor_mean_mm"] = direct.mean()
            scores.append(score)
            for s, (count, _), p, e in zip(samples, rows, points, errors[method]):
                details.append(dict(**s, method=method, views=count, estimate_x_m=p[0],
                                    estimate_y_m=p[1], estimate_z_m=p[2], xy_mm=e))
    write_csv(out / "scores.csv", scores)
    write_csv(out / "points.csv", details)
    base = next(s for s in scores if s["method"] == BASE)
    n = len(np.unique(locations))
    full = [s for s in scores if s["valid"] == len(samples)]
    full.sort(key=lambda s: s["mean_mm"])
    candidate = None
    if n >= 4 and base in full:
        eligible = [s for s in full if base["mean_mm"]-s["mean_mm"] >= max(1., .05*base["mean_mm"])
                    and all(s[k] <= base[k] for k in ("p95_mm", "max_mm", "repeat_mm", "anchor_mean_mm"))]
        if eligible:
            candidate = eligible[0]
    if candidate:
        decision = f"Test {candidate['method']} at fresh surveyed locations before adoption."
    elif n < 4 or base not in full:
        decision = "Inconclusive: collect at least four placements and restore full baseline coverage."
    else:
        decision = "Keep the baseline. No full-coverage alternative cleared the improvement checks."
    print(decision)
    lines = ["# Absolute localization — base_link", "", f"**{decision}**", "",
             f"{n} placements; {len(samples)} marker/pass observations. All errors in mm.",
             "Maps fit XY only, leaving the entire test placement out. Z is estimated independently.",
             "Only 5 and 2 are surveyed. The other three share their measurement errors. Anchor mean uses only 5 and 2.",
             "Selection requires ≥1 mm and ≥5% mean XY improvement, no worse anchor mean, P95, maximum or pass disagreement.",
             "This is exploratory model selection, not independent confirmation. Marker centers only.", "",
             "Camera: recorded = current; mount = fitted mount with factory intrinsics; intrinsics = fitted intrinsics only; both = joint fit.", "",
             "| Solver/camera/map | Coverage | Mean XY | Anchors | Median | P95 | Worst | Mean XYZ | Pass ΔXY | ≤26 mm (%) |",
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for s in full + [s for s in scores if s not in full]:
        cols = [s["method"], f"{s['valid']}/{len(samples)}"]
        cols += [f"{s[k]:.2f}" if s.get(k) is not None else "—" for k in
                 ("mean_mm", "anchor_mean_mm", "median_mm", "p95_mm", "max_mm", "xyz_mean_mm", "repeat_mm", "within_26mm_pct")]
        lines.append("| " + " | ".join(cols) + " |")
    lines += ["", "Missing views or insufficient training geometry reduce coverage. Threshold percentages count misses as failures.",
              "Three valid views required. Gray crosses indicate incomplete XY sites. Colors average passes and heights at each surveyed XY.",
              "See scores.csv for signed XYZ bias and 5/10/15/26 mm rates; points.csv for individual predictions."]
    if full or base["valid"]:
        shown = {BASE: errors[BASE]}
        if full:
            best = candidate or full[0]
            shown[best["method"]] = errors[best["method"]]
        heatmap(out / "heatmap.png", truth, shown)
        lines += ["", "![Measured workspace errors](heatmap.png)"]
    review = {"review_only": True, "decision": decision}
    if candidate:
        model, kind = candidate["method"].rsplit("/", 1)
        review.update(model=model, correction=kind)
        if kind != "none":
            xyz = np.array([p for _, p in predictions[model]])
            weights = fit_map(kind, xyz[:, :2], truth[:, :2])
            if weights is not None:
                review.update(features=["1", "x", "y", "x²", "xy", "y²"][:len(weights)],
                              xy_weights_meters=weights.tolist())
    (out / "review.yaml").write_text(yaml.safe_dump(review))
    (out / "REPORT.md").write_text("\n".join(lines) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, default=Path("workspace_report"))
    parser.add_argument("--time-budget", type=int, default=1200, help="Replay budget in seconds")
    args = parser.parse_args()
    progress = Progress(args.time_budget)
    runs, sites = {}, {}
    for run in args.runs:
        location, truth = ev.workspace_truth(run / "ground_truth.yaml")
        if set(truth) != {1, 2, 5, 7, 8}:
            raise ValueError(f"{run}: expected the five-tag workspace board")
        session, frames = ev.load_runs([run])[0]
        pans = session["pan_stops"]
        mid = len(pans)//2
        sizes = {t["id"]: t["size_m"] for t in session["markers"]["targets"]}
        if (session["frames"]["base"] != "base_link" or mid < 3 or pans[:mid] != pans[mid:][::-1]
                or session["frames_per_stop"] != 15 or len(frames) != 15*len(pans)
                or sorted(f.stop for f in frames) != list(np.repeat(range(len(pans)), 15))
                or any(not f.path.is_file() for f in frames)
                or any(not 0 < sizes.get(tag, 0) < 1 for tag in truth)):
            raise ValueError(f"{run}: check frame, marker IDs/sizes, two-pass sweep and saved images")
        if run.name in runs:
            raise ValueError(f"Duplicate recording: {run}")
        for point in truth.values():
            if sites.setdefault(tuple(point[:2]), location) != location:
                raise ValueError("Repeated XY sites must share a location name")
        runs[run.name] = (run, session, frames, location, truth)
    samples, predictions = [], {}
    for run, session, frames, location, truth in runs.values():
        estimates = {}
        for model, tag, side, count, point in replay(run, session, frames, truth, progress):
            estimates.setdefault(model, {})[tag, side] = (count, point)
        for tag, (x, y, z) in truth.items():
            for side in ("outbound", "return"):
                samples.append(dict(run=run.name, location=location, tag=tag, side=side, x_m=x, y_m=y, z_m=z))
                for model, values in estimates.items():
                    predictions.setdefault(model, []).append(values[tag, side])
    progress.begin("Held-out maps and report")
    args.out.mkdir(parents=True, exist_ok=True)
    compare(args.out, samples, predictions)
    print(f"Finished in {time.monotonic()-progress.start:.1f}s: {args.out / 'REPORT.md'}")


if __name__ == "__main__":
    try:
        main()
    except TimeoutError as exc:
        sys.exit(f"Replay budget reached during {exc}. Increase --time-budget; no partial ranking generated.")
    except (ValueError, OSError, KeyError) as exc:
        sys.exit(str(exc))
