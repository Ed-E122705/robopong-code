"""Budgeted offline comparison. Select on outbound stops; replay frozen methods on return."""
from collections import defaultdict
from itertools import combinations
from pathlib import Path
import csv
import json
import math
import time

import cv2
import numpy as np
import yaml

from . import perception_eval as ev
from . import perception_models as models
from .triangulation import triangulate_center


LAYOUTS = {
    "current": (0, -.12, .12), "single": (0,), "wide3": (0, -.24, .24),
    "dense5": (0, -.06, .06, -.12, .12), "wide5": (0, -.12, .12, -.24, .24),
}
APRIL = {
    "aprilTagQuadSigma": (.5, .8), "aprilTagQuadDecimate": (1.5, 2.),
    "aprilTagMinClusterPixels": (3, 10), "aprilTagMaxNmaxima": (6, 15),
    "aprilTagCriticalRad": (math.radians(5), math.radians(15)),
    "aprilTagMaxLineFitMse": (5., 20.), "aprilTagMinWhiteBlackDiff": (3, 10),
    "aprilTagDeglitch": (1,),
}
ARUCO = {"adaptiveThreshWinSizeMax": (13, 43), "adaptiveThreshConstant": (4., 10.),
         "minMarkerPerimeterRate": (.015, .05), "polygonalApproxAccuracyRate": (.02, .05),
         "errorCorrectionRate": (.4, .8), "cornerRefinementWinSize": (3, 7)}


def clock(seconds):
    return f"{int(seconds)//60:02d}:{int(seconds)%60:02d}"


class Progress:
    def __init__(self, seconds):
        self.start = self.last = self.stage_start = time.monotonic()
        self.end = self.start + seconds
        self.deadline = self.end
        self.stage = ""
        self.timings = []

    def begin(self, name):
        now = time.monotonic()
        if self.stage:
            duration = now - self.stage_start
            self.timings.append(dict(stage=self.stage, seconds=round(duration, 2)))
            print(f"  {self.stage}: {duration:.1f}s", flush=True)
        self.stage, self.stage_start = name, now
        self.tick(force=True)

    def tick(self, i=0, n=0, force=False, detail=""):
        now = time.monotonic()
        if force or now - self.last >= 4:
            count = f" {i}/{n}" if n else ""
            print(f"[{clock(now-self.start)} elapsed | {clock(max(0, self.end-now))} left] "
                  f"{self.stage} {detail}{count}", flush=True)
            self.last = now
        if now >= self.deadline:
            raise TimeoutError(self.stage)


def write_csv(path, rows):
    if rows:
        with path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
            writer.writeheader()
            writer.writerows(rows)


def calibrated(session):
    path = Path(__file__).resolve().parents[1] / "config/calibration-9x7/report.yaml"
    if not path.exists():
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory("aruco_throw_alignment")) / "config/calibration-9x7/report.yaml"
    report = yaml.safe_load(path.read_text())
    info = session["camera_info"]
    factory = report["factory"]["intrinsics"]
    mount = session.get("camera_mount", {})
    if (factory["image_size"] != [info["width"], info["height"]]
            or not np.allclose(info["K"], factory["k"], rtol=.001)
            or mount.get("parent_frame") != report["baseline_mount"]["parent_frame"]
            or mount.get("child_frame") != report["baseline_mount"]["child_frame"]):
        return {}
    result = {}
    for name, model, fitted in (("mount", "factory", True), ("intrinsics", "fitted", False),
                                ("both", "fitted", True)):
        params = report[model]["intrinsics"]
        new = report[model]["camera_mount"] if fitted else mount
        # T_base_new = T_base_old * inverse(T_wrist_old) * T_wrist_new
        inv = ev.quaternion_matrix(mount["quaternion_xyzw"]).T
        dr = inv @ ev.quaternion_matrix(new["quaternion_xyzw"])
        dt = inv @ (np.array(new["translation"]) - mount["translation"])
        result[name] = np.array(params["k"]).reshape(3, 3), np.array(params["d"]), dr, dt
    return result


def variants():
    clahe = cv2.createCLAHE(clipLimit=2.)
    gamma = np.uint8(255 * (np.arange(256) / 255)**.8)
    return {"raw": None, "clahe": clahe.apply, "blur": lambda im: cv2.GaussianBlur(im, (3, 3), .7),
            "sharpen": lambda im: cv2.addWeighted(im, 1.5, cv2.GaussianBlur(im, (3, 3), 1), -.5, 0),
            "gamma": lambda im: cv2.LUT(im, gamma)}


class Study:
    def __init__(self, session, pairs, floor, limit, progress):
        self.session, self.pairs, self.floor = session, pairs, floor
        self.limit, self.progress = limit, progress
        self.ids = sorted({i for a, b, _ in pairs for i in (a, b)})
        self.sizes = {int(t["id"]): float(t["size_m"]) for t in session["markers"]["targets"]}
        info = session["camera_info"]
        self.k, self.d = np.array(info["K"], float).reshape(3, 3), np.array(info["D"], float)
        self.pans = np.array(session["pan_stops"])
        self.samples = min(15, session["frames_per_stop"])
        self.tables = defaultdict(list)
        self.notes = []
        self.pre = variants()
        self.settings = {}
        self.calibration = calibrated(session)
        self.split = "outbound"
        self.centers = {}
        self.positions = {}
        self.views = {}

    def detect(self, frames, refinement="apriltag", pre="raw", params=None, images=None):
        def progress(i, n):
            self.progress.tick(i, n, detail=f"{refinement}/{pre} frames")

        rows = ev.detect_all(frames, self.session, refinement, self.limit, overrides=params,
                             images=images, preprocess=self.pre[pre], load_depth=False,
                             progress=progress)
        return {(r["frame"], r["tag"]): r for r in rows if r["tag"] in self.ids}

    def score(self, table, name, points, **extra):
        estimates = [(tag, p, 0.) for (_, tag), p in points.items() if p is not None and np.isfinite(p).all()]
        metrics, tags = ev.summarize(estimates, self.pairs)
        errors = []
        label = dict(split=self.split, experiment=table, method=name)
        for a, b, tape, dist in metrics.get("pairs", []):
            errors.append(abs(dist - tape) * 100)
            self.tables["per_pair"].append(dict(**label, a=a, b=b, tape_m=tape, estimate_m=dist,
                                                error_cm=errors[-1]))
        result = dict(**label, mae_cm=metrics.get("pair_mae_cm"), max_cm=max(errors, default=None),
                      rmse_cm=float(np.linalg.norm(errors)/np.sqrt(len(errors))) if errors else None,
                      pairs=len(errors), detections=len(estimates), tags=len(tags),
                      spread_cm=metrics.get("spread_cm") if len(estimates) > len(tags) else None,
                      ratio=metrics.get("pair_ratio"), **extra)
        if self.floor is not None and tags:
            result["z_mae_cm"] = 100 * np.mean([abs(t["z"] - self.floor) for t in tags])
        self.tables[table].append(result)
        for tag in tags:
            self.tables["per_tag"].append(dict(**label, **{k: tag[k] for k in ("tag", "n", "x", "y", "z")}))
        return result

    def valid(self, score):
        return score["pairs"] == len(self.pairs) and np.isfinite(score["mae_cm"])

    def baseline(self, frames):
        rows = self.detect(frames)
        self.rows = rows
        self.positions = {"IPPE": {key: ev.estimate(r, "pnp") for key, r in rows.items()}}
        self.views = {}
        self.frames = defaultdict(list)
        for f in frames:
            self.frames[f.stop].append(f)
        for tag in self.ids:
            distances = defaultdict(list)
            for (f, t), row in rows.items():
                if t == tag:
                    distances[f.stop].append(abs(row["corners"][:, 0].mean() - self.k[0, 2]))
            if distances:
                self.centers[self.split, tag] = min(distances, key=lambda s: np.median(distances[s]))
            self.tables["recording_quality"].append(dict(split=self.split, tag=tag, stops=len(distances),
                frames=sum(map(len, distances.values())), center_stop=self.centers.get((self.split, tag))))
        self.score("estimators", "apriltag/IPPE", self.positions["IPPE"])
        self.build_views("IPPE", rows, self.positions["IPPE"], self.samples)
        for layout, offsets in LAYOUTS.items():
            counts = [len(self.selected(self.views["IPPE"], t, offsets)) for t in self.ids]
            print(f"  {self.split} {layout}: {counts.count(len(offsets))}/{len(self.ids)} tags "
                  f"with all {len(offsets)} requested views", flush=True)

    def build_views(self, name, rows, positions, count, mode="mean", transform=None):
        """Fixed-frame replay of the live 3.5 cm inlier and 2.5 cm stddev gates."""
        views = {}
        config = self.session.get("estimation", {})
        minimum = min(count, max(2, min(config.get("minimum_inliers", 15), count//2 + 1)))
        for stop, frames in self.frames.items():
            for tag in self.ids:
                keys = [(f, tag) for f in frames[:count] if positions.get((f, tag)) is not None]
                if len(keys) < minimum:
                    continue
                pts = np.array([positions[key] for key in keys])
                keep = np.linalg.norm(pts - np.median(pts, axis=0), axis=1) <= config.get("outlier_radius_m", .035)
                pts = pts[keep]
                if len(pts) < minimum:
                    continue
                var = pts.var(axis=0, ddof=1) if len(pts) > 1 else np.zeros(3)
                if np.sqrt(var.max()) > config.get("max_position_stddev_m", .025):
                    continue
                accepted = [rows[key] for key, ok in zip(keys, keep) if ok]
                f = accepted[len(accepted)//2]["frame"]
                R, t = f.rotation, f.translation
                if transform:
                    dr, dt = transform
                    R, t = R @ dr, t + R @ dt
                pixels = np.mean([r["corners"] for r in accepted], axis=0)
                error = np.mean([min(c[0] for c in r["candidates"]) for r in accepted])
                point = np.median(pts, axis=0) if mode == "median" else pts.mean(axis=0)
                if mode == "corners":
                    solutions = ev.pnp_candidates(pixels, self.sizes[tag], self.k, self.d)
                    if not solutions or min(c[0] for c in solutions) > self.limit:
                        continue
                    point = t + R @ min(solutions, key=lambda c: c[0])[1]
                views[stop, tag] = models.View(R, t, pixels, point, error, var.sum())
        self.views[name] = views
        return views

    def selected(self, views, tag, offsets):
        center = self.centers.get((self.split, tag))
        if center is None:
            return []
        result = []
        for offset in offsets:
            target = self.pans[center] + offset
            stop = min(self.frames, key=lambda s: abs(self.pans[s] - target))
            # Never count a clipped edge stop twice or relabel a coarse sweep as a dense one.
            if abs(self.pans[stop] - target) <= .025 and (stop, tag) in views:
                result.append(views[stop, tag])
        return result

    def pipeline(self, model, layout, fusion, table="pipelines"):
        offsets = LAYOUTS[layout]
        k, d = self.calibration[model][:2] if model in self.calibration else (self.k, self.d)
        points, counts, disagreements = {}, [], []
        for tag in self.ids:
            views = self.selected(self.views[model], tag, offsets)
            counts.append(len(views))
            if not views:
                continue
            try:
                if fusion.startswith("joint_"):
                    point = models.joint_pose(views, k, d, self.sizes[tag], fusion[6:], self.floor, self.limit)
                elif fusion.startswith("tri_"):
                    point = models.triangulate(views, k, d, self.limit, fusion == "tri_refined") if len(views) >= 2 else None
                else:
                    point = models.fuse(views, fusion)
            except (cv2.error, ValueError, np.linalg.LinAlgError):
                point = None
            if point is not None:
                points[0, tag] = point
                disagreements.append(100 * max(np.linalg.norm(v.point[:2] - point[:2]) for v in views))
        name = f"{model}/{layout}/{fusion}"
        score = self.score(table, name, points, valid_views=sum(counts), requested=len(offsets)*len(self.ids),
                           complete=counts.count(len(offsets)), warnings=sum(d > 2 for d in disagreements),
                           max_disagreement_cm=max(disagreements, default=None), per_tag_views=str(counts))
        return score, points

    def depth(self, rows):
        points = {}
        last = None
        for key, r in rows.items():
            f, _ = key
            if f is not last:
                self.progress.tick()
                image, last = f.depth(), f
            if image is not None:
                pos = ev.estimate(dict(r, depth=image), "depth")
                if pos is not None:
                    points[key] = pos
        return points

    def add_model(self, name, rows, points, transform=None):
        self.positions[name] = points
        self.build_views(name, rows, points, self.samples, transform=transform)
        return self.score("estimators", name, points, lost=len(self.rows.keys() - points.keys()))

    def components(self, frames):
        depth = self.depth(self.rows)
        self.planes = {}
        if self.floor is not None:
            self.planes["measured"] = np.array([0., 0., self.floor])
        if len(depth) >= 5:
            z = float(np.median([p[2] for p in depth.values()]))
            self.planes["depth"] = np.array([0., 0., z])
            self.planes.update(models.fit_planes(list(depth.values())))
            self.tables["floor"].append(dict(depth_m=z, measured_m=self.floor, samples=len(depth),
                signed_error_cm=None if self.floor is None else 100*(z-self.floor),
                std_cm=100*np.std([p[2] for p in depth.values()])))
        else:
            self.notes.append("Fewer than five depth observations; depth plane unavailable.")
        for name, (a, b, c) in self.planes.items():
            self.tables["planes"].append(dict(source=name, a=a, b=b, c=c))
        for ref in ("apriltag", "none", "subpix", "contour"):
            self.progress.tick(force=True, detail=ref)
            rows = self.rows if ref == "apriltag" else self.detect(frames, ref)
            if ref != "apriltag":
                self.add_model(ref, rows, {key: ev.estimate(r, "pnp") for key, r in rows.items()})
            self.score("estimators", f"{ref}/depth", depth if ref == "apriltag" else self.depth(rows))
            self.score("estimators", f"{ref}/upward", {k: ev.estimate(r, "pnp_up") for k, r in rows.items()})
            for name, plane in self.planes.items():
                for four in (False, True):
                    label = f"{ref}/{name}/{'four' if four else 'center'}"
                    points = {k: models.intersect(r, plane, four, self.k) for k, r in rows.items()}
                    if ref == "apriltag" and name == "measured":
                        self.add_model(label, rows, {k: v for k, v in points.items() if v is not None})
                    else:
                        self.score("estimators", label, points)
            for method in ("ITERATIVE", "IPPE", "SQPNP", "EPNP", "LM", "VVS"):
                attr = ("solvePnPRefine" if method in ("LM", "VVS") else "SOLVEPNP_") + method
                if not hasattr(cv2, attr):
                    self.notes.append(f"{method} unavailable in this OpenCV version.")
                    continue
                pts = {}
                for (f, tag), row in rows.items():
                    self.progress.tick(detail=method)
                    try:
                        p = models.pnp(row, method, self.sizes[tag], self.k, self.d, self.limit)
                        if p is not None:
                            pts[f, tag] = p
                    except cv2.error:
                        continue
                label = f"{ref}/{method if method != 'IPPE' else 'generic-IPPE'}"
                if ref == "apriltag":
                    self.add_model(label, rows, pts)
                else:
                    self.score("estimators", label, pts)

    def calibrate(self, name):
        k, d, dr, dt = self.calibration[name]
        points = {}
        for (f, tag), r in self.rows.items():
            self.progress.tick(detail=name)
            solutions = ev.pnp_candidates(r["corners"], self.sizes[tag], k, d)
            if solutions:
                error, p, _ = min(solutions, key=lambda c: c[0])
                if error <= self.limit:
                    points[f, tag] = f.translation + f.rotation @ (dt + dr @ p)
        self.add_model(name, self.rows, points, (dr, dt))

    def detector_search(self):
        # One frame at each outbound stop for screening; full outbound replay for finalists.
        sample = [fs[len(fs)//2] for fs in self.frames.values()]
        images = {f: f.image() for f in sample}
        base = {k: v for k, v in self.positions["IPPE"].items() if k[0] in images}
        default = self.score("detector_trials", "default", base)
        if not self.valid(default):
            self.notes.append("Detector screen lacks measured pairs; no detector selected.")
            return

        def trial(ref, pre, settings):
            label = f"{ref}/{pre} {json.dumps(settings, sort_keys=True)}"
            self.progress.tick(detail=label)
            try:
                rows = self.detect(sample, ref, pre, settings, images)
            except (cv2.error, AttributeError) as exc:
                self.notes.append(f"Skipped {label}: {str(exc).splitlines()[0]}")
                return math.inf
            points = {key: ev.estimate(r, "pnp") for key, r in rows.items()}
            lost = len(base.keys() - points.keys())
            result = self.score("detector_trials", label, points, lost=lost)
            return result["mae_cm"] if not lost and self.valid(result) else math.inf

        settings = {}
        best = default["mae_cm"]
        for i, (param, values) in enumerate(APRIL.items(), 1):
            self.progress.tick(i, len(APRIL), True, param)
            for value in values:
                candidate = {**settings, param: value}
                err = trial("apriltag", "raw", candidate)
                if err < best:
                    settings, best = candidate, err
        rng = np.random.default_rng(206)
        for i in range(8):
            self.progress.tick(i+1, 8, detail="joint AprilTag trials")
            candidate = {key: choices[int(rng.integers(len(choices)))] for key, choices in APRIL.items()}
            err = trial("apriltag", "raw", candidate)
            if err < best:
                settings, best = candidate, err
        if settings:
            self.settings["tuned"] = ("apriltag", "raw", settings)
        # Adaptive threshold parameters apply to the classical ArUco path.
        aruco_best = trial("subpix", "raw", {})
        for i, (key, values) in enumerate(ARUCO.items(), 1):
            self.progress.tick(i, len(ARUCO), True, f"ArUco {key}")
            for value in values:
                err = trial("subpix", "raw", {key: value})
                if err < aruco_best:
                    self.settings["aruco"] = ("subpix", "raw", {key: value})
                    aruco_best = err
        best_pre = default["mae_cm"]
        for pre in list(self.pre)[1:]:
            self.progress.tick(force=True, detail=f"Preprocessing: {pre}")
            for ref in ("apriltag", "subpix", "none", "contour"):
                err = trial(ref, pre, {})
                if err < best_pre:
                    best_pre = err
                    self.settings["preprocessed"] = (ref, pre, {})
        for name in self.settings:
            self.redetect(name)

    def redetect(self, name):
        ref, pre, params = self.settings.get(name, (name, "raw", {}))
        rows = self.detect([f for fs in self.frames.values() for f in fs], ref, pre, params)
        self.add_model(name, rows, {k: ev.estimate(r, "pnp") for k, r in rows.items()})

    def temporal(self, burst):
        for split, batches in (("outbound", self.frames), ("stationary", burst)):
            if not batches:
                continue
            for n in (1, 3, 5, 10, 15):
                if not any(len(fs) >= n for fs in batches.values()):
                    continue
                groups = [frames[:n] for frames in batches.values() if len(frames) >= n]
                if split == "stationary":
                    fs = next(iter(batches.values()))
                    groups = [fs[i:i+n] for i in range(0, len(fs)-n+1, n)]
                self.progress.tick(force=True, detail=f"{split}: {n} frames")
                images = {}
                for i, g in enumerate(groups):
                    self.progress.tick(i, len(groups), detail="loading bursts")
                    stack = [f.image() for f in g]
                    if any(im is None for im in stack):
                        self.notes.append("Unreadable image; omitted affected temporal burst.")
                        continue
                    images[g[0]] = np.stack(stack)
                for mode in ("mean_image", "median_image"):
                    reduce = np.mean if mode == "mean_image" else np.median
                    averaged = {f: np.rint(reduce(stack, axis=0)).astype("uint8") for f, stack in images.items()}
                    rows = self.detect(list(averaged), images=averaged)
                    self.score("temporal", f"{split}/{mode}/{n}", {k: ev.estimate(r, "pnp") for k, r in rows.items()})
                for mode in ("mean", "median", "corners"):
                    if split == "outbound":
                        name = f"{mode}-{n}"
                        views = self.build_views(name, self.rows, self.positions["IPPE"], n, mode)
                        points = {key: v.point for key, v in views.items()}
                        for layout in LAYOUTS:
                            self.pipeline(name, layout, "median", "frame_count")
                    else:
                        points = {}
                        for g in groups:
                            for tag in self.ids:
                                rows = [self.burst_rows[f, tag] for f in g if (f, tag) in self.burst_rows]
                                if len(rows) < n//2 + 1:
                                    continue
                                if mode == "corners":
                                    pixels = np.mean([r["corners"] for r in rows], axis=0)
                                    solutions = ev.pnp_candidates(pixels, self.sizes[tag], self.k, self.d)
                                    if solutions:
                                        points[g[0], tag] = g[0].translation + g[0].rotation @ min(
                                            solutions, key=lambda c: c[0])[1]
                                else:
                                    reduce = np.mean if mode == "mean" else np.median
                                    points[g[0], tag] = reduce([ev.estimate(r, "pnp") for r in rows], axis=0)
                    self.score("temporal", f"{split}/{mode}/{n}", points)

    def multiview(self):
        for layout in LAYOUTS:
            self.progress.tick(force=True, detail=layout)
            for method in models.FUSIONS:
                self.pipeline("IPPE", layout, method, "fusion")
            for constraint in ("free", "horizontal", "floor"):
                if constraint != "floor" or self.floor is not None:
                    self.pipeline("IPPE", layout, "joint_" + constraint, "fusion")
            if layout != "single":
                for method in ("tri_linear", "tri_refined"):
                    self.pipeline("IPPE", layout, method, "fusion")
        for mode in ("horizontal", "floor"):
            if mode != "floor" or self.floor is not None:
                self.constrained(mode)
                self.score("constrained", mode, {key: v.point for key, v in self.views[mode].items()})
                for layout in LAYOUTS:
                    self.pipeline(mode, layout, "median", "fusion")

    def constrained(self, mode, model="IPPE"):
        k, d = self.calibration[model][:2] if model in self.calibration else (self.k, self.d)
        views = {}
        for tag in self.ids:
            for stop in self.frames:
                v = self.views[model].get((stop, tag))
                if v is None:
                    continue
                self.progress.tick(detail="constrained PnP")
                try:
                    point = models.joint_pose([v], k, d, self.sizes[tag], mode, self.floor, self.limit)
                except (cv2.error, ValueError, np.linalg.LinAlgError):
                    continue
                if point is not None:
                    views[stop, tag] = models.View(v.R, v.t, v.corners, point, v.error, v.variance)
        self.views[mode] = views

    def pair_sweep(self):
        for offsets in combinations([i * .06 for i in range(-4, 5)], 2):
            self.progress.tick()
            name = f"{offsets[0]:+.2f},{offsets[1]:+.2f}"
            fused, triangulated = {}, {}
            for tag in self.ids:
                vs = self.selected(self.views["IPPE"], tag, offsets)
                diag = dict(split=self.split, tag=tag, offsets=name, status="missing viewpoint")
                self.tables["triangulation_diagnostics"].append(diag)
                if len(vs) != 2:
                    continue
                fused[0, tag] = models.fuse(vs, "mean")
                try:
                    xyz = triangulate_center(*[(v.R, v.t, v.corners) for v in vs], self.k, self.d,
                                             self.sizes[tag], self.limit, diag)
                    diag["status"] = "accepted"
                    diag["difference_cm"] = 100*np.linalg.norm(xyz - fused[0, tag])
                    triangulated[0, tag] = xyz
                except (ValueError, cv2.error) as exc:
                    diag["status"] = str(exc).splitlines()[0]
            self.score("viewpoint_pairs", name + "/IPPE", fused)
            self.score("viewpoint_pairs", name + "/triangulation", triangulated)
            self.score("matched_pairs", name + "/IPPE", {k: fused[k] for k in triangulated})
            self.score("matched_pairs", name + "/triangulation", triangulated)

    def replay(self, model):
        if model in self.views:
            return
        if model in self.calibration:
            self.calibrate(model)
        elif model in ("horizontal", "floor"):
            self.constrained(model)
        elif model.startswith("apriltag/measured/"):
            points = {key: models.intersect(row, (0., 0., self.floor), model.endswith("four"), self.k)
                      for key, row in self.rows.items()}
            self.add_model(model, self.rows, {k: v for k, v in points.items() if v is not None})
        elif model.startswith(("mean-", "median-", "corners-")):
            mode, count = model.split("-")
            self.build_views(model, self.rows, self.positions["IPPE"], int(count), mode)
        elif model.startswith("apriltag/"):
            method = model.split("/")[1].replace("generic-IPPE", "IPPE")
            points = {}
            for (f, tag), row in self.rows.items():
                self.progress.tick()
                try:
                    point = models.pnp(row, method, self.sizes[tag], self.k, self.d, self.limit)
                    if point is not None:
                        points[f, tag] = point
                except cv2.error:
                    continue
            self.add_model(model, self.rows, points)
        else:
            self.redetect(model)

    def candidates(self):
        # Compare complete deployable pipelines, not single-frame detector scores.
        base = ("IPPE", "current", "median")
        choices = [base]
        for name in self.views:
            if name not in ("IPPE", f"mean-{self.samples}"):
                choices.append((name, "current", "median"))
        for layout in LAYOUTS:
            if layout != "current":
                choices.append(("IPPE", layout, "median"))
        for method in (*models.FUSIONS[1:], "joint_free", "joint_horizontal", "tri_linear", "tri_refined"):
            choices.append(("IPPE", "current", method))
        if self.floor is not None:
            choices.append(("IPPE", "current", "joint_floor"))

        def evaluate(config):
            self.progress.tick(detail="/".join(config))
            score, points = self.pipeline(*config)
            self.train[config] = score, points

        def rank(config):
            score = self.train[config][0]
            if not self.valid(score):
                return math.inf
            return score["mae_cm"]

        for i, config in enumerate(choices):
            self.progress.tick(i, len(choices), detail="single changes")
            evaluate(config)
        # Cross the two strongest options per factor, retaining the baseline in each.
        factors = []
        for i in range(3):
            ranked = sorted((c for c in choices if c[i] != base[i] and math.isfinite(rank(c))), key=rank)
            factors.append([base[i]] + [c[i] for c in ranked[:2]])
        for model in factors[0]:
            for layout in factors[1]:
                for method in factors[2]:
                    if (model, layout, method) in self.train or len(self.train) >= 50:
                        continue
                    if method not in models.FUSIONS and model not in ("IPPE", *self.calibration):
                        continue
                    evaluate((model, layout, method))

    def choose(self):
        base = ("IPPE", "current", "median")
        if base not in self.train:
            return []
        baseline = self.train[base][0]
        eligible = []
        for config, (score, _) in self.train.items():
            if config == base or not self.valid(score) or not self.valid(baseline):
                continue
            # Never promote detectors that drop difficult baseline observations.
            model = config[0]
            if model in self.positions and self.rows.keys() - self.positions[model].keys():
                continue
            if score["complete"] != len(self.ids) or score["max_cm"] > baseline["max_cm"]:
                continue
            if score["mae_cm"] < baseline["mae_cm"]:
                eligible.append(config)
        eligible.sort(key=lambda c: self.train[c][0]["mae_cm"])
        return [base] + eligible[:3]

    def validate(self, frames, frozen):
        self.split = "return"
        self.baseline(frames)
        for config in frozen:
            self.progress.tick(force=True, detail="/".join(config))
            self.replay(config[0])
            score, points = self.pipeline(*config)
            train_score, train_pts = self.train[config]
            differences = [100*np.linalg.norm(points[k][:2]-train_pts[k][:2]) for k in points.keys() & train_pts.keys()]
            score["repeat_cm"] = float(np.mean(differences)) if differences else None
            score["outbound_cm"] = train_score["mae_cm"]
            score["lost"] = len(self.rows.keys() - self.positions.get(config[0], self.positions["IPPE"]).keys())
            self.test[config] = score
        # Detector tuning is reported separately even if it didn't make the shortlist.
        if "tuned" in self.settings and "tuned" not in self.positions:
            self.redetect("tuned")

    def recommendation(self):
        if not self.test:
            return None, "INCONCLUSIVE: no complete validation. Keep the live settings."
        if any("Candidate search incomplete" in note for note in self.notes):
            return None, "INCONCLUSIVE: candidate comparison did not finish."
        base = next(iter(self.test))
        ref = self.test[base]
        if (not self.valid(ref) or not self.valid(self.train[base][0]) or self.samples < 15
                or ref["complete"] != len(self.ids) or self.train[base][0]["complete"] != len(self.ids)):
            return None, "INCONCLUSIVE: baseline lacks full pair coverage, three views per tag or 15 samples."
        if len(self.frozen) == 1:
            return base, "KEEP: no eligible tested alternative improved outbound error and preserved coverage and worst-case error."
        # Only the outbound winner is confirmatory. Don't pick a new winner on the held-out pass.
        winner = self.frozen[1]
        if winner not in self.test:
            return None, "INCONCLUSIVE: the outbound winner was not validated."
        score = self.test[winner]
        if not self.valid(score) or score["lost"] or score["complete"] < ref["complete"]:
            return base, "KEEP: the outbound winner lost detections, pairs or full-view coverage."
        if score["max_cm"] > ref["max_cm"] or score["repeat_cm"] > ref["repeat_cm"]:
            return base, "KEEP: worst-case error or pass-to-pass disagreement increased."
        for candidate, baseline in ((score, ref), (self.train[winner][0], self.train[base][0])):
            if baseline["mae_cm"] - candidate["mae_cm"] < max(.1, .05 * baseline["mae_cm"]):
                return base, "KEEP: improvement did not reach both 1 mm and 5% on each pass."
        return winner, f"REVIEW FOR DEMO: test {' / '.join(winner)} on the second layout before adopting."


def number(x):
    return "—" if x is None else f"{x:.3f}"


def report(study, out, budget):
    selected, decision = study.recommendation()
    tables = study.tables
    notes = list(dict.fromkeys(study.notes))
    settings = {"status": decision, "review_only": True}
    actions = []
    if selected:
        model, layout, method = selected
        n = int(model.split("-")[1]) if model.startswith(("mean-", "median-", "corners-")) else study.samples
        settings.update(model=model, fusion=method, view_pan_offsets_rad=list(LAYOUTS[layout]), view_samples=n)
        if model in study.settings:
            ref, pre, params = study.settings[model]
            settings.update(refinement=ref, preprocessing=pre, overrides=params)
        elif model in ("subpix", "none", "contour"):
            settings["refinement"] = model
        if model in study.calibration:
            actions.append(f"Use calibration-9x7/report.yaml: {model} (verify camera and wrist mounting).")
        elif model.startswith(("mean-", "median-", "corners-")):
            operation = {"mean": "Average inlier positions", "median": "Take the median of inlier positions",
                         "corners": "Average inlier corners before solving IPPE"}[model.split("-")[0]]
            actions.append(f"{operation} over {n} frames per stop.")
        elif model != "IPPE":
            actions.append(f"Use `{model}` in place of the baseline per-view estimate; see recommended_config.yaml.")
        if layout != "current" or n != 15:
            actions.append(f"alignment.yaml: view_pan_offsets_rad = {list(LAYOUTS[layout])}, view_samples = {n}.")
        if method != "median":
            actions.append(f"alignment_node.py: replace coordinate median with `{method}`.")
        if method == "joint_floor" or model == "floor" or model.startswith("apriltag/measured/"):
            settings["floor_z_m"] = study.floor
            actions.append("Only valid on the measured horizontal plane.")
        elif method == "joint_horizontal" or model == "horizontal":
            actions.append("Requires horizontal tags. Validate cup orientation before using the live offset.")
        if layout == "single" or n < 2:
            actions.append("Single-view or one-frame replay requires changing live sample gates, not just YAML.")
    (out / "recommended_config.yaml").write_text(yaml.safe_dump(settings, sort_keys=False))
    (out / "detector_settings.json").write_text(json.dumps(study.settings, indent=2))
    elapsed = time.monotonic() - study.progress.start
    lines = ["# RoboPong perception — demo decision", "", f"**{decision}**", "",
             *(f"- {s}" for s in (actions or ["Keep the current demo configuration."])), "",
             f"Analysis: {clock(elapsed)} / {clock(budget)} budget · OpenCV {cv2.__version__}.",
             f"Measured pairs: {len(study.pairs)}. Tag order: {study.ids}.",
             f"Baseline: AprilTag defaults, recorded camera, IPPE, up to {study.samples} frames per stop, "
             "inlier means and median at 0, ±0.12 rad.",
             "All distances are relative marker-center measurements, not absolute cup accuracy.", "",
             "## Held-out return pass", "",
             "| Frozen pipeline | Out MAE cm | Return MAE cm | Worst cm | Pass disagreement cm | Pairs | Views |",
             "|---|---:|---:|---:|---:|---:|---:|"]
    for row in study.test.values():
        lines.append(f"| {row['method']} | {number(row['outbound_cm'])} | {number(row['mae_cm'])} | "
                     f"{number(row['max_cm'])} | {number(row['repeat_cm'])} | {row['pairs']} | "
                     f"{row['valid_views']}/{row['requested']} |")
    lines += ["", "Only the first challenger was chosen for confirmation. Other rows are diagnostic.",
              "Require ≥1 mm and ≥5% lower MAE on both passes, no worse maximum error or mean XY "
              "pass disagreement, and preserved coverage. Two passes test the same layout.", "",
              "## What changed the result?", "",
              "Outbound screening, not validation. Lower errors are better. Check coverage before comparing.", "",
              "| Test | MAE cm | Worst cm | Pairs | Valid / requested views |",
              "|---|---:|---:|---:|---:|"]
    for row in tables["pipelines"]:
        if row["split"] != "outbound":
            continue
        if row["method"] in {f"IPPE/{name}/median" for name in LAYOUTS} or row["method"] in {
            f"{name}/current/median" for name in (*study.calibration, *study.settings, "none", "subpix", "contour")
        }:
            lines.append(f"| {row['method']} | {number(row['mae_cm'])} | {number(row['max_cm'])} | "
                         f"{row['pairs']} | {row['valid_views']}/{row['requested']} |")
    lines += ["", "Current = three views ±0.12 rad; wide3 = three ±0.24; dense5 = five ±0.12; "
              "wide5 = five ±0.24. Mount and intrinsics refer to the saved checkerboard fits.", "",
              "### Detector tuning", ""]
    if "tuned" in study.settings:
        lines.append(f"AprilTag overrides: `{json.dumps(study.settings['tuned'][2])}`.")
    elif tables["detector_trials"]:
        lines.append("No AprilTag override selected by screening. See detector_trials.csv for coverage.")
    for row in tables["estimators"]:
        if row["method"] in ("apriltag/IPPE", "tuned"):
            lines.append(f"- {row['split']} {row['method']}: {number(row['mae_cm'])} cm pair MAE, "
                         f"{number(row['spread_cm'])} cm spread, {row['detections']} accepted detections.")
    lines += ["",
              "## Recording checks", ""]
    for r in tables["recording_quality"]:
        lines.append(f"- {r['split']} tag {r['tag']}: {r['frames']} accepted detections at {r['stops']} stops.")
    for r in tables["floor"]:
        lines.append(f"- Depth Z {number(r['depth_m'])} m; measured {number(r['measured_m'])} m; "
                     f"signed difference {number(r['signed_error_cm'])} cm.")
    lines += ["", "## Outbound experiments", "",
              "Screening results only. Compare within each row's experiment; frame and fused scores differ.",
              "Full-pair coverage required for these summaries. See CSVs for individual trials and lost views.", ""]
    for table, title in (("estimators", "Per-frame estimators"), ("detector_trials", "Detector screen"),
                         ("calibration", "Camera model and estimator"),
                         ("temporal", "Temporal averaging"), ("constrained", "Constrained PnP"),
                         ("fusion", "Viewpoints and fusion"), ("viewpoint_pairs", "Two-view scan"),
                         ("pipelines", "Complete pipelines")):
        rows = [r for r in tables[table] if r["split"] == "outbound" and study.valid(r)
                and not r["method"].startswith("stationary/") and not r.get("lost")
                and r.get("valid_views") == r.get("requested")]
        if rows:
            best = min(rows, key=lambda r: r["mae_cm"])
            lines.append(f"- {title}: `{best['method']}` — {number(best['mae_cm'])} cm MAE "
                         f"({len(rows)} full-pair results).")
        else:
            lines.append(f"- {title}: no complete result.")
    lines += ["", "## Limits and skipped work", "",
              "- Constrained/triangulated estimates use per-stop averaged corners. Fitted planes use tag depth centers.",
              "- Offsets use the nearest recorded pan within 0.025 rad; missing views are counted and skipped.",
              "- Stationary frames are separate diagnostics. Detector screening uses one frame per outbound stop.",
              "- Replay approximates live centering, uses minimum-reprojection IPPE rather than live pose "
              "continuity penalties, and applies no cup offset.",
              *(f"- {s}" for s in notes), "", "## Runtime", "",
              *(f"- {r['stage']}: {r['seconds']} s" for r in study.progress.timings)]
    (out / "REPORT.md").write_text("\n".join(lines) + "\n")
    print(f"\n{decision}", flush=True)
    for action in actions:
        print(action, flush=True)
    print(f"Report: {out / 'REPORT.md'}", flush=True)


def plots(study, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out.mkdir(exist_ok=True)
    for table in ("estimators", "fusion", "temporal", "pipelines", "viewpoint_pairs", "calibration"):
        study.progress.tick(detail=table)
        rows = [r for r in study.tables[table] if study.valid(r) and r["split"] == "outbound"
                and r.get("valid_views") == r.get("requested") and not r["method"].startswith("stationary/")]
        if not rows:
            continue
        rows = sorted(rows, key=lambda r: r["mae_cm"])[:20]
        fig, ax = plt.subplots(figsize=(10, max(3, len(rows)*.33)))
        ax.barh([r["method"] for r in rows], [r["mae_cm"] for r in rows], color="#287769")
        ax.invert_yaxis()
        ax.set_xlabel("Outbound pair MAE (cm) — full pair coverage")
        ax.set_title(table.replace("_", " ").title() + " · up to 20 lowest errors")
        fig.tight_layout()
        fig.savefig(out / f"{table}.png", dpi=130)
        plt.close(fig)


def analyze(root, pairs, floor, out, budget, limit):
    p = Progress(budget)
    p.begin("Recording checks")
    session, frames = ev.load_runs([root])[0]
    pans = session["pan_stops"]
    mid = len(pans)//2
    if (mid < 2 or pans[:mid] != pans[mid:][::-1] or len(set(pans[:mid])) != mid
            or any(f.stop is None or not 0 <= f.stop < len(pans) for f in frames)):
        raise SystemExit("Full analysis needs a two-pass out-and-back sweep with stop indices.")
    train = [f for f in frames if f.stop < mid and f.path.is_file()]
    test = [f for f in frames if f.stop >= mid and f.path.is_file()]
    if not train or not test:
        raise SystemExit("No usable images on one or both passes.")
    study = Study(session, pairs, floor, limit, p)
    if set(study.ids) - study.sizes.keys():
        raise SystemExit("The measured IDs do not match session.json.")
    if any(not math.isfinite(study.sizes[t]) or study.sizes[t] <= 0 for t in study.ids):
        raise SystemExit("Each measured tag needs a positive, finite size_m in session.json.")
    print("Recorded tag sizes: " + ", ".join(f"ID {t}: {1000*study.sizes[t]:g} mm" for t in study.ids),
          flush=True)
    study.train, study.test, study.frozen = {}, {}, []
    out.mkdir(parents=True, exist_ok=True)
    results = out / "results"
    results.mkdir(exist_ok=True)
    depth_count = sum(bool(f.depth_path and f.depth_path.is_file()) for f in frames)
    quality = (f"{len(train)} outbound + {len(test)} return images of "
               f"{len(pans)*session['frames_per_stop']} requested; {depth_count} depth frames.")
    print(quality, flush=True)
    study.notes.append(quality)
    if not study.calibration:
        study.notes.append("Saved calibration incompatible with recorded camera or mount; omitted.")
    if floor is None:
        study.notes.append("No measured floor Z; known-height methods omitted.")
    if abs(pans[1]-pans[0]) > .08:
        study.notes.append("Coarse sweep: requested offsets may be unavailable.")
    burst = {}
    if (root/"stationary/frames.jsonl").exists():
        _, still = ev.load_runs([root/"stationary"])[0]
        burst = {0: [f for f in still if f.path.is_file()]}
        if not burst[0]:
            burst = {}
    if not burst:
        study.notes.append("No stationary burst; temporal tests use sweep stops only.")

    def temporal():
        if burst:
            study.burst_rows = study.detect(burst[0])
            study.notes.append(f"Stationary: {len(burst[0])} frames; tags "
                               f"{sorted({t for _, t in study.burst_rows})}.")
        study.temporal(burst)

    def calibrations():
        for name in ("IPPE", *study.calibration):
            if name != "IPPE":
                study.calibrate(name)
            for layout in LAYOUTS:
                study.pipeline(name, layout, "median", "calibration")
            for method in ("joint_free", "tri_linear"):
                study.pipeline(name, "current", method, "calibration")

    stages = [
        ("1/4 Baseline", lambda: study.baseline(train)),
        ("1/4 PnP, refinements and planes", lambda: study.components(train)),
        ("1/4 Camera models", calibrations),
        ("1/4 Detector and preprocessing search", study.detector_search),
        ("1/4 Temporal averaging", temporal),
        ("2/4 Viewpoints, fusion and joint pose", study.multiview),
        ("2/4 Two-view IPPE and triangulation", study.pair_sweep),
        ("3/4 Candidate search", study.candidates),
        ("4/4 Held-out replay", lambda: study.validate(test, study.frozen)),
        ("Report plots", lambda: plots(study, out / "plots")),
    ]
    for index, (name, work) in enumerate(stages):
        # Cooperative deadlines reserve time for the shortlist, return pass and text report.
        reserve = (.23 if index < 7 else .16 if index == 7 else .04 if index == 8 else .01)
        p.deadline = p.end - min(budget, 600) * reserve
        try:
            p.begin(name)
            work()
        except TimeoutError:
            study.notes.append(f"Time budget: {name} incomplete or skipped.")
            print(f"  Budget reached: {name} incomplete", flush=True)
            if index == 0:
                study.notes.extend(f"Skipped: {s}" for s, _ in stages[1:])
                break
        except (cv2.error, ImportError, np.linalg.LinAlgError) as exc:
            study.notes.append(f"{name} incomplete: {exc}")
            print(f"  {name} incomplete: {exc}", flush=True)
            if index == 0:
                break
        if index == 7:
            study.frozen = study.choose()
            print("Frozen candidates:", study.frozen, flush=True)
    p.deadline = math.inf
    p.begin("Saving results")
    study.tables["timings"] = p.timings
    for name, rows in study.tables.items():
        write_csv(results / f"{name}.csv", rows)
    (out / "analysis_inputs.yaml").write_text(yaml.safe_dump(
        dict(pairs=pairs, floor_z_m=floor, budget_seconds=budget, max_reprojection=limit,
             opencv=cv2.__version__, session=session)))
    report(study, out, budget)
    print(f"Finished in {clock(time.monotonic()-p.start)}", flush=True)
