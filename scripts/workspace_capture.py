"""Survey the five-tag board from two anchors, then run the existing ROS sweep."""
import argparse
from pathlib import Path
import subprocess
import tempfile

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
# Least-squares fit of all ten distances in perception_ground_truth_new.yaml.
# Meters from tag 8; +X points 5 -> 2. Viewed from above, tag 1 lies to its left.
BOARD = {5: (-.07236842, .00795172), 2: (.07480229, .00795172),
         1: (-.01651320, .07375534), 7: (.02489986, -.06127081), 8: (0., 0.)}


def placement(data, letter):
    row = data["placements"][letter]
    z = row.get("z_m", data["z_m"])
    anchors = np.array([row["tag5"], row["tag2"]], float)
    if (anchors.shape != (2, 2) or not np.isfinite(anchors).all()
            or type(z) not in (float, int) or not np.isfinite(z)):
        raise ValueError(f"{letter}: fill in both [X, Y] centers and printed surface Z in meters")
    delta = anchors[1] - anchors[0]
    distance = np.linalg.norm(delta)
    if abs(distance - .1472) > .003:
        raise ValueError(f"{letter}: 5–2 is {distance*1000:.2f} mm; expected 147.2 ± 3 mm. Recheck XY.")
    c, s = delta / distance
    rotation = np.array([[c, -s], [s, c]])
    midpoint = np.mean([BOARD[5], BOARD[2]], axis=0)
    # Preserve surveyed anchors exactly. Do not stretch the board to fit measurement noise.
    points = {5: anchors[0], 2: anchors[1]}
    for tag in (1, 7, 8):
        points[tag] = anchors.mean(axis=0) + rotation @ (BOARD[tag] - midpoint)
    return dict(frame="base_link", location=letter, measured_ids=[5, 2], inferred_ids=[1, 7, 8],
                markers_m=[[tag, *xy.round(8).tolist(), z] for tag, xy in points.items()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("location", choices=list("ABCDEFGH"))
    parser.add_argument("--check", action="store_true", help="Print positions only; no ROS or motion")
    args = parser.parse_args()
    try:
        survey = placement(yaml.safe_load((ROOT / "workspace_truth.yaml").read_text()), args.location)
    except (KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(f"Check workspace_truth.yaml: {exc}")
    print(f"Placement {args.location} | ID X Y Z (base_link meters)", flush=True)
    for tag, x, y, z in survey["markers_m"]:
        print(f"  {tag}: {x:+.5f} {y:+.5f} {z:+.5f}", "measured" if tag in (5, 2) else "inferred", flush=True)
    if args.check:
        return
    with tempfile.TemporaryDirectory(dir=ROOT) as folder:
        snapshot = Path(folder) / "survey.yaml"
        snapshot.write_text(yaml.safe_dump(survey))
        raise SystemExit(subprocess.call(["bash", str(ROOT / "scripts/perception_experiment.sh"),
                                          "--workspace-truth", str(snapshot)]))


if __name__ == "__main__":
    main()
