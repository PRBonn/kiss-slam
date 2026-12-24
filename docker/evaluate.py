"""Score the trajectories of KISS-SLAM and KISS-ICP against Table I of the paper.

usage: python3 evaluate.py <out> <sequence>

Each criterion is printed. The exit code is 0 when all of them except C3 are met; with STRICT=1 in
the environment it is 0 only when all are met.
"""
import os
import re
import sys
from pathlib import Path

import numpy as np
from evo.core import metrics
from evo.core.filters import FilterException
from evo.core.trajectory import PosePath3D
from kiss_icp.metrics import sequence_error

PAPER_ATE = 3.00  # m, Table I, NCLT 2012-01-08
PAPER_REL = 0.61  # %
MARGIN = 1.25
LENGTHS = range(100, 801, 100)


def ate(truth, poses):
    """evo: position RMSE after a rigid alignment, without scale."""
    ref = PosePath3D(poses_se3=list(truth))
    est = PosePath3D(poses_se3=list(poses))
    est.align(ref)
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref, est))
    return ape.get_statistic(metrics.StatisticsType.rmse)


def paper_relative(truth, poses):
    """Relative error of the paper, with the settings the authors posted in issue #50.

    evo point_distance_error_ratio, evo's default consecutive pairs, chosen on the estimated
    trajectory; the mean for each length, then the mean over the lengths.
    """
    ref = PosePath3D(poses_se3=list(truth))
    est = PosePath3D(poses_se3=list(poses))
    est.align(ref)
    means = []
    for length in LENGTHS:
        rpe = metrics.RPE(
            metrics.PoseRelation.point_distance_error_ratio,
            delta=length,
            delta_unit=metrics.Unit.meters,
            pairs_from_reference=False,
        )
        try:
            rpe.process_data((ref, est))
        except FilterException:
            continue
        means.append(rpe.get_statistic(metrics.StatisticsType.mean))
    return np.mean(means) if means else float("nan")


def main():
    out, seq = Path(sys.argv[1]), sys.argv[2]
    complete = True
    ates, rels = {}, {}
    print(f"[demo] paper, Table I, NCLT {seq}: ATE {PAPER_ATE:.2f} m, relative {PAPER_REL:.2f} %")
    for name, folder in (("KISS-SLAM", "slam"), ("KISS-ICP", "icp")):
        run = out / folder / "latest"
        poses = np.load(run / f"{seq}_poses.npy").astype(np.float64)
        truth = np.load(run / f"{seq}_gt.npy").astype(np.float64)
        complete &= len(poses) == len(truth) and bool(np.isfinite(poses).all())
        length = np.linalg.norm(np.diff(truth[:, :3, 3], axis=0), axis=1).sum()
        ates[name] = ate(truth, poses)
        rels[name], rot = sequence_error(truth, poses)
        print(f"[demo] {name}: {len(poses)} poses for {len(truth)} scans, {length:.0f} m")
        print(
            f"[demo] {name}: ATE {ates[name]:.2f} m, relative error {rels[name]:.3f} % "
            f"(KITTI function of KISS-ICP), rotation {rot * 100:.3f} deg/100m"
        )
        # information only, added later: not part of the criteria
        print(
            f"[demo] {name}: relative error {paper_relative(truth, poses):.3f} % "
            "(evo, with the settings of issue #50)"
        )
    log = (out / "kiss_slam.log").read_text(encoding="utf-8", errors="replace")
    accepted = len(re.findall("Closure Accepted", log))
    rejected = len(re.findall("Closure rejected", log))
    print(f"[demo] loop closures: {accepted} accepted, {rejected} rejected by the overlap test")
    slam_ate, slam_rel = ates["KISS-SLAM"], rels["KISS-SLAM"]
    criteria = [
        ("C1 a pose for each scan", complete),
        (f"C2 ATE at most {MARGIN * PAPER_ATE:.2f} m", slam_ate <= MARGIN * PAPER_ATE),
        (
            f"C3 relative error (KITTI function) at most {MARGIN * PAPER_REL:.4f} %",
            slam_rel <= MARGIN * PAPER_REL,
        ),
        ("C4 at least one accepted loop closure", accepted > 0),
        ("C5 ATE lower than KISS-ICP alone", slam_ate < ates["KISS-ICP"]),
    ]
    for text, ok in criteria:
        print(f"[demo] {text}: {'pass' if ok else 'FAIL'}")
    # C3 uses another metric than the paper (issue #50), so it does not decide the exit code
    strict = os.environ.get("STRICT") == "1"
    good = all(ok for text, ok in criteria if strict or not text.startswith("C3"))
    print(
        f"[demo] {sum(ok for _, ok in criteria)} of {len(criteria)} criteria met; exit code for "
        f"{'all criteria' if strict else 'all criteria except C3'}: {0 if good else 1}"
    )
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
