#!/usr/bin/env python3

import csv
import json
from datetime import datetime, timezone
from pathlib import Path
from threading import Lock
from uuid import uuid4

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger


# Numerical evaluation and export helpers

AXES = ("x", "y", "yaw")
P_FIELDS = tuple(f"p_{a}_{b}" for a in AXES for b in AXES)
CHI2_3_95 = 7.814727903
CHI2_2_95 = 5.991464547


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def yaw_from_quaternion(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.all(np.isfinite(q)) or not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("Invalid orientation quaternion")
    x, y, z, w = q / norm
    return float(np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z)))


def planar_covariance(covariance):
    """Extract x, y, yaw, including all cross-covariances, from ROS 6x6."""
    matrix = np.asarray(covariance, dtype=float).reshape(6, 6)
    return matrix[np.ix_([0, 1, 5], [0, 1, 5])]


def interpolate_pose(stamps, poses, target, max_gap_ns):
    """Interpolate only between nearby samples; never extrapolate."""
    hi = int(np.searchsorted(stamps, target))
    if hi < len(stamps) and stamps[hi] == target:
        return poses[hi].copy(), 0.0
    if hi == 0 or hi == len(stamps):
        return None
    lo = hi - 1
    gap = int(stamps[hi] - stamps[lo])
    if gap > max_gap_ns:
        return None
    a = (target - int(stamps[lo])) / gap
    pose = (1 - a) * poses[lo] + a * poses[hi]
    pose[2] = wrap(poses[lo, 2] + a * wrap(poses[hi, 2] - poses[lo, 2]))
    return pose, gap / 1e9


def consistency(error, p):
    """Return standard deviations and NEES; invalid covariance is not repaired."""
    if not np.all(np.isfinite(p)) or not np.allclose(
            p, p.T, rtol=1e-8, atol=1e-12):
        return np.full(3, np.nan), np.nan, np.nan
    p = (p + p.T) / 2
    try:
        factor = np.linalg.cholesky(p)
        factor_xy = np.linalg.cholesky(p[:2, :2])
        whitened = np.linalg.solve(factor, error)
        whitened_xy = np.linalg.solve(factor_xy, error[:2])
        return np.sqrt(np.diag(p)), float(whitened @ whitened), float(
            whitened_xy @ whitened_xy)
    except np.linalg.LinAlgError:
        return np.full(3, np.nan), np.nan, np.nan


def _series(mapping):
    times = np.array(sorted(mapping), dtype=np.int64)
    poses = np.array([mapping[int(t)] for t in times], dtype=float).reshape(-1, 3)
    return times, poses


def evaluate(estimates, odometry, truth, max_gap_s=0.1):
    """Maps: stamp -> (pose, P) for EKF; stamp -> pose for odom/truth.

    For a fair comparison, use exactly the same matched EKF timestamps for
    both methods. No trajectory alignment or timestamp substitution.
    """
    gt_t, gt_p = _series(truth)
    od_t, od_p = _series(odometry)
    gap = int(max_gap_s * 1e9)
    rows = []
    matched_truth = 0
    for t, (estimate, p) in sorted(estimates.items()):
        gt = interpolate_pose(gt_t, gt_p, t, gap)
        od = interpolate_pose(od_t, od_p, t, gap)
        if gt is not None:
            matched_truth += 1
        if gt is None or od is None:
            continue
        actual, gt_gap = gt
        raw, od_gap = od
        ekf_error = estimate - actual
        odom_error = raw - actual
        ekf_error[2] = wrap(ekf_error[2])
        odom_error[2] = wrap(odom_error[2])
        sigma, nees, nees_xy = consistency(ekf_error, p)
        rows.append((t, actual, raw, estimate, p, ekf_error, odom_error,
                     sigma, nees, nees_xy, gt_gap, od_gap))

    result = {
        "stamp_ns": np.array([r[0] for r in rows], dtype=np.int64),
        "matched_truth_only_or_both": matched_truth,
    }
    for i, key in enumerate((
        "truth", "odom", "ekf", "p", "ekf_error", "odom_error", "sigma",
        "nees", "nees_xy", "truth_bracket_s", "odom_bracket_s"
    ), 1):
        shape = (3, 3) if key == "p" else (3,) if i <= 7 else ()
        result[key] = np.array([r[i] for r in rows], dtype=float).reshape(
            (-1,) + shape)
    if not rows:
        return result

    result["time_s"] = (result["stamp_ns"] - result["stamp_ns"][0]) / 1e9
    dt = np.diff(result["time_s"])
    # Do not integrate across missing stretches of the comparison timeline.
    valid_interval = dt <= max_gap_s
    result["valid_interval"] = valid_interval
    result["distance_m"] = np.r_[0.0, np.cumsum(np.where(
        valid_interval, np.linalg.norm(np.diff(result["truth"][:, :2], axis=0),
                                       axis=1), 0.0))]
    result["integrated_duration_s"] = float(np.sum(dt[valid_interval]))
    for name in ("ekf", "odom"):
        error = result[name + "_error"]
        position_error = np.linalg.norm(error[:, :2], axis=1)
        result[name + "_position_error"] = position_error
        result[name + "_integrated_error"] = np.r_[0.0, np.cumsum(np.where(
            valid_interval, 0.5 * (position_error[:-1] + position_error[1:]) * dt,
            0.0))]
    return result


def summarize(data, counts):
    n = len(data["stamp_ns"])
    result = {
        "sample_counts": counts,
        "truth_match_count": data["matched_truth_only_or_both"],
        "common_match_count": n,
        "common_match_pct": 100 * n / counts["ekf"]["stored"]
        if counts["ekf"]["stored"] else 0.0,
    }
    if not n:
        return result
    result.update({
        "duration_s": float(data["time_s"][-1]),
        "integrated_duration_s": data["integrated_duration_s"],
        "truth_path_length_m": float(data["distance_m"][-1]),
        "skipped_integration_intervals": int(
            np.count_nonzero(~data["valid_interval"])),
        "max_truth_bracket_s": float(np.max(data["truth_bracket_s"])),
        "max_odom_bracket_s": float(np.max(data["odom_bracket_s"])),
    })
    for name in ("ekf", "odom"):
        e = data[name + "_error"]
        pos = data[name + "_position_error"]
        result[name] = {
            "position_rmse_m": float(np.sqrt(np.mean(pos**2))),
            "position_mae_m": float(np.mean(pos)),
            "position_p95_m": float(np.percentile(pos, 95)),
            "position_max_m": float(np.max(pos)),
            "position_final_m": float(pos[-1]),
            "x_rmse_m": float(np.sqrt(np.mean(e[:, 0]**2))),
            "y_rmse_m": float(np.sqrt(np.mean(e[:, 1]**2))),
            "yaw_rmse_deg": float(np.degrees(np.sqrt(np.mean(e[:, 2]**2)))),
            "yaw_mae_deg": float(np.degrees(np.mean(np.abs(e[:, 2])))),
            "yaw_max_abs_deg": float(np.degrees(np.max(np.abs(e[:, 2])))),
            "yaw_final_error_deg": float(np.degrees(e[-1, 2])),
            "integrated_position_error_m_s": float(
                data[name + "_integrated_error"][-1]),
            "final_error_over_path_pct": (
                float(100 * pos[-1] / data["distance_m"][-1])
                if data["distance_m"][-1] > 1e-6 else None),
        }
    odom_rmse = result["odom"]["position_rmse_m"]
    result["position_rmse_improvement_pct"] = (
        100 * (1 - result["ekf"]["position_rmse_m"] / odom_rmse)
        if odom_rmse > 1e-12 else None)
    yaw_rmse = result["odom"]["yaw_rmse_deg"]
    result["yaw_rmse_improvement_pct"] = (
        100 * (1 - result["ekf"]["yaw_rmse_deg"] / yaw_rmse)
        if yaw_rmse > 1e-12 else None)
    valid = np.isfinite(data["nees"]) & np.isfinite(data["nees_xy"])
    m = int(np.count_nonzero(valid))
    result["covariance_consistency"] = {
        "valid_covariance_count": m,
        "invalid_covariance_count": n - m,
    }
    if m:
        nees, xy = data["nees"][valid], data["nees_xy"][valid]
        inside = np.abs(data["ekf_error"][valid]) <= 2*data["sigma"][valid]
        result["covariance_consistency"].update({
            "mean_nees_3d": float(np.mean(nees)),
            "expected_mean_nees_3d": 3.0,
            "mean_nees_xy": float(np.mean(xy)),
            "expected_mean_nees_xy": 2.0,
            "nees_3d_at_or_below_95_pct": float(100*np.mean(nees <= CHI2_3_95)),
            "xy_inside_95_ellipse_pct": float(100*np.mean(xy <= CHI2_2_95)),
            "marginal_2sigma_coverage_pct": {
                axis: float(100*np.mean(inside[:, i]))
                for i, axis in enumerate(AXES)
            },
            "expected_marginal_2sigma_coverage_pct": 95.45,
        })
    return result


def write_raw(directory, estimates, odometry, truth):
    for name, stream in (("ekf", estimates), ("odom", odometry),
                         ("ground_truth", truth)):
        with (directory / (name + "_raw.csv")).open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(("stamp_ns", "x_m", "y_m", "yaw_rad") +
                            (P_FIELDS if name == "ekf" else ()))
            for stamp, value in sorted(stream.items()):
                if name == "ekf":
                    pose, p = value
                    writer.writerow([stamp, *pose, *p.ravel()])
                else:
                    writer.writerow([stamp, *value])


def write_matched(directory, d):
    with (directory / "matched_samples.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        headers = ["stamp_ns", "time_s", "truth_path_length_m",
                   "truth_bracket_s", "odom_bracket_s"]
        for name in ("truth", "odom", "ekf", "odom_error", "ekf_error", "sigma"):
            headers.extend(f"{name}_{axis}_{unit}" for axis, unit in
                           (("x", "m"), ("y", "m"), ("yaw", "rad")))
        headers += list(P_FIELDS) + [
            "ekf_position_error_m", "odom_position_error_m",
            "ekf_integrated_error_m_s", "odom_integrated_error_m_s",
            "nees_3d", "nees_xy", "covariance_valid"]
        writer.writerow(headers)
        for i, stamp in enumerate(d["stamp_ns"]):
            row = [int(stamp), d["time_s"][i], d["distance_m"][i],
                   d["truth_bracket_s"][i], d["odom_bracket_s"][i]]
            for name in ("truth", "odom", "ekf", "odom_error", "ekf_error", "sigma"):
                row.extend(d[name][i])
            row.extend(d["p"][i].ravel())
            row.extend(d[key][i] for key in (
                "ekf_position_error", "odom_position_error",
                "ekf_integrated_error", "odom_integrated_error", "nees", "nees_xy"))
            row.append(int(np.isfinite(d["nees"][i]) and np.isfinite(d["nees_xy"][i])))
            writer.writerow(row)


def write_plots(directory, d):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = d["time_s"]
    colors = {"truth": "#243447", "odom": "#d97706", "ekf": "#1677b8"}
    labels = {"truth": "Ground truth", "odom": "Wheel odometry", "ekf": "EKF"}

    # Break curves at gaps rather than implying continuous observations.
    def line(ax, values, **kwargs):
        time = t.copy()
        values = np.asarray(values, dtype=float).copy()
        breaks = np.flatnonzero(~d["valid_interval"]) + 1
        # Insert NaN between points, retaining observations on both sides.
        if len(breaks):
            time = np.insert(time, breaks, np.nan)
            values = np.insert(values, breaks, np.nan)
        ax.plot(time, values, marker="." if len(t) <= 2 else None, **kwargs)

    def finish(fig, filename):
        for ax in fig.axes:
            ax.grid(alpha=.22)
        fig.tight_layout()
        fig.savefig(directory / filename, dpi=160)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 7))
    for name in ("truth", "odom", "ekf"):
        x, y = d[name][:, :2].T
        breaks = np.flatnonzero(~d["valid_interval"]) + 1
        ax.plot(np.insert(x, breaks, np.nan), np.insert(y, breaks, np.nan),
                label=labels[name], color=colors[name])
        ax.scatter(x[0], y[0], color=colors[name], marker="o", s=35)
        ax.scatter(x[-1], y[-1], color=colors[name], marker="x", s=55)
    ax.set(xlabel="X (m)", ylabel="Y (m)", title="Planar trajectory • circle = start, x = finish")
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend()
    finish(fig, "01_trajectory.png")

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for name in ("truth", "odom", "ekf"):
        for i, ax in enumerate(axes):
            values = d[name][:, i]
            # Display wrapped headings; signed error plots use circular differences.
            if i == 2:
                values = np.degrees(values)
            line(ax, values, label=labels[name], color=colors[name])
    for ax, ylabel in zip(axes, ("X (m)", "Y (m)", "Wrapped yaw (deg)")):
        ax.set_ylabel(ylabel)
    axes[0].legend(ncol=3)
    axes[0].set_title("Position and heading versus time")
    axes[-1].set_xlabel("Time since first common match (s)")
    finish(fig, "02_pose_over_time.png")

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for name in ("odom", "ekf"):
        for ax, values in zip(axes, (
            d[name + "_position_error"],
            np.degrees(d[name + "_error"][:, 2]),
            d[name + "_integrated_error"])):
            line(ax, values, label=labels[name], color=colors[name])
    for ax, ylabel in zip(axes, ("Position error (m)", "Yaw error (deg)",
                                "Integrated error (m·s)")):
        ax.set_ylabel(ylabel)
    axes[0].legend()
    axes[0].set_title("Error against simulator ground truth")
    axes[-1].set_xlabel("Time since first common match (s)")
    finish(fig, "03_errors.png")

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for i, ax in enumerate(axes):
        factor = 180/np.pi if i == 2 else 1
        error = d["ekf_error"][:, i] * factor
        bound = 2*d["sigma"][:, i] * factor
        line(ax, error, label="EKF − truth", color=colors["ekf"])
        line(ax, bound, label="±2σ", color="#65758b", linestyle="--")
        line(ax, -bound, color="#65758b", linestyle="--")
        ax.axhline(0, color="black", alpha=.3)
        ax.set_ylabel(("X error (m)", "Y error (m)", "Yaw error (deg)")[i])
        ax.legend(loc="upper right")
    axes[0].set_title("Marginal covariance consistency: signed errors and ±2σ")
    axes[-1].set_xlabel("Time since first common match (s)")
    finish(fig, "04_covariance_consistency.png")

    fig, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for ax, key, expected, limit in (
        (axes[0], "nees", 3, CHI2_3_95), (axes[1], "nees_xy", 2, CHI2_2_95)):
        line(ax, d[key], color=colors["ekf"], label="NEES")
        ax.axhline(expected, color="#258b60", linestyle="--", label="Expected mean")
        ax.axhline(limit, color="#c43d3d", linestyle=":", label="95% upper threshold")
        ax.set_ylabel("NEES [x, y, yaw]" if key == "nees" else "NEES [x, y]")
        ax.legend(loc="upper right")
    axes[0].set_title("Normalized estimation error squared")
    axes[-1].set_xlabel("Time since first common match (s)")
    finish(fig, "05_nees.png")

    fig, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for i, axis in enumerate(AXES):
        ax = axes[1] if i == 2 else axes[0]
        values = d["sigma"][:, i]
        if i == 2:
            values = np.degrees(values)
        line(ax, values, label=f"σ {axis}")
    axes[0].set_ylabel("Position std. dev. (m)")
    axes[1].set_ylabel("Yaw std. dev. (deg)")
    for ax in axes:
        ax.legend()
    axes[0].set_title("Estimated uncertainty over time")
    axes[-1].set_xlabel("Time since first common match (s)")
    finish(fig, "06_uncertainty.png")


def write_report(directory, estimates, odometry, truth, counts, max_gap_s):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=False)
    write_raw(directory, estimates, odometry, truth)
    data = evaluate(estimates, odometry, truth, max_gap_s)
    summary = summarize(data, counts)
    summary["max_interpolation_gap_s"] = max_gap_s
    (directory / "metrics.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n")
    lines = ["LOCALIZATION EVALUATION", "",
             f"Common matched samples: {summary['common_match_count']}",
             f"Matched EKF coverage: {summary['common_match_pct']:.1f}%"]
    if len(data["stamp_ns"]):
        lines += [f"Duration: {summary['duration_s']:.3f} s",
                  f"Integrated duration: {summary['integrated_duration_s']:.3f} s",
                  f"Ground-truth path length (matched intervals): "
                  f"{summary['truth_path_length_m']:.3f} m", "",
                  f"{'Metric':40} {'Wheel odom':>14} {'EKF':>14}"]
        for key in summary["ekf"]:
            values = [summary[name][key] for name in ("odom", "ekf")]
            numbers = [f"{value:.6f}" if value is not None else "n/a" for value in values]
            lines.append(f"{key:40} {numbers[0]:>14} {numbers[1]:>14}")
        lines += ["", "Consistency (descriptive, not independent-sample tests):",
                  json.dumps(summary["covariance_consistency"], indent=2), "",
                  "Positive improvement means EKF error is lower."]
        for key in ("position_rmse_improvement_pct", "yaw_rmse_improvement_pct"):
            value = summary[key]
            lines.append(f"{key}: {value:.2f}%" if value is not None else f"{key}: n/a")
        write_matched(directory, data)
        write_plots(directory, data)
    else:
        lines.append("No common timestamp matches. Raw streams saved; check topics, "
                     "frames, timestamps and interpolation gap.")
    lines += ["", "No ground-truth alignment was fitted. Assumes world, map and odom "
              "share the initial origin and orientation.",
              "NEES requires an invertible symmetric positive definite P.",
              "Time-correlated samples are not independent; mean NEES and coverage "
              "are empirical diagnostics, not a formal chi-square test across time.",
              "NIS cannot be calculated from posterior pose and covariance alone."]
    (directory / "metrics.txt").write_text("\n".join(lines) + "\n")
    return summary


# ROS 2 recording node

class LocalizationEvaluator(Node):
    def __init__(self):
        super().__init__("localization_evaluator")
        self.declare_parameter("estimate_topic", "/localization/estimation")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("ground_truth_topic", "/ground_truth")
        self.declare_parameter("estimate_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("ground_truth_frame", "world")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("output_directory", "~/localization_evaluations")
        self.declare_parameter("max_interpolation_gap_s", 0.1)
        self.declare_parameter("max_samples_per_stream", 200000)

        self.max_gap_s = float(self.get_parameter("max_interpolation_gap_s").value)
        self.max_samples = int(self.get_parameter("max_samples_per_stream").value)
        if not np.isfinite(self.max_gap_s) or self.max_gap_s <= 0:
            raise ValueError("max_interpolation_gap_s must be positive and finite")
        if self.max_samples < 2:
            raise ValueError("max_samples_per_stream must be at least 2")

        self.output_directory = Path(self.get_parameter(
            "output_directory").value).expanduser().resolve()
        self.frames = {
            "ekf": self.get_parameter("estimate_frame").value,
            "odom": self.get_parameter("odom_frame").value,
            "truth": self.get_parameter("ground_truth_frame").value,
        }
        self.base_frame = self.get_parameter("base_frame").value
        self.lock = Lock()
        self.streams = {}
        self.counts = {}
        self._clear()
        # Use different callback groups so plotting does not stop the recorder.
        self.record_group = MutuallyExclusiveCallbackGroup()
        self.service_group = MutuallyExclusiveCallbackGroup()
        self.subscriptions_ = [
            self.create_subscription(
                PoseWithCovarianceStamped,
                self.get_parameter("estimate_topic").value,
                lambda msg: self._record("ekf", msg),
                qos_profile_sensor_data, callback_group=self.record_group),
            self.create_subscription(
                Odometry, self.get_parameter("odom_topic").value,
                lambda msg: self._record("odom", msg),
                qos_profile_sensor_data, callback_group=self.record_group),
            self.create_subscription(
                Odometry, self.get_parameter("ground_truth_topic").value,
                lambda msg: self._record("truth", msg),
                qos_profile_sensor_data, callback_group=self.record_group),
        ]
        self.save_service = self.create_service(
            Trigger, "~/save", self._save, callback_group=self.service_group)
        self.reset_service = self.create_service(
            Trigger, "~/reset", self._reset, callback_group=self.service_group)
        self.status_service = self.create_service(
            Trigger, "~/status", self._status, callback_group=self.service_group)
        self.get_logger().info(
            "Recording EKF, wheel odometry and simulator ground truth. "
            f"Call ~/save to write a report to {self.output_directory}. "
            "Assuming initial frames coincide; reset recording on simulator restart."
        )

    def _clear(self):
        self.streams = {name: {} for name in ("ekf", "odom", "truth")}
        self.counts = {name: dict(received=0, rejected=0, duplicate=0, evicted=0)
                       for name in self.streams}

    @staticmethod
    def _pose(msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        pose = np.array([p.x, p.y, yaw_from_quaternion([q.x, q.y, q.z, q.w])])
        if not np.all(np.isfinite(pose)):
            raise ValueError("Non-finite planar pose")
        return pose

    def _record(self, name, msg):
        try:
            if msg.header.frame_id.lstrip("/") != self.frames[name].lstrip("/"):
                raise ValueError(f"unexpected frame_id {msg.header.frame_id!r}, "
                                 f"expected {self.frames[name]!r}")
            if name != "ekf" and msg.child_frame_id.lstrip("/") != self.base_frame.lstrip("/"):
                raise ValueError(f"unexpected child_frame_id {msg.child_frame_id!r}, "
                                 f"expected {self.base_frame!r}")
            stamp = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if stamp < 0:
                raise ValueError("Negative timestamp")
            pose = self._pose(msg)
            # Keep invalid covariance for diagnosis; valid poses still contribute
            # to trajectory metrics even if consistency metrics are unavailable.
            value = (pose, planar_covariance(msg.pose.covariance)) if name == "ekf" else pose
        except (ValueError, TypeError) as error:
            with self.lock:
                self.counts[name]["received"] += 1
                self.counts[name]["rejected"] += 1
                rejected = self.counts[name]["rejected"]
            if rejected == 1 or rejected % 1000 == 0:
                self.get_logger().warning(f"Rejected {name} sample: {error}")
            return

        with self.lock:
            stats = self.counts[name]
            stats["received"] += 1
            stream = self.streams[name]
            if stamp in stream:
                stats["duplicate"] += 1
            stream[stamp] = value  # Latest arrival at this timestamp wins.
            if len(stream) > self.max_samples:
                del stream[next(iter(stream))]  # Bounded insertion-order buffer.
                stats["evicted"] += 1
                if stats["evicted"] == 1:
                    self.get_logger().warning(
                        f"{name} buffer full; oldest received samples will be evicted.")

    def _snapshot_counts(self):
        return {name: {**stats, "stored": len(self.streams[name])}
                for name, stats in self.counts.items()}

    def _status(self, request, response):
        del request
        with self.lock:
            counts = self._snapshot_counts()
        response.success = True
        response.message = "; ".join(
            f"{name}: " + ", ".join(f"{key}={value}" for key, value in stats.items())
            for name, stats in counts.items())
        return response

    def _reset(self, request, response):
        del request
        with self.lock:
            self._clear()
        response.success = True
        response.message = "Recording cleared; existing reports are unchanged."
        return response

    def _save(self, request, response):
        del request
        # Arrays are never modified by callbacks; a shallow copy of each
        # dictionary provides a consistent snapshot without blocking recording.
        with self.lock:
            snapshot = {name: stream.copy() for name, stream in self.streams.items()}
            counts = self._snapshot_counts()
        label = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        directory = self.output_directory / f"run_{label}_{uuid4().hex[:8]}"
        try:
            summary = write_report(directory, snapshot["ekf"], snapshot["odom"],
                                   snapshot["truth"], counts, self.max_gap_s)
            n = summary["common_match_count"]
            if n == 0:
                response.success = False
                response.message = f"No common matches; raw streams saved in {directory}"
            else:
                response.success = True
                response.message = (
                    f"Saved {n} matched samples to {directory}; "
                    f"position RMSE: EKF={summary['ekf']['position_rmse_m']:.4f} m, "
                    f"odom={summary['odom']['position_rmse_m']:.4f} m; "
                    f"yaw RMSE: EKF={summary['ekf']['yaw_rmse_deg']:.3f} deg, "
                    f"odom={summary['odom']['yaw_rmse_deg']:.3f} deg."
                )
            self.get_logger().info(response.message)
        except Exception as error:
            response.success = False
            response.message = f"Report failed: {error}. Partial files may exist at {directory}"
            self.get_logger().error(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationEvaluator()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
