#!/usr/bin/env python3
"""AegisPNT: dependency-free multi-antenna GNSS integrity demonstrator.

This is a defensive monitoring prototype, not a certified navigation system.
The live input is JSON Lines; see README.md for the schema. Position geometry
uses a flat-grid approximation near 55 degrees north, not a geodesic model.
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

LAT_METERS_PER_DEG = 111_320.0
LON_METERS_PER_DEG_55N = 63_800.0


@dataclass
class NodeTelemetry:
    node_id: str
    lat: float
    lon: float
    cn0_dbhz: float = 39.0
    osnma_state: str = "ok"  # simulated/input states: ok, pending, fail
    sas_verified: Optional[bool] = True


@dataclass
class Epoch:
    timestamp_sec: float
    speed_mps: float
    heading_deg: float
    nodes: List[NodeTelemetry]


@dataclass
class SpoofBubble:
    center_lat: float
    center_lon: float
    radius_m: float
    alerted_nodes: List[str]
    at_risk_nodes: List[str]
    updated_at: float


@dataclass
class PhaseConfig:
    geometry: bool = True
    cn0: bool = True
    authentication: bool = True
    motion: bool = True
    bubble: bool = True


@dataclass
class AppConfig:
    node_ids: List[str]
    baseline_mode: str = "auto"
    baselines_m: Dict[Tuple[str, str], float] = field(default_factory=dict)
    calibration_epochs: int = 5
    tolerance_m: float = 2.5
    phases: PhaseConfig = field(default_factory=PhaseConfig)
    cn0_spike_db: float = 8.0
    cn0_drop_db: float = -8.0
    cn0_ewma_alpha: float = 0.25
    motion_tolerance_m: float = 35.0
    bubble_radius_m: float = 15_000.0
    mode: str = "demo"


@dataclass
class EpochReport:
    epoch: int
    state: str
    risk: float
    output_lat: float
    output_lon: float
    phase_results: List[str]
    bubble: Optional[SpoofBubble]


def distance_m(a: NodeTelemetry, b: NodeTelemetry) -> float:
    """Approximate local planar distance at about 55°N (Baltic region)."""
    dx = (a.lon - b.lon) * LON_METERS_PER_DEG_55N
    dy = (a.lat - b.lat) * LAT_METERS_PER_DEG
    return math.hypot(dx, dy)


def offset_position(lat: float, lon: float, north_m: float, east_m: float = 0.0) -> Tuple[float, float]:
    return lat + north_m / LAT_METERS_PER_DEG, lon + east_m / LON_METERS_PER_DEG_55N


def project_motion(lat: float, lon: float, speed_mps: float, heading_deg: float,
                   dt_sec: float) -> Tuple[float, float]:
    """Simple dead reckoning: heading is degrees clockwise from north."""
    if dt_sec <= 0:
        return lat, lon
    angle = math.radians(heading_deg)
    return offset_position(lat, lon, speed_mps * math.cos(angle) * dt_sec,
                           speed_mps * math.sin(angle) * dt_sec)


class VerificationEngine:
    """Evaluates geometry, signal quality, auth, motion and risk-zone phases."""

    def __init__(self, config: AppConfig):
        self.config = config
        self.pairs = list(itertools.combinations(config.node_ids, 2))
        self.baselines = dict(config.baselines_m) if config.baseline_mode == "manual" else {}
        self.calibration: Dict[Tuple[str, str], List[float]] = {p: [] for p in self.pairs}
        self.calibrated = config.baseline_mode == "manual" or not self.pairs
        self.cn0_ewma: Dict[str, float] = {}
        self.last_verified: Optional[Tuple[float, float]] = None
        self.last_verified_time: Optional[float] = None
        self.bubble: Optional[SpoofBubble] = None
        self.epoch_number = 0

    def evaluate(self, epoch: Epoch) -> EpochReport:
        self.epoch_number += 1
        cfg = self.config
        by_id = {node.node_id: node for node in epoch.nodes}
        phase: List[str] = []
        risk = 0.0
        reasons: List[str] = []
        trusted = True

        # Phase 3: auth is checked before learning, so failed/pending epochs do not
        # silently become trusted geometry baselines.
        auth_failed: List[str] = []
        auth_pending: List[str] = []
        if cfg.phases.authentication:
            for node in epoch.nodes:
                state = node.osnma_state.lower()
                if state == "fail" or node.sas_verified is False:
                    auth_failed.append(node.node_id)
                if state == "pending":
                    auth_pending.append(node.node_id)
            if auth_failed:
                risk += 0.55
                trusted = False
                phase.append("AUTH FAIL: " + ", ".join(auth_failed))
                reasons.append("authentication failure")
            elif auth_pending:
                risk += 0.12
                trusted = False
                phase.append("AUTH PENDING: " + ", ".join(auth_pending))
            else:
                phase.append("AUTH OK (OSNMA/SAS)")

        # Phase 1: baseline calibration or rigid-body geometry comparison.
        geometry_bad = False
        geometry_alert_nodes: set[str] = set()
        if cfg.phases.geometry:
            if not self.calibrated and trusted:
                for pair in self.pairs:
                    if pair[0] in by_id and pair[1] in by_id:
                        self.calibration[pair].append(distance_m(by_id[pair[0]], by_id[pair[1]]))
                ready = all(len(self.calibration[p]) >= cfg.calibration_epochs for p in self.pairs)
                if ready:
                    for pair, samples in self.calibration.items():
                        ordered = sorted(samples)
                        self.baselines[pair] = ordered[len(ordered) // 2]
                    self.calibrated = True
                    phase.append("GEOMETRY calibrated (median baselines locked)")
                else:
                    phase.append(f"GEOMETRY calibrating ({min((len(v) for v in self.calibration.values()), default=0)}/{cfg.calibration_epochs})")
            elif not self.calibrated:
                phase.append("GEOMETRY waiting for clean calibration epochs")
            else:
                residuals: List[str] = []
                for pair, expected in self.baselines.items():
                    if pair[0] not in by_id or pair[1] not in by_id:
                        continue
                    observed = distance_m(by_id[pair[0]], by_id[pair[1]])
                    error = abs(observed - expected)
                    collapsed = expected > cfg.tolerance_m and observed < 0.5
                    if error > cfg.tolerance_m or collapsed:
                        geometry_bad = True
                        geometry_alert_nodes.update(pair)
                        residuals.append(f"{pair[0]}-{pair[1]} {observed:.1f}m vs {expected:.1f}m")
                if geometry_bad:
                    risk += 0.45
                    trusted = False
                    phase.append("GEOMETRY ALERT: " + "; ".join(residuals))
                    reasons.append("baseline mismatch/collapse")
                elif self.baselines:
                    phase.append("GEOMETRY OK (within tolerance)")
                else:
                    phase.append("GEOMETRY: no baselines configured")

        # Phase 2: EWMA C/N0 changes; one-node drops are reported as local
        # multipath-like behavior, synchronized multi-node rises increase risk.
        spikes: List[str] = []
        drops: List[str] = []
        if cfg.phases.cn0:
            for node in epoch.nodes:
                previous = self.cn0_ewma.get(node.node_id)
                if previous is not None:
                    delta = node.cn0_dbhz - previous
                    if delta > cfg.cn0_spike_db:
                        spikes.append(node.node_id)
                    elif delta < cfg.cn0_drop_db:
                        drops.append(node.node_id)
                self.cn0_ewma[node.node_id] = (node.cn0_dbhz if previous is None else
                    cfg.cn0_ewma_alpha * node.cn0_dbhz + (1.0 - cfg.cn0_ewma_alpha) * previous)
            quorum = max(2, (len(epoch.nodes) + 1) // 2)
            if len(spikes) >= quorum:
                risk += 0.30
                trusted = False
                phase.append("C/N0 synchronized spike: " + ", ".join(spikes))
                reasons.append("synchronized signal-power spike")
            elif drops:
                phase.append("C/N0 single/local drop (multipath-like): " + ", ".join(drops))
            else:
                phase.append("C/N0 OK")

        # Phase 4: compare GNSS movement to the speed/heading projection. When
        # untrusted, report the dead-reckoned position from the last trusted fix.
        anchor = epoch.nodes[0] if epoch.nodes else None
        dr_position: Optional[Tuple[float, float]] = None
        if cfg.phases.motion and anchor:
            if self.last_verified is not None and self.last_verified_time is not None:
                dt = max(0.0, epoch.timestamp_sec - self.last_verified_time)
                dr_position = project_motion(*self.last_verified, epoch.speed_mps,
                                             epoch.heading_deg, dt)
                displacement = distance_m(
                    NodeTelemetry("dr", dr_position[0], dr_position[1]), anchor)
                if displacement > cfg.motion_tolerance_m:
                    risk += 0.20
                    trusted = False
                    phase.append(f"MOTION divergence {displacement:.1f}m (limit {cfg.motion_tolerance_m:.1f}m)")
                    reasons.append("motion cross-check divergence")
                else:
                    phase.append(f"MOTION OK ({displacement:.1f}m from projection)")
            else:
                phase.append("MOTION baseline pending (first trusted fix)")
        elif cfg.phases.motion:
            phase.append("MOTION unavailable (no telemetry nodes)")

        risk = min(1.0, round(risk, 3))
        alert = risk >= 0.40
        if alert:
            state = "SPOOF ALERT"
            if cfg.phases.bubble and epoch.nodes:
                selected = [n for n in epoch.nodes if n.node_id in geometry_alert_nodes]
                if not selected:
                    selected = epoch.nodes
                center_lat = sum(n.lat for n in selected) / len(selected)
                center_lon = sum(n.lon for n in selected) / len(selected)
                selected_ids = {n.node_id for n in selected}
                at_risk = [n.node_id for n in epoch.nodes if n.node_id not in selected_ids and
                           distance_m(NodeTelemetry("center", center_lat, center_lon), n) <= cfg.bubble_radius_m]
                self.bubble = SpoofBubble(center_lat, center_lon, cfg.bubble_radius_m,
                                          [n.node_id for n in selected], at_risk, epoch.timestamp_sec)
                phase.append(f"BUBBLE active r={cfg.bubble_radius_m:.0f}m; at-risk={at_risk or 'none'}")
            output = dr_position or ((self.last_verified or (anchor.lat, anchor.lon)) if anchor else (0.0, 0.0))
        else:
            if auth_pending:
                state = "AUTH PENDING"
            elif drops and not geometry_bad:
                state = "MULTIPATH / DEGRADED"
            elif not self.calibrated and cfg.phases.geometry:
                state = "CALIBRATING"
            else:
                state = "NOMINAL"
            if anchor and trusted:
                self.last_verified = (anchor.lat, anchor.lon)
                self.last_verified_time = epoch.timestamp_sec
            output = ((anchor.lat, anchor.lon) if anchor and trusted else
                      (dr_position or self.last_verified or ((anchor.lat, anchor.lon) if anchor else (0.0, 0.0))))
            if cfg.phases.bubble and self.bubble and epoch.timestamp_sec - self.bubble.updated_at > 120:
                self.bubble = None

        return EpochReport(self.epoch_number, state, risk, output[0], output[1], phase, self.bubble)


def print_report(report: EpochReport) -> None:
    bubble = "none"
    if report.bubble:
        bubble = (f"center=({report.bubble.center_lat:.6f}, {report.bubble.center_lon:.6f}), "
                  f"r={report.bubble.radius_m:.0f}m, alerted={report.bubble.alerted_nodes}, "
                  f"at-risk={report.bubble.at_risk_nodes or 'none'}")
    print(f"\nEpoch {report.epoch:02d} | {report.state:20s} | spoof risk={report.risk:.2f}")
    print(f"  Output position: {report.output_lat:.6f}, {report.output_lon:.6f}")
    for result in report.phase_results:
        print(f"  - {result}")
    print(f"  Spoofing bubble: {bubble}")


def ask(prompt: str, default: str) -> str:
    value = input(f"{prompt} [{default}]: ").strip()
    return value or default


def ask_yes_no(prompt: str, default: bool = True) -> bool:
    marker = "Y/n" if default else "y/N"
    value = input(f"{prompt} ({marker}): ").strip().lower()
    if not value:
        return default
    return value in ("y", "yes", "1", "true")


def setup_wizard(default_mode: str = "demo") -> AppConfig:
    print("\n=== AegisPNT setup wizard ===")
    count = int(ask("Number of antenna nodes (2-4)", "3"))
    count = max(2, min(4, count))
    suggested = ["front", "mid", "rear", "edge4"]
    node_ids = [ask(f"Name for node {i + 1}", suggested[i]) for i in range(count)]
    pairs = list(itertools.combinations(node_ids, 2))
    baseline_mode = ask("Baseline setup: manual or auto", "auto").lower()
    if baseline_mode not in ("manual", "auto"):
        baseline_mode = "auto"
    calibration_epochs = max(1, int(ask("Clean epochs required for median auto-calibration", "5")))
    baselines: Dict[Tuple[str, str], float] = {}
    if baseline_mode == "manual":
        for a, b in pairs:
            baselines[(a, b)] = max(0.0, float(ask(f"Baseline {a}-{b} (meters)", "10")))
    else:
        if ask_yes_no("Provide manual fallback baselines if calibration cannot complete?", False):
            for a, b in pairs:
                baselines[(a, b)] = max(0.0, float(ask(f"Fallback baseline {a}-{b} (meters)", "10")))
    tolerance = max(0.0, float(ask("Acceptable baseline tolerance (meters)", "2.5")))

    phases = PhaseConfig(
        geometry=ask_yes_no("Enable Phase 1: rigid-body geometry", True),
        cn0=ask_yes_no("Enable Phase 2: C/N0 signal quality", True),
        authentication=ask_yes_no("Enable Phase 3: OSNMA/SAS authentication", True),
        motion=ask_yes_no("Enable Phase 4: motion/dead reckoning", True),
        bubble=ask_yes_no("Enable Phase 5: spoofing risk bubble", True),
    )
    spike = max(0.0, float(ask("Synchronized C/N0 spike threshold (+dB-Hz)", "8")))
    drop = min(0.0, float(ask("Single-node C/N0 drop threshold (-dB-Hz)", "-8")))
    mode = ask("Execution mode: demo, custom, or live JSONL", default_mode).lower()
    if mode not in ("demo", "custom", "live"):
        mode = "demo"
    return AppConfig(node_ids, baseline_mode, baselines, calibration_epochs, tolerance,
                     phases, spike, drop, mode=mode)


def make_epoch(config: AppConfig, timestamp: float, north: float, *,
               cn0: Optional[Sequence[float]] = None, auth: str = "ok",
               collapse: bool = False, speed_mps: float = 0.0) -> Epoch:
    """Build deterministic synthetic antenna positions and telemetry for scenarios."""
    origin_lat, origin_lon = 54.90, 23.90
    spacing = 10.0
    nodes: List[NodeTelemetry] = []
    for i, node_id in enumerate(config.node_ids):
        local_north = north if collapse else north + i * spacing
        lat, lon = offset_position(origin_lat, origin_lon, local_north)
        signal = cn0[i] if cn0 and i < len(cn0) else 39.0
        nodes.append(NodeTelemetry(node_id, lat, lon, signal, auth,
                                   False if auth == "fail" else True))
    return Epoch(timestamp, speed_mps, 0.0, nodes)


def run_demo(config: AppConfig) -> None:
    print("\n=== Built-in scenarios: clean calibration → multipath → pending auth → spoof collapse → recovery ===")
    # With custom node count the same scenarios apply; the engine learns the
    # selected layout's pairwise distances during the clean opening epochs.
    start = time.time()
    samples = max(1, config.calibration_epochs)
    for i in range(samples):
        report = VerificationEngineHolder.engine.evaluate(
            make_epoch(config, start + i * 5, i * 2.0))
        print_report(report)
    engine = VerificationEngineHolder.engine
    base = start + samples * 5
    normal_cn0 = [39.0] * len(config.node_ids)
    if config.phases.cn0 and len(config.node_ids) > 1:
        local_drop = normal_cn0.copy()
        local_drop[-1] = 27.0
        print_report(engine.evaluate(make_epoch(config, base, samples * 2.0, cn0=local_drop)))
        base += 5
    if config.phases.authentication:
        print_report(engine.evaluate(make_epoch(config, base, samples * 2.0, auth="pending")))
        base += 5
    if config.phases.geometry or config.phases.authentication:
        spoof_cn0 = [54.0] * len(config.node_ids)
        print_report(engine.evaluate(make_epoch(config, base, samples * 2.0,
                                                cn0=spoof_cn0, auth="fail", collapse=True)))
        base += 5
    print_report(engine.evaluate(make_epoch(config, base, (samples + 1) * 2.0)))


class VerificationEngineHolder:
    """Small holder so the scenario runner can share a single configured engine."""
    engine: VerificationEngine


def run_custom(config: AppConfig) -> None:
    engine = VerificationEngine(config)
    print("\nCustom epoch mode. Enter coordinates and telemetry for each configured node; type q to stop.")
    for node_id in config.node_ids:
        print(f"  {node_id}", end="")
    print("\nEach epoch: timestamp speed_mps heading_deg, then per node: lat lon cn0 osnma(ok/pending/fail) sas(1/0/-)")
    while True:
        try:
            header = input("epoch (or q): ").strip()
            if header.lower() == "q":
                break
            timestamp, speed, heading = map(float, header.split())
            nodes: List[NodeTelemetry] = []
            for node_id in config.node_ids:
                parts = input(f"{node_id}: ").split()
                lat, lon, cn0 = map(float, parts[:3])
                auth = parts[3].lower() if len(parts) > 3 else "ok"
                sas_text = parts[4] if len(parts) > 4 else "1"
                sas = None if sas_text == "-" else sas_text not in ("0", "false", "False")
                nodes.append(NodeTelemetry(node_id, lat, lon, cn0, auth, sas))
            print_report(engine.evaluate(Epoch(timestamp, speed, heading, nodes)))
        except (ValueError, EOFError) as exc:
            if isinstance(exc, EOFError):
                break
            print(f"Invalid epoch input: {exc}. Try again.")


def epoch_from_json(data: dict, expected_ids: Sequence[str]) -> Epoch:
    nodes: List[NodeTelemetry] = []
    for item in data["nodes"]:
        state = str(item.get("osnma_state", "ok")).lower()
        sas_raw = item.get("sas_verified", True)
        sas = None if sas_raw is None else bool(sas_raw)
        nodes.append(NodeTelemetry(str(item["node_id"]), float(item["lat"]),
                                   float(item["lon"]), float(item.get("cn0_dbhz", 39.0)),
                                   state, sas))
    missing = set(expected_ids) - {n.node_id for n in nodes}
    if missing:
        raise ValueError(f"missing configured nodes: {', '.join(sorted(missing))}")
    return Epoch(float(data.get("timestamp_sec", time.time())),
                 float(data.get("speed_mps", 0.0)), float(data.get("heading_deg", 0.0)), nodes)


def run_live(config: AppConfig) -> None:
    """Read trusted-upstream telemetry as JSON Lines from stdin (one epoch/line)."""
    engine = VerificationEngine(config)
    print("Live JSONL mode: reading one epoch per stdin line; Ctrl-D to finish.", file=sys.stderr)
    for line_number, line in enumerate(sys.stdin, 1):
        if not line.strip():
            continue
        try:
            data = json.loads(line)
            print_report(engine.evaluate(epoch_from_json(data, config.node_ids)))
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            print(f"line {line_number}: invalid telemetry: {exc}", file=sys.stderr)


def main() -> None:
    parser = argparse.ArgumentParser(description="AegisPNT multi-antenna GNSS integrity monitor")
    parser.add_argument("--mode", choices=("demo", "custom", "live"), help="execution mode (skips mode prompt)")
    parser.add_argument("--no-wizard", action="store_true", help="use sensible defaults without interactive setup")
    args = parser.parse_args()

    if args.no_wizard:
        config = AppConfig(["front", "mid", "rear"], baseline_mode="auto", mode=args.mode or "demo")
    elif sys.stdin.isatty():
        config = setup_wizard(args.mode or "demo")
    else:
        config = AppConfig(["front", "mid", "rear"], baseline_mode="auto", mode=args.mode or "demo")
    if args.mode:
        config.mode = args.mode

    if config.mode == "demo":
        VerificationEngineHolder.engine = VerificationEngine(config)
        run_demo(config)
    elif config.mode == "custom":
        run_custom(config)
    else:
        run_live(config)


if __name__ == "__main__":
    main()
