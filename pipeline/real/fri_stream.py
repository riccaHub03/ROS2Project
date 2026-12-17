"""Stage ``real_robot_execute``: manda al KUKA iiwa reale, via lbr-stack (FRI), il percorso dei giunti gia' validato in PyBullet.

    percorso validato (graspgen_sim_joint_path.npz, 240 Hz) --> ricampionato a 100 Hz e rallentato --> /lbr/command/joint_position
    --> driver lbr_fri_ros2 --FRI/UDP, 10 ms--> LBRServer (controller KUKA) --> robot;  /lbr/joint_states e /lbr/state tornano indietro.

Le regole sono quelle di ``third_party/medrob_iiwa_kit/examples/move_demo.py`` (provato dal laboratorio):
  * si parte dalla posa MISURATA: il controller tiene l'ultimo comando ricevuto, anche da un programma precedente;
  * passi piccoli: massimo 0.2 rad/s per giunto (--vmax, mai oltre 0.3), partenza e arresto morbidi;
  * ogni punto almeno 10 gradi dentro i limiti dei giunti;
  * si smette di inviare se i joint states si fermano, la sessione FRI esce da COMMANDING_ACTIVE (T1: interruttore di consenso o Start
    rilasciati; AUT: STOP o arresto di emergenza), cambia la modalita' operativa, o comando e misura differiscono di piu' di 0.08 rad;
    quando non si invia nulla il robot resta fermo;
  * in AUT serve --aut, un OK scritto e un conto alla rovescia di 3 s.

In piu' rispetto al kit: il percorso arriva dalla pipeline, quindi l'OK da terminale e' ``MOVE`` (non esiste --yes), i confini tra le
fasi con la pinza (chiudi / apri) fermano il robot e aspettano l'operatore, e il percorso e' rifiutato se non parte dalla posa reale.
ATTENZIONE: la validazione e' solo PyBullet (tavolo, vassoi, auto-collisioni). Gli ostacoli reali non sono noti: persona accanto al
robot, mano sul pulsante di arresto, prima prova in T1 a bassa velocita'.

Run:  python3 -m pipeline.real.fri_stream --path data/outputs/<run>/simulation/graspgen_sim_joint_path.npz --dry-run
"""

from __future__ import annotations

import csv
import logging
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence

import numpy as np

from pipeline.common import paths
from pipeline.common.cli import run_cli, stage_parser
from pipeline.common.report import StageError, StageReport, file_sha256, stage_run

STAGE = "real_robot_execute"
log = logging.getLogger(STAGE)

JOINTS = [f"lbr_A{i}" for i in range(1, 8)]
LIMITS_DEG = np.array([170, 120, 170, 120, 170, 120, 175], float)     # iiwa 7 R800
MARGIN_DEG = 10.0
SOURCE_DT_S = 1.0 / 240.0                     # pipeline.sim.constrained_differential_ik.CONTROL_DT
RATE_HZ = 100.0                               # FRI send period 10 ms
VMAX_DEFAULT, VMAX_CEILING = 0.2, 0.3         # rad/s per joint
MAX_TRACK_ERR = 0.08                          # rad, command vs measurement
STALE_S = 0.25
START_TOL_RAD = 0.03                          # the path must start where the robot is (else an approach move)
APPROACH_MAX_RAD = 0.35                       # largest joint distance an automatic approach may cover
COMMANDING_ACTIVE = 4
SESSION = {0: "IDLE", 1: "MONITORING_WAIT", 2: "MONITORING_READY", 3: "COMMANDING_WAIT", 4: "COMMANDING_ACTIVE"}
MODE = {0: "T1", 1: "T2", 2: "AUT"}
CONFIRM_WORD = "MOVE"
# Pick-and-place phases of pipeline/motion (same order as the keys phase_0 ... phase_8 of the joint path) and what the gripper must do
# AFTER each one. The robot stops there and waits for the operator (the gripper is not driven by FRI).
PHASES = ["Avvicinamento", "Discesa", "Chiusura pinza", "Sollevamento", "Trasferimento", "Deposito", "Apertura pinza", "Risalita",
          "Rientro"]
GRIPPER_AFTER = {"Avvicinamento": "open", "Chiusura pinza": "close", "Apertura pinza": "open"}


# ------------------------------------------------------------------------------------------------ pure logic
@dataclass
class Segment:
    label: str
    q: np.ndarray                              # (N, 7) at RATE_HZ
    gripper_after: Optional[str] = None
    duration_s: float = field(init=False)

    def __post_init__(self):
        self.duration_s = (len(self.q) - 1) / RATE_HZ


def load_phases(npz_path: str) -> List[np.ndarray]:
    """phase_0 ... phase_n of graspgen_sim_joint_path.npz, in order, each (N, 7) in radians."""
    data = np.load(npz_path)
    names = sorted((k for k in data.files if k.startswith("phase_")), key=lambda k: int(k.split("_")[1]))
    if not names:
        raise StageError(STAGE, f"{npz_path} has no phase_N arrays: not a graspgen_sim_joint_path.npz")
    phases = [np.asarray(data[k], float) for k in names]
    for name, q in zip(names, phases):
        if q.ndim != 2 or q.shape[1] != 7 or len(q) < 2 or not np.isfinite(q).all():
            raise StageError(STAGE, f"{name} must be a finite (N>=2, 7) joint path, got {q.shape}")
    return phases


def max_speed(q: np.ndarray, dt: float) -> float:
    return float(np.max(np.abs(np.diff(q, axis=0))) / dt) if len(q) > 1 else 0.0


def resample(q: np.ndarray, source_dt: float = SOURCE_DT_S, vmax: float = VMAX_DEFAULT, rate_hz: float = RATE_HZ) -> np.ndarray:
    """Same path, slowed down if needed so that no joint exceeds ``vmax``, sampled every 1/rate_hz seconds (linear interpolation).

    Slowing is a uniform time stretch, so the shape of the path (and its validated collision-free geometry) does not change.
    """
    stretch = max(1.0, max_speed(q, source_dt) / vmax)
    t_end = (len(q) - 1) * source_dt * stretch
    n = max(2, int(math.ceil(t_end * rate_hz)) + 1)
    t_new = np.linspace(0.0, t_end, n)
    t_src = np.arange(len(q)) * source_dt * stretch
    return np.column_stack([np.interp(t_new, t_src, q[:, j]) for j in range(7)])


def approach(q_from: np.ndarray, q_to: np.ndarray, vmax: float, rate_hz: float = RATE_HZ) -> np.ndarray:
    """Cosine move in joint space (zero speed at both ends); peak speed = pi/2 * distance / duration, like move_demo.py."""
    distance = float(np.max(np.abs(q_to - q_from)))
    duration = max(1.0, math.pi / 2 * distance / vmax)
    n = max(2, int(math.ceil(duration * rate_hz)) + 1)
    s = 0.5 * (1 - np.cos(np.pi * np.linspace(0.0, 1.0, n)))
    return q_from[None, :] + s[:, None] * (q_to - q_from)[None, :]


def limit_problems(q: np.ndarray, label: str) -> List[str]:
    lim = np.radians(LIMITS_DEG - MARGIN_DEG)
    bad = np.where(np.max(np.abs(q), axis=0) > lim)[0]
    return [f"{label}: A{j + 1} reaches {np.degrees(np.max(np.abs(q[:, j]))):.0f} deg, within {MARGIN_DEG:.0f} deg of its limit "
            f"({LIMITS_DEG[j]:.0f})" for j in bad]


def build_plan(q_now: np.ndarray, phases: Sequence[np.ndarray], *, vmax: float = VMAX_DEFAULT,
               labels: Optional[Sequence[str]] = None, gripper_after: Optional[Dict[str, str]] = None,
               start_tol: float = START_TOL_RAD, approach_max: float = APPROACH_MAX_RAD) -> List[Segment]:
    """The segments to stream: [approach from the measured pose,] then every phase, retimed. Raises if it cannot be done safely."""
    if not 0 < vmax <= VMAX_CEILING:
        raise StageError(STAGE, f"--vmax must be in (0, {VMAX_CEILING}] rad/s")
    names = list(labels or (PHASES if len(phases) == len(PHASES) else [f"fase {i + 1}" for i in range(len(phases))]))
    events = GRIPPER_AFTER if gripper_after is None else gripper_after
    segments: List[Segment] = []
    gap = float(np.max(np.abs(phases[0][0] - q_now)))
    if gap > approach_max:
        raise StageError(STAGE, f"the robot is {np.degrees(gap):.0f} deg (largest joint) away from where the path starts: move it near "
                                "the start pose first (T1 jog), or replan from its real pose")
    if gap > start_tol:
        segments.append(Segment("Avvicinamento alla posa di partenza", approach(q_now, phases[0][0], vmax)))
    for name, q in zip(names, phases):
        segments.append(Segment(name, resample(q, vmax=vmax), events.get(name)))
    problems = [p for s in segments for p in limit_problems(s.q, s.label)]
    if problems:
        raise StageError(STAGE, "refused: " + "; ".join(problems))
    return segments


def guard(now: float, *, q_meas: Optional[np.ndarray], q_time: float, session: Optional[int], mode: Optional[int],
          start_mode: Optional[int], q_cmd: np.ndarray, state_fresh: bool, stale_s: float = STALE_S,
          max_track_err: float = MAX_TRACK_ERR) -> Optional[str]:
    """Reason to STOP sending (None = fine). The same conditions as move_demo.py, in one testable function."""
    if q_meas is None or now - q_time > stale_s:
        return "joint states stopped (driver stopped, or FRI left COMMANDING_ACTIVE)"
    if start_mode is not None and not state_fresh:          # started with FRI state: losing it means session and mode are unchecked
        return "/lbr/state stopped: FRI session and operating mode can no longer be checked"
    if state_fresh and session != COMMANDING_ACTIVE:
        return (f"FRI session {SESSION.get(session, session)}: enabling switch or Start released (T1), STOP key or emergency stop (AUT)?")
    if start_mode is not None and state_fresh and mode != start_mode:
        return f"operating mode changed {MODE.get(start_mode)} -> {MODE.get(mode, mode)}"
    err = float(np.max(np.abs(q_cmd - q_meas)))
    if err > max_track_err:
        return f"commanded and measured differ by {err:.3f} rad"
    return None


def describe(segments: Sequence[Segment], q_now: np.ndarray) -> List[str]:
    lines = ["start pose (deg): " + " ".join(f"{v:7.1f}" for v in np.degrees(q_now))]
    for s in segments:
        lines.append(f"  -> {s.label:<38} {s.duration_s:6.1f} s  max {max_speed(s.q, 1 / RATE_HZ):.2f} rad/s"
                     + (f"  then GRIPPER {s.gripper_after.upper()} (operator)" if s.gripper_after else ""))
    lines.append(f"total {sum(s.duration_s for s in segments):.0f} s")
    return lines


# ------------------------------------------------------------------------------------------------ ROS 2 (only when streaming)
def _import_ros():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from lbr_fri_idl.msg import LBRJointPositionCommand, LBRState
    except ImportError as exc:
        raise StageError(STAGE, f"ROS 2 / lbr_fri_idl not available ({exc}): `source scripts/container/robot_env.sh` inside the container "
                                "(see docs/robot-reale-fri.md)") from exc
    return rclpy, Node, JointState, LBRJointPositionCommand, LBRState


class Robot:
    """Thin ROS 2 wrapper: measured joints, FRI state, and the streaming of one segment under the guard."""

    def __init__(self, rate_hz: float = RATE_HZ):
        self.rclpy, Node, JointState, self.Command, LBRState = _import_ros()
        if not self.rclpy.ok():
            self.rclpy.init()
        self.node = self.rclpy.create_node("pipeline_fri_stream")
        self.q: Optional[np.ndarray] = None
        self.q_time = 0.0
        self.session: Optional[int] = None
        self.mode: Optional[int] = None
        self.state_time = 0.0
        self.rate_hz = rate_hz
        self.start_mode: Optional[int] = None
        self.node.create_subscription(JointState, "/lbr/joint_states", self._on_joints, 10)
        self.node.create_subscription(LBRState, "/lbr/state", self._on_state, 10)
        self.pub = self.node.create_publisher(self.Command, "/lbr/command/joint_position", 1)
        self.log: List[list] = []

    def _on_joints(self, msg) -> None:
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in JOINTS):
            self.q = np.array([msg.position[idx[n]] for n in JOINTS])
            self.q_time = time.monotonic()

    def _on_state(self, msg) -> None:
        self.session, self.mode, self.state_time = int(msg.session_state), int(msg.operation_mode), time.monotonic()

    def spin_until(self, cond: Callable[[], bool], timeout: float) -> bool:
        end = time.monotonic() + timeout
        while self.rclpy.ok() and time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
            if cond():
                return True
        return False

    def has_fri_state(self) -> bool:
        return self.session is not None and time.monotonic() - self.state_time < STALE_S

    def stream(self, segment: Segment) -> Optional[str]:
        """Send the segment at ``rate_hz``; returns None when finished, or the reason it stopped (nothing more is sent after a stop)."""
        period = 1.0 / self.rate_hz
        # After a long wait at the terminal (MOVE, gripper) the callbacks are behind: read fresh joints (and state) before the first command.
        since = time.monotonic()
        self.spin_until(lambda: self.q_time > since and (self.start_mode is None or self.state_time > since), 1.0)
        t0 = time.monotonic()
        for k, q_cmd in enumerate(segment.q):
            target = t0 + k * period
            while True:
                self.rclpy.spin_once(self.node, timeout_sec=0.0)
                now = time.monotonic()
                if now >= target:
                    break
                time.sleep(min(0.002, target - now))
            why = guard(now, q_meas=self.q, q_time=self.q_time, session=self.session, mode=self.mode, start_mode=self.start_mode,
                        q_cmd=q_cmd, state_fresh=self.has_fri_state())
            if why:
                return why
            self.pub.publish(self.Command(joint_position=[float(v) for v in q_cmd]))
            self.log.append([now, segment.label] + list(q_cmd) + list(self.q))
        return None

    def close(self) -> None:
        self.node.destroy_node()


# ------------------------------------------------------------------------------------------------ stage
def run(*, path: str, vmax: float = VMAX_DEFAULT, dry_run: bool = False, aut: bool = False, wait_s: float = 120.0,
        mock_hardware: bool = False, out_dir: Optional[str] = None, report_path: Optional[str] = None,
        ask: Optional[Callable[[str], str]] = None, robot_factory=Robot) -> StageReport:
    out = paths.output_dir(out_dir)
    ask = ask or input
    with stage_run(STAGE, paths.output_report(report_path, "real_robot_execute.json", out),
                   inputs={"joint_path": path}, logger=log) as report:
        phases = load_phases(path)
        report.data = {"dry_run": dry_run, "joint_path_sha256": file_sha256(path), "vmax_rad_s": vmax, "confirmed": False,
                       "segments_done": [], "fault": None,
                       "validation_scope": "PyBullet only: table, trays and self-collisions; real obstacles unknown"}
        robot = None if dry_run else robot_factory()
        try:
            if robot is not None:
                print("waiting for /lbr/joint_states ...")
                if not robot.spin_until(lambda: robot.q is not None, 20.0):
                    raise StageError(STAGE, "no joint states: is the driver running (and LBRServer started on the smartPAD)?")
                robot.spin_until(robot.has_fri_state, 3.0)
                q_now = robot.q.copy()
                if robot.has_fri_state():
                    if robot.session != COMMANDING_ACTIVE and not robot.spin_until(lambda: robot.session == COMMANDING_ACTIVE, wait_s):
                        raise StageError(STAGE, "not COMMANDING_ACTIVE: start LBRServer (T1: hold the enabling switch + Start)")
                    in_aut = robot.mode not in (0, 1)
                    if in_aut and not aut:
                        raise StageError(STAGE, f"the robot is in {MODE.get(robot.mode, robot.mode)}: it would move without the "
                                                "enabling switch. Use T1, or add --aut (typed OK and 3 s countdown)")
                    robot.start_mode = robot.mode
                elif mock_hardware:
                    in_aut = False
                    print("note: no /lbr/state (--mock-hardware): FRI session and T1/AUT mode not checked")
                else:
                    raise StageError(STAGE, "no /lbr/state: FRI session and T1/AUT mode cannot be checked, the robot was not moved. "
                                            "Real robot: is lbr_state_broadcaster active (ros2 control list_controllers)? "
                                            "lbr-stack mock hardware: add --mock-hardware")
            else:
                q_now = phases[0][0].copy()                                   # dry run: pretend the robot is at the path start
            segments = build_plan(q_now, phases, vmax=vmax)
            for line in describe(segments, q_now):
                print(line)
            report.data["segments"] = [{"label": s.label, "duration_s": round(s.duration_s, 2), "samples": len(s.q),
                                        "gripper_after": s.gripper_after} for s in segments]
            if dry_run:
                print("DRY RUN: nothing was sent to the robot.")
                return report
            if in_aut:
                print("\n*** AUT: the robot will move WITHOUT the enabling switch: nobody within reach, emergency stop at hand ***")
            else:
                print("\nT1: keep holding the enabling switch and Start until 'done'. Clear 40 cm around the arm.")
            if ask(f"Type {CONFIRM_WORD} to start, anything else aborts: ").strip() != CONFIRM_WORD:
                raise StageError(STAGE, "aborted by the operator: the robot was not moved")
            if in_aut:
                for k in (3, 2, 1):
                    print(f"    starting in {k} s (Ctrl-C cancels)", flush=True)
                    time.sleep(1.0)
                robot.spin_until(lambda: False, 0.2)
                if robot.session != COMMANDING_ACTIVE or np.max(np.abs(robot.q - q_now)) > 0.01:
                    raise StageError(STAGE, "the robot state changed during the countdown: not started")
            report.data["confirmed"] = True
            for segment in segments:
                try:
                    why = robot.stream(segment)
                except KeyboardInterrupt:
                    why = "Ctrl-C"
                if why:
                    report.data["fault"] = why
                    raise StageError(STAGE, f"STOPPED in '{segment.label}': {why}. Nothing more is sent: the robot holds still")
                report.data["segments_done"].append(segment.label)
                print(f"  reached {segment.label}")
                if segment.gripper_after:
                    ask(f"  >> GRIPPER: {segment.gripper_after.upper()} it now, then press Enter to continue ")
            print("done")
        finally:
            if robot is not None:
                if robot.log:
                    out_csv = out / time.strftime("real_robot_execute_%Y%m%d_%H%M%S.csv")
                    t0 = robot.log[0][0]
                    with out_csv.open("w", newline="") as fh:
                        w = csv.writer(fh)
                        w.writerow(["t_s", "segment"] + [f"cmd_A{i}" for i in range(1, 8)] + [f"meas_A{i}" for i in range(1, 8)])
                        for row in robot.log:
                            w.writerow([f"{row[0] - t0:.3f}", row[1]] + [f"{v:.6f}" for v in row[2:]])
                    report.artifacts["log_csv"] = str(out_csv)
                robot.close()
    return report


def main(argv: Optional[List[str]] = None) -> int:
    parser = stage_parser(__doc__.splitlines()[0], config=False)
    parser.add_argument("--path", required=True, help="graspgen_sim_joint_path.npz validated by the PyBullet simulation stage")
    parser.add_argument("--vmax", type=float, default=VMAX_DEFAULT, help=f"max joint speed [rad/s], at most {VMAX_CEILING}")
    parser.add_argument("--dry-run", action="store_true", help="show the plan and the checks, no ROS, nothing sent")
    parser.add_argument("--aut", action="store_true", help="allow motion in AUT (no enabling switch): typed OK + 3 s countdown")
    parser.add_argument("--wait", type=float, default=120.0, dest="wait_s", help="seconds to wait for COMMANDING_ACTIVE")
    parser.add_argument("--mock-hardware", action="store_true",
                        help="lbr-stack mock.launch.py (no /lbr/state): allow running without FRI session/mode checks")
    return run_cli(parser, lambda a: run(path=a.path, vmax=a.vmax, dry_run=a.dry_run, aut=a.aut, wait_s=a.wait_s,
                                         mock_hardware=a.mock_hardware, out_dir=a.out_dir, report_path=a.report), argv)


if __name__ == "__main__":
    raise SystemExit(main())
