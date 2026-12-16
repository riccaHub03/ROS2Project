#!/usr/bin/env python3
"""Record the hover demo from the running D456 node (colour + aligned depth), without touching the camera itself.

The camera is owned by d456_sam3.launch.py, so this only listens to its topics (best effort: a slow disk never slows
the camera or the demo) and writes compressed frames:

    <out>/color_000000.jpg ...      colour, JPEG quality 95
    <out>/depth_000000.png ...      aligned depth, 16-bit PNG, millimetres
    <out>/frames_color.csv, frames_depth.csv   index, camera time stamp (ns), wall clock
    <out>/joints.csv                /lbr/joint_states (stamp, 7 positions in rad)
    <out>/sam3/mask_000000.png + events.jsonl   SAM3 masks and prompt changes
    <out>/camera.yaml               intrinsics (same keys as the recorded clips)

    python3 demo_hover/record_ros.py <out dir> [--max-seconds 900]
Stop: Ctrl-C, SIGTERM, or create the file <out>/STOP. It also stops when the disk has less than --min-free-gb left.
People may be in view: keep the output on this computer.
"""
from __future__ import annotations

import argparse
import json
import queue
import shutil
import signal
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calib.rosio import image_to_numpy  # noqa: E402


def stamp_ns(header) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


class Recorder(Node):
    def __init__(self, out: Path, ns: str):
        super().__init__("hover_recorder")
        self.out = out
        (out / "sam3").mkdir(parents=True, exist_ok=True)
        self.q: queue.Queue = queue.Queue(maxsize=90)
        self.n = dict(color=0, depth=0, mask=0, joints=0, dropped=0)
        self.lock = threading.Lock()
        self.files = {k: (out / f"frames_{k}.csv").open("w", buffering=1) for k in ("color", "depth")}
        for f in self.files.values():
            f.write("index,stamp_ns,wall_time\n")
        self.joints = (out / "joints.csv").open("w", buffering=1)
        self.joints.write("stamp_ns,wall_time,names,q1,q2,q3,q4,q5,q6,q7\n")
        self.events = (out / "sam3" / "events.jsonl").open("w", buffering=1)
        self.have_info = False
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Image, f"{ns}/color/image_raw", lambda m: self.put("color", m), best)
        self.create_subscription(Image, f"{ns}/aligned_depth_to_color/image_raw", lambda m: self.put("depth", m), best)
        self.create_subscription(CameraInfo, f"{ns}/color/camera_info", self.on_info, best)
        self.create_subscription(JointState, "/lbr/joint_states", self.on_joints, best)
        self.create_subscription(Image, "/sam3/mask", lambda m: self.put("mask", m), 5)
        self.create_subscription(String, "/sam3/active_prompt", self.on_prompt, latched)
        self.workers = [threading.Thread(target=self.work, daemon=True) for _ in range(3)]
        for w in self.workers:
            w.start()

    def put(self, kind: str, msg) -> None:
        with self.lock:
            idx = self.n[kind]
            self.n[kind] += 1
        try:
            self.q.put_nowait((kind, idx, msg, time.time()))
        except queue.Full:
            with self.lock:
                self.n["dropped"] += 1

    def work(self) -> None:
        while True:
            item = self.q.get()
            if item is None:
                return
            kind, idx, msg, wall = item
            try:
                img = image_to_numpy(msg)
                if kind == "color":
                    cv2.imwrite(str(self.out / f"color_{idx:06d}.jpg"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR),
                                [cv2.IMWRITE_JPEG_QUALITY, 95])
                elif kind == "depth":
                    cv2.imwrite(str(self.out / f"depth_{idx:06d}.png"), img, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                else:
                    cv2.imwrite(str(self.out / "sam3" / f"mask_{idx:06d}.png"), img)
                    self.events.write(json.dumps(dict(event="mask", index=idx, stamp_ns=stamp_ns(msg.header),
                                                      frame_id=msg.header.frame_id, wall_time=wall)) + "\n")
                    continue
                self.files[kind].write(f"{idx},{stamp_ns(msg.header)},{wall:.6f}\n")
            except Exception as e:  # one bad frame must not end the recording
                self.get_logger().warning(f"{kind} {idx}: {e}")

    def on_info(self, msg: CameraInfo) -> None:
        if self.have_info:
            return
        self.have_info = True
        k = dict(fu=float(msg.k[0]), fv=float(msg.k[4]), ppu=float(msg.k[2]), ppv=float(msg.k[5]),
                 width=int(msg.width), height=int(msg.height))
        (self.out / "camera.yaml").write_text(yaml.safe_dump(dict(
            intrinsics_color=k, intrinsics_depth=k,
            distortion_color=dict(model=str(msg.distortion_model), coeffs=[float(v) for v in msg.d]),
            depth_aligned_to_color=True, depth_unit_m=0.001, frame_id=msg.header.frame_id,
            source="ROS topics of d456_sam3.launch.py (record_ros.py)"), sort_keys=False))

    def on_joints(self, msg: JointState) -> None:
        order = np.argsort(msg.name)            # lbr_A1 .. lbr_A7
        q = [msg.position[i] for i in order]
        self.joints.write(f"{stamp_ns(msg.header)},{time.time():.6f},{'|'.join(msg.name[i] for i in order)},"
                          + ",".join(f"{v:.6f}" for v in q) + "\n")
        self.n["joints"] += 1

    def on_prompt(self, msg: String) -> None:
        self.events.write(json.dumps(dict(event="prompt", prompt=msg.data, wall_time=time.time())) + "\n")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--ns", default="/camera/camera")
    ap.add_argument("--max-seconds", type=float, default=900.0)
    ap.add_argument("--min-free-gb", type=float, default=6.0)
    a = ap.parse_args()
    out = Path(a.out)
    if out.exists() and any(out.iterdir()):
        sys.exit(f"{out} is not empty: choose a new folder")
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    rec = Recorder(out, a.ns)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(rec)
    threading.Thread(target=ex.spin, daemon=True).start()
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    t0 = time.time()
    why = "max seconds"
    print(f"REC start {time.strftime('%H:%M:%S')} -> {out}", flush=True)
    while time.time() - t0 < a.max_seconds:
        if stop.wait(5.0):
            why = "signal"
            break
        if (out / "STOP").exists():
            why = "STOP file"
            break
        free = shutil.disk_usage(out).free / 1e9
        n = dict(rec.n)
        print(f"REC {time.time() - t0:5.0f} s  colour {n['color']}  depth {n['depth']}  masks {n['mask']}  "
              f"joints {n['joints']}  dropped {n['dropped']}  queue {rec.q.qsize()}  free {free:.1f} GB", flush=True)
        if free < a.min_free_gb:
            why = f"disk below {a.min_free_gb} GB"
            break
    ex.shutdown(timeout_sec=1.0)
    while not rec.q.empty():          # let the writers finish what is queued
        time.sleep(0.1)
    for _ in rec.workers:
        rec.q.put(None)
    for w in rec.workers:
        w.join(timeout=5.0)
    dur = time.time() - t0
    (out / "recording.json").write_text(json.dumps(dict(
        started=time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t0)), seconds=round(dur, 1), stopped_by=why,
        counts=rec.n), indent=1))
    print(f"REC done {time.strftime('%H:%M:%S')} ({why}): {dur:.0f} s, {rec.n}", flush=True)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
