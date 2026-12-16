#!/usr/bin/env python3
"""Video of a hover-demo recording (record_ros.py): colour with the SAM3 outline, depth, robot state, typed commands.

    python3 demo_hover/make_hover_video.py <recording>/frames <out.mp4> --ffmpeg <ffmpeg binary>
        [--sessions results/hover_YYYYMMDD] [--first N --last M] [--step K] [--active-only]

1920x1080 H.264. Left: colour 1280x720. Right: depth (0.3-1.2 m) and a state panel. Bottom: the commands typed in
hover_cli (from its session_*.jsonl files) and the joint speed over the whole recording with a cursor.
People may be in view: keep the video on this computer.
"""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 1920, 1080
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
BG, FG, DIM, ACC, OK, WARN = (24, 26, 30), (236, 238, 240), (150, 156, 164), (255, 190, 60), (90, 200, 120), (240, 110, 90)


def font(size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT, size)


def read_frames(path: Path):
    rows = list(csv.DictReader(path.open()))
    return (np.array([int(r["index"]) for r in rows]), np.array([int(r["stamp_ns"]) for r in rows], np.int64),
            np.array([float(r["wall_time"]) for r in rows]))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("frames")
    ap.add_argument("out")
    ap.add_argument("--ffmpeg", required=True)
    ap.add_argument("--sessions", default=None, help="folder with hover_cli session_*.jsonl files")
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--last", type=int, default=-1)
    ap.add_argument("--step", type=int, default=1, help="use every k-th colour frame (the video stays real time)")
    ap.add_argument("--active-only", action="store_true",
                    help="keep only the time around robot motion (--lead s before, --tail s after); all if it never moved")
    ap.add_argument("--lead", type=float, default=12.0)
    ap.add_argument("--tail", type=float, default=6.0)
    a = ap.parse_args()
    fr = Path(a.frames)

    ci, cs, cw = read_frames(fr / "frames_color.csv")
    di, ds, _ = read_frames(fr / "frames_depth.csv")
    keep = np.array([(fr / f"color_{i:06d}.jpg").exists() for i in ci])
    ci, cs, cw = ci[keep], cs[keep], cw[keep]
    sel = slice(a.first, None if a.last < 0 else a.last + 1, a.step)
    ci, cs, cw = ci[sel], cs[sel], cw[sel]
    if len(ci) < 2:
        raise SystemExit("fewer than two colour frames")
    fps = (len(ci) - 1) / max(cw[-1] - cw[0], 1e-6)

    # joints (wall clock: the controller's own clock is years off)
    jt, jq = np.zeros(0), np.zeros((0, 7))
    jp = fr / "joints.csv"
    if jp.exists():
        rows = [r for r in csv.reader(jp.open())][1:]
        rows = [r for r in rows if len(r) == 10]
        if rows:
            jt = np.array([float(r[1]) for r in rows])
            jq = np.degrees(np.array([[float(v) for v in r[3:10]] for r in rows]))
    speed_t, speed = np.zeros(0), np.zeros(0)
    if len(jt) > 30:
        k = 10                                    # 0.1 s at 100 Hz
        speed = np.max(np.abs(jq[k:] - jq[:-k]), axis=1) / np.maximum(jt[k:] - jt[:-k], 1e-3)
        speed_t = 0.5 * (jt[k:] + jt[:-k])

    if a.active_only and len(speed):
        tm = speed_t[speed > 0.5]
        if len(tm):
            k0 = np.searchsorted(tm, cw - a.tail)          # any moving instant in [t - tail, t + lead]
            k1 = np.searchsorted(tm, cw + a.lead)
            act = k1 > k0
            print(f"active-only: {int(act.sum())} of {len(cw)} frames kept", flush=True)
            if act.sum() >= 2:
                span = (len(ci) - 1) / max(cw[-1] - cw[0], 1e-6)
                ci, cs, cw, fps = ci[act], cs[act], cw[act], span
        else:
            print("active-only: the robot never moved in this recording, keeping everything", flush=True)

    # SAM3 masks and prompts
    masks, prompts = [], []
    ev = fr / "sam3" / "events.jsonl"
    if ev.exists():
        for line in ev.open():
            e = json.loads(line)
            if e["event"] == "mask":
                masks.append((e["stamp_ns"], e["index"], e.get("frame_id", "")))
            else:
                prompts.append((e["wall_time"], e["prompt"]))
    mask_stamps = np.array([m[0] for m in masks], np.int64)

    # typed commands (hover_cli writes one line when a command has been handled; "t" is the wall clock HH:MM:SS)
    cmds = []
    day = time.strftime("%Y-%m-%d", time.localtime(cw[0]))
    for sp in sorted(Path(a.sessions).glob("session_*.jsonl")) if a.sessions else []:
        for line in sp.open():
            r = json.loads(line)
            t = time.mktime(time.strptime(f"{day} {r['t']}", "%Y-%m-%d %H:%M:%S"))
            if not cw[0] - 5 <= t <= cw[-1] + 5:
                continue
            ev_name = r.get("event")
            if ev_name == "detect":
                if r.get("executed"):
                    res, col = "hovering above it (planned pose reached)", OK
                elif r.get("refused"):
                    res, col = "refused: " + "; ".join(r["refused"]), WARN
                elif r.get("executed") is False:
                    res, col = "not executed" + (f" ({r['fault']})" if r.get("fault") else ""), WARN
                else:
                    res, col = "planned", DIM
                text = f"{r.get('command', '')}  →  '{r.get('prompt', '')}'  →  {res}"
            elif ev_name in ("back", "up"):
                text, col = f"{ev_name}  →  done", OK
            else:
                text, col = f"{r.get('command', ev_name)}  →  {r.get('why', ev_name)}", WARN
            cmds.append((t, r["t"], text, col))

    f_title, f_big, f_txt, f_small = font(26), font(40), font(24), font(20)
    proc = subprocess.Popen([a.ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
                             "-s", f"{W}x{H}", "-r", f"{fps:.3f}", "-i", "-", "-c:v", "libx264", "-crf", "18",
                             "-preset", "medium", "-pix_fmt", "yuv420p", str(a.out)], stdin=subprocess.PIPE)
    # joint-speed strip (static part), drawn once
    SX, SY, SW, SH = 1300, 760, 580, 250
    strip = np.full((SH, SW, 3), BG[::-1], np.uint8)
    if len(speed):
        xs = ((speed_t - cw[0]) / max(cw[-1] - cw[0], 1e-6) * (SW - 1))
        ok = (xs >= 0) & (xs <= SW - 1)
        top = max(10.0, float(np.percentile(speed[ok], 99.5)) * 1.15) if ok.any() else 10.0
        pts = np.column_stack([xs[ok], SH - 30 - np.clip(speed[ok] / top, 0, 1) * (SH - 60)]).astype(np.int32)
        if len(pts) > 1:
            cv2.polylines(strip, [pts[:: max(1, len(pts) // 4000)]], False, ACC[::-1], 2, cv2.LINE_AA)
        cv2.line(strip, (0, SH - 30), (SW - 1, SH - 30), DIM[::-1], 1)

    last_mask = (None, None)
    for n, (i, stamp, wall) in enumerate(zip(ci, cs, cw)):
        img = cv2.imread(str(fr / f"color_{i:06d}.jpg"))
        if img is None:
            continue
        img = cv2.resize(img, (1280, 720)) if img.shape[:2] != (720, 1280) else img
        # latest SAM3 mask, at most 1.5 s old
        if len(mask_stamps):
            m = int(np.searchsorted(mask_stamps, stamp, side="right")) - 1
            if m >= 0 and stamp - mask_stamps[m] < 1.5e9:
                if last_mask[0] != m:
                    mk = cv2.imread(str(fr / "sam3" / f"mask_{masks[m][1]:06d}.png"), cv2.IMREAD_GRAYSCALE)
                    full = None
                    if mk is not None:
                        fid = masks[m][2]
                        if "#roi=" in fid:
                            x, y, w, h = (int(v) for v in fid.split("#roi=")[1].split(","))
                            full = np.zeros((720, 1280), np.uint8)
                            crop = cv2.resize(mk, (w, h), interpolation=cv2.INTER_NEAREST)
                            full[y:y + h, x:x + w] = crop[: 720 - y, : 1280 - x]
                        else:
                            full = cv2.resize(mk, (1280, 720), interpolation=cv2.INTER_NEAREST)
                    last_mask = (m, full if full is not None else last_mask[1])
                if last_mask[1] is not None:
                    cnt, _ = cv2.findContours((last_mask[1] > 127).astype(np.uint8), cv2.RETR_EXTERNAL,
                                              cv2.CHAIN_APPROX_SIMPLE)
                    cv2.drawContours(img, cnt, -1, (60, 220, 255), 2, cv2.LINE_AA)
        # depth, nearest in time
        dimg = np.zeros((360, 640, 3), np.uint8)
        if len(ds):
            j = int(np.argmin(np.abs(ds - stamp)))
            d = cv2.imread(str(fr / f"depth_{di[j]:06d}.png"), cv2.IMREAD_UNCHANGED)
            if d is not None:
                d = cv2.resize(d, (640, 360), interpolation=cv2.INTER_NEAREST).astype(np.float32) * 0.001
                g = np.clip((d - 0.3) / 0.9, 0, 1)
                dimg = cv2.applyColorMap((255 - g * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
                dimg[d <= 0] = 0
        canvas = np.full((H, W, 3), BG[::-1], np.uint8)
        canvas[:720, :1280] = img
        canvas[:360, 1280:] = dimg
        canvas[SY:SY + SH, SX:SX + SW] = strip
        cx = SX + int((wall - cw[0]) / max(cw[-1] - cw[0], 1e-6) * (SW - 1))
        cv2.line(canvas, (cx, SY), (cx, SY + SH - 30), FG[::-1], 2)

        # robot state at this instant
        q_now, v_now = None, 0.0
        if len(jt):
            k = int(np.searchsorted(jt, wall))
            q_now = jq[min(k, len(jt) - 1)]
        if len(speed_t):
            k = int(np.searchsorted(speed_t, wall))
            v_now = float(speed[min(k, len(speed) - 1)])
        prompt = ""
        for t, p in prompts:
            if t <= wall + 0.5:
                prompt = p

        pil = Image.fromarray(canvas[..., ::-1].copy())
        dr = ImageDraw.Draw(pil)
        dr.text((1300, 372), "Language hover demo · iiwa 7 + D456 + SAM3", font=f_title, fill=FG)
        dr.text((1300, 420), time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(wall))
                + f"   +{wall - cw[0]:5.1f} s", font=f_txt, fill=DIM)
        dr.text((1300, 462), "SAM3 prompt", font=f_small, fill=DIM)
        dr.text((1300, 486), prompt or "–", font=f_big, fill=ACC)
        dr.text((1300, 548), "robot", font=f_small, fill=DIM)
        if q_now is None:
            dr.text((1300, 572), "no joint states", font=f_big, fill=DIM)
        else:
            moving = v_now > 0.5
            dr.text((1300, 572), "MOVING" if moving else "holding", font=f_big, fill=OK if moving else FG)
            dr.text((1520, 588), f"max joint speed {v_now:4.1f} °/s", font=f_txt, fill=DIM)
            dr.text((1300, 640), "A1–A7 (°)  " + "  ".join(f"{v:.1f}" for v in q_now), font=f_small, fill=FG)
        dr.text((1300, 690), "depth 0.3 m (red) – 1.2 m (blue)", font=f_small, fill=DIM)
        dr.text((SX, SY - 34), "fastest joint (°/s) over the recording", font=f_small, fill=DIM)
        dr.text((24, 736), "commands typed at the prompt", font=f_small, fill=DIM)
        shown = [c for c in cmds if c[0] <= wall][-7:]
        for r, (_, hhmmss, text, col) in enumerate(shown):
            y = 772 + r * 42
            dr.text((24, y), hhmmss, font=f_txt, fill=DIM)
            while dr.textlength(text, font=f_txt) > 1120 and len(text) > 10:
                text = text[:-4] + "…"
            dr.text((150, y), text, font=f_txt, fill=col if r == len(shown) - 1 else FG)
        proc.stdin.write(np.asarray(pil)[..., ::-1].tobytes())
        if n % 150 == 0:
            print(f"frame {n}/{len(ci)}", flush=True)
    proc.stdin.close()
    proc.wait()
    print(f"VIDEO done: {a.out} ({len(ci)} frames, {fps:.2f} fps, {(cw[-1] - cw[0]):.0f} s)", flush=True)


if __name__ == "__main__":
    main()
