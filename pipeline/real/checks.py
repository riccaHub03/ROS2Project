"""Controlli prima di una sessione con l'attrezzatura reale. Non muovono nulla: leggono rete, ROS 2, file e servizi.

    python3 -m pipeline.real.checks robot         rete verso il controller KUKA, driver FRI 1.16, joint states, sessione FRI
    python3 -m pipeline.real.checks camera        RealSense su USB, topic colore/profondita'/CameraInfo, un fotogramma, TF
    python3 -m pipeline.real.checks calibration   file YAML della calibrazione presenti, completi, coerenti e di buona qualita'
    python3 -m pipeline.real.checks services      Ollama + modello Qwen, pesi SAM 3, server GraspGen, URDF iiwa 7 / Robotiq, workspace
    python3 -m pipeline.real.checks all           tutto quanto, nell'ordine

(o gli script ``scripts/container/check_*.sh``). Ogni controllo stampa OK / WARN / FAIL con il rimedio, scrive ``checks_<gruppo>.json`` nella
cartella di output ed esce con 1 se c'e' almeno un FAIL. I controlli ROS 2 vanno lanciati dopo ``source scripts/container/robot_env.sh``
(stesso dominio ROS del driver e della camera, 30 di default).
"""

from __future__ import annotations

import argparse
import datetime
import os
import json
import logging
import math
import re
import socket
import subprocess
import time
import urllib.request
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence

import numpy as np
import yaml

from pipeline.common import paths
from pipeline.common.cli import setup_logging
from pipeline.common.report import StageError, write_json

log = logging.getLogger("real_checks")
OK, WARN, FAIL, SKIP = "OK", "WARN", "FAIL", "SKIP"
ROBOT_IP, PC_IP, FRI_PORT = "192.168.10.10", "192.168.10.11", 30200
FRI_MINOR_REQUIRED = 16                       # FRI del controller del laboratorio (vedi third_party/medrob_iiwa_kit)
REALSENSE_VENDOR = "8086"
DEFAULT_INTRINSICS = "data/calibration/camera_intrinsics.yaml"
DEFAULT_HANDEYE = "data/calibration/handeye_result.yaml"
DEFAULT_LLM = "qwen3.5:9b"
JOINTS = [f"lbr_A{i}" for i in range(1, 8)]
LIMITS_DEG = np.array([170, 120, 170, 120, 170, 120, 175], float)
SESSION = {0: "IDLE", 1: "MONITORING_WAIT", 2: "MONITORING_READY", 3: "COMMANDING_WAIT", 4: "COMMANDING_ACTIVE"}
MODE = {0: "T1", 1: "T2", 2: "AUT"}


@dataclass
class Check:
    status: str
    name: str
    detail: str
    fix: str = ""


# ================================================================================================ parsers (pure, tested)
def parse_ipv4(ip_output: str) -> Dict[str, List[str]]:
    """``ip -o -4 addr show`` -> {interfaccia: ["192.168.10.11/24", ...]}."""
    out: Dict[str, List[str]] = {}
    for line in ip_output.splitlines():
        m = re.match(r"\s*\d+:\s+(\S+)\s+inet\s+(\S+)", line)
        if m:
            out.setdefault(m.group(1), []).append(m.group(2))
    return out


def udp_port_in_use(ss_output: str, port: int = FRI_PORT) -> bool:
    """``ss -ulpn``: qualcuno ascolta su quella porta UDP (il driver FRI usa la 30200)."""
    return any(re.search(rf"[:\]]{port}\s", line + " ") for line in ss_output.splitlines()[1:])


def ping_received(ping_output: str) -> int:
    """Risposte ricevute da ``ping`` ("3 packets transmitted, 2 received, ...")."""
    m = re.search(r"(\d+) (?:packets )?received", ping_output)
    return int(m.group(1)) if m else 0


def realsense_devices(lsusb_output: str) -> List[str]:
    """Righe di ``lsusb`` che sono camere Intel RealSense (vendor 8086)."""
    return [line.strip() for line in lsusb_output.splitlines()
            if f"ID {REALSENSE_VENDOR}:" in line and ("RealSense" in line or "Intel" in line)]


def fri_version(system_config_text: str) -> Optional[tuple]:
    """(major, minor) da ``lbr_description/ros2_control/lbr_system_config.yaml``."""
    major = re.search(r"^\s*major_version:\s*(\d+)", system_config_text, re.M)
    minor = re.search(r"^\s*minor_version:\s*(\d+)", system_config_text, re.M)
    return (int(major.group(1)), int(minor.group(1))) if major and minor else None


SHM_MIN_TOTAL_MB, SHM_MIN_FREE_MB = 256, 128   # il profilo DDS del kit riserva 16 MB di /dev/shm per ogni processo ROS


def shared_memory(total_mb: float, free_mb: float) -> Check:
    """/dev/shm per DDS. Con i 64 MB di un container senza ``--ipc host`` i processi del driver non si parlano: gli spawner
    di joint_state_broadcaster e del controller di posizione muoiono dopo 30 s e /lbr/joint_states non arriva mai."""
    detail = f"/dev/shm {total_mb:.0f} MB, liberi {free_mb:.0f} MB"
    if total_mb < SHM_MIN_TOTAL_MB:
        return Check(FAIL, "DDS: memoria condivisa", detail + ": container creato senza --ipc host",
                     "ricreare il container con bash scripts/pc/docker_shell.sh (docs/installazione.md, opzioni del container)")
    if free_mb < SHM_MIN_FREE_MB:
        return Check(WARN, "DDS: memoria condivisa", detail, "fastdds shm clean (segmenti di programmi interrotti)")
    return Check(OK, "DDS: memoria condivisa", detail)


def _shared_memory_now(path: str = "/dev/shm") -> Check:
    try:
        st = os.statvfs(path)
    except OSError as exc:
        return Check(SKIP, "DDS: memoria condivisa", f"{path} non leggibile: {exc}")
    return shared_memory(st.f_blocks * st.f_frsize / 2**20, st.f_bavail * st.f_frsize / 2**20)


def _age_days(stamp: Any) -> Optional[float]:
    try:
        when = datetime.datetime.fromisoformat(str(stamp))
    except ValueError:
        return None
    return (datetime.datetime.now() - when).total_seconds() / 86400.0


def intrinsics_quality(data: Dict[str, Any]) -> List[Check]:
    """Il YAML di ``scripts/container/calibrate_camera.py`` (formato CameraInfo) ha i valori e sono buoni?"""
    out: List[Check] = []
    try:
        w, h = int(data["image_width"]), int(data["image_height"])
        k = np.asarray(data["camera_matrix"]["data"], float).reshape(3, 3)
        d = np.asarray(data["distortion_coefficients"]["data"], float).ravel()
    except (KeyError, TypeError, ValueError) as exc:
        return [Check(FAIL, "intrinseche: struttura", f"campo mancante o non numerico ({exc})",
                      "rifare: python3 scripts/container/calibrate_camera.py --realsense")]
    fx, fy, cx, cy = k[0, 0], k[1, 1], k[0, 2], k[1, 2]
    good = (np.isfinite(k).all() and np.isfinite(d).all() and fx > 0 and fy > 0 and 0 < cx < w and 0 < cy < h
            and 0.8 < fx / fy < 1.25)
    out.append(Check(OK if good else FAIL, "intrinseche: valori",
                     f"{w}x{h}, fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f}, distorsione {np.round(d, 4).tolist()}",
                     "" if good else "valori impossibili (fuoco <= 0, centro fuori immagine, fx/fy strano): rifare la calibrazione"))
    calib = data.get("calibration") or {}
    rms = calib.get("rms_reprojection_error_px")
    if calib.get("source") == "factory_camera_info":
        # scripts/container/import_lab_calibration.py: la mano-occhio del laboratorio usa le intrinseche di fabbrica della D456
        out.append(Check(OK, "intrinseche: provenienza", "valori di fabbrica della camera, gli stessi usati dalla mano-occhio "
                         "del laboratorio (nessun errore di riproiezione da riportare)"))
    elif rms is None:
        out.append(Check(WARN, "intrinseche: qualita'", "manca rms_reprojection_error_px", "rifare con scripts/container/calibrate_camera.py"))
    else:
        status = OK if rms < 0.5 else (WARN if rms < 1.0 else FAIL)
        out.append(Check(status, "intrinseche: errore di riproiezione", f"RMS {rms:.3f} px su {calib.get('views', '?')} viste "
                         "(buono < 0.5, accettabile < 1.0)", "" if status == OK else "piu' viste, scacchiera ben a fuoco e "
                         "in tutto il campo, poi ricalibrare"))
    views = calib.get("views")
    if isinstance(views, int) and views < 15:
        out.append(Check(WARN, "intrinseche: viste", f"solo {views} viste", "usare almeno 15-20 viste in pose diverse"))
    age = _age_days(calib.get("calibrated_at"))
    if age is not None and age > 30:
        out.append(Check(WARN, "intrinseche: eta'", f"calibrata {age:.0f} giorni fa", "se la camera e' stata smontata, ricalibrare"))
    return out


def handeye_quality(data: Dict[str, Any]) -> List[Check]:
    """Il YAML di ``scripts/container/calibrate_hand_eye.py solve`` ha superato fit e verifica? La posa della camera e' plausibile?"""
    out: List[Check] = []
    try:
        t = np.asarray(data["T_base_color_optical"], float)
    except (KeyError, TypeError, ValueError):
        return [Check(FAIL, "mano-occhio: struttura", "manca T_base_color_optical",
                      "eseguire: python3 scripts/container/calibrate_hand_eye.py collect ... poi solve")]
    rigid = (t.shape == (4, 4) and np.isfinite(t).all() and np.allclose(t[3], [0, 0, 0, 1], atol=1e-6)
             and np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-4) and abs(np.linalg.det(t[:3, :3]) - 1) < 1e-4)
    if not rigid:
        out.append(Check(FAIL, "mano-occhio: trasformazione", "T_base_color_optical non e' una trasformazione rigida",
                         "file corrotto o modificato a mano: rifare solve"))
        return out
    pos = t[:3, 3]
    axis_z = t[:3, 2]
    out.append(Check(OK if 0.2 <= np.linalg.norm(pos) <= 3.0 else WARN, "mano-occhio: posizione camera",
                     f"camera a [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}] m dalla base, asse ottico "
                     f"[{axis_z[0]:.2f}, {axis_z[1]:.2f}, {axis_z[2]:.2f}]",
                     "" if 0.2 <= np.linalg.norm(pos) <= 3.0 else "distanza dalla base implausibile: controllare i frame usati"))
    frames = [data.get(k) for k in ("base_frame", "camera_frame", "flange_frame")]
    out.append(Check(OK if all(frames) and len(set(frames)) == 3 else FAIL, "mano-occhio: frame",
                     f"base {frames[0]!r}, ottico {frames[1]!r}, flangia {frames[2]!r}",
                     "" if all(frames) and len(set(frames)) == 3 else "il YAML deve nominare tre frame diversi"))
    fit = data.get("fit_passed") is True
    rms, med, mx = data.get("reprojection_rms_px"), data.get("leave_one_out_centre_median_mm"), data.get("leave_one_out_centre_max_mm")
    out.append(Check(OK if fit else FAIL, "mano-occhio: fit", f"{data.get('poses', '?')} pose, RMS {rms} px, leave-one-out "
                     f"mediana {med} mm / max {mx} mm (soglie 0.6 px, 2.5 mm, 6 mm)",
                     "" if fit else "piu' pose, rotazioni su almeno due assi, scacchiera sempre ben visibile"))
    verified = data.get("verified_on_new_poses") is True
    out.append(Check(OK if verified else FAIL, "mano-occhio: verifica su pose nuove",
                     f"{data.get('verification_poses', 0)} pose nuove, centro mediana {data.get('verification_centre_median_mm')} mm"
                     f" / max {data.get('verification_centre_max_mm')} mm (soglie 3 mm, 6 mm)",
                     "" if verified else "collect di almeno 6 pose NUOVE, poi solve --verify-samples (la pipeline lo richiede)"))
    return out


def ollama_models(tags: Dict[str, Any]) -> List[str]:
    return [m.get("name", "") for m in tags.get("models", [])]


# ================================================================================================ helpers
def _run(cmd: Sequence[str], timeout: float = 10.0) -> Optional[str]:
    try:
        return subprocess.run(list(cmd), capture_output=True, text=True, timeout=timeout).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None


def _ros():
    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        return rclpy, qos_profile_sensor_data
    except ImportError:
        return None, None


def _sample_topics(topics: Dict[str, tuple], seconds: float) -> Dict[str, Dict[str, Any]]:
    """Ascolta i topic per ``seconds`` secondi: {nome: {count, rate_hz, last}}. ``topics``: nome -> (tipo, topic, qos)."""
    rclpy, _ = _ros()
    owns = not rclpy.ok()
    if owns:
        rclpy.init()
    node = rclpy.create_node("pipeline_checks")
    got = {name: {"count": 0, "last": None, "topic": topic} for name, (_, topic, _) in topics.items()}
    try:
        for name, (msg_type, topic, qos) in topics.items():
            def callback(msg, name=name):
                got[name]["count"] += 1
                got[name]["last"] = msg
            node.create_subscription(msg_type, topic, callback, qos)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        for name in got:
            got[name]["rate_hz"] = got[name]["count"] / seconds
        got["_publishers"] = {name: node.count_publishers(topic) for name, (_, topic, _) in topics.items()}
        got["_command_subscribers"] = node.count_subscribers("/lbr/command/joint_position")
        got["_topics"] = sorted(t for t, _ in node.get_topic_names_and_types() if node.count_publishers(t) > 0)
    finally:
        node.destroy_node()
        if owns:
            rclpy.shutdown()
    return got


def _config(config_path: Optional[str]):
    from pipeline.config_loader import load_environment_config
    return load_environment_config(config_path)


# ================================================================================================ groups
def check_robot(args) -> List[Check]:
    checks: List[Check] = []
    addrs = parse_ipv4(_run(["ip", "-o", "-4", "addr", "show"]) or "")
    mine = [i for i, a in addrs.items() if any(x.startswith(args.pc_ip + "/") for x in a)]
    clash = [f"{i} {x}" for i, a in addrs.items() for x in a if x.startswith("192.168.10.") and i not in mine]
    checks.append(Check(OK if mine else FAIL, "rete: indirizzo del PC",
                        f"{args.pc_ip} su {', '.join(mine)}" if mine else f"nessuna interfaccia ha {args.pc_ip}",
                        "" if mine else "sul PC: IP 192.168.10.11/24 sulla scheda Ethernet (python3 scripts/pc/check_connections.py robot)"))
    if clash:
        checks.append(Check(WARN, "rete: altre interfacce su 192.168.10.x", ", ".join(clash), "scollegarle durante la sessione"))
    ping = _run(["ping", "-c", "3", "-W", "1", args.robot_ip], timeout=8)
    alive = ping_received(ping or "") > 0
    checks.append(Check(OK if alive else FAIL, "rete: controller KUKA", f"ping {args.robot_ip}: " + ("risponde" if alive else "nessuna risposta"),
                        "" if alive else "cavo nella porta X66, controller acceso, IP del PC corretto"))
    share = _share("lbr_description")
    version = fri_version((share / "ros2_control/lbr_system_config.yaml").read_text()) if share else None
    checks.append(Check(OK if version and version[1] == FRI_MINOR_REQUIRED else FAIL, "driver: versione FRI",
                        f"lbr_system_config.yaml dichiara FRI {version[0]}.{version[1]}" if version else "lbr_description non trovato",
                        "" if version and version[1] == FRI_MINOR_REQUIRED else
                        "bash scripts/container/ros2_setup.sh e poi source scripts/container/robot_env.sh (il controller parla FRI 1.16)"))
    port = udp_port_in_use(_run(["ss", "-ulpn"]) or "", FRI_PORT)
    checks.append(Check(OK if port else WARN, "driver: porta FRI", f"UDP {FRI_PORT} " + ("in ascolto (driver avviato)" if port else "libera"),
                        "" if port else "avviare il driver: ros2 launch lbr_bringup hardware.launch.py "
                        "ctrl:=lbr_joint_position_command_controller model:=iiwa7 (o bash scripts/container/robot_tmux.sh)"))
    checks.append(_shared_memory_now())
    rclpy, qos = _ros()
    if rclpy is None:
        checks.append(Check(FAIL, "ROS 2", "rclpy non disponibile", "source scripts/container/robot_env.sh dentro il container"))
        return checks
    try:
        from sensor_msgs.msg import JointState
        from lbr_fri_idl.msg import LBRState
    except ImportError as exc:
        checks.append(Check(FAIL, "ROS 2: messaggi lbr", str(exc), "source scripts/container/robot_env.sh (workspace FRI 1.16 compilato)"))
        return checks
    got = _sample_topics({"joints": (JointState, "/lbr/joint_states", 10), "state": (LBRState, "/lbr/state", 10)}, args.duration)
    joints = got["joints"]
    if joints["count"] == 0:
        checks.append(Check(FAIL, "robot: joint states", f"nessun messaggio su /lbr/joint_states in {args.duration:.1f} s "
                            f"(dominio ROS {_domain()})", "driver avviato? LBRServer avviato sulla smartPAD? stesso ROS_DOMAIN_ID (30)?"))
    else:
        msg = joints["last"]
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in JOINTS):
            q = np.degrees([msg.position[idx[n]] for n in JOINTS])
            margin = float(np.min(LIMITS_DEG - np.abs(q)))
            checks.append(Check(OK if joints["rate_hz"] > 50 else WARN, "robot: joint states",
                                f"{joints['rate_hz']:.0f} Hz, A1..A7 = " + " ".join(f"{v:.1f}" for v in q) + " deg",
                                "" if joints["rate_hz"] > 50 else "frequenza bassa: rete o carico del PC"))
            checks.append(Check(OK if margin > 10 else WARN, "robot: distanza dai limiti dei giunti", f"{margin:.1f} deg",
                                "" if margin > 10 else "portare il robot lontano dai limiti in T1 prima di muoverlo"))
        else:
            checks.append(Check(FAIL, "robot: nomi dei giunti", f"{msg.name}", "atteso lbr_A1..lbr_A7: driver iiwa7 di lbr-stack"))
    state = got["state"]
    if state["count"] == 0:
        checks.append(Check(WARN if joints["count"] else FAIL, "robot: sessione FRI", "nessun /lbr/state",
                            "senza /lbr/state e' hardware finto (mock); sul robot vero manca LBRServer o il driver non e' in COMMANDING"))
    else:
        s = state["last"]
        session, mode = int(s.session_state), int(s.operation_mode)
        checks.append(Check(OK if session == 4 else FAIL, "robot: sessione FRI", f"{SESSION.get(session, session)}, modalita' "
                            f"{MODE.get(mode, mode)}", "" if session == 4 else "LBRServer: 10 ms, 192.168.10.11, POSITION_CONTROL, "
                            "POSITION; in T1 tenere premuti consenso e Start"))
        if mode == 2:
            checks.append(Check(WARN, "robot: modalita' AUT", "il robot si muove senza interruttore di consenso",
                                "per le prime prove usare T1"))
    subs = got["_command_subscribers"]
    checks.append(Check(OK if subs else WARN, "robot: controller di posizione", f"{subs} subscriber su /lbr/command/joint_position",
                        "" if subs else "controller lbr_joint_position_command_controller non attivo (ctrl:= nel launch)"))
    return checks


def check_camera(args) -> List[Check]:
    checks: List[Check] = []
    usb = _run(["lsusb"])
    if usb is None:
        checks.append(Check(SKIP, "camera: USB", "lsusb non disponibile"))
    else:
        found = realsense_devices(usb)
        checks.append(Check(OK if found else FAIL, "camera: USB", "; ".join(found) if found else "nessuna RealSense vista su USB",
                            "" if found else "camera in una porta USB 3 del PC; container creato da scripts/pc/docker_shell.sh "
                            "(passa /dev): se e' piu' vecchio, ricrealo"))
    checks.append(_shared_memory_now())
    rclpy, qos = _ros()
    if rclpy is None:
        checks.append(Check(FAIL, "ROS 2", "rclpy non disponibile", "source scripts/container/robot_env.sh dentro il container"))
        return checks
    from sensor_msgs.msg import CameraInfo, Image
    from pipeline.real import ros_camera
    config = _config(args.config)
    options = ros_camera.resolve_options(config, {})
    topics = {"colore": (Image, options["color_topic"], qos), "profondita'": (Image, options["depth_topic"], qos),
              "CameraInfo": (CameraInfo, options["camera_info_topic"], qos)}
    got = _sample_topics(topics, args.duration)
    for name in topics:
        g = got[name]
        if g["count"] == 0:
            camera_topics = [t for t in got["_topics"] if "camera" in t or "image" in t][:8]
            checks.append(Check(FAIL, f"camera: topic {name}", f"nessun messaggio su {g['topic']} in {args.duration:.1f} s; "
                                f"topic pubblicati: {camera_topics or 'nessuno'}", "avviare realsense2_camera (camera_namespace:=/ align_depth.enable:=true); "
                                "nomi in camera_overhead.ros2 del YAML; stesso ROS_DOMAIN_ID"))
            continue
        msg = g["last"]
        extra = f", {msg.width}x{msg.height}" + (f", {msg.encoding}" if hasattr(msg, "encoding") else "")
        checks.append(Check(OK if g["rate_hz"] >= 5 else WARN, f"camera: topic {name}", f"{g['rate_hz']:.1f} Hz{extra}",
                            "" if g["rate_hz"] >= 5 else "frequenza bassa"))
    if any(c.status == FAIL for c in checks):
        return checks
    expected = None
    intr, handeye = Path(args.intrinsics_yaml), Path(args.handeye_yaml)
    if intr.is_file() and handeye.is_file():
        from pipeline.real import calibration
        try:
            expected = calibration.load("ros2", str(intr), str(handeye))
            options = calibration.live_overrides(options, expected)
        except StageError as exc:
            checks.append(Check(WARN, "camera: calibrazione", str(exc).split("] ", 1)[-1], "python3 -m pipeline.real.checks calibration"))
    try:
        frame = ros_camera.acquire(options)
    except StageError as exc:
        checks.append(Check(FAIL, "camera: fotogramma RGB-D", str(exc).split("] ", 1)[-1], ""))
        return checks
    h, w = frame.rgb.shape[:2]
    checks.append(Check(OK if frame.depth_valid_fraction >= 0.5 else WARN, "camera: fotogramma RGB-D",
                        f"{w}x{h}, profondita' valida {frame.depth_valid_fraction:.0%}, scarto colore/profondita' "
                        f"{abs(frame.color_stamp - frame.depth_stamp) * 1000:.0f} ms",
                        "" if frame.depth_valid_fraction >= 0.5 else "luce, distanza minima, superfici riflettenti"))
    checks.append(Check(OK if not frame.distortion_nonzero else WARN, "camera: immagine rettificata",
                        "distorsione nulla in CameraInfo" if not frame.distortion_nonzero else "CameraInfo riporta distorsione",
                        "" if not frame.distortion_nonzero else "usare il flusso rettificato (la pipeline usa un modello pinhole)"))
    if expected is None:
        checks.append(Check(WARN, "camera: confronto con la calibrazione", "file di calibrazione non trovati: confronto saltato",
                            "python3 -m pipeline.real.checks calibration"))
    else:
        from pipeline.real import calibration
        try:
            calibration.check_live(frame, config, expected)
            checks.append(Check(OK, "camera: coerente con la calibrazione", "CameraInfo, frame e TF base->ottico uguali ai YAML"))
        except StageError as exc:
            checks.append(Check(FAIL, "camera: coerente con la calibrazione", str(exc).split("] ", 1)[-1],
                                "pubblicare la TF della calibrazione (comando stampato da calibrate_hand_eye.py solve)"))
    return checks


def check_calibration(args) -> List[Check]:
    checks: List[Check] = []
    files = {"intrinseche": Path(args.intrinsics_yaml), "mano-occhio": Path(args.handeye_yaml)}
    data: Dict[str, Any] = {}
    for name, path in files.items():
        if not path.is_file():
            hint = ("python3 scripts/container/calibrate_camera.py --realsense (o --video)" if name == "intrinseche" else
                    "python3 scripts/container/calibrate_hand_eye.py collect ..., poi solve --verify-samples ...")
            checks.append(Check(FAIL, f"calibrazione: file {name}", f"{path} non esiste", f"eseguire: {hint}"))
            continue
        try:
            data[name] = yaml.safe_load(path.read_text(encoding="utf-8"))
            checks.append(Check(OK, f"calibrazione: file {name}", f"{path} ({path.stat().st_size} byte)"))
        except (OSError, yaml.YAMLError) as exc:
            checks.append(Check(FAIL, f"calibrazione: file {name}", f"{path} non leggibile: {exc}", "rigenerarlo"))
    if isinstance(data.get("intrinseche"), dict):
        checks += intrinsics_quality(data["intrinseche"])
    if isinstance(data.get("mano-occhio"), dict):
        checks += handeye_quality(data["mano-occhio"])
    if len(data) == 2:
        from pipeline.real import calibration
        try:
            expected = calibration.load("ros2", str(files["intrinseche"]), str(files["mano-occhio"]))
            checks.append(Check(OK, "calibrazione: coerenza", f"stesse intrinseche nei due file, base {expected['base_frame']!r}, "
                                f"ottico {expected['optical_frame']!r}: la pipeline la accetta"))
            calibration.check_base(_config(args.config), expected)
            checks.append(Check(OK, "calibrazione: frame della scena", "environment.kuka_base coincide con la base calibrata"))
        except StageError as exc:
            checks.append(Check(FAIL, "calibrazione: accettata dalla pipeline", str(exc).split("] ", 1)[-1],
                                "le intrinseche usate per la mano-occhio devono essere quelle del file; rifare solve se cambiate"))
    return checks


def check_services(args) -> List[Check]:
    checks: List[Check] = []
    root = paths.project_root()
    # --- Ollama + Qwen
    from pipeline.plan import candidate_urls
    reached = None
    for url in candidate_urls(args.ollama_url):
        base = url.split("/v1/")[0]
        try:
            with urllib.request.urlopen(base + "/api/tags", timeout=3) as resp:
                reached = (base, ollama_models(json.loads(resp.read().decode())))
                break
        except Exception:
            continue
    if reached is None:
        checks.append(Check(FAIL, "Ollama", "nessun server risponde", "avviare Ollama sul PC: bash scripts/pc/run_ollama.sh"))
    else:
        has = args.llm_model in reached[1]
        checks.append(Check(OK if has else FAIL, "Ollama: modello", f"{reached[0]}: " + (f"{args.llm_model} presente" if has else
                            f"{args.llm_model} assente; modelli: {reached[1]}"), "" if has else f"ollama pull {args.llm_model}"))
    # --- SAM 3
    # scripts/container/download_sam3.py scrive in data/external/sam3-prepared (da passare con --sam3-model), non nella cache HF
    local = root / "data/external/sam3-prepared"
    if (local / "config.json").is_file() and any(local.glob("*.safetensors")):
        checks.append(Check(OK, "SAM 3: pesi", f"cartella locale {local.relative_to(root)} (usare --sam3-model {local.relative_to(root)})"))
    else:
        try:
            from huggingface_hub import try_to_load_from_cache
            from pipeline.common.vision import SAM3_MODEL_ID
            cached = isinstance(try_to_load_from_cache(SAM3_MODEL_ID, "config.json"), str)
            checks.append(Check(OK if cached else FAIL, "SAM 3: pesi", f"{SAM3_MODEL_ID} " + ("in cache" if cached else
                                "non scaricato (ne' in cache HF ne' in data/external/sam3-prepared)"),
                                "" if cached else "python3 scripts/container/download_sam3.py (serve l'accesso Hugging Face)"))
        except ImportError:
            checks.append(Check(WARN, "SAM 3: pesi", "huggingface_hub non installato", ""))
    # --- GraspGen
    try:
        from pipeline.graspgen.config import load_config
        server = load_config(args.graspgen_config)["server"]
        host, port = args.graspgen_host or server["host"], int(args.graspgen_port or server["port"])
        with socket.create_connection((host, port), timeout=2.0):
            checks.append(Check(OK, "GraspGen: server", f"raggiungibile su {host}:{port}"))
    except Exception as exc:
        checks.append(Check(FAIL, "GraspGen: server", f"non raggiungibile ({type(exc).__name__}: {exc})",
                            "sul PC con CUDA: python3 -m pipeline.graspgen.server ...; qui: ssh -N -L 5556:127.0.0.1:5556 UTENTE@PC"))
    # --- assets of the robot model and the gripper
    robot_yaml = yaml.safe_load((root / "config/robot.yaml").read_text())
    model = robot_yaml["models"][robot_yaml["default_model"]]
    for name, path in (("URDF iiwa 7", root / model["urdf"]), ("metadati iiwa 7", root / model["metadata"]),
                       ("Robotiq 2F-140", root / "data/external/robotiq-prepared/description.json")):
        checks.append(Check(OK if path.is_file() else FAIL, f"asset: {name}", str(path),
                            "" if path.is_file() else "python3 -m pipeline.prepare_assets (shell SENZA ROS: usa xacro 2.1.1)"))
    # --- ROS 2 workspace and kit
    ws = Path(os.environ.get("LBR_WS") or root / "ROS2_workspace")
    built = (ws / "install/lbr_bringup/share/lbr_bringup/package.xml").is_file()
    config = ws / "install/lbr_description/share/lbr_description/ros2_control/lbr_system_config.yaml"
    version = fri_version(config.read_text()) if config.is_file() else None
    checks.append(Check(OK if built and version and version[1] == FRI_MINOR_REQUIRED else FAIL, "workspace ROS 2",
                        f"lbr_bringup {'compilato' if built else 'mancante'}, FRI " + (f"{version[0]}.{version[1]}" if version else "?"),
                        "" if built and version and version[1] == FRI_MINOR_REQUIRED else "bash scripts/container/ros2_setup.sh nel container"))
    kit = root / "third_party/medrob_iiwa_kit"
    kit_ok = (kit / "ros2_ws/install/medrob_lab_demos").is_dir()
    checks.append(Check(OK if kit_ok else WARN, "kit medrob_iiwa_kit", "compilato" if kit_ok else "non compilato",
                        "" if kit_ok else "bash scripts/container/ros2_setup.sh"))
    return checks


def _share(package: str) -> Optional[Path]:
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(package))
    except Exception:
        return None


def _domain() -> str:
    return os.environ.get("ROS_DOMAIN_ID", "0")


GROUPS: Dict[str, Callable] = {"services": check_services, "calibration": check_calibration, "robot": check_robot,
                               "camera": check_camera}
ORDER = ["services", "calibration", "robot", "camera"]
MARK = {OK: "[ OK ]", WARN: "[WARN]", FAIL: "[FAIL]", SKIP: "[skip]"}


def run_group(name: str, args) -> List[Check]:
    try:
        return GROUPS[name](args)
    except Exception as exc:                     # a check must never crash the others
        return [Check(FAIL, f"{name}: errore del controllo", f"{type(exc).__name__}: {exc}", "")]


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("group", choices=ORDER + ["all"])
    parser.add_argument("--config", default=None, help="surgical_environment.yaml (topic della camera, base del robot)")
    parser.add_argument("--intrinsics-yaml", default=DEFAULT_INTRINSICS)
    parser.add_argument("--handeye-yaml", default=DEFAULT_HANDEYE)
    parser.add_argument("--robot-ip", default=ROBOT_IP)
    parser.add_argument("--pc-ip", default=PC_IP)
    parser.add_argument("--duration", type=float, default=2.0, help="secondi di ascolto dei topic")
    parser.add_argument("--llm-model", default=DEFAULT_LLM)
    parser.add_argument("--ollama-url", default=None)
    parser.add_argument("--graspgen-config", default=None)
    parser.add_argument("--graspgen-host", default=None)
    parser.add_argument("--graspgen-port", type=int, default=None)
    parser.add_argument("--out-dir", default=None)
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args(argv)
    setup_logging(args.verbose)
    groups = ORDER if args.group == "all" else [args.group]
    results: Dict[str, List[Dict[str, str]]] = {}
    failed = False
    for name in groups:
        print(f"\n== {name} " + "=" * (60 - len(name)))
        checks = run_group(name, args)
        for c in checks:
            print(f"{MARK[c.status]} {c.name}: {c.detail}")
            if c.fix and c.status in (WARN, FAIL):
                print(f"        -> {c.fix}")
        failed |= any(c.status == FAIL for c in checks)
        results[name] = [asdict(c) for c in checks]
    out = paths.output_dir(args.out_dir)
    report = out / f"checks_{args.group}.json"
    write_json(report, {"timestamp": datetime.datetime.now().isoformat(), "ros_domain_id": _domain(), "failed": failed,
                        "results": results})
    print(f"\n{'ESITO: ci sono FAIL' if failed else 'ESITO: nessun FAIL'}   (report: {report})")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
