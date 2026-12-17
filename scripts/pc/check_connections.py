#!/usr/bin/env python3
"""Verifica dei COLLEGAMENTI fisici prima di una sessione: camera RealSense (USB) e KUKA (Ethernet, FRI).

Lavora sotto ROS e prima del container: guarda i cavi, gli indirizzi e la porta FRI del PC con Ubuntu. Non muove nulla, non
serve ROS, solo la libreria standard di Python. Si lancia sul PC (o nel container, che usa la rete del PC).

  python3 scripts/pc/check_connections.py                    # camera + robot
  python3 scripts/pc/check_connections.py camera --probe     # anche la diagnosi della RealSense (apre la camera ~15 s)
  python3 scripts/pc/check_connections.py robot
  python3 scripts/pc/check_connections.py fri-listen         # ascolta i pacchetti FRI: driver SPENTO, poi avvia LBRServer

Poi i controlli ROS 2 nel container: bash scripts/container/check_robot.sh e bash scripts/check_camera.sh. Guida: docs/guida/README.md
Stampa OK / WARN / FAIL con il rimedio, scrive data/outputs/checks_connections.json ed esce con 1 se c'e' un FAIL.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import socket
import statistics
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ROBOT_IP, PC_IP, FRI_PORT = "192.168.10.10", "192.168.10.11", 30200
OK, WARN, FAIL, SKIP, INFO = "OK", "WARN", "FAIL", "SKIP", "INFO"
results: list[dict] = []


def add(status: str, name: str, detail: str, fix: str = "") -> None:
    results.append({"status": status, "name": name, "detail": detail, "fix": fix})
    mark = {OK: "[ OK ]", WARN: "[WARN]", FAIL: "[FAIL]", SKIP: "[skip]", INFO: "[info]"}[status]
    print(f"{mark} {name}: {detail}")
    if fix and status in (WARN, FAIL):
        print(f"        -> {fix}")


# ------------------------------------------------------------------------------------------------ comandi di sistema
def run(cmd: list[str], timeout: float = 15) -> str | None:
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None


def ipv4_by_interface() -> dict[str, list[str]]:
    out: dict[str, list[str]] = {}
    for line in (run(["ip", "-o", "-4", "addr", "show"]) or "").splitlines():
        m = re.match(r"\s*\d+:\s+(\S+)\s+inet\s+(\S+)", line)
        if m:
            out.setdefault(m[1], []).append(m[2])
    return out


def port_users(proto: str, port: int) -> list[str]:
    """Righe di ``ss`` di chi usa la porta (``proto`` 'u' = UDP, 't' = TCP in ascolto)."""
    out = run(["ss", f"-{proto}lpn"]) or ""
    return [line for line in out.splitlines()[1:] if re.search(rf"[:\]]{port}\s", line + " ")]


# ------------------------------------------------------------------------------------------------ camera
def check_camera(args) -> None:
    print("\n=== Camera RealSense (USB) ===")
    lsusb = run(["lsusb"])
    linux = [line.strip() for line in (lsusb or "").splitlines() if "ID 8086:" in line and "RealSense" in line]
    if lsusb is None:
        add(SKIP, "Linux vede la camera", "lsusb non disponibile (sudo apt install usbutils)")
    elif linux:
        speeds = []
        for dev in Path("/sys/bus/usb/devices").glob("*"):
            try:
                if (dev / "idVendor").read_text().strip() == "8086" and "RealSense" in (dev / "product").read_text():
                    speeds.append(int((dev / "speed").read_text().strip()))
            except (OSError, ValueError):
                continue
        speed = max(speeds) if speeds else None
        detail = "; ".join(linux) + (f"; velocita' {speed} Mbit/s" if speed else "")
        add(OK if speed is None or speed >= 5000 else WARN, "Linux vede la camera", detail,
            "collegamento USB 2: la profondita' non parte o e' limitata. Porta e cavo USB 3" if speed and speed < 5000 else "")
    else:
        add(FAIL, "Linux vede la camera", "nessuna RealSense collegata",
            "cavo dati USB 3 ben inserito, porta USB 3 del PC (blu/SS o USB-C), niente hub; poi ricontrolla")
    if args.probe:
        probe_camera()


def probe_camera() -> None:
    """Diagnosi vera (apre la camera): serve pyrealsense2, che c'e' nel container."""
    out = run([sys.executable, str(ROOT / "scripts/container/realsense_probe.py")], timeout=120)
    where = "Python locale"
    if not out:
        add(SKIP, "diagnosi RealSense", "non eseguita (pyrealsense2 manca?): lanciala nel container, che lo ha")
        return
    usb = re.search(r"usb_type_descriptor\s+(\S+)", out)
    verdict = re.search(r"ESITO: (.*)", out)
    text = (f"USB {usb[1]}; " if usb else "") + (verdict[1] if verdict else out.strip().splitlines()[-1])
    status = OK if verdict and "trasmette colore e profondita'" in verdict[1] else WARN if verdict and "colore trasmette" in verdict[1] else FAIL
    add(status, f"diagnosi RealSense ({where})", text, "" if status == OK else "porta/cavo USB 3; chiudi il Viewer; scripts/container/realsense_probe.py --reset")


# ------------------------------------------------------------------------------------------------ robot
def check_robot(args) -> None:
    print("\n=== KUKA (Ethernet, FRI) ===")
    addrs = ipv4_by_interface()
    mine = [i for i, a in addrs.items() if any(x.startswith(args.pc_ip + "/") for x in a)]
    clash = [f"{i} {x}" for i, a in addrs.items() for x in a if x.startswith("192.168.10.") and i not in mine]
    if mine:
        iface = mine[0]
        try:
            carrier = Path(f"/sys/class/net/{iface}/carrier").read_text().strip() == "1"
        except OSError:
            carrier = None
        add(OK, "indirizzo del PC", f"{args.pc_ip} su {iface}")
        if carrier is False:
            add(FAIL, "cavo", f"{iface} non ha segnale (carrier 0)", "cavo nella porta X66 del controller, controller acceso")
    else:
        candidates = [i for i in os.listdir("/sys/class/net") if i not in addrs and re.match(r"(eth|enx|enp|eno|usb)", i)]
        add(FAIL, "indirizzo del PC", f"nessuna interfaccia ha {args.pc_ip}" +
            (f"; interfacce cablate senza IPv4: {', '.join(candidates)}" if candidates else ""),
            f"sudo nmcli con add type ethernet ifname {candidates[0] if candidates else '<interfaccia>'} con-name kuka-fri "
            f"ipv4.method manual ipv4.addresses {args.pc_ip}/24 && sudo nmcli con up kuka-fri  (nessun gateway)")
    if clash:
        add(WARN, "altre reti su 192.168.10.x", ", ".join(clash), "scollegale durante la sessione (es. Wi-Fi sulla stessa sottorete)")
    ufw = (run(["systemctl", "is-active", "ufw"]) or "").strip()
    if ufw == "active":
        add(WARN, "firewall ufw attivo", "puo' bloccare FRI (UDP 30200 in ingresso)",
            f"sudo ufw allow in from {args.robot_ip} to any port {FRI_PORT} proto udp")
    ping = run(["ping", "-c", "3", "-W", "1", args.robot_ip], timeout=10) or ""
    got = re.search(r"(\d+) (?:packets )?received", ping)
    alive = bool(got and int(got[1]) > 0)
    add(OK if alive else FAIL, "controller KUKA", f"ping {args.robot_ip}: " + ("risponde" if alive else "nessuna risposta"),
        "" if alive else "cavo in X66, controller acceso, IP del PC corretto; poi scripts/pc/check_connections.py fri-listen")
    users = port_users("u", FRI_PORT)
    add(INFO, "porta FRI", f"UDP {FRI_PORT} " + ("in uso: un driver e' avviato" if users else "libera: driver spento"))


# ------------------------------------------------------------------------------------------------ ascolto FRI
def fri_listen(args) -> None:
    print("\n=== Ascolto dei pacchetti FRI ===")
    if port_users("u", FRI_PORT):
        add(FAIL, "porta FRI", f"UDP {FRI_PORT} e' gia' in uso da un driver", "fermalo (Ctrl-C nel suo terminale) per questa prova")
        return
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("0.0.0.0", FRI_PORT))
    except OSError as exc:
        add(FAIL, "porta FRI", f"impossibile ascoltare su UDP {FRI_PORT} ({exc})", "un altro programma la usa?")
        return
    sock.settimeout(0.5)
    print(f"In ascolto su UDP {FRI_PORT} per {args.seconds:.0f} s. ORA avvia LBRServer sulla smartPAD "
          f"(10 ms, IP {args.pc_ip}, POSITION_CONTROL, POSITION; in T1 tieni consenso e Start).", flush=True)
    arrivals: dict[str, list[float]] = {}
    sizes: dict[str, int] = {}
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        try:
            data, (ip, _port) = sock.recvfrom(65535)
        except socket.timeout:
            continue
        arrivals.setdefault(ip, []).append(time.monotonic())
        sizes[ip] = len(data)
    sock.close()
    if not arrivals:
        add(FAIL, "pacchetti FRI", f"nessun pacchetto in {args.seconds:.0f} s",
            "LBRServer avviato? IP client nei dialoghi = " + args.pc_ip + "? cavo e ping ok? firewall ufw che blocca?")
        return
    for ip, times in arrivals.items():
        gaps = [b - a for a, b in zip(times, times[1:])] or [0.0]
        rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
        p95 = sorted(gaps)[int(0.95 * (len(gaps) - 1))] * 1000
        detail = (f"{len(times)} pacchetti da {ip} ({sizes[ip]} byte), {rate:.0f} al secondo, intervallo mediano "
                  f"{statistics.median(gaps) * 1000:.1f} ms, 95% entro {p95:.1f} ms")
        good = ip == args.robot_ip and rate > 50
        add(OK if good else WARN, "pacchetti FRI", detail,
            "" if good else ("mittente inatteso" if ip != args.robot_ip else "frequenza bassa: send period diverso da 10 ms?"))
    if args.robot_ip in arrivals:
        print("\nLa rete e il firewall lasciano passare FRI. La smartPAD ora segnalera' il timeout di qualita' della connessione:\n"
              "e' atteso, perche' nessuno ha risposto. Ferma LBRServer, avvia il driver e solo DOPO riavvia LBRServer.")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("group", nargs="?", default="all", choices=("all", "camera", "robot", "fri-listen"))
    ap.add_argument("--probe", action="store_true", help="camera: apre la RealSense e misura i fotogrammi (~15 s)")
    ap.add_argument("--seconds", type=float, default=30.0, help="fri-listen: durata dell'ascolto")
    ap.add_argument("--robot-ip", default=ROBOT_IP)
    ap.add_argument("--pc-ip", default=PC_IP)
    ap.add_argument("--out", default=str(ROOT / "data/outputs/checks_connections.json"))
    args = ap.parse_args()
    if args.group in ("all", "camera"):
        check_camera(args)
    if args.group in ("all", "robot"):
        check_robot(args)
    if args.group == "fri-listen":
        fri_listen(args)
    failed = any(r["status"] == FAIL for r in results)
    print("\nESITO:", "ci sono FAIL: segui i rimedi (->) prima di avviare driver e camera" if failed else
          "collegamenti a posto: ora i controlli ROS 2 nel container (bash scripts/container/check_robot.sh, check_camera.sh)")
    try:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps({"group": args.group, "time": time.strftime("%Y-%m-%dT%H:%M:%S"),
                                              "results": results}, indent=2, ensure_ascii=False))
    except OSError:
        pass
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
