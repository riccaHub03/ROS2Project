#!/usr/bin/env python3
"""Verifica dei COLLEGAMENTI fisici prima di una sessione: camera RealSense (USB) e KUKA (Ethernet, FRI).

Lavora sotto ROS e prima del container: guarda Windows (se c'e'), la WSL o il Linux nativo, i cavi, gli indirizzi e la porta
FRI. Non muove nulla, non serve ROS, solo la libreria standard di Python. Si lancia dove arriva la rete del robot: nella WSL
(o nel container, che usa la rete dell'host) oppure sul PC Ubuntu del laboratorio. Dove non c'e' Windows i controlli lato
Windows vengono saltati.

  python3 scripts/check_connections.py                    # camera + robot
  python3 scripts/check_connections.py camera --probe     # anche la diagnosi della RealSense (apre la camera ~15 s)
  python3 scripts/check_connections.py robot
  python3 scripts/check_connections.py fri-listen         # ascolta i pacchetti FRI: driver SPENTO, poi avvia LBRServer

Poi i controlli ROS 2 nel container: bash scripts/check_robot.sh e bash scripts/check_camera.sh. Guida: docs/guida/README.md
Stampa OK / WARN / FAIL con il rimedio, scrive data/outputs/checks_connections.json ed esce con 1 se c'e' un FAIL.
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import re
import shutil
import socket
import statistics
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ROBOT_IP, PC_IP, FRI_PORT, BRIDGE_PORT = "192.168.10.10", "192.168.10.11", 30200, 50551
WSL_VM_ID = "{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}"      # id del firewall Hyper-V per la WSL
USB_NET = re.compile(r"ethernet|lan|gbe|gigabit|10/100|ax88|asix|rtl81|network", re.I)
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
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout,
                              cwd="/mnt/c" if os.path.isdir("/mnt/c") else None).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None


def windows() -> bool:
    return shutil.which("powershell.exe") is not None


def ps(script: str, timeout: float = 30) -> str | None:
    """PowerShell di Windows dalla WSL (None se non c'e' Windows). -EncodedCommand evita i problemi di virgolette."""
    if not windows():
        return None
    encoded = base64.b64encode(script.encode("utf-16-le")).decode()
    out = run(["powershell.exe", "-NoProfile", "-NonInteractive", "-EncodedCommand", encoded], timeout)
    return None if out is None else out.replace("\r", "")


def usbipd_devices() -> list[dict] | None:
    exe = shutil.which("usbipd.exe") or "/mnt/c/Program Files/usbipd-win/usbipd.exe"
    if not os.path.exists(exe) and not shutil.which("usbipd.exe"):
        return None
    out = run([exe, "list"])
    if out is None:
        return None
    devices = []
    for line in out.replace("\r", "").splitlines():
        m = re.match(r"^(\d+-\d+)\s+([0-9a-fA-F]{4}:[0-9a-fA-F]{4})\s+(.+?)\s+(Not shared|Shared \(forced\)|Shared|Attached)\s*$", line)
        if m:
            devices.append({"busid": m[1], "vidpid": m[2].lower(), "name": m[3], "state": m[4]})
    return devices


def wsl_mode() -> str | None:
    """'nat' / 'mirrored' nella WSL, None su un Linux nativo."""
    if "microsoft" not in Path("/proc/version").read_text(errors="ignore").lower():
        return None
    out = run(["wslinfo", "--networking-mode"])       # non esiste nel container: la modalita' non si puo' leggere da li'
    return (out or "").strip() or "non leggibile da qui (container?)"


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
    usb = usbipd_devices() if windows() else None
    realsense_usbipd = [d for d in usb or [] if d["vidpid"].startswith("8086:") and "realsense" in d["name"].lower()]
    if windows():
        names = (ps("Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -like 'USB\\VID_8086*' -and "
                    "$_.FriendlyName -match 'RealSense' } | ForEach-Object { $_.FriendlyName }") or "").split("\n")
        names = sorted({n.strip() for n in names if n.strip()})
        attached = [d for d in realsense_usbipd if d["state"] == "Attached"]
        if names:
            add(OK, "Windows vede la camera", "; ".join(names))
        elif attached:
            add(INFO, "Windows vede la camera", "no, perche' e' passata alla WSL con usbipd (busid " + attached[0]["busid"] + ")")
        else:
            add(FAIL, "Windows vede la camera", "nessuna RealSense collegata",
                "cavo dati USB 3 ben inserito, porta USB 3 del PC (blu/SS o USB-C), niente hub; poi ricontrolla")
        if usb is None:
            add(SKIP, "usbipd", "usbipd non installato o non raggiungibile da qui")
        for d in realsense_usbipd:
            owner = {"Not shared": (OK, "Windows (strada consigliata: ponte realsense_bridge.py)"),
                     "Attached": (OK, "WSL (usbipd attach): Windows non puo' usarla"),
                     "Shared": (WARN, "condivisa ma non collegata alla WSL: la usa ancora Windows"),
                     "Shared (forced)": (FAIL, "vincolata con --force e non collegata: NON la puo' usare nessuno")}[d["state"]]
            add(owner[0], f"chi possiede la camera (usbipd {d['busid']})", owner[1],
                f"PowerShell amministratore: usbipd unbind --busid {d['busid']} (torna a Windows)" if owner[0] != OK else "")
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
        add(INFO, "Linux vede la camera", "no (normale se la camera resta a Windows e si usa il ponte)")
    listening, connected = port_users("t", BRIDGE_PORT), [l for l in (run(["ss", "-tn"]) or "").splitlines()
                                                          if f":{BRIDGE_PORT} " in l + " " and "ESTAB" in l]
    add(INFO, "ponte Windows -> container", ("ricevitore in ascolto" if listening else "ricevitore spento") +
        (", mittente collegato" if connected else ", nessun mittente collegato") + f" (porta TCP {BRIDGE_PORT})")
    if args.probe:
        probe_camera(bool(linux))


def probe_camera(seen_by_linux: bool) -> None:
    """Diagnosi vera (apre la camera): dove la camera ha i driver."""
    if not seen_by_linux and windows():
        out = run(["bash", str(ROOT / "scripts/rs_windows.sh"), "scripts/realsense_probe.py"], timeout=120)
        where = "Python di Windows"
    else:
        out = run([sys.executable, str(ROOT / "scripts/realsense_probe.py")], timeout=120)
        where = "Python locale"
    if not out:
        add(SKIP, "diagnosi RealSense", f"non eseguita ({where} senza pyrealsense2?): vedi docs/guida/02-camera-realsense.md")
        return
    usb = re.search(r"usb_type_descriptor\s+(\S+)", out)
    verdict = re.search(r"ESITO: (.*)", out)
    text = (f"USB {usb[1]}; " if usb else "") + (verdict[1] if verdict else out.strip().splitlines()[-1])
    status = OK if verdict and "trasmette colore e profondita'" in verdict[1] else WARN if verdict and "colore trasmette" in verdict[1] else FAIL
    add(status, f"diagnosi RealSense ({where})", text, "" if status == OK else "porta/cavo USB 3; chiudi il Viewer; scripts/realsense_probe.py --reset")


# ------------------------------------------------------------------------------------------------ robot
def check_robot(args) -> None:
    print("\n=== KUKA (Ethernet, FRI) ===")
    mode = wsl_mode()
    add(INFO, "sistema", "Linux nativo" if mode is None else f"WSL, rete '{mode}'")
    addrs = ipv4_by_interface()
    mine = [i for i, a in addrs.items() if any(x.startswith(args.pc_ip + "/") for x in a)]
    clash = [f"{i} {x}" for i, a in addrs.items() for x in a if x.startswith("192.168.10.") and i not in mine]
    win_has_ip = bool((ps(f"Get-NetIPAddress -IPAddress {args.pc_ip} -ErrorAction SilentlyContinue | "
                          "ForEach-Object { $_.InterfaceAlias }") or "").strip()) if windows() else False
    if mine:
        iface = mine[0]
        try:
            carrier = Path(f"/sys/class/net/{iface}/carrier").read_text().strip() == "1"
        except OSError:
            carrier = None
        add(OK, "indirizzo del PC", f"{args.pc_ip} su {iface}")
        if carrier is False:
            add(FAIL, "cavo", f"{iface} non ha segnale (carrier 0)", "cavo nella porta X66 del controller, controller acceso")
    elif mode == "nat" and win_has_ip:
        add(FAIL, "indirizzo del PC", f"{args.pc_ip} e' su Windows, ma la WSL e' in rete NAT: i pacchetti FRI del controller si "
            "fermano a Windows e il driver nella WSL non li riceve (sulla smartPAD: 'Timeout before FRI connection quality reached GOOD')",
            "rete 'mirrored' (docs/robot-reale-fri.md, Via B) oppure adattatore USB-Ethernet passato alla WSL con usbipd (Via A)")
    elif mode == "nat" and not [i for i in os.listdir("/sys/class/net") if i not in addrs and re.match(r"(eth|enx|usb)", i)]:
        add(FAIL, "indirizzo del PC", f"nessuna interfaccia ha {args.pc_ip}, e con la rete WSL 'nat' la scheda Ethernet del PC "
            "non arriva alla WSL", "Via A: adattatore USB-Ethernet passato alla WSL (usbipd attach) e poi ip addr add; "
            "Via B: networkingMode=mirrored + IP fisso su Windows (docs/guida/04-kuka.md, sezione Rete)")
    else:
        candidates = [i for i in os.listdir("/sys/class/net") if i not in addrs and re.match(r"(eth|enx|enp|eno|usb)", i)]
        add(FAIL, "indirizzo del PC", f"nessuna interfaccia ha {args.pc_ip}" +
            (f"; interfacce cablate senza IPv4: {', '.join(candidates)}" if candidates else ""),
            f"sudo ip addr add {args.pc_ip}/24 dev {candidates[0] if candidates else '<interfaccia>'} && sudo ip link set "
            f"{candidates[0] if candidates else '<interfaccia>'} up  (nessun gateway; va rifatto a ogni avvio della WSL)")
    if clash:
        add(WARN, "altre reti su 192.168.10.x", ", ".join(clash), "scollegale durante la sessione (es. Wi-Fi sulla stessa sottorete)")
    if windows():
        adapters = (ps("Get-NetAdapter -Physical | Where-Object { $_.MediaType -eq '802.3' } | ForEach-Object { "
                       "'{0}|{1}|{2}|{3}' -f $_.Name, $_.InterfaceDescription, $_.Status, $_.LinkSpeed }") or "").strip().splitlines()
        for line in adapters:
            name, desc, status, speed = (line.split("|") + ["", "", "", ""])[:4]
            add(INFO, f"scheda Windows '{name}'", f"{desc}, {status}" + (f", {speed}" if status == "Up" else ""))
        nets = [d for d in usbipd_devices() or [] if USB_NET.search(d["name"])]
        for d in nets:
            add(INFO, f"adattatore USB di rete (usbipd {d['busid']})", f"{d['name']}: {d['state']}")
            if mode == "nat" and not mine and d["state"] != "Attached":
                add(WARN, "adattatore USB-Ethernet", "non e' collegato alla WSL",
                    f"PowerShell amministratore: usbipd bind --busid {d['busid']}; usbipd attach --wsl --busid {d['busid']}")
        if mode == "mirrored":
            check_hyperv_firewall()
    elif mode is None:
        ufw = (run(["systemctl", "is-active", "ufw"]) or "").strip()
        if ufw == "active":
            add(WARN, "firewall ufw attivo", "puo' bloccare FRI (UDP 30200 in ingresso)",
                f"sudo ufw allow in from {args.robot_ip} to any port {FRI_PORT} proto udp")
    ping = run(["ping", "-c", "3", "-W", "1", args.robot_ip], timeout=10) or ""
    got = re.search(r"(\d+) (?:packets )?received", ping)
    alive = bool(got and int(got[1]) > 0)
    add(OK if alive else FAIL, "controller KUKA", f"ping {args.robot_ip}: " + ("risponde" if alive else "nessuna risposta"),
        "" if alive else "cavo in X66, controller acceso, IP del PC corretto; poi scripts/check_connections.py fri-listen")
    users = port_users("u", FRI_PORT)
    add(INFO, "porta FRI", f"UDP {FRI_PORT} " + ("in uso: un driver e' avviato" if users else "libera: driver spento"))


def check_hyperv_firewall() -> None:
    action = (ps(f"(Get-NetFirewallHyperVVMSetting -PolicyStore ActiveStore -Name '{WSL_VM_ID}').DefaultInboundAction") or "").strip()
    rules = (ps(f"Get-NetFirewallHyperVRule -VMCreatorId '{WSL_VM_ID}' -ErrorAction SilentlyContinue | Where-Object "
                f"{{ $_.Direction -eq 'Inbound' -and $_.Action -eq 'Allow' -and ($_.LocalPorts -contains '{FRI_PORT}') }} | "
                "ForEach-Object { $_.Name }") or "").strip()
    if not action:
        add(SKIP, "firewall Hyper-V della WSL", "non leggibile da qui",
            f"controlla a mano: Get-NetFirewallHyperVVMSetting -Name '{WSL_VM_ID}' (PowerShell amministratore)")
    elif action == "Allow" or rules:
        add(OK, "firewall Hyper-V della WSL", f"ingresso consentito ({'regola ' + rules if rules else 'predefinito Allow'})")
    else:
        add(WARN, "firewall Hyper-V della WSL", f"ingresso predefinito '{action}': FRI (UDP {FRI_PORT}) puo' essere bloccato",
            f"PowerShell amministratore: Set-NetFirewallHyperVVMSetting -Name '{WSL_VM_ID}' -DefaultInboundAction Allow")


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
            "LBRServer avviato? IP client nei dialoghi = " + args.pc_ip + "? cavo e ping ok? WSL in NAT o firewall che blocca?")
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
    if not windows() and args.group != "fri-listen":
        add(INFO, "Windows", "non raggiungibile da qui (container o Linux nativo): i controlli lato Windows sono saltati")
    if args.group in ("all", "camera"):
        check_camera(args)
    if args.group in ("all", "robot"):
        check_robot(args)
    if args.group == "fri-listen":
        fri_listen(args)
    failed = any(r["status"] == FAIL for r in results)
    print("\nESITO:", "ci sono FAIL: segui i rimedi (->) prima di avviare driver e camera" if failed else
          "collegamenti a posto: ora i controlli ROS 2 nel container (bash scripts/check_robot.sh, check_camera.sh)")
    try:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps({"group": args.group, "time": time.strftime("%Y-%m-%dT%H:%M:%S"),
                                              "results": results}, indent=2, ensure_ascii=False))
    except OSError:
        pass
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
