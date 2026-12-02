#!/usr/bin/env bash
# Set up the wired connection to the KUKA controller and check it. Run it with the cable plugged in (once per
# computer; running it again is safe).
#   bash scripts/setup_network.sh               (finds the Ethernet port by itself)
#   bash scripts/setup_network.sh enx00e04c...  (name the port when the computer has several)
#   bash scripts/setup_network.sh --dry-run     (only print what it would do)
# It creates the NetworkManager connection "kuka-fri": address 192.168.10.11/24, no gateway (internet stays on Wi-Fi).
# Ubuntu may ask for your password in a dialog. It never changes the firewall: it prints the command when needed.
set -o pipefail
ROBOT=192.168.10.10
ME=192.168.10.11
CON=kuka-fri
DRY=0; IFACE=""
for a in "$@"; do case "$a" in --dry-run) DRY=1 ;; -h|--help) sed -n 2,8p "$0"; exit 0 ;; *) IFACE="$a" ;; esac; done
run() { echo "  \$ $*"; [ $DRY -eq 1 ] || "$@"; }
command -v nmcli >/dev/null || { echo "nmcli (NetworkManager) not found. Set $ME/24 on your Ethernet port by hand, see README section 3."; exit 1; }

echo "== 1. Ethernet port"
mapfile -t PORTS < <(nmcli -t -f DEVICE,TYPE device | awk -F: '$2=="ethernet"{print $1}')
if [ -z "$IFACE" ]; then
  if [ ${#PORTS[@]} -eq 0 ]; then
    echo "No Ethernet port found. Plug in the USB-Ethernet adapter (or the dock), then run this again."; exit 1
  elif [ ${#PORTS[@]} -gt 1 ]; then
    echo "Several Ethernet ports: ${PORTS[*]}"
    nmcli -f DEVICE,TYPE,STATE,CONNECTION device | awk 'NR==1 || $2=="ethernet"'
    echo "Run again with the one the robot cable is in, e.g.: bash scripts/setup_network.sh ${PORTS[0]}"; exit 1
  fi
  IFACE="${PORTS[0]}"
fi
echo "  using $IFACE"

echo "== 2. other connections on 192.168.10.x (they would take the robot's traffic)"
CLASH=$(ip -4 -o addr show | awk -v i="$IFACE" '$2!=i && $4 ~ /^192\.168\.10\./ {print $2" "$4}')
if [ -n "$CLASH" ]; then
  echo "  WARNING: $CLASH is also on 192.168.10.x. Disconnect it (e.g. that Wi-Fi) while you use the robot."
else
  echo "  none"
fi

echo "== 3. connection \"$CON\" on $IFACE: $ME/24"
if nmcli -t -f NAME con show | grep -qx "$CON"; then
  run nmcli con modify "$CON" connection.interface-name "$IFACE" ipv4.method manual ipv4.addresses "$ME/24" \
      ipv4.gateway "" ipv4.never-default yes ipv6.method disabled connection.autoconnect yes
else
  run nmcli con add type ethernet ifname "$IFACE" con-name "$CON" ipv4.method manual ipv4.addresses "$ME/24" \
      ipv4.never-default yes ipv6.method disabled connection.autoconnect yes
fi
if [ $DRY -eq 1 ]; then echo "(dry run: nothing changed)"; exit 0; fi
if ! nmcli con up "$CON" >/dev/null 2>&1; then
  echo "  could not bring \"$CON\" up. Is the cable plugged in at both ends (controller port X66) and the controller on?"
  nmcli -f DEVICE,STATE device | awk -v i="$IFACE" 'NR==1 || $1==i'; exit 1
fi
ip -4 -o addr show "$IFACE" | awk '{print "  "$2" "$4}'

echo "== 4. the controller ($ROBOT)"
if ping -c 3 -W 1 "$ROBOT" >/dev/null; then
  echo "  answers"
else
  echo "  NO ANSWER. Check the cable (port X66 on the controller) and that the controller has booted."; exit 1
fi

echo "== 5. firewall and port"
if grep -qs "^ENABLED=yes" /etc/ufw/ufw.conf; then
  echo "  ufw is on. Let FRI through once (otherwise the driver waits forever with 'Awaiting robot heartbeat'):"
  echo "    sudo ufw allow in from $ROBOT to any port 30200 proto udp"
else
  echo "  ufw is off: nothing to do"
fi
if ss -ulpn 2>/dev/null | grep -q ":30200 "; then
  echo "  UDP port 30200 is in use: a driver is already running. Stop it before you start another one."
fi
echo
echo "Network ready. Next: bash scripts/open_mirror_windows.sh, then start LBRServer on the smartPAD (README section 4)."
