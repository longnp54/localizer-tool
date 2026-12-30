#!/usr/bin/env bash
set -euo pipefail

# Deploy and (re)start the localizer on ONE robot, with YOUR map. Run it on the laptop.
# On the robot: build in ~/localizer_ws, map in ~/localizer_map, settings in ~/tb4_localizer.env, log in
# ~/tb4_localizer.log. It runs as tb4-localizer.service: starts at boot and finds itself on the map.
#
# FIRST TIME on a robot add --install (asks the sudo password once): installs the service, a sudoers rule that
# lets ubuntu start/stop/restart ONLY that service without a password and, if the robot has a zenoh-bridge.service,
# a drop-in that restarts the bridge together with turtlebot4.service. Later runs need no password.
# With a Zenoh bridge, every localizer start also restarts the bridge (~3 s without Zenoh on that robot): the
# bridge keeps a route for every publisher it has ever seen, so /<ns>/pose would arrive several times.
#
# USER INPUT:
#   Arg 1 = robot IP, Arg 2 = namespace, Arg 3 = your map (.yaml, with its .pgm next to it)
#   Args 4-6 (optional) = initial pose x y yaw[rad] in the map, for this start only. Without them the robot finds
#   itself from its scan; if the place is ambiguous it waits for /<ns>/initialpose.
#   The lidar range correction comes from tb4_localizer/config/robots.yaml; RC="[a, b, c]" in front overrides it.
# Example:
#   ./deploy_localizer.sh --install ROBOT_IP /robot1 ~/maps/my_room.yaml          # first time
#   ./deploy_localizer.sh ROBOT_IP /robot1 ~/maps/my_room.yaml
#   RC="[0.0, 0.9943, -0.0043]" ./deploy_localizer.sh ROBOT_IP /robot1 ~/maps/my_room.yaml 2.4 1.9 -1.53
INSTALL=0
if [[ "${1:-}" == "--install" ]]; then INSTALL=1; shift; fi
if [[ $# -ne 3 && $# -ne 6 ]]; then
  echo "Usage: $0 [--install] <ROBOT_IP> <NAMESPACE> <MAP_YAML> [x y yaw]"
  exit 1
fi
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$SCRIPT_DIR/../tb4_localizer"
ROBOT_IP="$1"
NS="${2#/}"
MAP_YAML="$3"
if [[ -z "${RC:-}" ]]; then
  RC=$(python3 - "$PKG/config/robots.yaml" "$NS" <<'PY'
import sys, yaml
table = yaml.safe_load(open(sys.argv[1]))['localizer_viewer']['ros__parameters']['range_correction']
print([float(v) for v in table.get(sys.argv[2], [0.0, 1.0, 0.0])])
PY
)
fi
INIT="[]"
[[ $# -eq 6 ]] && INIT="[$4, $5, $6]"
SSH_OPTS=(-o ConnectTimeout=5)
REMOTE="ubuntu@${ROBOT_IP}"

[[ -f "$MAP_YAML" ]] || { echo "[ERROR] no map $MAP_YAML: build your own first (README.md, Part 1)"; exit 1; }
MAP="$(basename "$MAP_YAML")"
PGM="$(dirname "$MAP_YAML")/$(sed -n 's/^image:[[:space:]]*//p' "$MAP_YAML")"
[[ -f "$PGM" ]] || { echo "[ERROR] the image named in $MAP_YAML is not next to it: $PGM"; exit 1; }
[[ "$MAP$(basename "$PGM")" != *" "* ]] || { echo "[ERROR] no spaces in the map file names, please"; exit 1; }
echo "[INFO] $NS @ $ROBOT_IP: map $MAP, range_correction $RC, initial pose $INIT"

ssh "${SSH_OPTS[@]}" "$REMOTE" 'mkdir -p ~/localizer_ws/src ~/localizer_map'
rsync -a --delete --exclude __pycache__ --exclude .pytest_cache -e "ssh ${SSH_OPTS[*]}" "$PKG" "$REMOTE:localizer_ws/src/"
rsync -a -e "ssh ${SSH_OPTS[*]}" "$MAP_YAML" "$PGM" "$REMOTE:localizer_map/"
echo "[INFO] building on the robot"
ssh "${SSH_OPTS[@]}" "$REMOTE" 'cd ~/localizer_ws && source /opt/ros/jazzy/setup.bash && nice colcon build --packages-select tb4_localizer 2>&1 | tail -1'

# Settings read by the service at start. INIT is reset to [] right after the start, so a reboot
# always begins with the global search, never with a stale pose.
ssh -n "${SSH_OPTS[@]}" "$REMOTE" "printf 'NS=%s\\nMAP=%s\\nRC=\"%s\"\\nINIT=\"%s\"\\n' '$NS' '$MAP' '$RC' '$INIT' > ~/tb4_localizer.env"

if [[ $INSTALL -eq 1 ]]; then
  echo "[INFO] installing tb4-localizer.service, its sudoers rule and (with Zenoh) the bridge drop-in (sudo password)"
  scp -q "${SSH_OPTS[@]}" "$SCRIPT_DIR/tb4-localizer.service" "$REMOTE:/tmp/"
  ssh -t "${SSH_OPTS[@]}" "$REMOTE" 'set -e
    sudo install -m 644 -o root -g root /tmp/tb4-localizer.service /etc/systemd/system/tb4-localizer.service
    if systemctl cat zenoh-bridge.service >/dev/null 2>&1; then
      sudo install -d -m 755 /etc/systemd/system/zenoh-bridge.service.d
      printf "[Unit]\nPartOf=turtlebot4.service\n" | sudo tee /etc/systemd/system/zenoh-bridge.service.d/partof-turtlebot4.conf >/dev/null
    fi
    printf "%s\n" "ubuntu ALL=(root) NOPASSWD: /usr/bin/systemctl start tb4-localizer.service, /usr/bin/systemctl stop tb4-localizer.service, /usr/bin/systemctl restart tb4-localizer.service" > /tmp/tb4-localizer.sudoers
    sudo visudo -cf /tmp/tb4-localizer.sudoers
    sudo install -m 440 -o root -g root /tmp/tb4-localizer.sudoers /etc/sudoers.d/tb4-localizer
    sudo systemctl daemon-reload
    sudo systemctl enable tb4-localizer.service
    rm -f /tmp/tb4-localizer.service /tmp/tb4-localizer.sudoers'
elif ! ssh -n "${SSH_OPTS[@]}" "$REMOTE" 'test -f /etc/systemd/system/tb4-localizer.service && sudo -n -l /usr/bin/systemctl restart tb4-localizer.service >/dev/null 2>&1'; then
  echo "[ERROR] tb4-localizer.service is not installed on $ROBOT_IP: run once with --install"
  exit 1
fi

echo "[INFO] (re)starting the localizer service"
# Stop the service, then any copy left by the old manual start (setsid ... &): such a background
# `ros2 launch` ignores SIGINT, so use SIGTERM and finally SIGKILL. "[l]" keeps pkill off this command line.
ssh -n "${SSH_OPTS[@]}" "$REMOTE" "sudo -n /usr/bin/systemctl stop tb4-localizer.service; \
  pkill -TERM -f '[l]ocalizer.launch.py|[t]b4_localizer/localizer ' || true; \
  for i in \$(seq 20); do pgrep -f '[t]b4_localizer/localizer ' >/dev/null || break; sleep 0.5; done; \
  pkill -KILL -f '[l]ocalizer.launch.py|[t]b4_localizer/localizer ' || true; \
  : > ~/tb4_localizer.log; sudo -n /usr/bin/systemctl start tb4-localizer.service; \
  sed -i 's/^INIT=.*/INIT=\"[]\"/' ~/tb4_localizer.env"
sleep 15
ssh -n "${SSH_OPTS[@]}" "$REMOTE" "n=\$(pgrep -fc '[t]b4_localizer/localizer '); echo \"[INFO] localizer processes: \$n (must be 1)\"; \
  systemctl is-active tb4-localizer.service; grep -a -E 'localizer\\]|Error|Traceback' ~/tb4_localizer.log | tail -2" || true
echo "[INFO] done. Live log: ssh ${SSH_OPTS[*]} $REMOTE tail -f tb4_localizer.log"
