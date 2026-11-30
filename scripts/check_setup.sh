#!/usr/bin/env bash
# Read-only check of the set-up. It does not move the robot and it changes nothing.
# Use: bash scripts/check_setup.sh [robot IP]   (default 172.16.0.3)

ROBOT_IP="${1:-172.16.0.3}"
LIBFRANKA_DIR="${LIBFRANKA_DIR:-$HOME/franka/libfranka}"

section() { printf '\n== %s ==\n' "$1"; }

section "Date and host"
date
hostname

section "Kernel (real-time kernels show PREEMPT_RT)"
uname -r
uname -v

section "Network interfaces"
ip -brief addr

section "NetworkManager connections"
nmcli -f NAME,TYPE,DEVICE con show 2>/dev/null || echo "nmcli not available"

section "Wired profile 'Franka Connection' (IPv4)"
nmcli con show "Franka Connection" 2>/dev/null | grep -E '^ipv4\.(method|addresses|never-default)' || echo "profile not found"

section "Ping $ROBOT_IP"
ping -c 3 -W 1 "$ROBOT_IP" || echo "RESULT: no reply from $ROBOT_IP"

section "Desk at https://$ROBOT_IP (HTTP code; 200 or 30x means Desk answers)"
curl -sk -o /dev/null -w '%{http_code}\n' --max-time 5 "https://$ROBOT_IP" || echo "RESULT: no answer"

section "libfranka from apt (expect none for a Panda)"
dpkg -l | grep -i franka || echo "none"

section "libfranka build in $LIBFRANKA_DIR"
if [ -d "$LIBFRANKA_DIR" ]; then
  git -C "$LIBFRANKA_DIR" describe --tags 2>/dev/null || echo "version unknown"
  ls "$LIBFRANKA_DIR/build/examples" 2>/dev/null | grep -vE '\.(cmake|make)$|CMakeFiles|Makefile' | head -40 || echo "not built"
  echo "examples with kIgnore:"
  grep -l "RealtimeConfig::kIgnore" "$LIBFRANKA_DIR"/examples/*.cpp 2>/dev/null | wc -l
else
  echo "not found"
fi

section "Real-time limits for this user (rtprio, memlock)"
ulimit -r
ulimit -l
groups

section "ROS"
ls /opt/ros 2>/dev/null || echo "no ROS in /opt/ros"

section "NVIDIA"
nvidia-smi 2>/dev/null || echo "nvidia-smi not found"

section "ZED SDK"
if [ -d /usr/local/zed ]; then
  ls /usr/local/zed
  ls /usr/local/zed/tools 2>/dev/null
else
  echo "not installed"
fi

section "USB devices (ZED cameras show as Stereolabs or STEREOLABS)"
lsusb

section "Python and PyTorch"
python3 --version
python3 -c "import torch; print('torch', torch.__version__, 'cuda', torch.cuda.is_available(), torch.cuda.get_device_name(0) if torch.cuda.is_available() else '')" 2>/dev/null || echo "torch not importable in this Python (activate ~/venvs/vjepa first)"
