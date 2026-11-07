#!/usr/bin/env bash
# Installs the path B onboard service on the onboard computer (Radxa ZERO 3W, Radxa OS / Debian 12 "bookworm").
# Idempotent: run it again after `git pull` to update the code; an existing config is never overwritten.
#
#   sudo bash src/onboard/deploy/install.sh                      # everything
#   sudo bash src/onboard/deploy/install.sh --wifi-ap gesture-cine --wifi-pass 'a long passphrase'
#
# Options:
#   --root DIR        install under DIR instead of / (staging, tests)
#   --pin N           web page PIN for a NEW config (default: 6 random digits, printed once)
#   --wifi-ap SSID    create/update a NetworkManager access point connection "gesture-cine-ap"
#   --wifi-pass P     its WPA2 passphrase (8–63 characters; required with --wifi-ap)
#   --wifi-band a|bg  a = 5 GHz (default: keeps 2.4 GHz free for a 2.4 GHz radio link), bg = 2.4 GHz
#   --wifi-ifname IF  the Wi-Fi interface (default wlan0; see `nmcli device`)
#   --no-apt --no-user --no-pip --no-models --no-systemctl   skip a step
#
# Steps: apt packages → system user → code into /opt/gesture-cine/src → venv + MediaPipe → models →
# config /etc/gesture-cine/onboard.json → systemd unit → (optional) Wi-Fi access point.
# NOT verified on the board yet (written against the Radxa, Debian and NetworkManager documentation).
set -euo pipefail

ROOT="/"
PIN=""
AP_SSID=""
AP_PASS=""
AP_BAND="a"
AP_IFNAME="wlan0"
DO_APT=1; DO_USER=1; DO_PIP=1; DO_MODELS=1; DO_SYSTEMCTL=1
SERVICE_USER="gesture-cine"
MEDIAPIPE_VERSION="1.2.2"     # the version the author's bench clips were extracted with; aarch64 wheel on PyPI

while [ $# -gt 0 ]; do
  case "$1" in
    --root) ROOT="$2"; shift 2 ;;
    --pin) PIN="$2"; shift 2 ;;
    --wifi-ap) AP_SSID="$2"; shift 2 ;;
    --wifi-pass) AP_PASS="$2"; shift 2 ;;
    --wifi-band) AP_BAND="$2"; shift 2 ;;
    --wifi-ifname) AP_IFNAME="$2"; shift 2 ;;
    --no-apt) DO_APT=0; shift ;;
    --no-user) DO_USER=0; shift ;;
    --no-pip) DO_PIP=0; shift ;;
    --no-models) DO_MODELS=0; shift ;;
    --no-systemctl) DO_SYSTEMCTL=0; shift ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

say() { printf '==> %s\n' "$*"; }
ROOT="${ROOT%/}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$(cd "$HERE/../.." && pwd)"                       # the repository's src/
PREFIX="$ROOT/opt/gesture-cine"
ETC="$ROOT/etc/gesture-cine"
VAR="$ROOT/var/lib/gesture-cine"
UNIT_DIR="$ROOT/etc/systemd/system"
UNIT="gesture-cine-onboard.service"
CONFIG="$ETC/onboard.json"
PY_SYSTEM="python3"
PACKAGES="onboard msp_bridge vision_engine bench communication_real_world"
MODULES="demo_webcam.py"

if [ -z "$ROOT" ] && [ "$(id -u)" -ne 0 ]; then
  echo "run as root (sudo), or use --root DIR for a staging install" >&2
  exit 1
fi
if [ -n "$AP_SSID" ] && { [ ${#AP_PASS} -lt 8 ] || [ ${#AP_PASS} -gt 63 ]; }; then
  echo "--wifi-pass must be 8–63 characters" >&2
  exit 2
fi
case "$AP_BAND" in a|bg) ;; *) echo "--wifi-band must be a or bg" >&2; exit 2 ;; esac

# ------------------------------------------------------------------ 1. packages
if [ "$DO_APT" = 1 ]; then
  say "apt packages"
  # python3-opencv: Debian's OpenCV is built with GStreamer (the CSI camera pipeline); the pip wheels are not.
  # python3-matplotlib: `import mediapipe` imports matplotlib (tasks/python/vision/drawing_utils.py in 1.2.2).
  # libegl1/libgles2: libmediapipe.so links libEGL.so.1 and libGLESv2.so.2 even for CPU inference.
  apt-get update
  DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    python3 python3-venv python3-pip python3-numpy python3-opencv python3-matplotlib python3-serial \
    gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good libegl1 libgles2
fi

# ------------------------------------------------------------------ 2. user
if [ "$DO_USER" = 1 ]; then
  if ! id -u "$SERVICE_USER" >/dev/null 2>&1; then
    say "system user $SERVICE_USER"
    useradd --system --user-group --home-dir /var/lib/gesture-cine --shell /usr/sbin/nologin "$SERVICE_USER"
  fi
  usermod -a -G dialout,video "$SERVICE_USER"      # /dev/ttyS*, /dev/video*
fi

# ------------------------------------------------------------------ 3. code (atomic swap)
say "code → $PREFIX/src"
mkdir -p "$PREFIX" "$ETC" "$VAR/models" "$UNIT_DIR"
STAGE="$PREFIX/src.new"
rm -rf "$STAGE" "$PREFIX/src.old"
mkdir -p "$STAGE"
for p in $PACKAGES; do cp -R "$SRC/$p" "$STAGE/"; done
for m in $MODULES; do cp "$SRC/$m" "$STAGE/"; done
find "$STAGE" -name '__pycache__' -type d -prune -exec rm -rf {} +
find "$STAGE" -name '*.pyc' -delete
if [ -d "$PREFIX/src" ]; then mv "$PREFIX/src" "$PREFIX/src.old"; fi
mv "$STAGE" "$PREFIX/src"
rm -rf "$PREFIX/src.old"
if [ -f "$SRC/../.git/HEAD" ] && command -v git >/dev/null 2>&1; then
  git -C "$SRC/.." rev-parse --short HEAD > "$PREFIX/VERSION" 2>/dev/null || true
fi

# ------------------------------------------------------------------ 4. venv + MediaPipe
VENV_PY="$PREFIX/venv/bin/python"
if [ "$DO_PIP" = 1 ]; then
  if [ ! -x "$VENV_PY" ]; then
    say "venv (with system site packages: numpy, OpenCV with GStreamer, matplotlib, pyserial from apt)"
    "$PY_SYSTEM" -m venv --system-site-packages "$PREFIX/venv"
  fi
  say "mediapipe==$MEDIAPIPE_VERSION (--no-deps: keep Debian's OpenCV instead of opencv-contrib-python)"
  "$VENV_PY" -m pip install --disable-pip-version-check --no-deps "mediapipe==$MEDIAPIPE_VERSION" \
    "absl-py~=2.3" "flatbuffers~=25.9"
  RUN_PY="$VENV_PY"
else
  RUN_PY="$PY_SYSTEM"
fi

# ------------------------------------------------------------------ 5. models (needs internet once)
if [ "$DO_MODELS" = 1 ]; then
  say "MediaPipe models → $VAR/models (SHA-256 pinned in bench/models.py)"
  PYTHONPATH="$PREFIX/src" "$RUN_PY" -c "
from bench.models import ensure_model
for name in ('hand_landmarker', 'pose_landmarker_lite', 'pose_landmarker_full'):
    print(ensure_model(name, model_dir='$VAR/models', log=print))"
fi

# ------------------------------------------------------------------ 6. config (never overwritten)
if [ -f "$CONFIG" ]; then
  say "config kept: $CONFIG"
  PYTHONPATH="$PREFIX/src" "$RUN_PY" -m onboard --config "$CONFIG" --check-config
else
  if [ -z "$PIN" ]; then
    PIN="$(printf '%06d' "$(( $(od -An -N4 -tu4 /dev/urandom | tr -d ' \n') % 1000000 ))")"
  fi
  say "new config: $CONFIG (web PIN: $PIN — write it down)"
  umask 027
  PYTHONPATH="$PREFIX/src" "$RUN_PY" -m onboard --print-default-config --pin "$PIN" > "$CONFIG.tmp"
  mv "$CONFIG.tmp" "$CONFIG"
  umask 022
fi
if [ "$DO_USER" = 1 ]; then
  chown -R "$SERVICE_USER:$SERVICE_USER" "$ETC" "$VAR"
  chmod 750 "$ETC"; chmod 640 "$CONFIG"
fi

# ------------------------------------------------------------------ 7. systemd unit
if ! cmp -s "$HERE/$UNIT" "$UNIT_DIR/$UNIT"; then
  say "systemd unit → $UNIT_DIR/$UNIT"
  install -m 644 "$HERE/$UNIT" "$UNIT_DIR/$UNIT"
fi
if [ "$DO_SYSTEMCTL" = 1 ]; then
  systemctl daemon-reload
  systemctl enable "$UNIT"
  systemctl restart "$UNIT"
  say "service: $(systemctl is-active "$UNIT" || true)  (logs: journalctl -u $UNIT -f)"
fi

# ------------------------------------------------------------------ 8. Wi-Fi access point (optional)
if [ -n "$AP_SSID" ]; then
  say "Wi-Fi access point '$AP_SSID' (band $AP_BAND) — NetworkManager connection gesture-cine-ap"
  if nmcli -t -f NAME connection show | grep -qx "gesture-cine-ap"; then
    nmcli connection modify gesture-cine-ap 802-11-wireless.ssid "$AP_SSID" 802-11-wireless.band "$AP_BAND" \
      wifi-sec.psk "$AP_PASS"
  else
    # The form of Radxa's own guide (common/radxa-os/_ap-and-sta.mdx); `band` is from the nmcli manual.
    nmcli device wifi hotspot ifname "$AP_IFNAME" con-name gesture-cine-ap ssid "$AP_SSID" band "$AP_BAND" \
      password "$AP_PASS"
  fi
  nmcli connection modify gesture-cine-ap connection.autoconnect yes
  nmcli connection up gesture-cine-ap || echo "could not start the access point now; it starts on the next boot" >&2
  say "page: http://10.42.0.1:8080/ (NetworkManager's default address for a shared connection)"
fi
say "done"
