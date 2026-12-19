#!/usr/bin/env bash
# 実機（G1 の PC: Ubuntu 20.04 / Python 3.8）で動かすための依存を一括で入れる。
# 何度実行してもよい（入っているものは飛ばす）。
#
#   bash scripts/setup.sh
#
# 入れるもの:
#   apt : ROS 2 Foxy（rclpy, message_filters, tf2_ros, sensor_msgs）、realsense2_camera、
#         tesseract-ocr（eng）、fonts-noto-cjk、ビルド道具
#   pip : requirements.txt の numpy scipy pyyaml Pillow pytest、pyserial、
#         OpenCV（aruco が使えないときだけ opencv-python-headless<4.11）
#   src : cyclonedds 0.10.x と unitree_sdk2_python（unitree_sdk2py が import できないときだけ）
#         置き場所は SRC_DIR（既定 ~/src）
#   その他: シリアル（吸着ハンド）のため、ユーザーを dialout に入れる
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC_DIR="${SRC_DIR:-$HOME/src}"
PY=python3

log() { printf '\n\033[1;32m==> %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33m[warn] %s\033[0m\n' "$*"; }

. /etc/os-release
if [ "${VERSION_CODENAME:-}" != "focal" ]; then
    warn "Ubuntu 20.04 (focal) を想定している（いまは ${VERSION_CODENAME:-不明}）。ROS 2 Foxy が入らないかもしれない"
fi

# --- ROS 2 Foxy の apt リポジトリ ---
if [ ! -d /opt/ros/foxy ] && [ ! -f /etc/apt/sources.list.d/ros2.list ] && [ ! -f /etc/apt/sources.list.d/ros2.sources ]; then
    log "ROS 2 の apt リポジトリを追加"
    sudo apt-get update
    sudo apt-get install -y curl software-properties-common
    sudo add-apt-repository -y universe
    ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
          | grep -F '"tag_name"' | awk -F'"' '{print $4}')
    curl -fsSL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${VERSION_CODENAME}_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
fi

# --- apt ---
log "apt のパッケージを入れる"
sudo apt-get update
sudo apt-get install -y \
    git cmake build-essential curl \
    python3 python3-pip python3-dev python3-venv \
    ros-foxy-ros-base ros-foxy-message-filters ros-foxy-tf2-ros ros-foxy-sensor-msgs \
    ros-foxy-realsense2-camera \
    tesseract-ocr tesseract-ocr-eng fonts-noto-cjk

# --- pip ---
log "Python のパッケージを入れる"
$PY -m pip install --user --upgrade pip
# OpenCV は requirements.txt から外して、aruco の有無で決める（Jetson の apt の OpenCV を壊さないため）
grep -v -i '^opencv' "$REPO/requirements.txt" | sed 's/#.*//' | grep -v '^\s*$' > /tmp/ikbase-req.txt
$PY -m pip install --user -r /tmp/ikbase-req.txt pyserial
if $PY -c 'import cv2, sys; sys.exit(0 if hasattr(cv2, "aruco") else 1)' 2>/dev/null; then
    echo "OpenCV（aruco 付き）はすでにある: $($PY -c 'import cv2; print(cv2.__version__)')"
else
    $PY -m pip install --user 'opencv-python-headless<4.11'
fi

# --- unitree_sdk2py（cyclonedds 0.10.x が要る） ---
if $PY -c 'import unitree_sdk2py' 2>/dev/null; then
    echo "unitree_sdk2py はすでにある"
else
    log "cyclonedds 0.10.x をビルド（${SRC_DIR}/cyclonedds）"
    mkdir -p "$SRC_DIR"
    [ -d "$SRC_DIR/cyclonedds" ] || git clone -b releases/0.10.x https://github.com/eclipse-cyclonedds/cyclonedds "$SRC_DIR/cyclonedds"
    # ROS の環境を混ぜずにビルドする
    env -i HOME="$HOME" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin bash -c "
        set -e
        cmake -S '$SRC_DIR/cyclonedds' -B '$SRC_DIR/cyclonedds/build' -DCMAKE_INSTALL_PREFIX='$SRC_DIR/cyclonedds/install' -DBUILD_EXAMPLES=OFF
        cmake --build '$SRC_DIR/cyclonedds/build' --target install -j\$(nproc)
    "
    log "unitree_sdk2_python を入れる（${SRC_DIR}/unitree_sdk2_python）"
    [ -d "$SRC_DIR/unitree_sdk2_python" ] || git clone https://github.com/unitreerobotics/unitree_sdk2_python "$SRC_DIR/unitree_sdk2_python"
    CYCLONEDDS_HOME="$SRC_DIR/cyclonedds/install" $PY -m pip install --user -e "$SRC_DIR/unitree_sdk2_python"
fi

# --- シリアル ---
if ! id -nG "$USER" | grep -qw dialout; then
    log "$USER を dialout に入れる（ログインし直すと有効）"
    sudo usermod -aG dialout "$USER"
fi

# --- 確認 ---
log "import の確認"
# shellcheck disable=SC1091
set +u; . /opt/ros/foxy/setup.bash; set -u
$PY - <<'EOF'
import importlib
for name in ["numpy", "scipy", "yaml", "PIL", "cv2", "serial", "pytest",
             "rclpy", "message_filters", "tf2_ros", "sensor_msgs.msg", "unitree_sdk2py"]:
    try:
        importlib.import_module(name)
        print("ok  ", name)
    except Exception as exc:
        print("NG  ", name, "-", exc)
import cv2
print("aruco:", hasattr(cv2, "aruco"))
EOF
command -v tesseract >/dev/null && echo "ok   tesseract $(tesseract --version 2>&1 | head -1)"
[ -f /usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc ] && echo "ok   NotoSansCJK"

cat <<EOF

完了。使う前に:
  source /opt/ros/foxy/setup.bash
  config/sequence.yaml の robot.interface（NIC）、hand.port（吸着ハンドのシリアル）、camera の topic を現場に合わせる
EOF
