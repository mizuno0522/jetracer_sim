#!/bin/bash
# このパソコンで JetRacer sim の何ができるかを調べ、足りない物と、次に打つ命令を表示する。
# 調べるだけで、何も変えない。sudo も要らない。Mac・Windows (WSL2)・Ubuntu・Jetson のどれでも動く。
#   ./scripts/doctor.sh
HERE="$(cd "$(dirname "$0")/.." && pwd)"
ok()   { echo "  [OK]   $1"; }
ng()   { echo "  [なし] $1"; [ -n "$2" ] && echo "         → $2"; }
note() { echo "  [注意] $1"; [ -n "$2" ] && echo "         → $2"; }
have() { command -v "$1" >/dev/null 2>&1; }

OS=$(uname -s); ARCH=$(uname -m); DIST=""; VER=""
if [ -f /etc/os-release ]; then DIST=$(. /etc/os-release; echo "$ID"); VER=$(. /etc/os-release; echo "$VERSION_ID"); fi
WSL=0; grep -qi microsoft /proc/version 2>/dev/null && WSL=1
JETSON=0; [ -f /etc/nv_tegra_release ] && JETSON=1
UBUNTU=0; [ "$DIST" = ubuntu ] && [ "$VER" = 22.04 ] && UBUNTU=1

echo "== このパソコン"
if   [ "$JETSON" = 1 ]; then echo "  Jetson (Ubuntu $VER)"
elif [ "$WSL" = 1 ];    then echo "  Windows の WSL2 ($DIST $VER)"
elif [ "$OS" = Darwin ]; then echo "  Mac ($ARCH)"
else echo "  ${DIST:-$OS} $VER ($ARCH)"; fi
if [ "$OS" = Darwin ]; then MEM=$(( $(sysctl -n hw.memsize) / 1073741824 ))
else MEM=$(awk '/MemTotal/{printf "%.0f", $2/1048576}' /proc/meminfo); fi
FREE=$(df -Pk "$HERE" | awk 'NR==2{printf "%d", $4/1048576}')
[ "$MEM" -ge 8 ] && ok "メモリ ${MEM} GB" || note "メモリ ${MEM} GB (8 GB 以上を推奨)" "ほかのアプリを閉じてから動かす"
[ "$FREE" -ge 10 ] && ok "ディスクの空き ${FREE} GB" || note "ディスクの空き ${FREE} GB (10 GB 以上を推奨)" "空きを増やしてから始める"

echo "== A. お試し (Docker。ROS 2 を入れずに、ブラウザで見る)"
A=0
if ! have docker; then ng "Docker" "https://docs.docker.com/get-started/get-docker/ から入れる"
elif ! docker info >/dev/null 2>&1; then ng "Docker は入っているが、動いていないか、使う権限がない" "Docker Desktop を起動する (Ubuntu なら sudo usermod -aG docker \$USER のあと、ログインし直す)"
else ok "Docker"; A=1; fi

echo "== B. 本格的に使う (Ubuntu 22.04 に ROS 2 Humble を入れる)"
B=""
if [ "$UBUNTU" != 1 ]; then ng "Ubuntu 22.04" "このパソコンでは A を使う"
else
  ok "Ubuntu 22.04"
  if [ -f /opt/ros/humble/setup.bash ]; then ok "ROS 2 Humble"; else ng "ROS 2 Humble"; B=host; fi
  if [ -f /opt/ros/humble/share/rmw_cyclonedds_cpp/package.xml ]; then ok "通信の部品 (Cyclone DDS)"; else ng "通信の部品 (Cyclone DDS)"; B=host; fi
  if have colcon; then ok "組み立ての道具 (colcon)"; else ng "組み立ての道具 (colcon)"; B=host; fi
  for m in numpy scipy yaml cv2; do
    PYTHONNOUSERSITE=1 python3 -c "import $m" 2>/dev/null && ok "Python の $m" || { ng "Python の $m"; B=host; }
  done
  if [ -d "$HERE/ros_ws/install/minicar_sim" ]; then ok "このリポジトリの組み立て (build)"; else ng "このリポジトリの組み立て (build)"; [ -z "$B" ] && B=build; fi
  echo "  -- Unity の画面で見るとき (パソコンだけ。無くても走る)"
  if [ "$ARCH" != x86_64 ]; then note "組み立て済みの Unity 画面は x86_64 用だけ" "このマシンでは、簡単な描画 (OpenCV) で動かす"
  else
    [ -e "$HERE/ros_ws/src/ros_tcp_endpoint" ] && ok "Unity との中継" || ng "Unity との中継" "./scripts/setup_ws.sh のあと ./scripts/build.sh"
    [ -x "${JETRACER_UNITY_PLAYER:-$HOME/jetracer/unity/player}/MinicarSim.x86_64" ] && ok "Unity の画面 (プレイヤー)" || ng "Unity の画面 (プレイヤー)" "./scripts/get_unity_player.sh"
  fi
fi

echo
echo "== 次に打つ命令"
ROLE=pc; [ "$JETSON" = 1 ] && ROLE=jetson
if   [ "$UBUNTU" = 1 ] && [ -z "$B" ];      then echo "  ./scripts/run_sim_local.sh        # 準備はできている。車が走る"
elif [ "$UBUNTU" = 1 ] && [ "$B" = build ]; then echo "  ./scripts/build.sh"
elif [ "$A" = 1 ];                          then echo "  ./scripts/try_docker.sh           # ブラウザで車が走るのを見る"
  [ "$UBUNTU" = 1 ] && echo "  sudo ./scripts/setup_host.sh $ROLE --no-net   # ROS 2 をこのパソコンに入れて本格的に使うなら、こちら"
elif [ "$UBUNTU" = 1 ];                     then echo "  sudo ./scripts/setup_host.sh $ROLE --no-net"
else echo "  Docker を入れて起動し、もう一度 ./scripts/doctor.sh"; fi
echo "  くわしい手順: docs/first_steps.md"
