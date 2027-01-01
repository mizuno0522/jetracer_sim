#!/bin/bash
# お試し: ROS 2 を入れずに、Docker だけで車を走らせる。Mac・Windows (WSL2)・Linux 共通。
#   ./scripts/try_docker.sh           # 起動する。初回は組み立てに数分かかる。Ctrl-C で止める
#   ./scripts/try_docker.sh shell     # 動いている sim の中に入り、ros2 の命令を試す (別の窓で)
#   ./scripts/try_docker.sh test      # 単体テストと、1 周走れるかの確認
#   PORT=8081 ./scripts/try_docker.sh # 8080 番がほかで使われているとき
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
IMG=jetracer-sim:try; NAME=jetracer_try; PORT="${PORT:-8080}"
docker info >/dev/null 2>&1 || { echo "Docker が動いていません。./scripts/doctor.sh で確かめてください" >&2; exit 1; }
if [ "$1" = shell ]; then exec docker exec -it "$NAME" bash; fi
echo "組み立て中… (初回は数分。2 回目からはすぐ)"
# 要るファイルだけを一時フォルダーに写して組み立てる (unity/ は大きい)。buildx の無い Docker でも動く
CTX="$(mktemp -d)"; trap 'rm -rf "$CTX"' EXIT
mkdir -p "$CTX/unity" "$CTX/ros_ws"
cp -R "$HERE/scripts" "$HERE/tools" "$CTX/"; cp "$HERE/unity/course.json" "$CTX/unity/"; cp -R "$HERE/ros_ws/src" "$CTX/ros_ws/"
rm -rf "$CTX/ros_ws/src/ros_tcp_endpoint"      # Unity との中継。お試しでは使わない
docker build -t "$IMG" -f "$HERE/docker/try.Dockerfile" "$CTX"
rm -rf "$CTX"
if [ "$1" = test ]; then exec docker run --rm "$IMG" ./scripts/smoke_test.sh; fi
echo "起動します。10 秒ほど待って、ブラウザで開いてください:"
echo "  車が見ている画   http://localhost:$PORT/stream?topic=/camera/image_raw&width=672&height=672&qos_profile=sensor_data"
echo "止めるとき: Ctrl-C"
TTY=""; [ -t 0 ] && TTY="-it"
exec docker run --rm --init $TTY --name "$NAME" -p "127.0.0.1:$PORT:8080" "$IMG"
