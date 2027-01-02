#!/bin/bash
# sim_host.launch.py を実際に起動し、Unity に渡る車体の名前が設計どおりかを確かめる (Unity は要らない。約 30 秒)。
#   ./tools/checks/launch_cars.sh
# Unity プレイヤーの代わりに、渡された引数を書き出すだけの偽物を起動する。ros_tcp_endpoint は要る。
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
source "$REPO/scripts/sim_env.sh" > /dev/null
export ROS_LOCALHOST_ONLY=1; unset CYCLONEDDS_URI
OUT="$(mktemp -d)"; export OUT
cat > "$OUT/player.sh" <<'P'
#!/bin/bash
printf '%s\n' "$*" > "$OUT/$CASE.txt"; exec sleep 60
P
chmod +x "$OUT/player.sh"
run() {   # run <名前> <ドメイン> <期待する 3 台> [launch の引数...]
  local n=$1 d=$2 want=$3; shift 3
  CASE=$n ROS_DOMAIN_ID=$d timeout -s INT 14 ros2 launch minicar_sim sim_host.launch.py \
    unity_player:="$OUT/player.sh" tcp_port:=$((10100 + d)) "$@" > "$OUT/$n.log" 2>&1
  local got; got=$(sed -E 's/.*-owncar (.*) -rivalcar (.*) -rival2car (.*) -sound .*/\1,\2,\3/' "$OUT/$n.txt" 2>/dev/null)
  if [ "$got" = "$want" ]; then echo "OK $n: $got"; else echo "NG $n: $got (期待 $want、ログ $OUT/$n.log)"; fi | tee -a "$OUT/result"
}
run default 51 nd,rx7,b787 &
run train 52 ,, mlagents:=true sim_mode:=lockstep &
run old 53 default,default,default car:=default rival_car:=default rival2_car:=default &
run pick 54 ae86,rx7,b787 car:=ae86 & wait
run fuji_b787 55 b787,rx7,b787 course:=fuji vehicle_profile:=real_b787 &
run fuji_rx7 56 rx7,rx7,b787 course:=fuji vehicle_profile:=real_rx7 &
run fuji_nd 57 nd,rx7,b787 course:=fuji vehicle_profile:=real_nd & wait
[ "$(grep -c '^OK' "$OUT/result")" = 7 ] && rm -rf "$OUT"
