#!/usr/bin/env bash
# 无界面启动 SimEnv，自动检查环境是否可用，最后自动关掉。约 3 分钟。
# 检查项：gzserver 不崩、/scan 约 10 Hz、按 2 站立、按 4 + W 键盘行走、按 6 + /cmd_vel 行走、按 8 复位、实时因子。
# 不读任何裁判真值（/ground_truth、/Odometry_gazebo、/gazebo/model_states 等）：
# "狗有没有走动"用雷达自己判断——比较走动前后点云占据的体素集合，重合度明显下降就是动了。
# 用法：bash tools/verify_simenv.sh      可选：SIMENV_DIR=~/SimEnv
set -uo pipefail

SIMENV_DIR="${SIMENV_DIR:-$HOME/SimEnv}"
WORK="$(mktemp -d /tmp/verify_simenv.XXXX)"
KEYS="$WORK/keys"; OUT="$WORK/auto.log"; GZLOG="$SIMENV_DIR/logs/competition_gazebo.log"
pass=0; fail=0
ok()   { printf '\033[1;32m  PASS\033[0m %s\n' "$*"; pass=$((pass+1)); }
bad()  { printf '\033[1;31m  FAIL\033[0m %s\n' "$*"; fail=$((fail+1)); }
info() { printf '       %s\n' "$*"; }

[ -f "$SIMENV_DIR/devel/setup.bash" ] || { echo "没找到 $SIMENV_DIR/devel/setup.bash，先跑 tools/setup_simenv.sh"; exit 2; }
if pgrep -x gzserver >/dev/null || pgrep -x rosmaster >/dev/null; then
  echo "已经有 gzserver/rosmaster 在跑（auto.sh 启动时会把它们全杀掉），先关掉再验证"; exit 2
fi
# 去掉 Claude 桌面应用塞进来的运行时库，避免 ROS 进程加载到它的 libc
if [[ "${LD_LIBRARY_PATH:-}" == *claude-desktop* ]]; then
  LD_LIBRARY_PATH="$(tr ':' '\n' <<<"$LD_LIBRARY_PATH" | grep -v claude-desktop | paste -sd: || true)"; export LD_LIBRARY_PATH
fi
# 用本机默认的 ROS master，不受调用者环境影响
export ROS_MASTER_URI=http://localhost:11311; unset ROS_IP ROS_HOSTNAME
set +u; source "$SIMENV_DIR/devel/setup.bash"; set -u

: > "$KEYS"
[ -f "$GZLOG" ] && mv -f "$GZLOG" "$GZLOG.prev"   # 免得把上一次运行的段错误算进来
echo "启动 SimEnv（无界面、默认传感器全开），结束后输出存到 $SIMENV_DIR/logs/verify_last_auto.log"
# 固定测试配置，不继承调用者的 ENABLE_*、START_CONTROLLER 等环境变量
PROFILE=(GUI=false PAUSED=false START_CONTROLLER=1 CONTROLLER_FOREGROUND=1 START_BUILDING_CONTROL=1
         ENABLE_SENSOR_DATA=1 ENABLE_LIVOX=1 ENABLE_REALSENSE=1 UNITREE_STAND_DURATION=3.0)
for v in $(env | grep -oE '^(ENABLE_[A-Z_]+|START_[A-Z_]+|CONTROLLER_FOREGROUND|UNITREE_[A-Z_]+|GUI|PAUSED)='); do unset "${v%=}"; done
# 控制器从标准输入读按键：接到 tail -f 一个文件上，往文件里写字符就等于按键
( cd "$SIMENV_DIR" && exec setsid env "${PROFILE[@]}" bash -c "tail -f '$KEYS' | stdbuf -oL -eL ./auto.sh" ) > "$OUT" 2>&1 &
LAUNCH_PID=$!
cleanup() {
  local pgid; pgid="$(ps -o pgid= "$LAUNCH_PID" 2>/dev/null | tr -d ' ')"
  if [ -n "$pgid" ]; then kill -INT -- "-$pgid" 2>/dev/null; sleep 5; kill -9 -- "-$pgid" 2>/dev/null; fi
  # auto.sh 启动的 gzserver/rosmaster 有时脱离进程组，按名字补刀（开头已确认没有别人的）
  pkill -9 -x gzserver 2>/dev/null; pkill -9 -x rosmaster 2>/dev/null
  cp -f "$OUT" "$SIMENV_DIR/logs/verify_last_auto.log" 2>/dev/null   # 留着 auto.sh 的输出，出问题时看
  rm -rf "$WORK"; true
}
trap cleanup EXIT
press() { printf '%s' "$1" >> "$KEYS"; }
crashed() { grep -q "Segmentation fault" "$GZLOG" 2>/dev/null; }
wait_for() { # wait_for <秒> <命令...>：成功 0，超时 1，期间 gzserver 崩了 2
  local t=$1; shift
  for _ in $(seq 1 "$t"); do "$@" && return 0; crashed && return 2; sleep 1; done
  return 1
}
# 连续抓 10 帧 /scan（约 1 秒），体素化（0.3 m）后存成集合。Livox 是非重复扫描，每帧射线不同，
# 所以不能逐点比，只能比"哪些空间被打到了"。
grab() { timeout 25 python3 - "$1" <<'PY' 2>/dev/null
import sys, rospy, numpy as np
from sensor_msgs.msg import PointCloud
rospy.init_node('verify_grab', anonymous=True, disable_signals=True)
vox = set()
for _ in range(10):
    m = rospy.wait_for_message('/scan', PointCloud, timeout=10)
    a = np.array([(p.x, p.y, p.z) for p in m.points])
    a = a[np.linalg.norm(a, axis=1) > 0.2]          # 0 = 没回波
    vox |= set(map(tuple, np.floor(a / 0.3).astype(int)))
np.save(sys.argv[1], np.array(sorted(vox)))
PY
}
# 两组体素的重合度 IoU（0~1），越小说明狗的位置/朝向变化越大
iou() { python3 - "$1" "$2" <<'PY'
import sys, numpy as np
a = set(map(tuple, np.load(sys.argv[1]))); b = set(map(tuple, np.load(sys.argv[2])))
print("%.2f" % (len(a & b) / max(1, len(a | b))))
PY
}
moved() { # moved <名字> <基线>：输出与基线的 IoU；抓不到数据输出 -1
  grab "$WORK/$1.npy" && iou "$2" "$WORK/$1.npy" || echo "-1"
}
# 走动判定：IoU 比静止基线低 0.15 以上
is_moved() { awk -v d="$1" -v b="$BASE_IOU" 'BEGIN{exit !(d>=0 && d < b-0.15)}'; }

echo "1/7 等 Gazebo 和控制器就绪（最多 180 秒）"
# 注意：控制器只有在"需要等"关节反馈时才打印 Waiting/ready，Gazebo 先就绪时一行都不打，不能拿它判断
ready() { grep -q "load model to device" "$OUT" && grep -q "SetModelConfiguration: success" "$GZLOG" 2>/dev/null; }
wait_for 180 ready; r=$?
if [ $r = 0 ]; then sleep 5; ok "机器狗已生成、控制器已加载模型"
else
  [ $r = 2 ] && bad "gzserver 段错误（Livox 插件没打补丁？见 docs/06 第 6 节）" || bad "180 秒内控制器没就绪"
  info "最后几行输出："; tail -8 "$OUT" | sed 's/^/       /'; tail -5 "$GZLOG" 2>/dev/null | sed 's/^/       /'
  echo; echo "结果：$pass 通过，$fail 失败"; exit 1
fi

echo "2/7 雷达 /scan（插件启动后有约 5 秒仿真时间的保护期，最多等 90 秒）"
hdr() { timeout 8 rostopic echo -n1 /scan/header 2>/dev/null | awk '/seq/{s=$2}/ secs/{t=$2}/nsecs/{n=$2}END{if(s!="")print s, t+n/1e9}'; }
a=""; deadline=$((SECONDS+90)); while [ $SECONDS -lt $deadline ]; do a="$(hdr)"; [ -n "$a" ] && break; sleep 3; done
if [ -z "$a" ]; then bad "/scan 90 秒内没有数据"
else
  sleep 10; b="$(hdr)"
  # rostopic hz 解析 24000 点的点云太慢，常常一行都打不出来；用 seq 和时间戳差算频率
  rate=$(awk -v a="$a" -v b="$b" 'BEGIN{split(a,x," ");split(b,y," "); if(y[2]>x[2]) printf "%.1f",(y[1]-x[1])/(y[2]-x[2]); else print 0}')
  awk -v r="$rate" 'BEGIN{exit !(r>=8 && r<=12)}' && ok "/scan ${rate} Hz（按仿真时间）" || bad "/scan 频率 ${rate} Hz，期望约 10"
  npts=$(timeout 15 python3 -c "
import rospy; from sensor_msgs.msg import PointCloud
rospy.init_node('verify_npts', anonymous=True, disable_signals=True)
print(len(rospy.wait_for_message('/scan', PointCloud, timeout=10).points))" 2>/dev/null)
  [ "$npts" = 24000 ] && ok "/scan 每帧 24000 点" || bad "/scan 每帧 ${npts:-?} 点，期望 24000（传感器配置被改过？）"
fi

echo "3/7 按 2：站起来"
press 2
wait_for 20 grep -q "Switched from passive to fixed stand" "$OUT" && ok "进入站立（fixed stand）" || bad "按 2 后没进入站立"
sleep 5
grab "$WORK/base.npy"; grab "$WORK/base2.npy"
BASE_IOU=$(iou "$WORK/base.npy" "$WORK/base2.npy" 2>/dev/null || echo 1); info "静止时两次采样的体素重合度 IoU=${BASE_IOU}（基线）"

echo "4/7 按 4 + W：键盘行走"
press 4
wait_for 20 grep -q "Entered RL keyboard mode" "$OUT" && ok "进入 RL 键盘行走模式" || bad "按 4 后没进入行走模式"
for _ in $(seq 1 16); do press w; sleep 0.5; done; press ' '; sleep 2
d=$(moved walk "$WORK/base.npy")
is_moved "$d" && ok "按 W 后狗走动了（与静止时的体素重合度 ${d}）" || bad "按 W 后看不出走动（重合度 ${d}，基线 ${BASE_IOU}）"

echo "5/7 按 6 + /cmd_vel：算法接口"
grab "$WORK/before6.npy"
press 6
wait_for 20 grep -qE "Entered RL /cmd_vel mode|Switched RL command source to /cmd_vel" "$OUT" && ok "进入 /cmd_vel 模式" || bad "按 6 后没进入 /cmd_vel 模式"
timeout 6 rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{angular: {z: 0.6}}' >/dev/null 2>&1
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}' >/dev/null 2>&1; sleep 2
d=$(moved turn "$WORK/before6.npy")
is_moved "$d" && ok "发 /cmd_vel 转向后狗转动了（重合度 ${d}）" || bad "发 /cmd_vel 后看不出转动（重合度 ${d}，基线 ${BASE_IOU}）"

echo "6/7 按 8 复位，再按 2 站起来"
press 8
wait_for 30 grep -q "Gazebo robot reset complete" "$OUT"; r=$?
[ $r = 0 ] && ok "复位完成" || { [ $r = 2 ] && bad "复位时 gzserver 段错误" || bad "按 8 后没看到复位完成"; }
if ! crashed; then
  n0=$(grep -c "to fixed stand" "$OUT"); press 2
  wait_for 20 bash -c "[ \$(grep -c 'to fixed stand' '$OUT') -gt $n0 ]" && ok "复位后重新站起" || bad "复位后按 2 没站起来"
  sleep 8
fi

echo "7/7 实时因子、崩溃检查"
# 用 /clock 测 10 秒墙钟时间内的平均值（gz performance_metrics 是瞬时值，跳得厉害）
clk() { timeout 8 rostopic echo -n1 /clock 2>/dev/null | awk '/ secs:/{s=$2}/nsecs/{n=$2}END{if(s!="")printf "%.3f", s+n/1e9}'; }
c0=$(clk); w0=$(date +%s.%N); sleep 10; c1=$(clk); w1=$(date +%s.%N)
rtf=$(awk -v a="$c0" -v b="$c1" -v c="$w0" -v d="$w1" 'BEGIN{if(a!=""&&b!="")printf "%.2f",(b-a)/(d-c)}')
[ -n "$rtf" ] && info "实时因子（10 秒平均）${rtf}（1 最好，低于 0.3 调试会很慢，见 docs/06 第 7 节）" || info "没读到实时因子"
if [ ! -s "$GZLOG" ]; then bad "没找到 $GZLOG，无法确认 gzserver 是否崩溃"
elif crashed; then bad "运行中出现段错误"
else ok "全程没有段错误"; fi

echo
echo "结果：$pass 通过，$fail 失败    CPU：$(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | xargs)"
echo "（请把结果和实时因子回复到「环境搭建记录」Issue）"
[ $fail = 0 ]
