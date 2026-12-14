#!/usr/bin/env bash
# 一键配置 SimEnv（Ubuntu 20.04 + ROS Noetic + Gazebo 11）。可重复运行，已完成的步骤会跳过。
# 用法：bash tools/setup_simenv.sh
# 可选环境变量：
#   SIMENV_DIR   SimEnv 放在哪（默认 ~/SimEnv）
#   LIBTORCH_DIR libtorch 放在哪（默认 ~/libtorch）
#   NO_SUDO=1    强制不用 sudo，缺的 apt 包解压到 ~/ros_overlay（没有 sudo 权限、或 AI 代理拿不到 root 时用）
#   JOBS         编译并行数（默认按内存估算）
#   SIMENV_COMMIT 新克隆时检出的版本（默认已验证的 9111f20；写 latest 表示用最新）
#   FAST_LIDAR=1 打可选补丁 optional/lidar-parent-ray-1x1.patch：去掉雷达父传感器里没人用的 36000 条射线，
#                /scan 内容不变，实时因子约 0.37 -> 0.58（见 docs/06 第 7 节）。撤销：FAST_LIDAR=0 重跑
# 详细说明见 docs/06-环境配置.md 和 docs/07-AI环境配置手册.md。
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PATCH_DIR="$REPO_DIR/tools/simenv_patches"
SIMENV_DIR="${SIMENV_DIR:-$HOME/SimEnv}"
LIBTORCH_DIR="${LIBTORCH_DIR:-$HOME/libtorch}"
OVERLAY="$HOME/ros_overlay"
SIMENV_URL="https://gitee.com/guoyulun/SimEnv.git"
SIMENV_TESTED_COMMIT="9111f20"
SIMENV_COMMIT="${SIMENV_COMMIT:-$SIMENV_TESTED_COMMIT}"
LIBTORCH_URL="https://download-r2.pytorch.org/libtorch/cpu/libtorch-cxx11-abi-shared-with-deps-1.13.1%2Bcpu.zip"
LIBTORCH_ZIP="$HOME/libtorch-cxx11-abi-shared-with-deps-1.13.1+cpu.zip"

APT_PKGS=(
  ros-noetic-desktop-full ros-noetic-joy
  ros-noetic-gazebo-ros-control ros-noetic-joint-state-controller
  ros-noetic-controller-manager ros-noetic-pcl-ros ros-noetic-move-base-msgs
  libarmadillo-dev python3-yaml python3-numpy
  liblcm-dev   # 官方文档没写：junior_ctrl 链接 -llcm
)

step() { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
ok()   { printf '\033[1;32m    ✓ %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33m    ! %s\033[0m\n' "$*"; }
die()  { printf '\033[1;31m    ✗ %s\033[0m\n' "$*" >&2; exit 1; }

# ---------------------------------------------------------------- 0. 前置检查
step "0. 检查系统"
grep -q 'VERSION_ID="20.04"' /etc/os-release || die "需要 Ubuntu 20.04"
[ "$(uname -m)" = x86_64 ] || die "只在 x86_64 上验证过（libtorch 包和库路径都是 amd64 的）"
[ -f /opt/ros/noetic/setup.bash ] || die "没装 ROS Noetic：先按 wiki.ros.org/noetic/Installation/Ubuntu 装 ros-noetic-desktop-full"
for c in git curl unzip; do command -v $c >/dev/null || die "缺少命令 $c（sudo apt install $c）"; done
# Claude 桌面应用等工具会往 LD_LIBRARY_PATH 里塞自带运行时的 libc，混进 ROS 进程容易出怪问题
if [[ "${LD_LIBRARY_PATH:-}" == *claude-desktop* ]]; then
  warn "LD_LIBRARY_PATH 里有 Claude 应用的运行时目录，本脚本内已去掉"
  LD_LIBRARY_PATH="$(tr ':' '\n' <<<"$LD_LIBRARY_PATH" | grep -v claude-desktop | paste -sd: || true)"
  export LD_LIBRARY_PATH
fi
ok "Ubuntu 20.04 + ROS Noetic"

# ---------------------------------------------------------------- 1. apt 依赖
step "1. 安装 apt 依赖"
missing=()
for p in "${APT_PKGS[@]}"; do
  dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" || missing+=("$p")
done
if [ ${#missing[@]} -eq 0 ]; then
  ok "依赖都已安装"
else
  echo "    缺：${missing[*]}"
  use_sudo=0
  if [ "${NO_SUDO:-0}" != 1 ] && sudo -v 2>/dev/null; then use_sudo=1; fi
  if [ $use_sudo = 1 ]; then
    # apt update 失败（比如某个第三方源 404）不应该挡住安装
    sudo apt-get update || warn "apt update 有源报错（常见：Cloudflare WARP 源已不支持 focal），继续安装"
    sudo apt-get install -y "${missing[@]}"
    ok "已用 sudo 安装"
  else
    warn "拿不到 sudo，改为把缺的包解压到 $OVERLAY（不改系统）"
    # 算出含依赖的完整缺包列表
    mapfile -t debs < <(apt-get install -s "${missing[@]}" 2>/dev/null | awk '/^Inst /{print $2}')
    [ ${#debs[@]} -gt 0 ] || die "apt-get install -s 没算出要装的包：先 sudo apt update，或检查软件源"
    mkdir -p "$OVERLAY/debs" "$OVERLAY/root"
    (cd "$OVERLAY/debs" && apt-get download "${debs[@]}")
    for f in "$OVERLAY"/debs/*.deb; do dpkg -x "$f" "$OVERLAY/root"; done
    R="$OVERLAY/root"
    # 让 catkin 把它当成一个工作区串进环境链（这样只 source SimEnv 就能找到 joy 等包）
    mkdir -p "$R/opt/ros/noetic/lib"; touch "$R/opt/ros/noetic/.catkin"
    # 系统库目录不在 catkin 的 LD_LIBRARY_PATH 里，软链进 opt/ros/noetic/lib
    for so in "$R"/usr/lib/x86_64-linux-gnu/*.so*; do [ -e "$so" ] && ln -sf "$so" "$R/opt/ros/noetic/lib/"; done
    cat > "$OVERLAY/setup.bash" <<'EOS'
# 免 sudo 解压的 apt 包（由 tools/setup_simenv.sh 生成）。编译 SimEnv 前 source 一次即可；
# 编译后 SimEnv 的 devel/setup.bash 会自动串上它。
_O=$HOME/ros_overlay/root
export CMAKE_PREFIX_PATH=$_O/opt/ros/noetic${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}
export ROS_PACKAGE_PATH=$_O/opt/ros/noetic/share${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}
export LD_LIBRARY_PATH=$_O/opt/ros/noetic/lib:$_O/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
export LIBRARY_PATH=$_O/usr/lib/x86_64-linux-gnu${LIBRARY_PATH:+:$LIBRARY_PATH}
export CPATH=$_O/usr/include${CPATH:+:$CPATH}
export PYTHONPATH=$_O/opt/ros/noetic/lib/python3/dist-packages:$_O/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}
export PATH=$PATH:$_O/usr/bin:$_O/opt/ros/noetic/bin
unset _O
EOS
    ok "已解压 ${#debs[@]} 个包到 $OVERLAY"
  fi
fi

# ---------------------------------------------------------------- 2. libtorch
step "2. 下载 libtorch 1.13.1 CPU (cxx11-abi)"
if [ -f "$LIBTORCH_DIR/build-version" ]; then
  ok "已存在：$LIBTORCH_DIR ($(cat "$LIBTORCH_DIR/build-version"))"
  grep -q '^1.13.1' "$LIBTORCH_DIR/build-version" || warn "版本不是 1.13.1，加载模型出错时换成 1.13.1"
  [ -f "$LIBTORCH_DIR/share/cmake/Torch/TorchConfig.cmake" ] || die "$LIBTORCH_DIR 不完整（缺 TorchConfig.cmake），删掉后重跑"
else
  # 文件 184MB，走代理容易中途断：-C - 断点续传，循环直到 zip 完整
  for i in 1 2 3 4 5 6 7 8; do
    curl -fL -C - --retry 5 --retry-delay 3 -o "$LIBTORCH_ZIP" "$LIBTORCH_URL" || true
    unzip -tq "$LIBTORCH_ZIP" >/dev/null 2>&1 && break
    warn "压缩包不完整，第 $i 次续传"
    sleep 2
  done
  unzip -tq "$LIBTORCH_ZIP" >/dev/null 2>&1 || die "libtorch 下载失败，手动下载 $LIBTORCH_URL"
  [ -e "$LIBTORCH_DIR" ] && die "$LIBTORCH_DIR 已存在但不完整，删掉后重跑"
  tmp="$(mktemp -d)"; unzip -q "$LIBTORCH_ZIP" -d "$tmp"; mkdir -p "$(dirname "$LIBTORCH_DIR")"
  mv "$tmp/libtorch" "$LIBTORCH_DIR"; rmdir "$tmp"
  ok "解压到 $LIBTORCH_DIR ($(cat "$LIBTORCH_DIR/build-version"))"
fi

# ---------------------------------------------------------------- 3. 克隆 SimEnv
step "3. 克隆 SimEnv"
if [ -d "$SIMENV_DIR/.git" ]; then
  ok "已存在：$SIMENV_DIR"
  git -C "$SIMENV_DIR" remote get-url origin | grep -q "guoyulun/SimEnv" \
    || die "$SIMENV_DIR 不是 SimEnv 的克隆，换个 SIMENV_DIR"
else
  [ -e "$SIMENV_DIR" ] && [ -n "$(ls -A "$SIMENV_DIR" 2>/dev/null)" ] \
    && die "$SIMENV_DIR 已存在且不是空目录，不会覆盖它；删掉或换个 SIMENV_DIR"
  # 先克隆到临时目录，成功了再挪过去，失败也不会动到目标位置
  tmpclone="$(mktemp -d "$(dirname "$SIMENV_DIR")/.simenv_clone.XXXX")"
  # gitee 在国内，走代理反而容易被断开（fatal: early EOF），失败时去掉代理重试
  if ! git clone "$SIMENV_URL" "$tmpclone/SimEnv"; then
    warn "克隆失败，去掉代理重试"
    rm -rf "$tmpclone/SimEnv"
    env -u http_proxy -u https_proxy -u HTTP_PROXY -u HTTPS_PROXY -u all_proxy -u ALL_PROXY \
      git -c http.proxy= -c https.proxy= clone "$SIMENV_URL" "$tmpclone/SimEnv" \
      || { rm -rf "$tmpclone"; die "克隆 SimEnv 失败"; }
  fi
  if [ "$SIMENV_COMMIT" != latest ]; then
    git -C "$tmpclone/SimEnv" -c advice.detachedHead=false checkout -q "$SIMENV_COMMIT" \
      || { rm -rf "$tmpclone"; die "检出 $SIMENV_COMMIT 失败"; }
  fi
  rmdir "$SIMENV_DIR" 2>/dev/null || true
  mv "$tmpclone/SimEnv" "$SIMENV_DIR"; rmdir "$tmpclone"
  ok "克隆到 $SIMENV_DIR"
fi
head="$(git -C "$SIMENV_DIR" rev-parse --short=7 HEAD)"
[ "$head" = "$SIMENV_TESTED_COMMIT" ] && ok "版本 $head（已验证）" \
  || warn "SimEnv 版本是 $head，本脚本在 $SIMENV_TESTED_COMMIT 上验证过；补丁打不上时请对照 docs/06 手动改"

# ---------------------------------------------------------------- 4. 清理、打补丁、改路径
step "4. 清理原作者编译产物、打补丁、改 libtorch 路径"
cd "$SIMENV_DIR"
# 仓库里带了原作者编译好的 build/ devel/（CMakeCache 指向他的电脑），只在不是本机编译的时候删
if [ -f build/CMakeCache.txt ] && ! grep -q "CMAKE_HOME_DIRECTORY:INTERNAL=$SIMENV_DIR/src" build/CMakeCache.txt; then
  rm -rf build devel; ok "删掉了原作者的 build/ devel/"
else
  ok "build/ 已是本机的或不存在"
fi
CM=src/unitree_guide/unitree_guide/unitree_guide/CMakeLists.txt
ORIG_TORCH=/home/ros/Guoyulun/Download/libtorch
# 补丁是按原始 libtorch 路径做的：先把上次 sed 改的路径还原，补丁的上下文才对得上
sed -i "s#$LIBTORCH_DIR#$ORIG_TORCH#g" "$CM"
for p in "$PATCH_DIR"/*.patch; do
  name="$(basename "$p")"
  if git apply --reverse --check "$p" 2>/dev/null; then ok "补丁已打过：$name"
  elif git apply --check "$p" 2>/dev/null; then git apply "$p"; ok "打补丁：$name"
  else die "补丁 $name 既不能打也不能撤：相关文件被手动改过或 SimEnv 版本变了。用 git -C $SIMENV_DIR diff 查看，必要时 git checkout 那个文件后重跑"; fi
done
OPT="$PATCH_DIR/optional/lidar-parent-ray-1x1.patch"
if [ "${FAST_LIDAR:-}" = 1 ]; then
  git apply --reverse --check "$OPT" 2>/dev/null && ok "可选补丁已打过：$(basename "$OPT")" \
    || { git apply "$OPT" && ok "打可选补丁：$(basename "$OPT")（只为本机调试提速）"; }
elif [ "${FAST_LIDAR:-}" = 0 ] && git apply --reverse --check "$OPT" 2>/dev/null; then
  git apply -R "$OPT"; ok "撤掉可选补丁：$(basename "$OPT")"
fi
sed -i "s#$ORIG_TORCH#$LIBTORCH_DIR#g" "$CM"
grep -q "find_package(Torch REQUIRED PATHS \"$LIBTORCH_DIR\")" "$CM" && ok "libtorch 路径 -> $LIBTORCH_DIR" \
  || die "libtorch 路径没改成功：检查 $CM 里的 find_package(Torch ...)"
touch src/uav_simulator/CATKIN_IGNORE; ok "跳过用不到的 uav_simulator"

# ---------------------------------------------------------------- 5. 编译
step "5. catkin_make"
if [ -z "${JOBS:-}" ]; then
  mem_gb=$(awk '/MemTotal/{print int($2/1048576)}' /proc/meminfo)
  JOBS=$(( mem_gb / 4 )); [ $JOBS -lt 1 ] && JOBS=1; [ $JOBS -gt "$(nproc)" ] && JOBS=$(nproc); [ $JOBS -gt 8 ] && JOBS=8
fi
set +u
source /opt/ros/noetic/setup.bash
[ -f "$OVERLAY/setup.bash" ] && source "$OVERLAY/setup.bash"
set -u
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || die "JOBS 必须是正整数"
mkdir -p logs
echo "    并行数 -j$JOBS，日志 $SIMENV_DIR/logs/catkin_make.log"
if ! catkin_make -j"$JOBS" > logs/catkin_make.log 2>&1; then
  grep -nE "error|Error|找不到|cannot find" logs/catkin_make.log | tail -15 || tail -15 logs/catkin_make.log
  die "编译失败，完整日志见 logs/catkin_make.log，对照 docs/06 第 6 节"
fi
[ -x devel/lib/unitree_guide/junior_ctrl ] || die "没生成 junior_ctrl"
[ -f devel/lib/liblivox_laser_simulation.so ] || die "没生成 liblivox_laser_simulation.so"
ok "编译完成：junior_ctrl、liblivox_laser_simulation.so 都在"

step "完成"
cat <<EOF
    下一步：
      自动验证（无界面，约 3 分钟）：bash $REPO_DIR/tools/verify_simenv.sh
      手动启动：cd $SIMENV_DIR && source devel/setup.bash && ./auto.sh   # 慢就加 GUI=false
EOF
