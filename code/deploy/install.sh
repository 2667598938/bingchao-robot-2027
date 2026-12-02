#!/bin/bash
# ============================================================================
# competition —— 一键部署脚本（离线优先）
#   0 加载 ROS 环境            1 环境自检(缺项中止)
#   2 Python 依赖自检          3 备份(功能包/动作组/颜色阈值)
#   4 替换功能包               5 安装动作组
#   6 安装颜色阈值文件          7 离线安装缺失依赖      8 编译
# 用法:  cd competition_deploy && bash install.sh
# ============================================================================
set -u

HERE="$(cd "$(dirname "$0")" && pwd)"
WS="${WORKSPACE:-$HOME/ros_ws}"
PKG_SRC="$HERE/competition"
PKG_DST="$WS/src/competition"
AG_SRC="$HERE/ActionGroups"
AG_DST="/home/ubuntu/software/arm_pc/ActionGroups"
LAB_SRC="$HERE/lab_config.yaml"
LAB_DST="/home/ubuntu/software/lab_tool/lab_config.yaml"
PKGS="$HERE/pkgs"
STAMP="$(date +%Y%m%d_%H%M%S)"
BACKUP="$HOME/backups/deploy_$STAMP"
ROS_SETUP="/opt/ros/melodic/setup.bash"

ok(){   echo "  [OK] $*"; }
warn(){ echo "  [!!] $*"; }
err(){  echo "  [XX] $*"; }

echo "=============================================================="
echo " competition 部署   $STAMP"
echo " 工作区   : $WS"
echo " 动作组   : $AG_DST"
echo " 颜色阈值 : $LAB_DST"
echo " 离线包   : $PKGS"
echo "=============================================================="

# ---------------------------------------------------------------- 0
echo; echo "[0/8] 加载 ROS 环境"
[ -f "$ROS_SETUP" ] && { . "$ROS_SETUP"; ok "已 source $ROS_SETUP"; } || { err "找不到 $ROS_SETUP"; exit 1; }
[ -f "$WS/devel/setup.bash" ] && { . "$WS/devel/setup.bash"; ok "已 source $WS/devel/setup.bash"; }

# ---------------------------------------------------------------- 1
echo; echo "[1/8] 环境自检 (镜像应自带)"
FAIL=0
command -v catkin >/dev/null 2>&1 && ok "catkin_tools: $(command -v catkin)" || { err "缺少 catkin(catkin_tools)"; FAIL=1; }
[ -d "$WS/src" ] && ok "工作区 $WS/src" || { err "找不到 $WS/src"; exit 1; }
for p in servo_msgs servo_controllers interfaces xf_mic_asr_offline navigation slam move_base teb_local_planner; do
    rospack find "$p" >/dev/null 2>&1 && ok "包 $p" || { err "包 $p 缺失"; FAIL=1; }
done
echo "  环境变量: MACHINE_TYPE=$MACHINE_TYPE ROBOT_HOST=$ROBOT_HOST ROBOT_MASTER=$ROBOT_MASTER LIDAR_TYPE=$LIDAR_TYPE ASR_LANGUAGE=$ASR_LANGUAGE"
[ -n "${MACHINE_TYPE:-}" ] && ok "MACHINE_TYPE 已设置" || { err "MACHINE_TYPE 未设置(见 ~/.bashrc)"; FAIL=1; }
[ "$FAIL" = "1" ] && { echo; err "环境自检未通过: 请先补齐镜像缺失项"; exit 1; }

# ---------------------------------------------------------------- 2
echo; echo "[2/8] Python 依赖自检"
python3 --version
python3 -c "import cv2,numpy" >/dev/null 2>&1 && ok "cv2 / numpy" || warn "cv2 / numpy 缺失"
python3 -c "from sklearn.linear_model import LinearRegression" >/dev/null 2>&1 && ok "scikit-learn" || warn "scikit-learn 缺失(形状识别需要)"
python3 -c "import transforms3d" >/dev/null 2>&1 && ok "transforms3d" || warn "transforms3d 缺失"
python3 -c "import PIL" >/dev/null 2>&1 && ok "pillow(dt_apriltags 依赖)" || warn "pillow 缺失(dt_apriltags 依赖, 需放进 pkgs/)"
NEED_APRILTAG=0
if python3 -c "import dt_apriltags" >/dev/null 2>&1; then ok "dt_apriltags"; else warn "dt_apriltags 缺失 -> 第 [7/8] 步安装"; NEED_APRILTAG=1; fi

# ---------------------------------------------------------------- 3
echo; echo "[3/8] 备份"
mkdir -p "$BACKUP"
[ -d "$PKG_DST" ] && cp -a "$PKG_DST" "$BACKUP/competition.old" && ok "功能包 -> $BACKUP/competition.old"
[ -f "$AG_DST/navigation_pick.d6a" ] && cp -a "$AG_DST/navigation_pick.d6a" "$BACKUP/navigation_pick.d6a.old" && ok "动作组 -> $BACKUP/navigation_pick.d6a.old"
[ -f "$LAB_DST" ] && cp -a "$LAB_DST" "$BACKUP/lab_config.yaml.old" && ok "颜色阈值 -> $BACKUP/lab_config.yaml.old"

# ---------------------------------------------------------------- 4
echo; echo "[4/8] 替换功能包"
[ -d "$PKG_SRC" ] || { err "找不到 $PKG_SRC"; exit 1; }
rm -rf "$PKG_DST"; cp -a "$PKG_SRC" "$PKG_DST"; ok "已替换 -> $PKG_DST"
find "$PKG_DST" -name "*.py" -exec chmod +x {} \; && ok "已给所有 *.py 加可执行权限"

# ---------------------------------------------------------------- 5
echo; echo "[5/8] 安装动作组"
if [ -d "$AG_SRC" ] && ls "$AG_SRC"/*.d6a >/dev/null 2>&1; then
    mkdir -p "$AG_DST"; cp -av "$AG_SRC"/*.d6a "$AG_DST/"; ok "动作组 -> $AG_DST"
else warn "未找到动作组文件($AG_SRC/*.d6a)"; fi

# ---------------------------------------------------------------- 6
echo; echo "[6/8] 安装颜色阈值文件"
if [ -f "$LAB_SRC" ]; then
    mkdir -p "$(dirname "$LAB_DST")"; cp -a "$LAB_SRC" "$LAB_DST"; ok "lab_config.yaml -> $LAB_DST"
    for k in purple_box blue box; do
        grep -q "$k" "$LAB_DST" && ok "颜色键 $k 存在" || warn "颜色键 $k 缺失"
    done
    grep -q "orange" "$LAB_DST" || warn "颜色键 orange 缺失(主流程不用, 仅 place_1/place_2 使用)"
else warn "未找到颜色阈值文件($LAB_SRC)"; fi

# ---------------------------------------------------------------- 7
echo; echo "[7/8] 安装缺失的 Python 依赖"
if [ "$NEED_APRILTAG" = "1" ]; then
    if ls "$PKGS"/*.whl >/dev/null 2>&1 || ls "$PKGS"/*.tar.gz >/dev/null 2>&1; then
        echo "  使用离线包: $PKGS"
        sudo pip3 install --no-index --find-links="$PKGS" dt-apriltags
    else
        warn "pkgs/ 下没有离线包, 尝试联网安装..."; sudo pip3 install dt-apriltags
    fi
    if python3 -c "import dt_apriltags" >/dev/null 2>&1; then
        ok "dt_apriltags 安装成功"
    else
        err "dt_apriltags 安装失败"
        echo "     可能原因: pkgs/ 缺依赖(numpy / pillow)"
        echo "     处理: pip3 download pillow -d pkgs/ --no-deps   然后重跑本脚本"
    fi
else
    ok "dt_apriltags 已存在, 跳过"
fi

# ---------------------------------------------------------------- 8
echo; echo "[8/8] 编译"
cd "$WS"
catkin build competition
[ $? -ne 0 ] && { err "编译失败: 请查看上方错误"; exit 1; }
ok "编译完成: $(rospack find competition 2>/dev/null)"

# ---------------------------------------------------------------- 后续
cat <<'TIP'

==============================================================
 部署完成。请再执行（当前终端）：
    source ~/ros_ws/devel/setup.zsh      # bash 用户用 setup.bash
    roslaunch competition position_correction_pick.launch
==============================================================
TIP
echo " 【备份位置】 $BACKUP"
