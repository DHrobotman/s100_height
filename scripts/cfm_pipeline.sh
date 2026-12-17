#!/usr/bin/env bash
# Sourced by ~/start_cfm_pipeline.sh on S100. The host wrapper owns ssh_rk.
set -eo pipefail
die() { echo "$*" >&2; exit 2; }
declare -F ssh_rk >/dev/null || die '请使用 bash ~/start_cfm_pipeline.sh 启动'
height_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
fdm_root="$HOME/diffusion_fdm_deployment"
phase=all
case "${1:-}" in
  perception|navigation|restart-navigation|relocalize|all) phase=$1; shift ;;
  -h|--help)
    echo 'bash ~/start_cfm_pipeline.sh perception [live|scene编号|prior_scene:=路径] [--check]'
    echo 'scene4、scene004、scene_004 均选择 scene_004，--check 仅检查配置和地图文件'
    echo 'bash ~/start_cfm_pipeline.sh navigation [publish_commands:=false]'
    echo 'bash ~/start_cfm_pipeline.sh restart-navigation [导航参数] 或 relocalize'
    echo '省略阶段时按顺序启动感知及导航，无地图参数时只用实时高程'
    exit 0 ;;
esac
live_topic=/elevation_mapping_node/height_map
prior_topic=/elevation/fused
topic=$live_topic
scene=maps/scene_002
strategy=manual
publish_commands=true
check_only=false
scene_root=${S100_SCENE_ROOT:-/mnt/data/s100_height_bags}
planner_mode=cfm_mppi
navigation_args=()
check_args=()
for arg in "$@"; do
  case "$arg" in
    --check)
      [[ $phase == perception || $phase == all ]] || die '--check 仅用于检查感知配置'
      check_only=true ;;
    live|scene[0-9]*|scene_[0-9]*|prior_scene:=*|prior_strategy:=*|height_topic:=*)
      [[ $phase == all || $phase == perception ]] || die '导航复用感知阶段的地图和高程话题，不能在此切换'
      case "$arg" in
        live) topic=$live_topic ;;
        scene*)
          [[ $arg =~ ^scene_?0*([0-9]+)$ ]] || die "地图编号无效 $arg，请使用 scene4 或 prior_scene:=路径"
          # Use decimal digits directly, including 008 and numbers above 999.
          number=${BASH_REMATCH[1]}
          while (( ${#number} < 3 )); do number=0$number; done
          scene="$scene_root/scene_$number"
          [[ -d $scene ]] || scene="$height_root/maps/scene_$number"
          [[ -d $scene ]] || die "未找到地图 $scene_root/scene_$number 或 $scene"
          topic=$prior_topic ;;
        prior_scene:=*) scene=${arg#*:=}; topic=$prior_topic ;;
        prior_strategy:=*) strategy=${arg#*:=} ;;
        height_topic:=*) explicit_topic=${arg#*:=} ;;
      esac ;;
    *)
      [[ $phase != perception && $phase != relocalize && $arg == *:=* ]] || die "不支持的参数 $arg"
      case "$arg" in
        planner_mode:=cfm|planner_mode:=cfm_mppi) planner_mode=${arg#*:=}; continue ;;
        planner_mode:=*) die "仅支持 cfm_mppi 或 cfm" ;;
        publish_commands:=*) publish_commands=${arg#*:=}; continue ;;
        odometry_topic:=*|history_topic:=*|depth_topic:=*|sync_tolerance:=*|input_max_age:=*)
          check_args+=("--${arg%%:=*}=${arg#*:=}") ;;
      esac
      navigation_args+=("$arg") ;;
  esac
done
topic=${explicit_topic-$topic}
[[ $topic == /* ]] || die '高程话题必须是绝对 ROS 话题名'
case "$strategy" in manual|loop|prior_pgo) ;; *) die 'prior_strategy 仅支持 manual、loop、prior_pgo' ;; esac
[[ $strategy == manual || $topic == "$prior_topic" ]] || die 'prior_strategy 需要先验地图'

if [[ $phase == perception || $phase == all ]]; then
  if [[ $topic == "$prior_topic" ]]; then
    [[ -n $scene ]] || die 'prior_scene 不能为空'
    [[ $scene == /* ]] || scene="$height_root/$scene"
    for file in metadata.yaml elevation_map.pcd global_map.pcd localization/poses.npz; do
      [[ -s "$scene/$file" ]] || die "先验文件不存在或为空 $scene/$file"
    done
  fi
  if [[ $check_only == true ]]; then
    if [[ $topic == "$prior_topic" ]]; then echo "先验地图 $scene，策略 $strategy"; fi
    echo "高程输入 $topic，仅检查配置，未启停服务"
    exit 0
  fi
fi

# Record mode and service instances. Never infer live mode from a missing prior.
state_dir="${XDG_RUNTIME_DIR:-$HOME/.cache}/s100-height"
mkdir -p "$state_dir"
state="$state_dir/perception"
exec 9>"$state_dir/start.lock"
flock -n 9 || die '另一个启动操作正在执行'
unit_id() {
  local id
  systemctl is-active --quiet "$1" || die "$1 未运行，请先启动 perception"
  id=$(systemctl show --property=InvocationID --value "$1")
  [[ -n $id ]] || die "无法识别 $1 运行实例"
  echo "$id"
}
verify_perception() {
  [[ -s "$state" ]] || die '未找到本次感知配置，请先启动 perception'
  local saved
  mapfile -t saved < "$state"
  [[ ${#saved[@]} == 3 && ${saved[0]} == /* ]] || die '感知配置无效'
  topic=${saved[0]}
  [[ $(unit_id fdm-mapping) == "${saved[1]}" ]] || die '定位实例已改变，请重新启动 perception'
  if [[ $topic == "$prior_topic" ]]; then
    [[ $(unit_id fdm-prior-elevation) == "${saved[2]}" ]] || die '先验实例已改变，请重新启动 perception'
  fi
}
stop_unit() {
  if systemctl is-active --quiet "$1" || systemctl is-failed --quiet "$1"; then
    sudo systemctl stop "$1"
  fi
  sudo systemctl reset-failed "$1" 2>/dev/null || true
}
check_inputs() (
  # shellcheck disable=SC1091
  source "$height_root/scripts/runtime_env.sh"
  if [[ $1 == navigation ]]; then
    # shellcheck disable=SC1091
    source "$fdm_root/install/setup.bash"
  fi
  PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 python3 "$height_root/scripts/prior/wait_fused.py" \
    --stage "$1" --timeout "$2" --height_topic "$topic" "${check_args[@]}"
)

if [[ $phase == perception || $phase == all ]]; then
  echo '停止旧规划器和感知服务，启动 Sapphire 定位、双目与双雷达高程'
  stop_unit fdm-walk-preview
  stop_unit fdm-walk-history
  stop_unit fdm-prior-elevation
  stop_unit fdm-mapping
  : > "$state"
  robot-launch stop 6 13 14 17 18
  # Only the masked/fused path carries observation_age into the planner.
  project_fdm_pose=false
  if [[ $topic == "$prior_topic" ]]; then project_fdm_pose=true; fi
  prior_pgo_enabled=false
  if [[ $strategy == prior_pgo ]]; then prior_pgo_enabled=true; fi
  sudo systemd-run --unit=fdm-mapping --working-directory="$height_root" \
    /bin/bash "$height_root/scripts/start_mapping.sh" compact_height_map:=true "project_fdm_pose:=$project_fdm_pose" \
    outlier_filter_enabled:=false "prior_pgo_enabled:=$prior_pgo_enabled"
  mapping_id=$(unit_id fdm-mapping)
  prior_id=none
  if [[ $topic == "$prior_topic" ]]; then
    echo "加载 $scene，策略 $strategy。首次重定位成功后停止搜索。"
    sudo systemd-run --unit=fdm-prior-elevation --property=BindsTo=fdm-mapping.service \
      /bin/bash "$height_root/scripts/start_prior_elevation.sh" "$scene" --mode hybrid \
      --strategy "$strategy" --auto-relocalize
    prior_id=$(unit_id fdm-prior-elevation)
    echo '可保持遥控移动。查看锁定进度请执行 journalctl -fu fdm-prior-elevation'
  fi
  printf '%s\n' "$topic" "$mapping_id" "$prior_id" > "$state"
  if [[ $phase == perception ]]; then
    echo '感知服务已启动，未启动导航。确认地图后执行 bash ~/start_cfm_pipeline.sh navigation'
    exit 0
  fi
fi

verify_perception
if [[ $phase == relocalize ]]; then
  [[ $topic == "$prior_topic" ]] || die '实时模式没有先验地图'
  if systemctl is-active --quiet fdm-walk-preview; then
    die '导航仍在运行，请先停稳、切回遥控并停止 fdm-walk-preview'
  fi
  # shellcheck disable=SC1091
  source "$height_root/scripts/runtime_env.sh"
  timeout 10 ros2 service call /elevation/relocalize std_srvs/srv/Trigger '{}'
  echo '已请求重定位，实际结果以 /elevation/relocalization_status 为准'
  exit 0
fi

if [[ $phase == navigation ]] && systemctl is-active --quiet fdm-walk-preview; then
  die '导航已运行。如需重启请使用 restart-navigation'
fi
echo "检查感知输入 $topic"
if [[ $phase == all ]]; then check_inputs perception 90; else check_inputs perception 8; fi
if [[ $phase == restart-navigation ]]; then stop_unit fdm-walk-preview; fi
echo '启动或复用 RK3588 转发和 S100 本体历史'
relay_pattern='^([^ ]*/)?python3( -u)? /home/robot/fdm_walk_capture/relay[.]py([[:space:]]|$)'
ssh_rk "
if ! pgrep -f '$relay_pattern' >/dev/null; then
  setsid -f /usr/bin/python3 -u /home/robot/fdm_walk_capture/relay.py >> /home/robot/fdm_walk_capture/relay-live.log 2>&1 < /dev/null
fi
sleep 0.5
pgrep -af '$relay_pattern' || { tail -n 10 /home/robot/fdm_walk_capture/relay-live.log >&2; exit 1; }
"
if ! systemctl is-active --quiet fdm-walk-history; then
  sudo systemctl reset-failed fdm-walk-history 2>/dev/null || true
  sudo systemd-run --unit=fdm-walk-history /bin/bash -c \
    'source /opt/runtime/env.bash >/dev/null && source "$1/install/setup.bash" >/dev/null && exec /usr/bin/python3 -u "$1/scripts/walk_history.py" --frame-id sapphire_base_link' bash "$fdm_root"
fi

check_inputs navigation 15
verify_perception
systemctl is-active --quiet fdm-walk-history || die '本体历史服务未运行'
deps='fdm-mapping.service fdm-walk-history.service'
if [[ $topic == "$prior_topic" ]]; then deps+=' fdm-prior-elevation.service'; fi
echo "启动 $planner_mode + FDM，publish_commands:=$publish_commands，不切换控制权"
sudo systemctl reset-failed fdm-walk-preview 2>/dev/null || true
sudo systemd-run --unit=fdm-walk-preview --property="BindsTo=$deps" /bin/bash -c \
  'root=$1; shift; source /opt/runtime/env.bash >/dev/null && source "$root/install/setup.bash" >/dev/null && exec ros2 launch diffusion_fdm_deployment navigation.launch.py height_yaw_frame:=base_link_fix input_max_age:=0.7 cmd_accel_x:=1.2 cmd_accel_y:=0.6 cmd_accel_yaw:=3.0 "$@"' \
  bash "$fdm_root" "planner_mode:=$planner_mode" "height_topic:=$topic" "publish_commands:=$publish_commands" "${navigation_args[@]}"
exec 9>&-
echo '实时跟踪 fdm-walk-preview 日志，Ctrl+C 退出日志，不停止服务'
journalctl -u fdm-walk-preview -n 20 -f --no-pager
