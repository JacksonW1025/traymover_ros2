#!/usr/bin/env bash
# Interactive launcher for the Traymover robot.
# Most "start" options open a new terminal window. Option 19 keeps its one-button
# controller in this terminal and owns its background sensor/safety processes.

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS_DISTRO_SETUP="/opt/ros/humble/setup.bash"
WS_SETUP="${WORKSPACE_DIR}/install/setup.bash"
ROS_LOG_DIR_DEFAULT="${TRAYMOVER_ROS_LOG_DIR:-/tmp/roslog}"

DEFAULT_MAP_DIR="${WORKSPACE_DIR}/src/traymover_robot_nav2/map"
FASTLIO_PCD_DIR="${TRAYMOVER_PCD_DIR:-${WORKSPACE_DIR}/src/traymover_robot_slam/FAST_LIO/PCD}"
FASTLIO_ROSBAG_MOUNT="/media/$(id -un)/Elements SE"
FASTLIO_ROSBAG_DIR="${FASTLIO_ROSBAG_MOUNT}/rosbags"
FASTLIO_LEGACY_ROSBAG_DIR="${WORKSPACE_DIR}/src/traymover_robot_slam/FAST_LIO/rosbag"
FASTLIO_POS_LOG="${WORKSPACE_DIR}/src/traymover_robot_slam/FAST_LIO/Log/pos_log.txt"
FASTLIO_FILTER_STAGING="${FASTLIO_PCD_DIR}/traymover_filtered.pcd"
RECORD_RVIZ_CONFIG="${SCRIPT_DIR}/rviz/traymover_record_rgb_pointcloud.rviz"
NAV_PKG_DIR="${WORKSPACE_DIR}/src/traymover_robot_nav"
NAV_CONFIG_DIR="${NAV_PKG_DIR}/config"
NAV_MAP_DIR="${NAV_PKG_DIR}/map"
NAV_SCRIPTS_DIR="${NAV_PKG_DIR}/scripts"
NAV_RUNTIME_DIR="/tmp/traymover_nav_runtime"
NAV_PGM_Z_MIN="0.17"
NAV_PGM_Z_MAX="2.20"
NAV_PGM_MIN_POINTS="1"
NAV_PGM_DILATE="2"
NAV_PGM_MIN_REGION_CELLS="2"
NAV_OBSTACLE_PGM_RESOLUTION="0.10"
NAV_OBSTACLE_PGM_Z_MIN="0.50"
NAV_OBSTACLE_PGM_Z_MAX="7.00"
NAV_OBSTACLE_PGM_MIN_POINTS="1"
NAV_OBSTACLE_PGM_DILATE="2"
NAV_OBSTACLE_PGM_MIN_REGION_CELLS="1"

REALSENSE_LAUNCH_CMD="ros2 launch realsense2_camera rs_launch.py enable_color:=true rgb_camera.color_profile:=640x480x15 enable_depth:=false align_depth.enable:=false enable_sync:=true pointcloud.enable:=false"
REALSENSE_ROSBAG_TOPICS=(
    '/camera/camera/color/image_raw'
    '/camera/camera/color/camera_info'
)
AUTO_ESTOP_ENABLED="false"

# ---- terminal spawning ------------------------------------------------------
# Pick whichever terminal emulator is installed. gnome-terminal on Jetson Orin
# Ubuntu 22.04, xterm as a generic fallback.
pick_terminal() {
    if command -v gnome-terminal >/dev/null 2>&1; then
        echo "gnome-terminal"
    elif command -v xterm >/dev/null 2>&1; then
        echo "xterm"
    else
        echo ""
    fi
}

# Spawn a ROS command in a new terminal window. Args: <window_title> <command...>
spawn_in_terminal() {
    local title="$1"; shift
    local cmd="$*"
    local term
    term="$(pick_terminal)"

    # Wrap the command so the shell sources ROS first and keeps the window open
    # on exit (so the user can read any error before the window closes).
    local wrapped ros_log_dir_q
    printf -v ros_log_dir_q '%q' "${ROS_LOG_DIR_DEFAULT}"
    wrapped="echo '[traymover] ${title}'; \
mkdir -p ${ros_log_dir_q}; \
export ROS_LOG_DIR=${ros_log_dir_q}; \
source '${ROS_DISTRO_SETUP}'; \
if [ -f '${WS_SETUP}' ]; then source '${WS_SETUP}'; else echo '[traymover] WARNING: ${WS_SETUP} not found — did you colcon build?'; fi; \
${cmd}; \
echo; echo '[traymover] ${title} exited. Press Enter to close.'; read"

    case "${term}" in
        gnome-terminal)
            gnome-terminal --title="${title}" -- env TRAYMOVER_MANAGED_PROCESS=1 bash -lc "${wrapped}" &
            ;;
        xterm)
            xterm -T "${title}" -e env TRAYMOVER_MANAGED_PROCESS=1 bash -lc "${wrapped}" &
            ;;
        *)
            echo "No supported terminal emulator found (gnome-terminal/xterm)."
            echo "Running in this window instead. Ctrl+C to return to the menu."
            TRAYMOVER_MANAGED_PROCESS=1 bash -lc "${wrapped}"
            return
            ;;
    esac
    # Give the new window a moment to appear before redrawing the menu.
    sleep 0.3
}

# ---- clean slate ------------------------------------------------------------
# Kill anything this launcher may have started previously so each start action
# begins from a known-empty state. We match on launch/run command lines and
# known node executables — broad on purpose (this is a dedicated robot).
KILL_PATTERNS=(
    'scripts/run_nav_logged.sh'
    'scripts/ndt_diagnostics.py'
    'scripts/fastlio_diagnostics.py'
    'ros2 launch turn_on_traymover_robot'
    'ros2 launch traymover_slam_toolbox'
    'ros2 launch traymover_robot_nav2'
    'ros2 launch traymover_robot_nav '
    'ros2 launch traymover_robot_nav traymover_3d_nav'
    'ros2 launch lslidar_driver'
    'ros2 launch fast_lio'
    'ros2 launch realsense2_camera'
    'ros2 launch traymover_robot_safety'
    'ros2 bag play'
    'ros2 run traymover_robot_keyboard'
    'ros2 run traymover_robot_safety'
    'traymover_keyboard'
    'traymover_estop_keyboard'
    'traymover_auto_estop'
    'detour_supervisor.py'
    'option22_obstacle_gate.py'
    'map_2d_editor_node.py'
    'traymover_robot.py'
    # setuptools launches this console entry point, not the source .py file.
    'lib/turn_on_traymover_robot/traymover_robot_node([[:space:]]|$)'
    'lib/hipnuc_imu/(talker|hipnuc_imu_node)([[:space:]]|$)'
    'traymover_ekf_filter_node'
    'async_slam_toolbox_node'
    'sync_slam_toolbox_node'
    'lslidar_driver_node'
    'fastlio_mapping'
    'realsense2_camera_node'
    'realsense2_camera_container'
    'fastlio_online_map_filter'
    'depthimage_to_laserscan_node'
    'pointcloud_to_laserscan'
    'pointcloud_nav_preprocessor'
    'scripts/run_option20.sh'
    'option20_odom.py'
    'option20_clouds.py'
    'option20_depth.py'
    'option20_guard.py'
    'option20_pcd_display.py'
    'imu_pose_broadcaster'
    'robot_state_publisher'
    'joint_state_publisher'
    # These survive a killed launch process unless explicitly stopped. Option
    # 20 and option 10 assign different parents to base_link; stale static TF
    # would otherwise disconnect the next localization tree.
    'lib/tf2_ros/static_transform_publisher .*__node:=(static_odom_to_camera_init|static_body_to_base_link|option20_raw_origin|option20_base_height|option20_scan_origin|stm32_base_height)([[:space:]]|$)'
    'rviz2'
    'ekf_node'
    # traymover_robot_nav components
    'lidar_localization_node'
    'pose_to_odom'
    # CMU autonomous_exploration_development_environment executables
    'lib/terrain_analysis'
    'lib/local_planner'
    'lib/sensor_scan_generation'
    'goal_pose_to_waypoint'
    'twist_stamped_to_twist'
    # nav2 node executables live at /opt/ros/humble/lib/<pkg>/<exe>. pkill -f
    # matches substrings of the full command line, so the pattern must read
    # "lib/<pkg>" (not "<pkg>/lib"). Getting this wrong leaves orphaned
    # planner_server / controller_server / bt_navigator etc. running after
    # option 0, which re-publish /tf and /map and cause RViz to black out
    # on the next nav start until they self-terminate from lost heartbeats.
    'lib/nav2_map_server'
    'lib/nav2_amcl'
    'lib/nav2_planner'
    'lib/nav2_controller'
    'lib/nav2_behaviors'
    'lib/nav2_bt_navigator'
    'lib/nav2_waypoint_follower'
    'lib/nav2_collision_monitor'
    'lib/nav2_lifecycle_manager'
    'lib/nav2_velocity_smoother'
    'lib/nav2_smoother'
    '\[traymover\]'  # the wrapper banner, matches bash processes in spawned terminals
)

ROSBAG_RECORD_PATTERN='ros2 bag record'
ROSBAG_STOP_TIMEOUT_SECONDS="${TRAYMOVER_ROSBAG_STOP_TIMEOUT_SECONDS:-300}"

rosbag_record_pids() {
    local pid comm args

    ps -eo pid=,comm=,args= | while read -r pid comm args; do
        case "${comm}" in
            bash|sh|gnome-terminal*|xterm|awk|ps|rg|grep|pkill|pgrep)
                continue
                ;;
        esac
        case "${args}" in
            *"${ROSBAG_RECORD_PATTERN}"*)
                echo "${pid}"
                ;;
        esac
    done
}

rosbag_recorders_running() {
    [ -n "$(rosbag_record_pids)" ]
}

signal_rosbag_recorders() {
    local signal="$1"
    local -a pids=()

    mapfile -t pids < <(rosbag_record_pids)
    [ "${#pids[@]}" -gt 0 ] || return 0
    kill "-${signal}" "${pids[@]}" 2>/dev/null || true
}

fastlio_bag_directories() {
    local -a roots=()
    if mountpoint -q -- "${FASTLIO_ROSBAG_MOUNT}" && [ -d "${FASTLIO_ROSBAG_DIR}" ]; then
        roots+=("${FASTLIO_ROSBAG_DIR}")
    fi
    if [ -d "${FASTLIO_LEGACY_ROSBAG_DIR}" ]; then
        roots+=("${FASTLIO_LEGACY_ROSBAG_DIR}")
    fi
    [ "${#roots[@]}" -gt 0 ] || return 0
    find "${roots[@]}" -mindepth 1 -maxdepth 1 -type d -print0 2>/dev/null
}

reindex_missing_rosbag_metadata() {
    local quiet="${1:-false}"
    local bag_dir has_db

    [ -f "${ROS_DISTRO_SETUP}" ] || return 0

    while IFS= read -r -d '' bag_dir; do
        [ ! -f "${bag_dir}/metadata.yaml" ] || continue
        has_db="$(find "${bag_dir}" -maxdepth 1 -type f -name '*.db3' -print -quit 2>/dev/null)"
        [ -n "${has_db}" ] || continue

        [ "$quiet" = "true" ] || echo "[traymover] Rebuilding missing rosbag metadata: ${bag_dir}"
        (
            set +u
            # shellcheck disable=SC1090
            source "${ROS_DISTRO_SETUP}"
            set -u
            ros2 bag reindex -s sqlite3 "${bag_dir}"
        ) >/tmp/traymover_rosbag_reindex.log 2>&1 || {
            echo "[traymover] WARNING: ros2 bag reindex failed for ${bag_dir}"
            echo "[traymover]          See /tmp/traymover_rosbag_reindex.log"
        }
    done < <(fastlio_bag_directories)
}

rosbag_duration_ns() {
    local metadata="${1}/metadata.yaml"
    [ -f "${metadata}" ] || {
        echo 0
        return
    }
    awk '
        $1 == "duration:" { in_duration = 1; next }
        in_duration && $1 == "nanoseconds:" { print $2; exit }
    ' "${metadata}"
}

format_duration_ns() {
    local ns="${1:-0}"
    case "${ns}" in
        ''|*[!0-9]*)
            ns=0
            ;;
    esac

    local seconds minutes hours
    seconds=$((ns / 1000000000))
    hours=$((seconds / 3600))
    minutes=$(((seconds % 3600) / 60))
    seconds=$((seconds % 60))

    if [ "${hours}" -gt 0 ]; then
        printf "%dh%02dm%02ds" "${hours}" "${minutes}" "${seconds}"
    elif [ "${minutes}" -gt 0 ]; then
        printf "%dm%02ds" "${minutes}" "${seconds}"
    else
        printf "%ds" "${seconds}"
    fi
}

rosbag_topic_count() {
    local metadata="${1}/metadata.yaml"
    local topic="${2}"
    [ -f "${metadata}" ] || {
        echo 0
        return
    }
    awk -v topic="${topic}" '
        $1 == "name:" && $2 == topic { found = 1; next }
        found && $1 == "message_count:" { print $2; exit }
    ' "${metadata}"
}

stop_rosbag_recorders() {
    local quiet="${1:-false}"
    local waited=0
    local timeout="${ROSBAG_STOP_TIMEOUT_SECONDS}"

    case "${timeout}" in
        ''|*[!0-9]*)
            timeout=300
            ;;
    esac

    rosbag_recorders_running || return 0

    [ "$quiet" = "true" ] || echo "[traymover] Stopping rosbag recorder and waiting for metadata..."
    signal_rosbag_recorders INT

    while rosbag_recorders_running && { [ "${timeout}" -le 0 ] || [ "${waited}" -lt "${timeout}" ]; }; do
        sleep 1
        waited=$((waited + 1))
        if [ "$quiet" != "true" ] && [ $((waited % 10)) -eq 0 ]; then
            echo "[traymover] Still waiting for rosbag to finalize... ${waited}s"
        fi
    done

    if rosbag_recorders_running; then
        [ "$quiet" = "true" ] || echo "[traymover] rosbag is still stopping; sending TERM and waiting briefly..."
        signal_rosbag_recorders TERM
        waited=0
        while rosbag_recorders_running && [ "${waited}" -lt 30 ]; do
            sleep 1
            waited=$((waited + 1))
        done
    fi

    if rosbag_recorders_running; then
        echo "[traymover] WARNING: rosbag did not exit cleanly; forcing stop may require reindex."
        signal_rosbag_recorders KILL
    fi
}

kill_previous() {
    local quiet="${1:-false}"
    [ "$quiet" = "true" ] || echo "[traymover] Cleaning up previous processes..."
    stop_rosbag_recorders "$quiet"
    python3 "${SCRIPT_DIR}/traymover_stop_processes.py" "${KILL_PATTERNS[@]}" || return 1
    reindex_missing_rosbag_metadata "$quiet"
    [ "$quiet" = "true" ] || echo "[traymover] Cleanup done."
}

# ---- actions ----------------------------------------------------------------

action_start_chassis() {
    # Bringup without lidar/EKF/SLAM — for teleop, IMU, URDF, RViz only.
    spawn_in_terminal "traymover: chassis" \
        "ros2 launch turn_on_traymover_robot turn_on_traymover_robot.launch.py use_lidar:=false use_ekf:=false"
}

action_start_keyboard() {
    spawn_in_terminal "traymover: keyboard" \
        "ros2 run traymover_robot_keyboard traymover_keyboard"
}

action_start_estop_keyboard() {
    spawn_in_terminal "traymover: estop keyboard" \
        "ros2 run traymover_robot_safety traymover_estop_keyboard"
}

prompt_auto_estop() {
    local auto_estop_opt
    read -r -p "Start automatic EStop? [y/N]: " auto_estop_opt
    auto_estop_opt="${auto_estop_opt:-N}"
    if [[ "${auto_estop_opt}" =~ ^[Yy] ]]; then
        AUTO_ESTOP_ENABLED="true"
    else
        AUTO_ESTOP_ENABLED="false"
    fi
}

action_start_auto_estop() {
    [ "${AUTO_ESTOP_ENABLED}" = "true" ] || return 0
    spawn_in_terminal "traymover: automatic estop" \
        "ros2 launch traymover_robot_safety traymover_auto_estop.launch.py start_realsense_driver:=${1:-true}"
}

action_test_auto_estop() {
    echo "[traymover] Starting stationary automatic EStop test ..."
    echo "[traymover] No chassis, navigation, RViz, or velocity-control nodes will be started."
    echo "[traymover] Watch for 'Automatic EStop state: ESTOP/FREE' in the test terminal."
    spawn_in_terminal "traymover: automatic estop static test" \
        "ros2 launch traymover_robot_safety traymover_auto_estop.launch.py"
}

action_start_teleop() {
    # 纯遥控模式:只启动底盘串口 + 键盘节点,不拉 LiDAR / IMU / EKF。
    # base_serial.launch.py 带 use_imu:=false 时只跑 wheeltec_robot(/cmd_vel 订阅、
    # 轮式里程计、/battery_state),够手动开着玩/搬运。
    spawn_in_terminal "traymover: chassis_serial" \
        "ros2 launch turn_on_traymover_robot base_serial.launch.py use_imu:=false"
    # 给串口一点时间初始化,避免键盘先起来发的第一条 cmd_vel 被丢。
    sleep 2
    spawn_in_terminal "traymover: keyboard" \
        "ros2 run traymover_robot_keyboard traymover_keyboard"
}

action_start_slam() {
    # online_async launch already includes chassis bringup with lidar + EKF.
    spawn_in_terminal "traymover: slam_toolbox" \
        "ros2 launch traymover_slam_toolbox online_async.launch.py"
}

action_save_fastlio_map() {
    # The online FAST-LIO map filter writes to a fixed staging PCD, then we
    # rename it into a user-chosen destination so multiple runs do not clobber
    # each other.
    local default_name="traymover_$(date +%Y%m%d_%H%M%S)"
    read -r -p "Map name (without .pcd) [default: ${default_name}]: " map_name
    map_name="${map_name:-${default_name}}"
    # Strip a trailing .pcd if the user typed one.
    map_name="${map_name%.pcd}"

    read -r -p "Save directory [default: ${FASTLIO_PCD_DIR}]: " map_dir
    map_dir="${map_dir:-${FASTLIO_PCD_DIR}}"
    mkdir -p "${map_dir}"

    set +u
    mkdir -p "${ROS_LOG_DIR_DEFAULT}"
    export ROS_LOG_DIR="${ROS_LOG_DIR_DEFAULT}"
    export ROS2CLI_NO_DAEMON=1
    # shellcheck disable=SC1090
    source "${ROS_DISTRO_SETUP}"
    if [ -f "${WS_SETUP}" ]; then
        # shellcheck disable=SC1090
        source "${WS_SETUP}"
    fi
    set -u

    local staging="${FASTLIO_FILTER_STAGING}"
    # Remove any stale staging file so we can tell whether this call actually wrote one.
    rm -f "${staging}"

    echo "[traymover] Calling /save_filtered_map on the FAST-LIO online filter (up to 10s)..."
    local srv_output
    srv_output="$(timeout 12 python3 "${NAV_SCRIPTS_DIR}/call_trigger_service.py" /save_filtered_map --timeout 10 2>&1)"
    local rc=$?
    if [ $rc -ne 0 ]; then
        echo "[traymover] /save_filtered_map call failed. Is FAST-LIO running (option 6 or 9)?"
        echo "${srv_output}"
        return 1
    fi

    if [ ! -f "${staging}" ]; then
        echo "[traymover] Service returned but ${staging} was not written."
        echo "[traymover] Likely the filtered cloud is still empty — move the robot and try again."
        echo "${srv_output}"
        return 1
    fi

    local dest="${map_dir%/}/${map_name}.pcd"
    if ! mv "${staging}" "${dest}"; then
        echo "[traymover] Failed to move ${staging} → ${dest}"
        return 1
    fi
    local size
    size="$(du -h "${dest}" | awk '{print $1}')"
    echo "[traymover] Saved ${dest} (${size})"
}

action_start_fastlio() {
    # LiDAR-IMU odometry via FAST-LIO. No STM32 wheel odometry is fed into
    # the estimator — pose comes purely from LSLiDAR CX32 + HiPNUC N300 Pro.
    # The base_serial node is still started so /cmd_vel can drive the chassis
    # (pair this option with option 2 "keyboard" to teleop during mapping).
    # IMU driver is launched standalone here; we pass use_imu:=false to
    # base_serial.launch.py so it does NOT spawn a second IMU publisher.
    # A sidecar online map filter subscribes to FAST-LIO's /cloud_registered in
    # camera_init frame, drops a near-rear exclusion box around the robot, and
    # only keeps voxels re-observed across multiple scans before saving to PCD.
    spawn_in_terminal "traymover: chassis_serial" \
        "ros2 launch turn_on_traymover_robot base_serial.launch.py use_imu:=false"
    spawn_in_terminal "traymover: imu" \
        "ros2 launch turn_on_traymover_robot traymover_imu.launch.py"
    spawn_in_terminal "traymover: lidar" \
        "ros2 launch turn_on_traymover_robot traymover_lidar.launch.py"
    # Give LiDAR/IMU a moment to come up so FAST-LIO's IMU init doesn't stall.
    sleep 5
    spawn_in_terminal "traymover: fast_lio" \
        "ros2 launch fast_lio mapping.launch.py config_file:=traymover.yaml rviz:=true"
    sleep 2
    spawn_in_terminal "traymover: fastlio_map_filter" \
        "python3 '${NAV_SCRIPTS_DIR}/fastlio_online_map_filter.py' --ros-args \
            -p input_topic:=/cloud_registered \
            -p odom_topic:=/odom \
            -p output_topic:=/filtered_map \
            -p map_file_path:='${FASTLIO_FILTER_STAGING}'"
}

action_kill_all() {
    kill_previous
}

action_replay_fastlio_bag() {
    # 用之前录的 rosbag 离线跑 FAST-LIO。关键点:fast_lio 和 bag 都走 sim_time
    # (bag play --clock 发布 /clock,fast_lio 用 use_sim_time:=true 订阅它),
    # 这样时间戳匹配、IMU 初始化不会因为 wall clock 差异失败。
    # 列出候选,按修改时间排序,最新的在最上。
    local -a bags=()
    while IFS= read -r -d '' d; do
        bags+=("$d")
    done < <(fastlio_bag_directories | xargs -0 -I{} stat --format='%Y %n' {} 2>/dev/null | sort -rn | cut -d' ' -f2- | tr '\n' '\0')

    if [ ${#bags[@]} -eq 0 ]; then
        echo "[traymover] No bags found. Mount Elements SE or record a bag with option 8."
        return 1
    fi

    echo "Available bags (newest first):"
    local i default_pick duration_ns duration_s duration_text cloud_count imu_count bag_size
    default_pick=""
    for i in "${!bags[@]}"; do
        duration_ns="$(rosbag_duration_ns "${bags[i]}")"
        case "${duration_ns}" in
            ''|*[!0-9]*)
                duration_ns=0
                ;;
        esac
        duration_s=$((duration_ns / 1000000000))
        duration_text="$(format_duration_ns "${duration_ns}")"
        cloud_count="$(rosbag_topic_count "${bags[i]}" "/point_cloud_raw")"
        imu_count="$(rosbag_topic_count "${bags[i]}" "/imu/data_raw")"
        bag_size="$(du -sh "${bags[i]}" 2>/dev/null | awk '{print $1}')"
        bag_size="${bag_size:-?}"

        if [ -z "${default_pick}" ] &&
           [ "${duration_s}" -ge 60 ] &&
           [ "${cloud_count:-0}" -gt 0 ] &&
           [ "${imu_count:-0}" -gt 0 ]; then
            default_pick="$((i+1))"
        fi

        printf "  [%d] %-32s duration=%-8s size=%-8s point_cloud_raw=%-7s imu=%s\n" \
            "$((i+1))" "$(basename "${bags[i]}")" "${duration_text}" "${bag_size}" \
            "${cloud_count:-0}" "${imu_count:-0}"
    done
    default_pick="${default_pick:-1}"

    local pick bag_path
    read -r -p "Select bag number [default: ${default_pick} = first >=60s LiDAR+IMU bag]: " pick
    pick="${pick:-${default_pick}}"
    if ! [[ "${pick}" =~ ^[0-9]+$ ]] || [ "${pick}" -lt 1 ] || [ "${pick}" -gt "${#bags[@]}" ]; then
        echo "[traymover] Invalid selection: ${pick}"
        return 1
    fi
    bag_path="${bags[$((pick-1))]}"

    duration_ns="$(rosbag_duration_ns "${bag_path}")"
    case "${duration_ns}" in
        ''|*[!0-9]*)
            duration_ns=0
            ;;
    esac
    duration_s=$((duration_ns / 1000000000))
    if [ "${duration_s}" -lt 30 ]; then
        echo "[traymover] WARNING: selected bag duration is only $(format_duration_ns "${duration_ns}"); bag play may finish quickly."
    fi

    echo "[traymover] Replaying bag: ${bag_path}"
    echo "[traymover]   FAST-LIO will run with use_sim_time:=true."
    echo "[traymover]   /point_cloud_raw is filtered to front 180 deg before FAST-LIO."
    echo "[traymover]   Select option 7 to save the filtered PCD afterwards."
    echo "[traymover]   Select option 0 to stop replay + fast_lio."

    # The bag already contains /point_cloud_raw, so driver angle_disable cannot
    # affect replay. Republish a front 180 deg raw cloud while preserving all
    # per-point fields (time/ring/intensity) that FAST-LIO needs.
    spawn_in_terminal "traymover: pointcloud_front180_filter (sim_time)" \
        "python3 '${NAV_SCRIPTS_DIR}/pointcloud_angular_filter.py' --ros-args \
            -p input_topic:=/point_cloud_raw \
            -p output_topic:=/point_cloud_raw_front \
            -p angle_min_rad:=-1.57079632679 \
            -p angle_max_rad:=1.57079632679 \
            -p use_sim_time:=true"
    sleep 1
    # Start FAST-LIO so it is ready to receive filtered scans once the bag plays.
    spawn_in_terminal "traymover: fast_lio (sim_time)" \
        "ros2 launch fast_lio mapping.launch.py \
            config_path:='${NAV_CONFIG_DIR}' \
            config_file:=fastlio_traymover_front180.yaml \
            rviz:=true \
            use_sim_time:=true"
    sleep 2
    spawn_in_terminal "traymover: fastlio_map_filter (sim_time)" \
        "python3 '${NAV_SCRIPTS_DIR}/fastlio_online_map_filter.py' --ros-args \
            -p input_topic:=/cloud_registered \
            -p odom_topic:=/odom \
            -p output_topic:=/filtered_map \
            -p map_file_path:='${FASTLIO_FILTER_STAGING}' \
            -p publish_period_sec:=1.0 \
            -p pose_timeout_sec:=0.50 \
            -p rear_filter_enabled:=true \
            -p use_sim_time:=true"
    # Let fast_lio subscribe + init before playback starts.
    sleep 3
    spawn_in_terminal "traymover: bag_play" \
        "ros2 bag play '${bag_path}' --clock -r 0.5"
}

action_record_fastlio_bag() {
    # 录制 FAST-LIO 离线建图所需的 topic:LiDAR 点云 + IMU + TF,
    # 并同步录制 Intel RealSense RGB-D 数据供后处理/标注/数据集使用。
    # FAST-LIO replay 只依赖 /point_cloud_raw + /imu/data_raw；相机 topic
    # 不进入 FAST-LIO 本体,但保存在同一个 bag 里方便按时间对齐。
    # 启动 rosbag record,0 选项的 pkill -TERM 会让它干净地 flush metadata 再退出。
    if ! mountpoint -q -- "${FASTLIO_ROSBAG_MOUNT}"; then
        echo "[traymover] Mount Elements SE at ${FASTLIO_ROSBAG_MOUNT} before recording." >&2
        return 1
    fi
    if ! mkdir -p -- "${FASTLIO_ROSBAG_DIR}" || [ ! -w "${FASTLIO_ROSBAG_DIR}" ]; then
        echo "[traymover] Cannot write rosbag output to ${FASTLIO_ROSBAG_DIR}." >&2
        return 1
    fi
    local ts bag_path
    ts="$(date +%Y%m%d_%H%M%S)"
    bag_path="${FASTLIO_ROSBAG_DIR}/traymover_${ts}"
    local bag_topics="/point_cloud_raw /imu/data_raw /tf_static /tf ${REALSENSE_ROSBAG_TOPICS[*]}"

    echo "[traymover] Starting FAST-LIO sensors + RealSense + rosbag recording."
    echo "[traymover]   Bag path : ${bag_path}"
    echo "[traymover]   Topics   : ${bag_topics}"
    echo "[traymover]   To drive : select option 2 (keyboard) in another pass."
    echo "[traymover]   To stop  : select option 0; bag metadata will be finalized."

    spawn_in_terminal "traymover: chassis_serial" \
        "ros2 launch turn_on_traymover_robot base_serial.launch.py use_imu:=false"
    spawn_in_terminal "traymover: imu" \
        "ros2 launch turn_on_traymover_robot traymover_imu.launch.py"
    # Same LiDAR launch as action_start_fastlio for consistency — the
    # angle_disable_min/max mask from traymover_param.yaml is applied.
    # The bagged /point_cloud_raw will already be front-180°-only, so the
    # recorded bag is appropriate for offline re-mapping without needing
    # post-hoc filtering.
    spawn_in_terminal "traymover: lidar" \
        "ros2 launch turn_on_traymover_robot traymover_lidar.launch.py"
    spawn_in_terminal "traymover: realsense" \
        "${REALSENSE_LAUNCH_CMD}"
    # Let sensors stabilize so the bag starts with valid data.
    sleep 7
    spawn_in_terminal "traymover: record_view" \
        "rviz2 -d '${RECORD_RVIZ_CONFIG}'"
    spawn_in_terminal "traymover: rosbag" \
        "ros2 bag record -o '${bag_path}' ${bag_topics}"
}

action_show_battery() {
    # ROS setup.bash 里用了未初始化变量,需要临时关掉 nounset
    set +u
    # shellcheck disable=SC1090
    source "${ROS_DISTRO_SETUP}"
    if [ -f "${WS_SETUP}" ]; then
        # shellcheck disable=SC1090
        source "${WS_SETUP}"
    fi
    set -u

    echo "[traymover] Reading /battery_state (waiting up to 5s)..."
    local output
    output="$(timeout 5 ros2 topic echo /battery_state --no-daemon --once \
        --filter '0.0 <= m.percentage <= 1.0' 2>&1)"
    local rc=$?
    if [ $rc -ne 0 ] || ! echo "${output}" | grep -q 'percentage:'; then
        echo "[traymover] Could not read /battery_state. Is the chassis running?"
        echo "[traymover] Start option 1 (chassis) or 3 (SLAM) first, then try again."
        return 1
    fi

    local pct temp charge_status version
    pct="$(echo "${output}" | awk '/^percentage:/ {print $2}')"
    temp="$(echo "${output}" | awk '/^temperature:/ {print $2}')"
    charge_status="$(echo "${output}" | awk '/^power_supply_status:/ {print $2}')"
    version="$(echo "${output}" | awk '/^serial_number:/ {print $2}' | tr -d "'\"")"

    local pct_display
    if [ -n "${pct}" ]; then
        pct_display="$(awk -v p="${pct}" 'BEGIN{printf "%.0f%%", p*100}')"
    else
        pct_display="?"
    fi

    local charge_text
    case "${charge_status}" in
        1) charge_text="CHARGING" ;;
        2) charge_text="DISCHARGING" ;;
        3) charge_text="NOT_CHARGING" ;;
        4) charge_text="FULL" ;;
        *) charge_text="UNKNOWN(${charge_status})" ;;
    esac

    echo "  Battery : ${pct_display}"
    [[ "${temp}" =~ ^-?[0-9]+([.][0-9]+)?$ ]] || temp='?'
    echo "  Temp    : ${temp} °C"
    echo "  Status  : ${charge_text}"
    echo "  Firmware: ${version:-?}"
}

prompt_ndt_height_boost() {
    NDT_HEIGHT_BOOST_ENABLED="false"
    NDT_HEIGHT_BOOST_MIN_Z="2.0"
    local height_input height_value
    while true; do
        if ! read -r -p "NDT high-structure threshold (base_link z, metres; Enter = disabled): " height_input; then
            echo "[traymover] Input ended. Aborting nav startup before hardware bringup."
            return 1
        fi
        if [[ "${height_input}" =~ ^[[:space:]]*$ ]]; then
            echo "[traymover] NDT height weighting disabled for this run."
            return 0
        fi
        if height_value="$(command python3 - "${height_input}" <<'PY'
import math
import re
import sys

text = sys.argv[1].strip()
if not re.fullmatch(r'(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)', text):
    sys.exit(1)
value = float(text)
if not math.isfinite(value):
    sys.exit(1)
print(repr(value))
PY
        )"; then
            NDT_HEIGHT_BOOST_ENABLED="true"
            NDT_HEIGHT_BOOST_MIN_Z="${height_value}"
            echo "[traymover] NDT height weighting: z >= ${height_value} m in base_link; +1 source copy (normal/far/high+far = 1/2/3 at default far weighting)."
            echo "[traymover] This is relative to base_link, not floor height; low points remain included."
            return 0
        fi
        echo "[traymover] Enter a finite nonnegative decimal in metres (e.g. 2.0), or Enter to disable."
    done
}

action_start_nav() {
    # Options 18, 21 and 22 share map selection and conversion.
    local nav_option="${1:-10}" nav_auto_estop_enabled
    local odometry_label="FAST-LIO" chassis_velocity_topic="/cmd_vel"
    if [[ "${nav_option}" = 21 || "${nav_option}" = 22 ]]; then
        odometry_label="STM32 feedback"
    fi
    # Autonomous navigation bringup. Prompts the user to:
    #   1) pick a PCD map from FAST_LIO/PCD/ (the prior map for lidar_localization_ros2)
    #   2) choose ground-plane fitting, then regenerate a matching PGM/YAML
    #      into /tmp so Nav2's static layer and NDT always share one source map
    #   3) choose whether to launch RViz
    # Then spawns chassis + lidar + nav stack in separate terminals so each
    # subsystem's log is readable.
    if [ ! -d "${FASTLIO_PCD_DIR}" ]; then
        echo "[traymover] FAST-LIO PCD directory missing: ${FASTLIO_PCD_DIR}"
        echo "[traymover] Record a map first (options 6 + 7)."
        return 1
    fi

    # Enumerate PCDs newest first.
    local -a pcds=()
    while IFS= read -r -d '' f; do
        pcds+=("$f")
    done < <(find "${FASTLIO_PCD_DIR}" -maxdepth 1 -name '*.pcd' -type f -print0 2>/dev/null \
             | xargs -0 -I{} stat --format='%Y %n' {} 2>/dev/null \
             | sort -rn | cut -d' ' -f2- | tr '\n' '\0')

    if [ ${#pcds[@]} -eq 0 ]; then
        echo "[traymover] No .pcd files in ${FASTLIO_PCD_DIR}. Save a map first (option 7)."
        return 1
    fi

    echo "Available PCD maps in ${FASTLIO_PCD_DIR} (newest first):"
    local i size
    for i in "${!pcds[@]}"; do
        size="$(du -h "${pcds[i]}" 2>/dev/null | awk '{print $1}')"
        printf "  [%d] %s  (%s)\n" "$((i+1))" "$(basename "${pcds[i]}")" "${size:-?}"
    done

    local pick pcd_path
    read -r -p "Select PCD number [default: 1 = newest]: " pick
    pick="${pick:-1}"
    if ! [[ "${pick}" =~ ^[0-9]+$ ]] || [ "${pick}" -lt 1 ] || [ "${pick}" -gt "${#pcds[@]}" ]; then
        echo "[traymover] Invalid selection: ${pick}"
        return 1
    fi
    pcd_path="${pcds[$((pick-1))]}"
    echo "[traymover] Selected: ${pcd_path}"

    local runtime_name runtime_prefix runtime_map_yaml runtime_meta_json
    local map_cache_dir="${TRAYMOVER_2D_MAP_CACHE_DIR:-${FASTLIO_PCD_DIR}/2d_cache}"
    local map_profile="standard"
    runtime_name="$(basename "${pcd_path}" .pcd)"
    local -a map_options=()
    if [ "${nav_option}" = 22 ]; then
        map_profile="option22"
        runtime_name="${runtime_name}_option22"
        map_options+=(--observed-ground-only)
    fi
    runtime_prefix="${NAV_RUNTIME_DIR}/${runtime_name}_2d"
    runtime_map_yaml="${runtime_prefix}.yaml"
    runtime_meta_json="${runtime_prefix}.meta.json"

    local map_cache_hit="false" map_cache_info="" map_cache_yaml="" map_cache_summary=""
    local ground_fit_opt z_reference="floor"
    if map_cache_info="$(python3 "${NAV_SCRIPTS_DIR}/map_2d_cache.py" lookup \
            --pcd "${pcd_path}" \
            --cache-dir "${map_cache_dir}" \
            --profile "${map_profile}" \
            --check-only \
            --resolution 0.05 \
            --z-min "${NAV_PGM_Z_MIN}" \
            --z-max "${NAV_PGM_Z_MAX}" \
            --min-points "${NAV_PGM_MIN_POINTS}" \
            --dilate "${NAV_PGM_DILATE}" \
            --min-region-cells "${NAV_PGM_MIN_REGION_CELLS}" "${map_options[@]}")"; then
        map_cache_hit="true"
        while IFS='=' read -r cache_key cache_val; do
            case "${cache_key}" in
                z_reference) z_reference="${cache_val}" ;;
                cache_yaml) map_cache_yaml="${cache_val}" ;;
                summary) map_cache_summary="${cache_val}" ;;
            esac
        done <<< "${map_cache_info}"
        echo "[traymover] Found saved 2D map for $(basename "${pcd_path}") (${map_cache_summary})."
    else
        echo "[traymover] No saved 2D map found for $(basename "${pcd_path}") (profile=${map_profile})."
        while true; do
            if ! read -r -p "Enable ground-plane fitting for 2D map? [y/N]: " ground_fit_opt; then
                echo "[traymover] Input ended. Aborting nav startup."
                return 1
            fi
            case "${ground_fit_opt,,}" in
                y|yes) z_reference="plane"; break ;;
                n|no|"") break ;;
                *) echo "[traymover] Please enter y or n (Enter = n)." ;;
            esac
        done
        echo "[traymover] Ground reference for this run: ${z_reference}"
    fi

    # Keep Nav2's static map and the PCD used by NDT strictly matched by
    # restoring a validated per-PCD cache or regenerating into /tmp.
    mkdir -p "${NAV_RUNTIME_DIR}"

    set +u
    mkdir -p "${ROS_LOG_DIR_DEFAULT}"
    export ROS_LOG_DIR="${ROS_LOG_DIR_DEFAULT}"
    # shellcheck disable=SC1090
    source "${ROS_DISTRO_SETUP}"
    if [ -f "${WS_SETUP}" ]; then
        # shellcheck disable=SC1090
        source "${WS_SETUP}"
    fi
    set -u

    # Check before overwriting shared runtime maps or starting hardware. Scope
    # orphan cleanup to our named static publishers in the current ROS domain.
    python3 "${SCRIPT_DIR}/cleanup_static_tf.py" || return 1
    if [ "${map_cache_hit}" = "true" ]; then
        if ! python3 "${NAV_SCRIPTS_DIR}/map_2d_cache.py" lookup \
                --pcd "${pcd_path}" \
                --cache-dir "${map_cache_dir}" \
                --profile "${map_profile}" \
                --runtime-prefix "${runtime_prefix}" \
                --resolution 0.05 \
                --z-min "${NAV_PGM_Z_MIN}" \
                --z-max "${NAV_PGM_Z_MAX}" \
                --min-points "${NAV_PGM_MIN_POINTS}" \
                --dilate "${NAV_PGM_DILATE}" \
                --min-region-cells "${NAV_PGM_MIN_REGION_CELLS}" "${map_options[@]}" >/dev/null; then
            echo "[traymover] Failed to restore cached 2D map. Aborting nav startup."
            return 1
        fi
        echo "[traymover] Reusing saved 2D map (no regeneration needed): ${map_cache_yaml}"
    else
        echo "[traymover] Generating runtime 2D nav map from selected PCD ..."
        if ! python3 "${NAV_SCRIPTS_DIR}/pcd2pgm.py" \
                --pcd "${pcd_path}" \
                --out "${runtime_prefix}" \
                --meta-out "${runtime_meta_json}" \
                --z-reference "${z_reference}" \
                --z-min "${NAV_PGM_Z_MIN}" \
                --z-max "${NAV_PGM_Z_MAX}" \
                --min-points "${NAV_PGM_MIN_POINTS}" \
                --dilate "${NAV_PGM_DILATE}" \
                --min-region-cells "${NAV_PGM_MIN_REGION_CELLS}" "${map_options[@]}"; then
            echo "[traymover] pcd2pgm failed. Aborting nav startup."
            return 1
        fi
        if [ ! -f "${runtime_map_yaml}" ]; then
            echo "[traymover] Expected runtime map YAML missing: ${runtime_map_yaml}"
            return 1
        fi
        local save_cache_opt save_cache="true" saved_info=""
        while true; do
            if ! read -r -p "Save this 2D map (with ground-plane angle & metadata) for future reuse? [Y/n]: " save_cache_opt; then
                echo "[traymover] Input ended. Aborting nav startup."
                return 1
            fi
            case "${save_cache_opt,,}" in
                y|yes|"") save_cache="true"; break ;;
                n|no) save_cache="false"; break ;;
                *) echo "[traymover] Please enter y or n (Enter = y)." ;;
            esac
        done
        if [ "${save_cache}" = "true" ]; then
            if saved_info="$(python3 "${NAV_SCRIPTS_DIR}/map_2d_cache.py" save \
                    --pcd "${pcd_path}" \
                    --cache-dir "${map_cache_dir}" \
                    --profile "${map_profile}" \
                    --runtime-prefix "${runtime_prefix}" \
                    --z-reference "${z_reference}" \
                    --meta-in "${runtime_meta_json}" \
                    --resolution 0.05 \
                    --z-min "${NAV_PGM_Z_MIN}" \
                    --z-max "${NAV_PGM_Z_MAX}" \
                    --min-points "${NAV_PGM_MIN_POINTS}" \
                    --dilate "${NAV_PGM_DILATE}" \
                    --min-region-cells "${NAV_PGM_MIN_REGION_CELLS}" "${map_options[@]}")"; then
                while IFS='=' read -r cache_key cache_val; do
                    case "${cache_key}" in
                        cache_yaml) map_cache_yaml="${cache_val}" ;;
                        summary) map_cache_summary="${cache_val}" ;;
                    esac
                done <<< "${saved_info}"
                echo "[traymover] Saved 2D map cache: ${map_cache_yaml} (${map_cache_summary})"
            else
                echo "[traymover] Warning: failed to save 2D map cache; continuing with runtime map."
            fi
        else
            echo "[traymover] Skipped saving 2D map cache; future runs will regenerate from PCD."
        fi
    fi
    if [ ! -f "${runtime_map_yaml}" ]; then
        echo "[traymover] Expected runtime map YAML missing: ${runtime_map_yaml}"
        return 1
    fi
    echo "[traymover] Runtime map YAML: ${runtime_map_yaml}"
    echo "[traymover] Runtime map params: reference=${z_reference}, height=[${NAV_PGM_Z_MIN}, ${NAV_PGM_Z_MAX}] m, min_points=${NAV_PGM_MIN_POINTS}, dilate=${NAV_PGM_DILATE}, min_region_cells=${NAV_PGM_MIN_REGION_CELLS}"

    local rviz_opt rviz_arg
    read -r -p "Launch RViz? [Y/n]: " rviz_opt
    rviz_opt="${rviz_opt:-Y}"
    if [[ "${rviz_opt}" =~ ^[Yy] ]]; then
        rviz_arg="launch_rviz:=true"
    else
        rviz_arg="launch_rviz:=false"
    fi
    if [ "${nav_option}" = 18 ]; then
        prompt_wait_detour_settings || return 1
        nav_auto_estop_enabled="${DETOUR_AUTO_ESTOP_ENABLED}"
    elif [ "${nav_option}" != 22 ]; then
        prompt_auto_estop
        nav_auto_estop_enabled="${AUTO_ESTOP_ENABLED}"
    fi

    local NDT_HEIGHT_BOOST_ENABLED NDT_HEIGHT_BOOST_MIN_Z
    prompt_ndt_height_boost || return 1

    # Scope every navigation run to its own logs, including launch stdout and
    # passive monitors. No localization parameter is changed by the collectors.
    local nav_log_root nav_run_dir logged_nav_cmd
    nav_log_root="${TRAYMOVER_NAV_LOG_ROOT:-${WORKSPACE_DIR}/logs/nav}"
    mkdir -p "${nav_log_root}" || return 1
    nav_log_root="$(cd "${nav_log_root}" && pwd)" || return 1
    nav_run_dir="$(mktemp -d "${nav_log_root}/$(date -u +%Y%m%dT%H%M%SZ)_option${nav_option}.XXXXXX")" || return 1
    local ROS_LOG_DIR_DEFAULT="${nav_run_dir}/ros"
    mkdir -p "${ROS_LOG_DIR_DEFAULT}" || return 1
    printf 'mode=live_option%s\npcd=%s\nmap=%s\nz_reference=%s\nuse_sim_time=false\n' \
        "${nav_option}" "${pcd_path}" "${runtime_map_yaml}" "${z_reference}" > "${nav_run_dir}/run_info.txt"
    printf 'height_boost_enabled=%s\nheight_boost_min_z=%s\nheight_boost_frame=base_link\nheight_boost_extra_copies=1\n' \
        "${NDT_HEIGHT_BOOST_ENABLED}" "${NDT_HEIGHT_BOOST_MIN_Z}" >> "${nav_run_dir}/run_info.txt"
    printf 'auto_correction_enabled=true\n' >> "${nav_run_dir}/run_info.txt"
    if [ "${odometry_label}" = "STM32 feedback" ]; then
        printf 'odometry_source=stm32_velocity\n' >> "${nav_run_dir}/run_info.txt"
    fi
    cp -- "${runtime_map_yaml}" "${nav_run_dir}/map.yaml"
    git -C "${WORKSPACE_DIR}" rev-parse HEAD > "${nav_run_dir}/software_commit.txt" 2>/dev/null || true
    git -C "${WORKSPACE_DIR}" status --short > "${nav_run_dir}/software_status.txt" 2>/dev/null || true
    echo "[traymover] Option ${nav_option} logs: ${nav_run_dir}"

    if [ "${nav_option}" = 22 ]; then
        echo "[traymover] Option 22 starts the chassis, LiDAR and RealSense under its guarded launch."
    elif [ "${nav_option}" = 21 ]; then
        echo "[traymover] Starting chassis with measured wheel odometry (no IMU estimator) ..."
        spawn_in_terminal "traymover: chassis_serial" \
            "ros2 launch turn_on_traymover_robot base_serial.launch.py use_imu:=false odom_source_mode:=stm32_velocity robot_config:='${WORKSPACE_DIR}/src/turn_on_traymover_robot/config/stm32_navigation.yaml' auto_estop_enabled:=${nav_auto_estop_enabled}"
    else
        echo "[traymover] Starting chassis + IMU (base_serial) ..."
        spawn_in_terminal "traymover: chassis_serial" \
            "ros2 launch turn_on_traymover_robot base_serial.launch.py odom_source_mode:=none auto_estop_enabled:=${nav_auto_estop_enabled}"
    fi
    action_start_estop_keyboard
    # The detour launch owns one camera and the Auto EStop node. Baseline
    # navigation retains its existing optional standalone Auto EStop launch.
    if [[ "${nav_option}" != 18 && "${nav_option}" != 22 ]]; then
        action_start_auto_estop
    fi

    if [ "${nav_option}" != 22 ]; then
        echo "[traymover] Starting LiDAR driver ..."
        spawn_in_terminal "traymover: lidar" \
            "ros2 launch turn_on_traymover_robot traymover_lidar.launch.py enable_scan_bridge:=false"

        # Let sensors stabilize before legacy Nav2 bringup.
        sleep 6
    fi

    echo "[traymover] Starting nav stack with pcd_path=${pcd_path} map=${runtime_map_yaml} ..."
    echo "[traymover] NDT automatic correction enabled (bounded, multi-frame confirmation for larger corrections)."
    local nav_launch="traymover_nav.launch.py" nav_title="traymover: nav_stack"
    local -a nav_args=("${rviz_arg}" "pcd_path:=${pcd_path}" "map:=${runtime_map_yaml}"
        "height_boost_enabled:=${NDT_HEIGHT_BOOST_ENABLED}"
        "height_boost_min_z:=${NDT_HEIGHT_BOOST_MIN_Z}" "auto_correction_enabled:=true")
    if [ "${nav_option}" = 21 ]; then
        nav_launch="traymover_nav_stm32.launch.py"
        nav_title="traymover: stm32_nav_stack"
    elif [ "${nav_option}" = 22 ]; then
        nav_launch="option22.launch.py"
        nav_title="traymover: stm32_dynamic_nav_stack"
        chassis_velocity_topic="/option22/cmd_vel_safe"
        nav_args+=("bringup_hardware:=true")
    fi
    if [ "${nav_option}" = 18 ]; then
        nav_launch="traymover_nav_lidar_realsense_detour.launch.py"
        nav_title="traymover: wait_detour_nav_stack"
        nav_args+=("enable_auto_estop:=${DETOUR_AUTO_ESTOP_ENABLED}"
            "enable_detour:=${DETOUR_ENABLED}" "wait_before_detour_sec:=${DETOUR_WAIT_SEC}"
            "detour_trigger_distance_m:=${DETOUR_TRIGGER_M}"
            "detour_guard_distance_m:=${DETOUR_GUARD_M}"
            "detour_max_linear_speed:=${DETOUR_LINEAR_SPEED}"
            "detour_max_angular_speed:=${DETOUR_ANGULAR_SPEED}")
    fi
    printf -v logged_nav_cmd '%q ' bash "${SCRIPT_DIR}/run_nav_logged.sh" "${nav_run_dir}" \
        ros2 launch traymover_robot_nav "${nav_launch}" "${nav_args[@]}"
    if [ "${odometry_label}" = "STM32 feedback" ]; then
        logged_nav_cmd="TRAYMOVER_ODOMETRY_SOURCE=stm32 ${logged_nav_cmd}"
    fi
    spawn_in_terminal "${nav_title}" "${logged_nav_cmd}"

    cat <<EOF
[traymover] Nav stack starting. Next steps once lifecycle activates (~10-20 s):
  NDT + ${odometry_label} analysis logs: ${nav_run_dir}
  1) In RViz click '2D Pose Estimate' and drag on the map at the robot's current spot.
  2) Wait for RobotModel to snap to pose and /pcl_pose to converge.
  3) Click '2D Goal Pose' to send a navigation goal.
  Health checks:
    ros2 topic info /odom -v
    ./scripts/check_localization.sh
    ros2 action list | grep navigate_to_pose
    ros2 topic echo --once ${chassis_velocity_topic}
EOF
    if [ "${nav_option}" = 22 ]; then
        echo "  Option 22 motion and EStop status: ros2 topic echo /option22/state"
    fi
    if [ "${nav_option}" = 18 ]; then
        cat <<EOF
[traymover] Wait detour speed chain:
  Nav2 -> /cmd_vel_nav -> detour supervisor -> /cmd_vel_detour
  -> Collision Monitor -> /cmd_vel -> driver aggregate EStop gate -> chassis
[traymover] Auto EStop=${DETOUR_AUTO_ESTOP_ENABLED}; detour=${DETOUR_ENABLED}
  Distances and speeds require hardware validation before normal operation.
  Detour health checks:
    ros2 topic echo /traymover_detour/state
    ros2 topic echo /traymover_detour/reason
    ros2 topic echo /traymover_estop/auto_reason
EOF
    fi
}

action_start_nav_lidar_realsense_obstacle() {
    # Option 16 is an additive dynamic-obstacle variant of option 10. It keeps
    # the same PCD selection, pcd2pgm runtime map generation, chassis/LiDAR
    # bringup, FAST-LIO + NDT localization, and Nav2 planner/controller stack.
    # Only this option enables LiDAR /scan obstacle input, RealSense depth
    # LaserScan input, local_costmap obstacle_layer, and collision monitor.
    if [ ! -d "${FASTLIO_PCD_DIR}" ]; then
        echo "[traymover] FAST-LIO PCD directory missing: ${FASTLIO_PCD_DIR}"
        echo "[traymover] Record a map first (options 6 + 7)."
        return 1
    fi

    local -a pcds=()
    while IFS= read -r -d '' f; do
        pcds+=("$f")
    done < <(find "${FASTLIO_PCD_DIR}" -maxdepth 1 -name '*.pcd' -type f -print0 2>/dev/null \
             | xargs -0 -I{} stat --format='%Y %n' {} 2>/dev/null \
             | sort -rn | cut -d' ' -f2- | tr '\n' '\0')

    if [ ${#pcds[@]} -eq 0 ]; then
        echo "[traymover] No .pcd files in ${FASTLIO_PCD_DIR}. Save a map first (option 7)."
        return 1
    fi

    echo "Available PCD maps in ${FASTLIO_PCD_DIR} (newest first):"
    local i size
    for i in "${!pcds[@]}"; do
        size="$(du -h "${pcds[i]}" 2>/dev/null | awk '{print $1}')"
        printf "  [%d] %s  (%s)\n" "$((i+1))" "$(basename "${pcds[i]}")" "${size:-?}"
    done

    local pick pcd_path
    read -r -p "Select PCD number [default: 1 = newest]: " pick
    pick="${pick:-1}"
    if ! [[ "${pick}" =~ ^[0-9]+$ ]] || [ "${pick}" -lt 1 ] || [ "${pick}" -gt "${#pcds[@]}" ]; then
        echo "[traymover] Invalid selection: ${pick}"
        return 1
    fi
    pcd_path="${pcds[$((pick-1))]}"
    echo "[traymover] Selected: ${pcd_path}"

    mkdir -p "${NAV_RUNTIME_DIR}"
    local runtime_name runtime_prefix runtime_map_yaml runtime_meta_json
    local map_cache_dir="${TRAYMOVER_2D_MAP_CACHE_DIR:-${FASTLIO_PCD_DIR}/2d_cache}"
    runtime_name="$(basename "${pcd_path}" .pcd)"
    runtime_prefix="${NAV_RUNTIME_DIR}/${runtime_name}_2d"
    runtime_map_yaml="${runtime_prefix}.yaml"
    runtime_meta_json="${runtime_prefix}.meta.json"

    set +u
    mkdir -p "${ROS_LOG_DIR_DEFAULT}"
    export ROS_LOG_DIR="${ROS_LOG_DIR_DEFAULT}"
    # shellcheck disable=SC1090
    source "${ROS_DISTRO_SETUP}"
    if [ -f "${WS_SETUP}" ]; then
        # shellcheck disable=SC1090
        source "${WS_SETUP}"
    fi
    set -u

    local map_cache_info="" map_cache_yaml="" map_cache_summary=""
    if map_cache_info="$(python3 "${NAV_SCRIPTS_DIR}/map_2d_cache.py" lookup \
            --pcd "${pcd_path}" \
            --cache-dir "${map_cache_dir}" \
            --profile obstacle \
            --required-z-reference absolute \
            --runtime-prefix "${runtime_prefix}" \
            --resolution "${NAV_OBSTACLE_PGM_RESOLUTION}" \
            --z-min "${NAV_OBSTACLE_PGM_Z_MIN}" \
            --z-max "${NAV_OBSTACLE_PGM_Z_MAX}" \
            --min-points "${NAV_OBSTACLE_PGM_MIN_POINTS}" \
            --dilate "${NAV_OBSTACLE_PGM_DILATE}" \
            --min-region-cells "${NAV_OBSTACLE_PGM_MIN_REGION_CELLS}")"; then
        while IFS='=' read -r cache_key cache_val; do
            case "${cache_key}" in
                cache_yaml) map_cache_yaml="${cache_val}" ;;
                summary) map_cache_summary="${cache_val}" ;;
            esac
        done <<< "${map_cache_info}"
        echo "[traymover] Reusing saved 2D obstacle map (${map_cache_summary}): ${map_cache_yaml}"
    else
        echo "[traymover] No saved 2D obstacle map found; generating from selected PCD ..."
        if ! python3 "${NAV_SCRIPTS_DIR}/pcd2pgm.py" \
                --pcd "${pcd_path}" \
                --out "${runtime_prefix}" \
                --meta-out "${runtime_meta_json}" \
                --z-reference absolute \
                --z-min "${NAV_OBSTACLE_PGM_Z_MIN}" \
                --z-max "${NAV_OBSTACLE_PGM_Z_MAX}" \
                --resolution "${NAV_OBSTACLE_PGM_RESOLUTION}" \
                --min-points "${NAV_OBSTACLE_PGM_MIN_POINTS}" \
                --dilate "${NAV_OBSTACLE_PGM_DILATE}" \
                --min-region-cells "${NAV_OBSTACLE_PGM_MIN_REGION_CELLS}"; then
            echo "[traymover] pcd2pgm failed. Aborting obstacle nav startup."
            return 1
        fi
        local save_cache_opt save_cache="true" saved_info=""
        while true; do
            if ! read -r -p "Save this 2D obstacle map & metadata for future reuse? [Y/n]: " save_cache_opt; then
                echo "[traymover] Input ended. Aborting obstacle nav startup."
                return 1
            fi
            case "${save_cache_opt,,}" in
                y|yes|"") save_cache="true"; break ;;
                n|no) save_cache="false"; break ;;
                *) echo "[traymover] Please enter y or n (Enter = y)." ;;
            esac
        done
        if [ "${save_cache}" = "true" ]; then
            if saved_info="$(python3 "${NAV_SCRIPTS_DIR}/map_2d_cache.py" save \
                    --pcd "${pcd_path}" \
                    --cache-dir "${map_cache_dir}" \
                    --profile obstacle \
                    --runtime-prefix "${runtime_prefix}" \
                    --z-reference absolute \
                    --meta-in "${runtime_meta_json}" \
                    --resolution "${NAV_OBSTACLE_PGM_RESOLUTION}" \
                    --z-min "${NAV_OBSTACLE_PGM_Z_MIN}" \
                    --z-max "${NAV_OBSTACLE_PGM_Z_MAX}" \
                    --min-points "${NAV_OBSTACLE_PGM_MIN_POINTS}" \
                    --dilate "${NAV_OBSTACLE_PGM_DILATE}" \
                    --min-region-cells "${NAV_OBSTACLE_PGM_MIN_REGION_CELLS}")"; then
                while IFS='=' read -r cache_key cache_val; do
                    case "${cache_key}" in
                        cache_yaml) map_cache_yaml="${cache_val}" ;;
                        summary) map_cache_summary="${cache_val}" ;;
                    esac
                done <<< "${saved_info}"
                echo "[traymover] Saved 2D obstacle map cache: ${map_cache_yaml} (${map_cache_summary})"
            else
                echo "[traymover] Warning: failed to save 2D map cache; continuing with runtime map."
            fi
        else
            echo "[traymover] Skipped saving 2D map cache; future runs will regenerate from PCD."
        fi
    fi
    if [ ! -f "${runtime_map_yaml}" ]; then
        echo "[traymover] Expected runtime map YAML missing: ${runtime_map_yaml}"
        return 1
    fi
    echo "[traymover] Runtime map YAML: ${runtime_map_yaml}"
    echo "[traymover] Runtime map params: absolute_z=[${NAV_OBSTACLE_PGM_Z_MIN}, ${NAV_OBSTACLE_PGM_Z_MAX}] m, resolution=${NAV_OBSTACLE_PGM_RESOLUTION}, min_points=${NAV_OBSTACLE_PGM_MIN_POINTS}, dilate=${NAV_OBSTACLE_PGM_DILATE}, min_region_cells=${NAV_OBSTACLE_PGM_MIN_REGION_CELLS}"

    local rviz_opt rviz_arg
    read -r -p "Launch RViz? [Y/n]: " rviz_opt
    rviz_opt="${rviz_opt:-Y}"
    if [[ "${rviz_opt}" =~ ^[Yy] ]]; then
        rviz_arg="launch_rviz:=true"
    else
        rviz_arg="launch_rviz:=false"
    fi
    prompt_auto_estop

    local realsense_depth_topic="/camera/camera/depth/image_rect_raw"
    local realsense_info_topic="/camera/camera/depth/camera_info"
    local realsense_scan_topic="/scan_realsense"

    cat <<EOF
[traymover] Option 16 starts one RealSense driver for the depth scan and optional Auto EStop.
[traymover] RealSense depth topic default      : ${realsense_depth_topic}
[traymover] RealSense camera_info topic default: ${realsense_info_topic}
[traymover] RealSense scan output             : ${realsense_scan_topic}
EOF

    echo "[traymover] Starting chassis + IMU (base_serial) ..."
    spawn_in_terminal "traymover: chassis_serial" \
        "ros2 launch turn_on_traymover_robot base_serial.launch.py odom_source_mode:=none auto_estop_enabled:=${AUTO_ESTOP_ENABLED}"
    action_start_estop_keyboard
    action_start_auto_estop false

    echo "[traymover] Starting LiDAR driver (option 16 navigation publishes obstacle /scan) ..."
    spawn_in_terminal "traymover: lidar" \
        "ros2 launch turn_on_traymover_robot traymover_lidar.launch.py enable_scan_bridge:=false"

    sleep 6

    echo "[traymover] Starting LiDAR + RealSense obstacle nav stack with pcd_path=${pcd_path} map=${runtime_map_yaml} ..."
    spawn_in_terminal "traymover: obstacle_nav_stack" \
        "ros2 launch traymover_robot_nav traymover_nav_lidar_realsense_obstacle.launch.py ${rviz_arg} \
            start_realsense_driver:=true \
            pcd_path:='${pcd_path}' \
            map:='${runtime_map_yaml}' \
            realsense_depth_topic:='${realsense_depth_topic}' \
            realsense_info_topic:='${realsense_info_topic}' \
            realsense_scan_topic:='${realsense_scan_topic}'"

    cat <<EOF
[traymover] Obstacle nav stack starting. Expected speed chain:
  Nav2 controller -> /cmd_vel_nav -> collision_monitor -> /cmd_vel -> chassis
  Health checks:
    ros2 topic list | grep -E "scan|cmd_vel|point_cloud|costmap|camera"
    ros2 topic hz /scan
    ros2 topic hz /scan_realsense
    ros2 topic hz /cmd_vel_nav
    ros2 topic hz /cmd_vel
EOF
}

# Option 18 has its own prompts: existing options keep their opt-in EStop default.
prompt_wait_detour_settings() {
    local auto_opt detour_opt
    DETOUR_AUTO_ESTOP_ENABLED="true"
    DETOUR_ENABLED="true"
    DETOUR_WAIT_SEC="1.0"
    DETOUR_TRIGGER_M="1.00"
    DETOUR_GUARD_M="0.90"
    DETOUR_LINEAR_SPEED="0.08"
    DETOUR_ANGULAR_SPEED="0.25"
    read -r -p "Enable automatic EStop? [Y/n]: " auto_opt
    if [[ "${auto_opt:-Y}" =~ ^[Nn] ]]; then
        DETOUR_AUTO_ESTOP_ENABLED="false"
        DETOUR_ENABLED="false"
        echo "[traymover] Wait-and-detour requires automatic EStop."
        echo "[traymover] Detour has been forced OFF."
        return 0
    fi
    read -r -p "Enable wait-and-detour? [Y/n]: " detour_opt
    if [[ "${detour_opt:-Y}" =~ ^[Nn] ]]; then
        DETOUR_ENABLED="false"
        return 0
    fi
    read -r -p "Wait before detour [default: 1.0 s]: " DETOUR_WAIT_SEC
    read -r -p "Detour trigger distance [default: 1.00 m]: " DETOUR_TRIGGER_M
    read -r -p "Detour guard distance [default: 0.90 m]: " DETOUR_GUARD_M
    read -r -p "Detour linear speed [default: 0.08 m/s]: " DETOUR_LINEAR_SPEED
    read -r -p "Detour angular speed [default: 0.25 rad/s]: " DETOUR_ANGULAR_SPEED
    DETOUR_WAIT_SEC="${DETOUR_WAIT_SEC:-1.0}"
    DETOUR_TRIGGER_M="${DETOUR_TRIGGER_M:-1.00}"
    DETOUR_GUARD_M="${DETOUR_GUARD_M:-0.90}"
    DETOUR_LINEAR_SPEED="${DETOUR_LINEAR_SPEED:-0.08}"
    DETOUR_ANGULAR_SPEED="${DETOUR_ANGULAR_SPEED:-0.25}"
    # Validate before interpolating any input into a spawned shell command.
    local value
    for value in "${DETOUR_WAIT_SEC}" "${DETOUR_TRIGGER_M}" "${DETOUR_GUARD_M}" \
                 "${DETOUR_LINEAR_SPEED}" "${DETOUR_ANGULAR_SPEED}"; do
        if ! [[ "${value}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
            echo "[traymover] Detour settings must be non-negative decimal numbers."
            return 1
        fi
    done
    if ! python3 - "${DETOUR_WAIT_SEC}" "${DETOUR_TRIGGER_M}" "${DETOUR_GUARD_M}" \
            "${DETOUR_LINEAR_SPEED}" "${DETOUR_ANGULAR_SPEED}" <<'PY_VALIDATE'
import math
import sys
wait, trigger, guard, linear, angular = map(float, sys.argv[1:])
valid = all(math.isfinite(v) for v in (wait, trigger, guard, linear, angular))
valid = valid and wait > 0 and trigger > guard > 0.8
valid = valid and 0 < linear <= 0.10 and 0 < angular <= 0.30
sys.exit(0 if valid else 1)
PY_VALIDATE
    then
        echo "[traymover] Require wait > 0, trigger > guard > 0.80 m, linear in (0, 0.10] m/s, angular in (0, 0.30] rad/s."
        return 1
    fi
}

action_start_nav_wait_detour() {
    action_start_nav 18
}


action_start_nav_speed_modes() {
    # Option 15 is an additive variant of option 10: same map selection,
    # runtime 2D map generation, hardware bringup, localization, Nav2 launch,
    # and RViz prompt; only the Nav2 params_file changes for speed modes 1/2.
    local speed_mode speed_label nav_params_file nav_params_arg
    cat <<EOF
[traymover] Navigation speed modes:
  0) Option 10 default: linear 0.35 m/s, turning 0.45 rad/s
  1) Linear 0.28 m/s, turning 0.45 rad/s
  2) Linear 0.35 m/s, turning 0.90 rad/s
EOF
    read -r -p "Select speed mode [default: 0]: " speed_mode
    speed_mode="${speed_mode:-0}"
    nav_params_file=""
    nav_params_arg=""
    case "${speed_mode}" in
        0)
            speed_label="mode 0 option-10 default (0.35 m/s, 0.45 rad/s)"
            ;;
        1)
            speed_label="mode 1 (0.28 m/s, 0.45 rad/s)"
            nav_params_file="${NAV_PKG_DIR}/config/nav2_params_linear_2x.yaml"
            ;;
        2)
            speed_label="mode 2 (0.35 m/s, 0.90 rad/s)"
            nav_params_file="${NAV_PKG_DIR}/config/nav2_params_linear_2_5x_turn_2x.yaml"
            ;;
        *)
            echo "[traymover] Invalid speed mode: ${speed_mode}"
            return 1
            ;;
    esac

    if [ -n "${nav_params_file}" ]; then
        if [ ! -f "${nav_params_file}" ]; then
            echo "[traymover] Missing Nav2 params file: ${nav_params_file}"
            return 1
        fi
        nav_params_arg="params_file:='${nav_params_file}'"
    fi
    echo "[traymover] Selected navigation speed: ${speed_label}"

    if [ ! -d "${FASTLIO_PCD_DIR}" ]; then
        echo "[traymover] FAST-LIO PCD directory missing: ${FASTLIO_PCD_DIR}"
        echo "[traymover] Record a map first (options 6 + 7)."
        return 1
    fi

    local -a pcds=()
    while IFS= read -r -d '' f; do
        pcds+=("$f")
    done < <(find "${FASTLIO_PCD_DIR}" -maxdepth 1 -name '*.pcd' -type f -print0 2>/dev/null \
             | xargs -0 -I{} stat --format='%Y %n' {} 2>/dev/null \
             | sort -rn | cut -d' ' -f2- | tr '\n' '\0')

    if [ ${#pcds[@]} -eq 0 ]; then
        echo "[traymover] No .pcd files in ${FASTLIO_PCD_DIR}. Save a map first (option 7)."
        return 1
    fi

    echo "Available PCD maps in ${FASTLIO_PCD_DIR} (newest first):"
    local i size
    for i in "${!pcds[@]}"; do
        size="$(du -h "${pcds[i]}" 2>/dev/null | awk '{print $1}')"
        printf "  [%d] %s  (%s)\n" "$((i+1))" "$(basename "${pcds[i]}")" "${size:-?}"
    done

    local pick pcd_path
    read -r -p "Select PCD number [default: 1 = newest]: " pick
    pick="${pick:-1}"
    if ! [[ "${pick}" =~ ^[0-9]+$ ]] || [ "${pick}" -lt 1 ] || [ "${pick}" -gt "${#pcds[@]}" ]; then
        echo "[traymover] Invalid selection: ${pick}"
        return 1
    fi
    pcd_path="${pcds[$((pick-1))]}"
    echo "[traymover] Selected: ${pcd_path}"

    mkdir -p "${NAV_RUNTIME_DIR}"
    local runtime_name runtime_prefix runtime_map_yaml runtime_meta_json
    local map_cache_dir="${TRAYMOVER_2D_MAP_CACHE_DIR:-${FASTLIO_PCD_DIR}/2d_cache}"
    runtime_name="$(basename "${pcd_path}" .pcd)"
    runtime_prefix="${NAV_RUNTIME_DIR}/${runtime_name}_2d"
    runtime_map_yaml="${runtime_prefix}.yaml"
    runtime_meta_json="${runtime_prefix}.meta.json"

    set +u
    mkdir -p "${ROS_LOG_DIR_DEFAULT}"
    export ROS_LOG_DIR="${ROS_LOG_DIR_DEFAULT}"
    # shellcheck disable=SC1090
    source "${ROS_DISTRO_SETUP}"
    if [ -f "${WS_SETUP}" ]; then
        # shellcheck disable=SC1090
        source "${WS_SETUP}"
    fi
    set -u

    local map_cache_info="" map_cache_yaml="" map_cache_summary=""
    if map_cache_info="$(python3 "${NAV_SCRIPTS_DIR}/map_2d_cache.py" lookup \
            --pcd "${pcd_path}" \
            --cache-dir "${map_cache_dir}" \
            --profile standard \
            --runtime-prefix "${runtime_prefix}" \
            --resolution 0.05 \
            --z-min "${NAV_PGM_Z_MIN}" \
            --z-max "${NAV_PGM_Z_MAX}" \
            --min-points "${NAV_PGM_MIN_POINTS}" \
            --dilate "${NAV_PGM_DILATE}" \
            --min-region-cells "${NAV_PGM_MIN_REGION_CELLS}")"; then
        while IFS='=' read -r cache_key cache_val; do
            case "${cache_key}" in
                cache_yaml) map_cache_yaml="${cache_val}" ;;
                summary) map_cache_summary="${cache_val}" ;;
            esac
        done <<< "${map_cache_info}"
        echo "[traymover] Reusing saved 2D map (${map_cache_summary}): ${map_cache_yaml}"
    else
        echo "[traymover] No saved 2D map found; generating from selected PCD ..."
        if ! python3 "${NAV_SCRIPTS_DIR}/pcd2pgm.py" \
                --pcd "${pcd_path}" \
                --out "${runtime_prefix}" \
                --meta-out "${runtime_meta_json}" \
                --z-min "${NAV_PGM_Z_MIN}" \
                --z-max "${NAV_PGM_Z_MAX}" \
                --min-points "${NAV_PGM_MIN_POINTS}" \
                --dilate "${NAV_PGM_DILATE}" \
                --min-region-cells "${NAV_PGM_MIN_REGION_CELLS}"; then
            echo "[traymover] pcd2pgm failed. Aborting nav startup."
            return 1
        fi
        local save_cache_opt save_cache="true" saved_info=""
        while true; do
            if ! read -r -p "Save this 2D map (with ground-plane angle & metadata) for future reuse? [Y/n]: " save_cache_opt; then
                echo "[traymover] Input ended. Aborting nav startup."
                return 1
            fi
            case "${save_cache_opt,,}" in
                y|yes|"") save_cache="true"; break ;;
                n|no) save_cache="false"; break ;;
                *) echo "[traymover] Please enter y or n (Enter = y)." ;;
            esac
        done
        if [ "${save_cache}" = "true" ]; then
            if saved_info="$(python3 "${NAV_SCRIPTS_DIR}/map_2d_cache.py" save \
                    --pcd "${pcd_path}" \
                    --cache-dir "${map_cache_dir}" \
                    --profile standard \
                    --runtime-prefix "${runtime_prefix}" \
                    --z-reference floor \
                    --meta-in "${runtime_meta_json}" \
                    --resolution 0.05 \
                    --z-min "${NAV_PGM_Z_MIN}" \
                    --z-max "${NAV_PGM_Z_MAX}" \
                    --min-points "${NAV_PGM_MIN_POINTS}" \
                    --dilate "${NAV_PGM_DILATE}" \
                    --min-region-cells "${NAV_PGM_MIN_REGION_CELLS}")"; then
                while IFS='=' read -r cache_key cache_val; do
                    case "${cache_key}" in
                        cache_yaml) map_cache_yaml="${cache_val}" ;;
                        summary) map_cache_summary="${cache_val}" ;;
                    esac
                done <<< "${saved_info}"
                echo "[traymover] Saved 2D map cache: ${map_cache_yaml} (${map_cache_summary})"
            else
                echo "[traymover] Warning: failed to save 2D map cache; continuing with runtime map."
            fi
        else
            echo "[traymover] Skipped saving 2D map cache; future runs will regenerate from PCD."
        fi
    fi
    if [ ! -f "${runtime_map_yaml}" ]; then
        echo "[traymover] Expected runtime map YAML missing: ${runtime_map_yaml}"
        return 1
    fi
    echo "[traymover] Runtime map YAML: ${runtime_map_yaml}"
    echo "[traymover] Runtime map params: z=[${NAV_PGM_Z_MIN}, ${NAV_PGM_Z_MAX}] m above floor, min_points=${NAV_PGM_MIN_POINTS}, dilate=${NAV_PGM_DILATE}, min_region_cells=${NAV_PGM_MIN_REGION_CELLS}"

    local rviz_opt rviz_arg
    read -r -p "Launch RViz? [Y/n]: " rviz_opt
    rviz_opt="${rviz_opt:-Y}"
    if [[ "${rviz_opt}" =~ ^[Yy] ]]; then
        rviz_arg="launch_rviz:=true"
    else
        rviz_arg="launch_rviz:=false"
    fi
    prompt_auto_estop

    echo "[traymover] Starting chassis + IMU (base_serial) ..."
    spawn_in_terminal "traymover: chassis_serial" \
        "ros2 launch turn_on_traymover_robot base_serial.launch.py odom_source_mode:=none auto_estop_enabled:=${AUTO_ESTOP_ENABLED}"
    action_start_estop_keyboard
    action_start_auto_estop

    echo "[traymover] Starting LiDAR driver (Nav2 is not using scan-based avoidance) ..."
    spawn_in_terminal "traymover: lidar" \
        "ros2 launch turn_on_traymover_robot traymover_lidar.launch.py enable_scan_bridge:=false"

    sleep 6

    local nav_cmd
    nav_cmd="ros2 launch traymover_robot_nav traymover_nav.launch.py ${rviz_arg} pcd_path:='${pcd_path}' map:='${runtime_map_yaml}'"
    if [ -n "${nav_params_arg}" ]; then
        nav_cmd="${nav_cmd} ${nav_params_arg}"
    fi

    echo "[traymover] Starting nav stack (${speed_label}) with pcd_path=${pcd_path} map=${runtime_map_yaml} ..."
    spawn_in_terminal "traymover: nav_stack ${speed_mode}" "${nav_cmd}"

    cat <<EOF
[traymover] Nav stack starting with ${speed_label}. Next steps once lifecycle activates (~10-20 s):
  1) In RViz click '2D Pose Estimate' and drag on the map at the robot's current spot.
  2) Wait for RobotModel to snap to pose and /pcl_pose to converge.
  3) Click '2D Goal Pose' to send a navigation goal.
  Health checks:
    ros2 topic info /odom -v
    ./scripts/check_localization.sh
    ros2 action list | grep navigate_to_pose
    ros2 topic echo --once /cmd_vel
EOF
}

action_start_3d_nav() {
    # Alternative to option 10 that skips the 2D PGM projection entirely
    # and drives from the 3D point cloud directly using CMU's
    # autonomous_exploration_development_environment stack
    # (terrain_analysis + local_planner). lidar_localization_ros2 (NDT)
    # still runs so goal coords remain map-consistent across sessions.
    if [ ! -d "${FASTLIO_PCD_DIR}" ]; then
        echo "[traymover] FAST-LIO PCD directory missing: ${FASTLIO_PCD_DIR}"
        echo "[traymover] Record a map first (options 6 + 7)."
        return 1
    fi

    local -a pcds=()
    while IFS= read -r -d '' f; do
        pcds+=("$f")
    done < <(find "${FASTLIO_PCD_DIR}" -maxdepth 1 -name '*.pcd' -type f -print0 2>/dev/null \
             | xargs -0 -I{} stat --format='%Y %n' {} 2>/dev/null \
             | sort -rn | cut -d' ' -f2- | tr '\n' '\0')

    if [ ${#pcds[@]} -eq 0 ]; then
        echo "[traymover] No .pcd files in ${FASTLIO_PCD_DIR}. Save a map first (option 7)."
        return 1
    fi

    echo "Available PCD maps in ${FASTLIO_PCD_DIR} (newest first):"
    local i size
    for i in "${!pcds[@]}"; do
        size="$(du -h "${pcds[i]}" 2>/dev/null | awk '{print $1}')"
        printf "  [%d] %s  (%s)\n" "$((i+1))" "$(basename "${pcds[i]}")" "${size:-?}"
    done

    local pick pcd_path
    read -r -p "Select PCD number [default: 1 = newest]: " pick
    pick="${pick:-1}"
    if ! [[ "${pick}" =~ ^[0-9]+$ ]] || [ "${pick}" -lt 1 ] || [ "${pick}" -gt "${#pcds[@]}" ]; then
        echo "[traymover] Invalid selection: ${pick}"
        return 1
    fi
    pcd_path="${pcds[$((pick-1))]}"
    echo "[traymover] Selected: ${pcd_path}"

    local rviz_opt rviz_arg
    read -r -p "Launch RViz? [Y/n]: " rviz_opt
    rviz_opt="${rviz_opt:-Y}"
    if [[ "${rviz_opt}" =~ ^[Yy] ]]; then
        rviz_arg="launch_rviz:=true"
    else
        rviz_arg="launch_rviz:=false"
    fi
    prompt_auto_estop

    echo "[traymover] Starting chassis + IMU (base_serial) ..."
    spawn_in_terminal "traymover: chassis_serial" \
        "ros2 launch turn_on_traymover_robot base_serial.launch.py odom_source_mode:=none auto_estop_enabled:=${AUTO_ESTOP_ENABLED}"
    action_start_estop_keyboard
    action_start_auto_estop

    echo "[traymover] Starting LiDAR driver (navigation owns /scan) ..."
    spawn_in_terminal "traymover: lidar" \
        "ros2 launch turn_on_traymover_robot traymover_lidar.launch.py enable_scan_bridge:=false"

    # Localization (FAST_LIO + NDT) needs /point_cloud_raw + /imu/data_raw
    # before its lifecycle activates; give sensors a moment.
    sleep 6

    echo "[traymover] Starting 3D nav stack with pcd_path=${pcd_path} ..."
    spawn_in_terminal "traymover: 3d_nav_stack" \
        "ros2 launch traymover_robot_nav traymover_3d_nav.launch.py ${rviz_arg} pcd_path:='${pcd_path}'"

    cat <<EOF
[traymover] 3D nav stack starting. Flow:
  1) Wait ~8-12 s for FAST_LIO IMU init + NDT lifecycle activation.
  2) In RViz: '2D Pose Estimate' to initialize NDT pose on the prior map.
  3) Once /pcl_pose stabilizes, click '2D Goal Pose'.
     goal_pose_to_waypoint bridge republishes it as /way_point (in camera_init
     frame) for CMU localPlanner.
  Synthetic waypoint probe (skip RViz):
    ros2 topic pub --once /way_point geometry_msgs/PointStamped \\
      "{header: {frame_id: camera_init}, point: {x: 2.0, y: 0.0, z: 0.0}}"
  — expect /cmd_vel_nav to emit non-zero linear.x within ~1 s.
EOF
}

action_clean_pcd() {
    # Offline dynamic-object cleanup for a FAST-LIO PCD. Wraps
    # scripts/pcd_clean.py (SOR, optional DBSCAN person-cluster filter).
    # Output goes back into FASTLIO_PCD_DIR with a "_clean" suffix so
    # option 10 will see it in its newest-first listing.
    if [ ! -d "${FASTLIO_PCD_DIR}" ]; then
        echo "[traymover] FAST-LIO PCD directory missing: ${FASTLIO_PCD_DIR}"
        return 1
    fi

    local -a pcds=()
    while IFS= read -r -d '' f; do
        pcds+=("$f")
    done < <(find "${FASTLIO_PCD_DIR}" -maxdepth 1 -name '*.pcd' -type f -print0 2>/dev/null \
             | xargs -0 -I{} stat --format='%Y %n' {} 2>/dev/null \
             | sort -rn | cut -d' ' -f2- | tr '\n' '\0')

    if [ ${#pcds[@]} -eq 0 ]; then
        echo "[traymover] No .pcd files in ${FASTLIO_PCD_DIR}."
        return 1
    fi

    echo "Available PCD maps in ${FASTLIO_PCD_DIR} (newest first):"
    local i size
    for i in "${!pcds[@]}"; do
        size="$(du -h "${pcds[i]}" 2>/dev/null | awk '{print $1}')"
        printf "  [%d] %s  (%s)\n" "$((i+1))" "$(basename "${pcds[i]}")" "${size:-?}"
    done

    local pick pcd_in
    read -r -p "Select PCD number to clean [default: 1 = newest]: " pick
    pick="${pick:-1}"
    if ! [[ "${pick}" =~ ^[0-9]+$ ]] || [ "${pick}" -lt 1 ] || [ "${pick}" -gt "${#pcds[@]}" ]; then
        echo "[traymover] Invalid selection: ${pick}"
        return 1
    fi
    pcd_in="${pcds[$((pick-1))]}"

    local base_name="$(basename "${pcd_in}" .pcd)_clean"
    local default_out="${FASTLIO_PCD_DIR}/${base_name}.pcd"
    local pcd_out
    read -r -p "Output path [default: ${default_out}]: " pcd_out
    pcd_out="${pcd_out:-${default_out}}"

    local mode
    read -r -p "Cleaning mode: [l]ight-preset / [s]OR-only / [f]loating-columns / [d]bscan / [a]ggressive-preset [default: l]: " mode
    mode="${mode:-l}"
    local extra_args=""
    case "${mode,,}" in
        l|light) extra_args="--light" ;;
        s|sor) extra_args="" ;;
        f|floating) extra_args="--floating" ;;
        d|dbscan) extra_args="--dbscan" ;;
        a|aggressive) extra_args="--aggressive" ;;
        *) echo "[traymover] Unknown mode '${mode}', defaulting to --light."
           extra_args="--light" ;;
    esac

    local corridor_opt
    read -r -p "Enable trajectory-corridor sparse cleanup near the driven path? [y/N]: " corridor_opt
    corridor_opt="${corridor_opt:-N}"
    if [[ "${corridor_opt}" =~ ^[Yy] ]]; then
        local traj_log
        read -r -p "Trajectory log [default: ${FASTLIO_POS_LOG}]: " traj_log
        traj_log="${traj_log:-${FASTLIO_POS_LOG}}"
        if [ ! -s "${traj_log}" ]; then
            echo "[traymover] Trajectory log missing or empty: ${traj_log}"
            echo "[traymover] FAST-LIO path logging is now enabled for future mapping runs;"
            echo "[traymover] re-map once, then retry corridor cleanup."
            return 1
        fi

        local corridor_width corridor_min_pts
        read -r -p "Corridor half-width [default: 0.80 m]: " corridor_width
        corridor_width="${corridor_width:-0.80}"
        read -r -p "Drop sparse corridor cells below point-count [default: 120]: " corridor_min_pts
        corridor_min_pts="${corridor_min_pts:-120}"

        extra_args="${extra_args} --trajectory-corridor --trajectory-log ${traj_log} --corridor-width ${corridor_width} --corridor-min-pts ${corridor_min_pts}"
    fi

    set +u
    # shellcheck disable=SC1090
    source "${ROS_DISTRO_SETUP}"
    if [ -f "${WS_SETUP}" ]; then
        # shellcheck disable=SC1090
        source "${WS_SETUP}"
    fi
    set -u

    echo "[traymover] Running pcd_clean.py ${extra_args} ..."
    if ! python3 "${NAV_SCRIPTS_DIR}/pcd_clean.py" \
            --pcd "${pcd_in}" --out "${pcd_out}" ${extra_args}; then
        echo "[traymover] pcd_clean.py failed."
        return 1
    fi
    echo "[traymover] Cleaned PCD written to ${pcd_out}"
    echo "[traymover] Option 10 will now list this as the newest PCD."
}

action_intersect_pcds() {
    # Intersect multiple FAST-LIO PCDs: keep only voxels that appear in a
    # majority of inputs. Effective at removing dynamic objects whose
    # positions differ between mapping sessions. Requires inputs to share
    # a coordinate frame (start each FAST-LIO run from the same physical
    # pose, or pre-align with ICP).
    if [ ! -d "${FASTLIO_PCD_DIR}" ]; then
        echo "[traymover] FAST-LIO PCD directory missing: ${FASTLIO_PCD_DIR}"
        return 1
    fi

    local -a pcds=()
    while IFS= read -r -d '' f; do
        pcds+=("$f")
    done < <(find "${FASTLIO_PCD_DIR}" -maxdepth 1 -name '*.pcd' -type f -print0 2>/dev/null \
             | xargs -0 -I{} stat --format='%Y %n' {} 2>/dev/null \
             | sort -rn | cut -d' ' -f2- | tr '\n' '\0')

    if [ ${#pcds[@]} -lt 2 ]; then
        echo "[traymover] Need at least 2 PCDs in ${FASTLIO_PCD_DIR}; found ${#pcds[@]}."
        return 1
    fi

    echo "Available PCD maps (newest first):"
    local i size
    for i in "${!pcds[@]}"; do
        size="$(du -h "${pcds[i]}" 2>/dev/null | awk '{print $1}')"
        printf "  [%d] %s  (%s)\n" "$((i+1))" "$(basename "${pcds[i]}")" "${size:-?}"
    done

    local picks
    read -r -p "Select 2+ PCDs to intersect (space-separated numbers, e.g. '1 2 3'): " picks
    local -a selected=()
    local tok
    for tok in ${picks}; do
        if ! [[ "${tok}" =~ ^[0-9]+$ ]] || [ "${tok}" -lt 1 ] || [ "${tok}" -gt "${#pcds[@]}" ]; then
            echo "[traymover] Invalid selection: ${tok}"
            return 1
        fi
        selected+=("${pcds[$((tok-1))]}")
    done
    if [ ${#selected[@]} -lt 2 ]; then
        echo "[traymover] Need at least 2 selections; got ${#selected[@]}."
        return 1
    fi

    local ts default_out pcd_out
    ts="$(date +%Y%m%d_%H%M%S)"
    default_out="${FASTLIO_PCD_DIR}/traymover_intersected_${ts}.pcd"
    read -r -p "Output path [default: ${default_out}]: " pcd_out
    pcd_out="${pcd_out:-${default_out}}"

    local voxel
    read -r -p "Voxel size in meters [default: 0.1]: " voxel
    voxel="${voxel:-0.1}"

    set +u
    # shellcheck disable=SC1090
    source "${ROS_DISTRO_SETUP}"
    if [ -f "${WS_SETUP}" ]; then
        # shellcheck disable=SC1090
        source "${WS_SETUP}"
    fi
    set -u

    echo "[traymover] Intersecting ${#selected[@]} PCDs (voxel=${voxel} m) ..."
    if ! python3 "${NAV_SCRIPTS_DIR}/pcd_intersect.py" \
            --pcds "${selected[@]}" --out "${pcd_out}" --voxel "${voxel}"; then
        echo "[traymover] pcd_intersect.py failed."
        return 1
    fi
    echo "[traymover] Intersected PCD written to ${pcd_out}"
    echo "[traymover] Option 10 will now list this as a selectable map."
}

action_save_map() {
    mkdir -p "${DEFAULT_MAP_DIR}"

    local default_name="traymover_$(date +%Y%m%d_%H%M%S)"
    read -r -p "Map name [default: ${default_name}]: " map_name
    map_name="${map_name:-${default_name}}"

    read -r -p "Save directory [default: ${DEFAULT_MAP_DIR}]: " map_dir
    map_dir="${map_dir:-${DEFAULT_MAP_DIR}}"
    mkdir -p "${map_dir}"

    local map_path="${map_dir%/}/${map_name}"
    echo "[traymover] Saving map to ${map_path}.{pgm,yaml} ..."

    # Run in this terminal so the user sees success/failure directly.
    # shellcheck disable=SC1090
    source "${ROS_DISTRO_SETUP}"
    if [ -f "${WS_SETUP}" ]; then
        # shellcheck disable=SC1090
        source "${WS_SETUP}"
    fi

    if ! ros2 run nav2_map_server map_saver_cli -f "${map_path}"; then
        echo "[traymover] map_saver_cli failed. Is slam_toolbox publishing /map?"
        return 1
    fi
    echo "[traymover] Saved ${map_path}.pgm and ${map_path}.yaml"
}

action_start_guided_detour_test() {
    # Option 19 intentionally has one user action: press Enter in the runner.
    # Safety nodes start in this owned process group and are cleaned on exit.
    (
        local sensor_pid='' runner_status=0 session_stamp sensor_log
        cat <<'EOF'

=============================================
Option 19: Single-button straight-line detour
=============================================
No map and no Nav2. Press Enter once in the next prompt.
The robot drives forward, bypasses one front obstacle, returns to the
recorded straight line, verifies lateral/yaw error with wheel odometry,
and stops. The chassis manual EStop and command watchdog remain available.
EOF
        if [[ ! -f "${WS_SETUP}" ]]; then
            echo "[traymover] Option 19 unavailable: build the workspace first."
            exit 1
        fi
        set +u
        # shellcheck disable=SC1090
        source "${ROS_DISTRO_SETUP}" || exit 1
        # shellcheck disable=SC1090
        source "${WS_SETUP}" || exit 1
        set -u
        if ! command -v setsid >/dev/null 2>&1 || ! command -v ros2 >/dev/null 2>&1; then
            echo "[traymover] Option 19 requires ros2 and setsid."
            exit 1
        fi
        session_stamp="$(date +%Y%m%d_%H%M%S)_${BASHPID}"
        mkdir -p "${WORKSPACE_DIR}/logs" "${ROS_LOG_DIR_DEFAULT}" || exit 1
        export ROS_LOG_DIR="${ROS_LOG_DIR_DEFAULT}"
        sensor_log="${WORKSPACE_DIR}/logs/option19_${session_stamp}.log"

        cleanup_guided_session() {
            local attempt
            trap '' INT TERM
            if [[ -n "${sensor_pid}" ]]; then
                kill -INT -- "-${sensor_pid}" 2>/dev/null || true
                for attempt in {1..30}; do
                    kill -0 -- "-${sensor_pid}" 2>/dev/null || break
                    sleep 0.1
                done
                if kill -0 -- "-${sensor_pid}" 2>/dev/null; then
                    kill -TERM -- "-${sensor_pid}" 2>/dev/null || true
                    for attempt in {1..20}; do
                        kill -0 -- "-${sensor_pid}" 2>/dev/null || break
                        sleep 0.1
                    done
                fi
                if kill -0 -- "-${sensor_pid}" 2>/dev/null; then
                    kill -KILL -- "-${sensor_pid}" 2>/dev/null || true
                fi
                wait "${sensor_pid}" 2>/dev/null || true
            fi
        }
        trap cleanup_guided_session EXIT
        trap 'exit 130' INT
        trap 'exit 143' TERM
        echo "[traymover] Option 19 hardware log: ${sensor_log}"
        setsid ros2 launch traymover_robot_nav guided_detour_test.launch.py \
            >"${sensor_log}" 2>&1 &
        sensor_pid=$!
        ros2 run traymover_robot_nav guided_detour_test.py --ros-args \
            --params-file "${NAV_CONFIG_DIR}/guided_detour_test.yaml" || runner_status=$?
        echo "[traymover] Option 19 ended."
        exit "${runner_status}"
    )
}

action_start_option20() {
    local -a pcds=()
    while IFS= read -r -d '' file; do pcds+=("${file}"); done < <(
        python3 - "${FASTLIO_PCD_DIR}" <<'PY'
from pathlib import Path
import sys
for path in sorted(Path(sys.argv[1]).glob('*.pcd'),
                   key=lambda p: (p.stat().st_mtime_ns, p.name), reverse=True):
    if path.is_file():
        sys.stdout.buffer.write(str(path).encode() + b'\0')
PY
    )
    if [[ ${#pcds[@]} -eq 0 ]]; then
        echo '[traymover] No PCD maps available.'
        return 1
    fi
    local i pick pcd_path run_dir command
    for i in "${!pcds[@]}"; do
        printf '  [%d] %s\n' "$((i + 1))" "$(basename "${pcds[i]}")"
    done
    read -r -p 'Option 20 PCD [1 = newest]: ' pick || return 1
    pick="${pick:-1}"
    if ! [[ "${pick}" =~ ^[0-9]+$ ]] || [[ ${#pick} -gt 5 ]]; then
        echo '[traymover] Invalid PCD selection.'; return 1
    fi
    pick=$((10#${pick}))
    if (( pick < 1 || pick > ${#pcds[@]} )); then
        echo '[traymover] Invalid PCD selection.'; return 1
    fi
    pcd_path="${pcds[$((pick - 1))]}"
    mkdir -p "${WORKSPACE_DIR}/logs/nav" || return 1
    run_dir="$(mktemp -d "${WORKSPACE_DIR}/logs/nav/$(date -u +%Y%m%dT%H%M%SZ)_option20.XXXXXX")" || return 1
    echo "[traymover] Preparing levelled AMCL/navigation maps from ${pcd_path}"
    echo '[traymover] Three height bands feed one AMCL. Unknown navigation cells remain blocked.'
    if ! python3 "${SCRIPT_DIR}/option20_prepare_map.py" \
            --pcd "${pcd_path}" --output-dir "${run_dir}/maps" \
            > "${run_dir}/map_preparation.log" 2>&1; then
        cat "${run_dir}/map_preparation.log"
        echo '[traymover] Map preparation failed; hardware was not started.'
        return 1
    fi
    cat "${run_dir}/map_preparation.log"
    cp "${NAV_CONFIG_DIR}/nav2_option20.yaml" "${run_dir}/nav2_params.yaml"
    git -C "${WORKSPACE_DIR}" rev-parse HEAD > "${run_dir}/software_commit.txt" 2>/dev/null || true
    printf -v command '%q ' bash "${SCRIPT_DIR}/run_option20.sh" "${run_dir}/maps" "${run_dir}"
    spawn_in_terminal 'traymover: option20 AMCL' "${command}"
    echo "[traymover] Option 20 logs: ${run_dir}"
}

action_edit_2d_map() {
    local map_cache_dir="${TRAYMOVER_2D_MAP_CACHE_DIR:-${FASTLIO_PCD_DIR}/2d_cache}"
    local -a yamls=()
    local -a labels=()
    local -a pcd_paths=()

    while IFS=$'\t' read -r yaml_path pcd_path label; do
        [ -n "${yaml_path}" ] || continue
        yamls+=("${yaml_path}")
        pcd_paths+=("${pcd_path}")
        labels+=("${label}")
    done < <(
        python3 - "${map_cache_dir}" "${FASTLIO_PCD_DIR}" <<'PY'
import json
from pathlib import Path
import sys
import yaml

cache_dir = Path(sys.argv[1])
pcd_dir = Path(sys.argv[2])
if not cache_dir.is_dir():
    raise SystemExit(0)

entries = []
for yml in cache_dir.glob('*.yaml'):
    if not yml.is_file():
        continue
    try:
        map_meta = yaml.safe_load(yml.read_text(encoding='utf-8'))
    except Exception:
        continue
    if not isinstance(map_meta, dict) or 'image' not in map_meta:
        continue
    img_ref = Path(str(map_meta['image']))
    pgm = img_ref if img_ref.is_absolute() else (yml.parent / img_ref)
    if not pgm.is_file():
        continue

    meta_path = yml.with_name(f'{yml.stem}.meta.json')
    meta = {}
    if meta_path.is_file():
        try:
            loaded = json.loads(meta_path.read_text(encoding='utf-8'))
            if isinstance(loaded, dict):
                meta = loaded
        except Exception:
            meta = {}

    pcd_name = ''
    if isinstance(meta.get('pcd'), dict):
        pcd_name = str(meta['pcd'].get('name', ''))
    pcd_file = pcd_dir / pcd_name if pcd_name else None
    pcd_str = str(pcd_file) if (pcd_file is not None and pcd_file.is_file()) else ''

    details = []
    if pcd_name:
        details.append(f'pcd={pcd_name}')
    if meta.get('profile'):
        details.append(f"profile={meta['profile']}")
    if meta.get('z_reference'):
        details.append(f"z_ref={meta['z_reference']}")
    grid = meta.get('grid')
    if isinstance(grid, dict) and grid.get('width') and grid.get('height'):
        details.append(f"{grid['width']}x{grid['height']}")
    manual_edit = meta.get('manual_edit')
    edited = isinstance(manual_edit, dict) and bool(manual_edit.get('edited'))
    details.append(f"edited={'yes' if edited else 'no'}")

    label = f"{yml.name}  ({', '.join(details)})" if details else yml.name
    mtime_ns = max(pgm.stat().st_mtime_ns, yml.stat().st_mtime_ns)
    entries.append((mtime_ns, yml.name, str(yml), pcd_str, label))

entries.sort(key=lambda item: (item[0], item[1]), reverse=True)
for _, _, yml_str, pcd_str, label in entries:
    print(f'{yml_str}\t{pcd_str}\t{label}')
PY
    )

    if [ ${#yamls[@]} -eq 0 ]; then
        echo "[traymover] No cached 2D maps found in ${map_cache_dir}."
        echo "[traymover] Run option 10, 21, or 22 first to generate a cached 2D map from a 3D PCD."
        return 1
    fi

    echo "Cached 2D maps in ${map_cache_dir} (newest first):"
    local i pick
    for i in "${!yamls[@]}"; do
        printf '  [%d] %s\n' "$((i + 1))" "${labels[i]}"
    done

    if ! read -r -p "Pick cached 2D map to edit [1 = newest]: " pick; then
        echo "[traymover] Input ended. Aborting 2D map editor."
        return 1
    fi
    pick="${pick:-1}"
    if ! [[ "${pick}" =~ ^[0-9]+$ ]] || [ ${#pick} -gt 5 ]; then
        echo "[traymover] Invalid map selection."
        return 1
    fi
    pick=$((10#${pick}))
    if [ "${pick}" -lt 1 ] || [ "${pick}" -gt "${#yamls[@]}" ]; then
        echo "[traymover] Invalid map selection."
        return 1
    fi

    local selected_yaml="${yamls[$((pick - 1))]}"
    local selected_pcd="${pcd_paths[$((pick - 1))]}"
    local command
    printf -v command 'ros2 launch traymover_robot_nav map_editor.launch.py map_yaml:=%q pcd_path:=%q' \
        "${selected_yaml}" "${selected_pcd}"

    echo "[traymover] Launching RViz2 2D Map Editor for: ${selected_yaml}"
    if [ -n "${selected_pcd}" ]; then
        echo "[traymover] Reference 3D PCD available (toggle 'MapPCD' in RViz Displays): ${selected_pcd}"
    fi
    echo "[traymover] Controls: Left-drag paint/erase | Middle or Shift+Left drag pan | Wheel zoom | Ctrl+Z undo | Ctrl+S save"
    echo "[traymover] Saving overwrites this cached 2D map (with automatic .orig.pgm backup) and takes effect on the next navigation launch."
    spawn_in_terminal "traymover: edit 2D map" "${command}"
}

# ---- menu -------------------------------------------------------------------

print_menu() {
    cat <<EOF

===== Traymover Launcher =====
  Workspace: ${WORKSPACE_DIR}
  0) Kill all traymover processes (clean up before starting)
  1) Start chassis           (bringup: description + RViz + IMU + base serial)
  2) Start keyboard teleop
  3) Start SLAM (slam_toolbox async; includes chassis + lidar + EKF)
  4) Save SLAM map
  5) Show battery (requires chassis running)
  6) Start FAST-LIO (LiDAR-IMU odometry + RViz; no STM32 wheel odom)
  7) Save filtered FAST-LIO PCD map (requires option 6 or 9 running)
  8) Record FAST-LIO + RealSense rosbag to Elements SE (0 stops and saves)
  9) Replay FAST-LIO rosbag offline (bag + fast_lio with sim_time)
 10) Start navigation (pick PCD -> regen 2D map -> chassis + lidar + Nav2 + RViz)
 11) Start teleop-only  (chassis serial + keyboard; no lidar / IMU / EKF)
 12) Clean FAST-LIO PCD  (SOR + optional DBSCAN; removes dynamic-object ghosts)
 13) Intersect multiple FAST-LIO PCDs  (majority vote across sessions)
 14) Start 3D point-cloud navigation  (FAST_LIO + NDT + CMU local_planner + RViz; no 2D PGM)
 15) Start navigation with speed mode  (option 10 flow + selectable Nav2 speed)
 16) Navigation with LiDAR + RealSense Dynamic Obstacle Avoidance
 17) Test automatic EStop while stationary  (RealSense + ESTOP/FREE status only)
 18) Navigation with LiDAR + RealSense + EStop-safe Wait Detour
 19) Single-button Straight-line Detour Test (No Map / No Nav2)
 20) Conservative 2D AMCL navigation (3 height bands + LiDAR/IMU odom + depth safety + 3D RViz)
 21) Navigation with STM32 wheel feedback odometry (option 10 + NDT; no FAST-LIO)
 22) STM32 navigation + fixed global route and local obstacle detours
 23) Edit cached 2D map in RViz (add/erase black obstacles for path planning)
  q) Quit
==============================
EOF
}

main() {
    if [ ! -f "${ROS_DISTRO_SETUP}" ]; then
        echo "ERROR: ROS 2 Humble not found at ${ROS_DISTRO_SETUP}" >&2
        exit 1
    fi

    while true; do
        print_menu
        if ! read -r -p "Select an option: " choice; then
            echo "Input closed. Bye."
            return 0
        fi
        case "${choice}" in
            0) action_kill_all ;;
            1) action_start_chassis ;;
            2) action_start_keyboard ;;
            3) action_start_slam ;;
            4) action_save_map ;;
            5) action_show_battery ;;
            6) action_start_fastlio ;;
            7) action_save_fastlio_map ;;
            8) action_record_fastlio_bag ;;
            9) action_replay_fastlio_bag ;;
            10) action_start_nav ;;
            11) action_start_teleop ;;
            12) action_clean_pcd ;;
            13) action_intersect_pcds ;;
            14) action_start_3d_nav ;;
            15) action_start_nav_speed_modes ;;
            16) action_start_nav_lidar_realsense_obstacle ;;
            17) action_test_auto_estop ;;
            18) action_start_nav_wait_detour ;;
            19) action_start_guided_detour_test ;;
            20) action_start_option20 ;;
            21) action_start_nav 21 ;;
            22) action_start_nav 22 ;;
            23) action_edit_2d_map ;;
            q|Q|quit|exit) echo "Bye."; exit 0 ;;
            "") ;;
            *) echo "Unknown option: ${choice}" ;;
        esac
    done
}

main "$@"
