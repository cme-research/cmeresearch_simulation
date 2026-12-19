#!/bin/bash
# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
#
# Mapping -> save -> localization -> navigation, in Webots, on the bringup stack.
#
#   test/full_mapping_navigation.sh [robot]          (default cmexamini)
#
# Needs a sourced workspace with cmeresearch_simulation, _bringup,
# _description, _msgs, _robot_state, mqtt_bridge (and Webots R2025a). Steps:
#   1. webots.launch.py (headless, nav:=none), then nav.launch.py mode:=mapping
#   2. drive a loop through the room (test/sim/drive.py, via twist_mux)
#   3. pose error map -> base_link vs ground truth (/truth)
#   4. save the map via map_manager with "navigate": true (save & navigate)
#   5. stop the nav stack completely, Webots keeps running, robot stays put
#   6. nav.launch.py mode:=localization map_name:=<map>; map_manager hands the
#      kept position to slam_toolbox (/initialpose); pose error again
#   7. Nav2 goals across the room: status and pose error after each
#   8. software e-stop (sm_robot, twist_mux lock, Nav2 cancel; test/sim/estop.py):
#      a goal across the room, e-stop via /hardware/e_stop_trigger after ~3 s of
#      driving: stopped (/truth speed < 0.02 m/s) within 1 s and for 10 s, goal
#      canceled/aborted, /robot_state emergency_stop, /hardware/e_stop true;
#      0.2 m/s on /teleop/cmd_vel for 2 s must not move it; reset via
#      `ros2 service call /hardware/e_stop_reset` succeeds (a second one is
#      refused); no motion for 5 s after the reset; a new goal succeeds
#   9. the same with /robot_cmd "emergency_stop" and "reset" (what the webapp
#      sends through MQTT)
# Also reports the wheel odometry vs /truth after mapping and at the end
# (information only). The e-stop is a software stop, a supplement to the
# hardware e-stop and not a safety function; in Webots there is no stepper
# driver, so only the twist_mux lock and the controller stop the robot.
# Exits 1 if a step fails, a pose error is >= MAX_ERROR or a goal does not
# succeed. Output and logs: $OUT (default: new folder under ${TMPDIR:-/tmp}).
#
# Environment: ROS_DOMAIN_ID (default 77), WEBOTS_PORT (1234), MAX_ERROR (0.10),
# GUI=1 to watch, MQTT=1 to start mqtt_bridge (needs a broker on localhost:1883),
# WHEEL_SEPARATION=<m> to override the bringup controller's wheel_separation
# (test only, see README).
set -u
ROBOT=${1:-cmexamini}
HERE=$(cd "$(dirname "$0")" && pwd)
SIM=$HERE/sim
OUT=${OUT:-$(mktemp -d "${TMPDIR:-/tmp}/sim_test.XXXX")}
MAPS=$OUT/maps
MAP=sim_test_map
MAX_ERROR=${MAX_ERROR:-0.10}
GUI=${GUI:-0}
MQTT=${MQTT:-0}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
[ "$GUI" = 1 ] || export WEBOTS_OFFSCREEN=1
mkdir -p "$MAPS"
case $ROBOT in
  # ESTOP_GOALS: goal for the e-stop via service, goal after its reset, goal
  # for the e-stop via /robot_cmd, goal after that reset
  cmexamini) GOALS=("3.3 0.9" "5.0 -0.8" "-1.0 1.0")
             ESTOP_GOALS=("5.0 -0.8" "3.3 0.9" "-1.0 1.0" "-1.0 1.0") ;;
  *) echo "no route and goals for $ROBOT"; exit 2 ;;
esac

SIM_PID= NAV_PID= FAILED=0 START=$SECONDS
log() { echo "[$(printf '%4d' $((SECONDS - START)))s] $*" | tee -a "$OUT/summary.txt"; }
check() {  # check <label> <command...>: run, log its output, count failures
  local label=$1 out rc; shift
  out=$("$@" 2>>"$OUT/helpers.log"); rc=$?
  log "$out"
  [ $rc -eq 0 ] || { log "FAIL: $label"; FAILED=$((FAILED + 1)); }
  return $rc
}

# Launches run in their own process group, so that stopping one ends all its
# nodes. env --default-signal: a background job of a script starts with SIGINT
# ignored, and ros2 launch would then not react to it.
start_group() {  # start_group <logfile> <cmd...>; prints the pid (= pgid)
  local logfile=$1; shift
  setsid env --default-signal=INT "$@" > "$logfile" 2>&1 < /dev/null &
  echo $!
}
stop_group() {  # stop_group <pgid>
  local pg=$1 i
  [ -n "$pg" ] || return 0
  # Like Ctrl-C (or `docker stop`): only ros2 launch gets the signal and shuts
  # its nodes down. Signalling the nodes directly races with launch, which
  # then respawns map_manager (respawn=True).
  kill -INT "$pg" 2>/dev/null
  for i in $(seq 30); do kill -0 "$pg" 2>/dev/null || break; sleep 1; done
  # What launch leaves behind (Webots under xvfb-run, the driver binary)
  for sig in TERM KILL; do
    kill -"$sig" -- -"$pg" 2>/dev/null || return 0
    for i in $(seq 10); do pgrep -g "$pg" > /dev/null || return 0; sleep 1; done
  done
}
cleanup() {
  stop_group "$NAV_PID"
  stop_group "$SIM_PID"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

wait_topic() {  # wait_topic <topic> <seconds>: until a message arrives
  local end=$((SECONDS + $2))
  # `ros2 topic echo` fails at once while nobody publishes the topic yet.
  until timeout 10 ros2 topic echo --once "$1" > /dev/null 2>&1; do
    [ $SECONDS -lt $end ] || return 1
    sleep 2
  done
}
start_nav() {  # start_nav mapping|localization [map]
  local args=(robot:="$ROBOT" mode:="$1" maps_dir:="$MAPS")
  [ -n "${2:-}" ] && args+=(map_name:="$2")
  NAV_PID=$(start_group "$OUT/nav-$1.log" ros2 launch cmeresearch_simulation nav.launch.py "${args[@]}")
  log "nav $1 started (pgid $NAV_PID)"
}
stop_nav() {
  stop_group "$NAV_PID"
  NAV_PID=
  # Nothing of the old stack may be left: two slam_toolbox give wrong results.
  local left
  left=$(ros2 node list --no-daemon 2>/dev/null | grep -E 'slam_toolbox|map_manager|bt_navigator|controller_server' || true)
  [ -z "$left" ] || { log "FAIL: nodes left after stop: $left"; FAILED=$((FAILED + 1)); }
  log "nav stopped"
}

log "robot $ROBOT, output $OUT, ROS_DOMAIN_ID $ROS_DOMAIN_ID"
gui=false; [ "$GUI" = 1 ] && gui=true
mqtt=false; [ "$MQTT" = 1 ] && mqtt=true
sim_args=(robot:="$ROBOT" nav:=none gui:=$gui mqtt:=$mqtt port:="${WEBOTS_PORT:-1234}")
if [ -n "${WHEEL_SEPARATION:-}" ]; then
  sim_args+=(wheel_separation:="$WHEEL_SEPARATION")
  log "wheel_separation overridden: $WHEEL_SEPARATION m (bringup config not used as it is)"
fi
SIM_PID=$(start_group "$OUT/webots.log" ros2 launch cmeresearch_simulation webots.launch.py \
  "${sim_args[@]}")
log "webots started (pgid $SIM_PID)"
if ! wait_topic /truth 90 || ! wait_topic /joint_states 60; then
  log "FAIL: simulation did not come up, see $OUT/webots.log"; exit 1
fi
sleep 3

# 1-3: mapping
start_nav mapping
check 'map -> base_link while mapping' python3 "$SIM/pose_error.py" mapping_start \
  --seconds 2 --wait 60 --max-error "$MAX_ERROR"
check 'drive' python3 "$SIM/drive.py"
sleep 3
check 'pose error after mapping' python3 "$SIM/pose_error.py" after_mapping --max-error "$MAX_ERROR"
check 'odometry after mapping' python3 "$SIM/odom_error.py" after_mapping

# 4: save & navigate
check 'map save' python3 "$SIM/map_manager_cmd.py" save "$MAP" --navigate
sleep 3   # map_manager keeps writing the position until it is stopped
ls "$MAPS" >> "$OUT/summary.txt"

# 5-6: localization on the saved map, robot where it is
stop_nav
start_nav localization "$MAP"
check 'map_manager localization' python3 "$SIM/map_manager_cmd.py" wait-map "$MAP" --timeout 90
check 'pose error after loading' python3 "$SIM/pose_error.py" after_load --max-error "$MAX_ERROR"

# 7: Nav2 goals
for goal in "${GOALS[@]}"; do
  read -r gx gy <<< "$goal"
  check "goal $gx $gy" python3 "$SIM/nav_goal.py" "$gx" "$gy" --timeout 150
  sleep 2
  check "pose error at goal $gx $gy" python3 "$SIM/pose_error.py" "goal_${gx}_${gy}" \
    --max-error "$MAX_ERROR"
done

goal_and_pose() {  # goal_and_pose <x> <y> <label>
  check "goal $1 $2 ($3)" python3 "$SIM/nav_goal.py" "$1" "$2" --timeout 150
  sleep 2
  check "pose error at goal $1 $2 ($3)" python3 "$SIM/pose_error.py" "${3}_goal_${1}_${2}" \
    --max-error "$MAX_ERROR"
}
reset_service() {  # reset_service ok|refused: ros2 service call /hardware/e_stop_reset
  local out
  out=$(timeout 20 ros2 service call /hardware/e_stop_reset std_srvs/srv/Trigger 2>&1 |
    grep -m1 'success=')
  log "reset via /hardware/e_stop_reset (expect $1): $out"
  case $1:$out in
    ok:*success=True*|refused:*success=False*) ;;
    *) log "FAIL: reset via /hardware/e_stop_reset, expected $1"; FAILED=$((FAILED + 1)) ;;
  esac
}

# 8: e-stop via the service, while driving
read -r gx gy <<< "${ESTOP_GOALS[0]}"
check 'state before the e-stop' python3 "$SIM/estop.py" state idle --e-stop false --timeout 10
check 'e-stop via /hardware/e_stop_trigger' python3 "$SIM/estop.py" stop "$gx" "$gy" --via service
check 'e-stop lock against teleop' python3 "$SIM/estop.py" lock --topic /teleop/cmd_vel \
  --speed 0.2 --seconds 2
reset_service ok
check 'state after reset' python3 "$SIM/estop.py" state idle --e-stop false --timeout 10
reset_service refused
check 'no motion after reset (old goal gone)' python3 "$SIM/estop.py" still --seconds 5
read -r gx gy <<< "${ESTOP_GOALS[1]}"
goal_and_pose "$gx" "$gy" after_estop_reset

# 9: e-stop and reset via /robot_cmd, as the webapp sends them through MQTT
read -r gx gy <<< "${ESTOP_GOALS[2]}"
check 'e-stop via /robot_cmd' python3 "$SIM/estop.py" stop "$gx" "$gy" --via robot_cmd
check 'reset via /robot_cmd' python3 "$SIM/estop.py" reset-cmd
check 'state after /robot_cmd reset' python3 "$SIM/estop.py" state idle --e-stop false \
  --timeout 10
check 'no motion after /robot_cmd reset' python3 "$SIM/estop.py" still --seconds 5
read -r gx gy <<< "${ESTOP_GOALS[3]}"
goal_and_pose "$gx" "$gy" after_robot_cmd_reset
check 'odometry at the end' python3 "$SIM/odom_error.py" end

log "run took $((SECONDS - START)) s, $FAILED failed check(s); logs in $OUT"
[ "$FAILED" -eq 0 ] && log PASSED || log FAILED
exit $((FAILED > 0))
