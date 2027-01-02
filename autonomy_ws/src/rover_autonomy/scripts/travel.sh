#!/usr/bin/env bash
# Travel autonomy on the brain Pi, safe from Wi-Fi drops.
#
#   ~/brain_ws/src/rover_autonomy/scripts/travel.sh start [launch args...]
#       e.g.  start start_pose:=1.0,4.0,0.0           (x m, y m, heading rad; arena frame)
#             start start_pose:=1.0,4.0,0.0 autostart:=false   (then: travel.sh go)
#   travel.sh go        start the mission (when started with autostart:=false)
#   travel.sh stop      stop everything (the wheels stop within 0.5 s)
#   travel.sh status    running or not, and the mission's last words
#   travel.sh log       follow the launch output (Ctrl-C only stops watching)
#
# The launch runs detached from SSH (setsid + nohup): if the laptop's Wi-Fi drops
# mid-run, the autonomy keeps going (the rules: hands off once it has started).
# Every run records a rosbag next to its log in ~/travel_runs/<date_time>/, so a bad
# run can be looked at afterwards instead of re-run. ~40 MB a minute.
RUNS=~/travel_runs
PIDS=$RUNS/.pids
source /opt/ros/jazzy/setup.bash          # (not under set -u: ROS's setup breaks)
source ~/brain_ws/install/setup.bash
export ROS_DOMAIN_ID=7
set -u

TOPICS=(/odom /odom/checked /odometry/filtered /imu/gyro /camera/ground_flow
        /tip_guard/tilt /tip_guard/event /tip_guard/hazards /travel_mission/status
        /cmd_vel /cmd_vel_nav /scan /scan_arena /camera/obstacles_arena
        /camera/drops_arena /plan /tf /tf_static /rosout /initialpose /arena/locked
        /esp32/tx /esp32/paused)

running() { [ -f $PIDS ] && kill -0 "$(head -1 $PIDS)" 2>/dev/null; }

case "${1:-}" in
start)
    shift
    if running; then echo "already running: travel.sh stop first"; exit 1; fi
    for d in /dev/esp32 /dev/lidar; do
        [ -e $d ] || { echo "ERROR: $d missing (USB plugged in?)"; exit 1; }
    done
    if fuser /dev/esp32 >/dev/null 2>&1; then
        echo "ERROR: /dev/esp32 is in use (close Rover Control / a bringup first):"
        fuser -v /dev/esp32 2>&1 | tail -n +2; exit 1
    fi
    DIR=$RUNS/$(date +%F_%H%M%S); mkdir -p $DIR
    # real rover: dig by hand at the excavation zone, then CONTINUE in Rover Control
    # (give operator_dig:=false to use the 5 s stand-in instead)
    case " $* " in *" operator_dig:="*) ;; *) set -- "$@" operator_dig:=true ;; esac
    setsid nohup ros2 launch rover_autonomy travel.launch.py "$@" > $DIR/launch.log 2>&1 < /dev/null &
    L=$!
    sleep 3
    setsid nohup ros2 bag record -s mcap -o $DIR/bag "${TOPICS[@]}" > $DIR/bag.log 2>&1 < /dev/null &
    B=$!
    printf '%s\n%s\n%s\n' $L $B $DIR > $PIDS
    echo "started: $DIR  (args: $*)"
    echo "watch:   travel.sh log      stop: travel.sh stop"
    seen() { timeout -s KILL 20 ros2 topic echo --once $1 --field header.stamp.sec >/dev/null 2>&1; }
    seen /imu/gyro || echo "!!! WARNING: no /imu/gyro after 20 s: is rover-camera running on the" \
                           "camera Pi and the D435i on USB? (the mission waits for it)"
    if ! seen /scan; then                    # the lidar hangs now and then at start
        echo "lidar not scanning: restarting it"
        pkill -KILL -f rplidar_composition    # the launch respawns it
        sleep 8
        seen /scan && echo "lidar ok now" || echo "!!! WARNING: still no /scan. Travel works without" \
            "it (rocks and craters are the camera's); or travel.sh stop + start"
    fi
    ;;
go)
    ros2 service call /travel_mission/start std_srvs/srv/Trigger
    ;;
stop)
    running || { echo "not running"; rm -f $PIDS; exit 0; }
    L=$(sed -n 1p $PIDS); B=$(sed -n 2p $PIDS); DIR=$(sed -n 3p $PIDS)
    # TERM, not INT: bash starts a script's background jobs with SIGINT ignored
    kill -TERM -- -$L 2>/dev/null                    # whole launch: ros2 launch + its nodes
    kill -TERM -- -$B 2>/dev/null
    for i in $(seq 1 30); do kill -0 $L 2>/dev/null || kill -0 $B 2>/dev/null || break; sleep 0.5; done
    kill -0 $L 2>/dev/null && { echo "launch slow to stop: killing"; kill -KILL -- -$L 2>/dev/null; }
    sleep 1; rm -f $PIDS
    echo "stopped. log and bag: $DIR"
    ;;
status)
    if running; then DIR=$(sed -n 3p $PIDS); echo "RUNNING: $DIR"
    else echo "not running"; DIR=$(ls -d $RUNS/2* 2>/dev/null | tail -1); fi
    [ -n "${DIR:-}" ] && grep '\[mission\]' $DIR/launch.log 2>/dev/null | tail -5 | sed 's/.*\[mission\]/  /'
    ;;
log)
    DIR=$( (running && sed -n 3p $PIDS) || ls -d $RUNS/2* 2>/dev/null | tail -1)
    [ -n "$DIR" ] && tail -n 40 -f $DIR/launch.log
    ;;
*)
    sed -n 2,14p "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
