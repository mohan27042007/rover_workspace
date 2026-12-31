#!/usr/bin/env bash
# Start / stop / check the camera stack on the camera Pi, in the background.
#   camera_ctl.sh start [launch args...]   e.g. camera_ctl.sh start enable_color:=true
#   camera_ctl.sh stop
#   camera_ctl.sh status
#   camera_ctl.sh log
# Output goes to ~/camera_ws/camera_run.log. Uses its own process group, so
# stop reaches the launch and every node it started.
set -u
WS="${CAMERA_WS:-$HOME/camera_ws}"
PIDF="$WS/camera_run.pgid"
LOG="$WS/camera_run.log"

running() { [ -f "$PIDF" ] && kill -0 -- "-$(cat "$PIDF")" 2>/dev/null; }

# On the real camera Pi the camera runs as the systemd service rover-camera
# (installed by setup_camera_pi.sh, starts at boot). Then this script just
# drives the service. Launch args only apply in the manual mode below.
if [ -f /etc/systemd/system/rover-camera.service ]; then
  case "${1:-status}" in
    start)   sudo systemctl start --no-block rover-camera && echo "started (service rover-camera)" ;;
    stop)    sudo systemctl stop rover-camera && echo "stopped (service rover-camera; starts again at next boot)" ;;
    restart) sudo systemctl restart --no-block rover-camera && echo "restarted (service rover-camera)" ;;
    status)  systemctl --no-pager --lines=0 status rover-camera | head -3
             P=$(systemctl show -p MainPID --value rover-camera)
             [ "${P:-0}" != 0 ] && ps -o pid,rss,pcpu,args --ppid "$P" -p "$P" | cut -c1-110 ;;
    log)     journalctl -u rover-camera -n 40 --no-pager ;;
    *) echo "usage: $0 start|stop|restart|status|log"; exit 2 ;;
  esac
  exit $?
fi

case "${1:-status}" in
  start)
    shift
    if running; then echo "already running (pgid $(cat "$PIDF"))"; exit 0; fi
    # setsid gives the launch its own process group; its PID is the group id.
    setsid bash -c "source /opt/ros/jazzy/setup.bash && source '$WS/install/setup.bash' \
        && export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-7} && exec ros2 launch rover_camera camera.launch.py $*" \
        > "$LOG" 2>&1 < /dev/null &
    echo $! > "$PIDF"
    sleep 1
    running && echo "started (pgid $(cat "$PIDF")), log: $LOG" || { echo "failed to start, see $LOG"; exit 1; }
    ;;
  stop)
    if ! running; then echo "not running"; rm -f "$PIDF"; exit 0; fi
    G=$(cat "$PIDF")
    kill -INT -- "-$G"
    for i in $(seq 1 20); do kill -0 -- "-$G" 2>/dev/null || break; sleep 1; done
    if kill -0 -- "-$G" 2>/dev/null; then kill -KILL -- "-$G"; echo "stopped (had to force)"; else echo "stopped"; fi
    rm -f "$PIDF"
    ;;
  status)
    if running; then echo "running (pgid $(cat "$PIDF"))"; ps -o pid,rss,pcpu,args -g "$(cat "$PIDF")" | cut -c1-110
    else echo "not running"; fi
    ;;
  log)
    tail -n 40 "$LOG"
    ;;
  *) echo "usage: $0 start|stop|status|log"; exit 2 ;;
esac
