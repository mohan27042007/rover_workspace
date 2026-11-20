#!/usr/bin/env python3
import sys
import termios
import tty
import select
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

msg = """
Control Your Rover! (STANDARD +1 BINDINGS)
---------------------------
Moving around:
        w
   a    s    d

q/z : increase/decrease speed by 10%
x   : force stop

w : move forward
s : move backward
a : turn left
d : turn right

CTRL-C to quit
"""

# START WITH STANDARD BINDINGS
# w: x=1 (Forward)
# s: x=-1 (Backward)
# a: th=1 (Turn Left)
# d: th=-1 (Turn Right) 
moveBindings = {
    'w': (1, 0, 0, 0),
    's': (-1, 0, 0, 0),
    'a': (0, 0, 0, 1),
    'd': (0, 0, 0, -1),
}

# q/z change SPEED only. They used to scale 'turn' as well, which silently made
# the steering stronger/weaker every time the speed was adjusted.
speedBindings = {
    'q': 1.1,
    'z': 0.9,
}

# --- speed / turn limits ---------------------------------------------------
# The Pi bridge maps  speed / max_wheel_speed * 255  to PWM, and the launch
# uses max_wheel_speed = 0.5 m/s (PWM 255). So on this rover:
#   0.50 m/s -> PWM 255 (100 %)      0.40 -> 204 (80 %)      0.30 -> 153 (61 %)
# Below ~0.30 m/s (PWM ~150) the motors only whine and the rover does not move,
# which is why there is a floor. The ceiling keeps 'q' from being silently
# clamped at 255 and makes the speed keys behave the same in both directions.
SPEED_MIN = 0.30
SPEED_MAX = 0.50
SPEED_START = 0.40

# Turning is left at its own scale; a/d keep working the same at any speed.
TURN_MIN = 0.40
TURN_MAX = 1.50
TURN_START = 1.00

def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# A terminal can't report key RELEASE, only repeats of a held key.
# The first auto-repeat arrives ~500 ms after the press, so treat the key as
# held while repeats keep coming within KEY_HOLD_TIMEOUT, and re-publish at 10 Hz.
# When repeats stop (key released) we send one stop and go quiet.
KEY_HOLD_TIMEOUT = 0.6
PUBLISH_PERIOD = 0.1

class TeleopNode(Node):
    def __init__(self):
        super().__init__('custom_teleop')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel_teleop', 10)
        self.settings = termios.tcgetattr(sys.stdin)

    def publish_twist(self, x, th, speed, turn):
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "base_footprint"
        t.twist.linear.x = float(x * speed)
        t.twist.angular.z = float(th * turn)
        self.pub.publish(t)

def main():
    rclpy.init()
    teleop = TeleopNode()
    
    speed = SPEED_START
    turn = TURN_START
    x = 0
    th = 0

    try:
        print(msg)
        print(f"currently:\tspeed {speed:.2f} m/s\tturn {turn:.2f}")
        
        moving = False
        last_key_time = 0.0

        while True:
            # Check for key press without blocking
            tty.setraw(sys.stdin.fileno())
            rlist, _, _ = select.select([sys.stdin], [], [], PUBLISH_PERIOD)
            now = time.monotonic()

            if rlist:
                key = sys.stdin.read(1)

                if key in moveBindings:
                    x = moveBindings[key][0]
                    th = moveBindings[key][3]
                    moving = True
                    last_key_time = now
                    teleop.publish_twist(x, th, speed, turn)

                elif key in speedBindings:
                    speed = clamp(speed * speedBindings[key], SPEED_MIN, SPEED_MAX)
                    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, teleop.settings)
                    # Print status properly (escaping raw mode temporarily)
                    print(f"currently:\tspeed {speed:.2f} m/s\tturn {turn:.2f}")
                    tty.setraw(sys.stdin.fileno())
                    
                elif key == 'x':
                    x = 0
                    th = 0
                    moving = False
                    teleop.publish_twist(x, th, speed, turn)

                elif key == '\x03': # CTRL-C
                    break

            if moving:
                if now - last_key_time < KEY_HOLD_TIMEOUT:
                    # Key still held: keep the command fresh for the rover's timeouts
                    teleop.publish_twist(x, th, speed, turn)
                else:
                    # Key released: explicit stop, then go quiet
                    moving = False
                    x = 0
                    th = 0
                    teleop.publish_twist(0, 0, speed, turn)

    except Exception as e:
        print(e)
        
    finally:
        # Publish Stop
        teleop.publish_twist(0, 0, speed, turn)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, teleop.settings)
        rclpy.shutdown()

if __name__ == '__main__':
    main()
