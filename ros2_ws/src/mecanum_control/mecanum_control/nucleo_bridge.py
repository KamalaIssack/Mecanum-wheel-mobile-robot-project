"""
Serial bridge between ROS 2 and the Nucleo motor controller.

The USB port belongs to a second process, serial_keeper, started from here.
It sends the heartbeat that feeds the firmware's 300 ms watchdog, so a
publish() stuck in DDS no longer stops it.

ROS to Nucleo: the latest /wheel_speeds_cmd is given to the keeper as a C
line every heartbeat_period, and the keeper ramps toward it. A command older
than cmd_timeout is replaced by zeros, so a dead upstream node stops the
robot instead of the heartbeat hiding it.

Nucleo to ROS: every V line (measured wheel speeds, 50 Hz) is published on
/wheel_speeds, the same contract joint_state_adapter fills in simulation, so
mecanum_odometry runs unchanged on the real robot. The same line is also
published on /joint_states, with the wheel angle accumulated here, so
robot_state_publisher can place the four wheel frames. The board state from
S lines is published on /nucleo_status. Each M line (raw IMU counts, 50 Hz)
is published on /imu/data_raw in rad/s and m/s^2, once the gyro bias has been
measured from the first BIAS_SAMPLES lines while the board is still disarmed.

Start-up: newline, E,0, then K and I, each confirmed by its reply. E,1 is
sent arm_delay seconds later (see arm_board), and the node exits if any reply
is missing. Exit: C,0,0,0,0 then E,0, sent again by the keeper as it closes.
"""

import math
import os
import subprocess
import sys
import time

from mecanum_control.serial_keeper import parse_four, READY, split_lines, ZEROS
from mecanum_interfaces.msg import WheelSpeeds
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

BOARD_STATES = ('ARMED', 'DISARMED', 'TIMEOUT')

# Must match the URDF exactly: robot_state_publisher silently ignores a name
# it does not know. Order is the V line order, FL FR RL RR.
WHEEL_JOINTS = (
    'front_left_wheel_joint',
    'front_right_wheel_joint',
    'rear_left_wheel_joint',
    'rear_right_wheel_joint',
)

# The firmware reports counts x 2*pi / 937.2 / 0.02 per 50 Hz tick, so
# speed x 0.02 is the exact encoder angle for that tick, whatever the clock
# or the USB link did. Pi arrival time would add link jitter instead.
FIRMWARE_TICK = 0.02  # s

# Must match the firmware's IMU ranges (+-500 deg/s, +-4 g).
GYRO_COUNTS_PER_DPS = 65.5
ACCEL_COUNTS_PER_G = 8192.0
GRAVITY = 9.80665  # m/s^2

# Gyro bias calibration: 2 s of M lines with the robot standing still.
BIAS_SAMPLES = 100
# About 1 deg/s: a bump makes the readings jump by more than this. First
# guess, to be checked against real data in 8D.
BIAS_MAX_SPREAD = 65  # counts
# About 6 deg/s, a little above the chip's own +-5 deg/s zero-rate limit, so
# a fast steady turn is not taken for bias. A slow steady turn still passes
# both checks: only keeping the robot still while it starts prevents that.
BIAS_MAX = 400  # counts

# Imu covariances: variance on the diagonal of each row-major 3x3. A zero
# tells the EKF "perfect", and it then trusts this reading over everything.
# Gyro: first guess, sigma 0.01 rad/s; 8D replaces it with the spread
# measured at rest. Accel: sigma about 1.2 m/s^2, the size of the
# uncorrected 0.12 g excess on az. The EKF does not fuse the accelerometer;
# the value warns any other reader not to trust it.
GYRO_VARIANCE = 1e-4  # (rad/s)^2
ACCEL_VARIANCE = 1.44  # (m/s^2)^2

KEEPER_GONE = 'serial_keeper has stopped, see its message above'


class BridgeError(RuntimeError):
    """A failure that ends the bridge with one readable message."""

    # main() catches only this type. Anything else is a bug and keeps its
    # traceback.


def parse_status(line):
    """Return 'ARMED', 'DISARMED' or 'TIMEOUT' for an S line, else None."""
    if line.startswith('S,') and line[2:] in BOARD_STATES:
        return line[2:]
    return None


def fresh_goal(target, target_time, now, timeout):
    """Return the target if it is younger than timeout seconds, else zeros."""
    if target_time is None or now - target_time >= timeout:
        return list(ZEROS)
    return list(target)


def command_goal(armed, target, target_time, now, timeout):
    """Return the wheel goal for the next C line: zeros unless the board is armed."""
    # Hold the ramp at zero while disarmed: a command arriving during
    # arm_delay would otherwise ramp up unseen, and the first C line after
    # arming would jump straight to that speed.
    if not armed:
        return list(ZEROS)
    return fresh_goal(target, target_time, now, timeout)


def parse_imu(line):
    """Return the six counts of an 'M,gx,gy,gz,ax,ay,az' line, or None."""
    parts = line.split(',')
    if len(parts) != 7 or parts[0] != 'M':
        return None
    try:
        values = tuple(int(p) for p in parts[1:])
    except ValueError:
        return None
    # The chip sends int16 values. Anything outside that range is damage,
    # for example two numbers merged by a lost comma.
    if not all(-32768 <= v <= 32767 for v in values):
        return None
    return values


def gyro_bias(samples):
    """Return the mean (gx, gy, gz) of samples, or None if the robot moved."""
    bias = []
    for axis in zip(*samples):
        mean = sum(axis) / len(axis)
        if max(axis) - min(axis) > BIAS_MAX_SPREAD or abs(mean) > BIAS_MAX:
            return None
        bias.append(mean)
    return tuple(bias)


def gyro_to_rad_s(count, bias):
    """Convert one gyro reading in counts to rad/s, bias removed."""
    return math.radians((count - bias) / GYRO_COUNTS_PER_DPS)


def accel_to_m_s2(count):
    """Convert one accelerometer reading in counts to m/s^2."""
    # No offset removed: on this board flat az reads about 1.12 g. The EKF
    # does not use the accelerometer, so it is published as measured.
    return count / ACCEL_COUNTS_PER_G * GRAVITY


def diagonal3(variance):
    """Return a row-major 3x3 covariance with variance on the diagonal."""
    return [variance, 0.0, 0.0,
            0.0, variance, 0.0,
            0.0, 0.0, variance]


def integrate_angles(angles, velocities, dt):
    """Return angles advanced by velocities * dt (rad, rad/s, s)."""
    # Not wrapped to [-pi, pi]: robot_state_publisher accepts any value and
    # a running total plots better.
    return [a + v * dt for a, v in zip(angles, velocities)]


class NucleoBridge(Node):
    """ROS 2 node that owns the Nucleo serial port."""

    def __init__(self):
        super().__init__('nucleo_bridge')

        # Defaults mirror config/nucleo_bridge.yaml in mecanum_bringup, so a
        # bare 'ros2 run' behaves the same as the launched node.
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('kp', 10.0)
        self.declare_parameter('ki', 100.0)
        self.declare_parameter('heartbeat_period', 0.1)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('ack_timeout', 0.5)
        self.declare_parameter('max_accel', 20.0)
        self.declare_parameter('max_wheel_speed', 41.9)
        # DDS discovery can block publish() for about 320 ms at start-up
        # (HB1, 9 Dec 2026). The keeper now rides out such a stall; arming
        # after it is kept as a second layer, and the gyro calibration needs
        # the wheels off for this long anyway.
        self.declare_parameter('arm_delay', 5.0)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.kp = self.get_parameter('kp').value
        self.ki = self.get_parameter('ki').value
        self.period = self.get_parameter('heartbeat_period').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.ack_timeout = self.get_parameter('ack_timeout').value
        max_step = self.get_parameter('max_accel').value * self.period
        max_speed = self.get_parameter('max_wheel_speed').value
        arm_delay = self.get_parameter('arm_delay').value

        # The state is published only on change, so late subscribers such as
        # Foxglove need TRANSIENT_LOCAL to receive the current one.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, 'nucleo_status', latched)
        self.state = None

        self.keeper = subprocess.Popen(
            [sys.executable, '-m', 'mecanum_control.serial_keeper', port,
             str(baud), str(self.period), str(max_step), str(max_speed)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        # Reading must never wait: read_serial runs on the executor thread.
        os.set_blocking(self.keeper.stdout.fileno(), False)
        self.rx_buf = b''

        self.target = list(ZEROS)
        self.target_time = None

        try:
            self.handshake()
        except BridgeError:
            self.stop_board()  # never leave the board armed after a failure
            raise

        self.set_state('DISARMED')  # arm_board sends E,1 after arm_delay
        self.last_ack_time = time.monotonic()
        self.ack_warned = False
        self.arm_sent_time = None  # set when E,1 goes out

        self.pub = self.create_publisher(WheelSpeeds, 'wheel_speeds', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.angles = list(ZEROS)  # wheel angles in rad, WHEEL_JOINTS order
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.bias = None  # (gx, gy, gz) in counts, set by on_imu
        self.bias_samples = []
        self.sub = self.create_subscription(
            WheelSpeeds, 'wheel_speeds_cmd', self.on_cmd, 10
        )
        # V, D and M lines arrive at 50 Hz each, so read far more often than that.
        self.read_timer = self.create_timer(0.01, self.read_serial)
        self.send_timer = self.create_timer(self.period, self.send_goal)
        # One-shot: arm_board cancels it on its first call.
        self.arm_timer = self.create_timer(arm_delay, self.arm_board)

        self.get_logger().info(
            'nucleo_bridge ready on %s, arming in %.1f s' % (port, arm_delay))

    # ----- serial helpers -------------------------------------------------

    def write_line(self, text):
        """Send one line to the keeper; a dead keeper becomes a BridgeError."""
        try:
            self.keeper.stdin.write((text + '\n').encode('ascii'))
        except OSError:
            raise BridgeError(KEEPER_GONE)

    def read_lines(self):
        """Return complete lines received so far; keep any partial line."""
        try:
            data = os.read(self.keeper.stdout.fileno(), 65536)
        except BlockingIOError:
            return []  # nothing new
        if not data:  # end of file: the keeper has exited
            raise BridgeError(KEEPER_GONE)
        lines, self.rx_buf = split_lines(self.rx_buf + data)
        return lines

    def wait_for(self, expected, timeout=0.5):
        """Wait until a line equal to expected arrives; True if it did."""
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if expected in self.read_lines():
                return True
            time.sleep(0.005)
        return False

    # ----- start and stop ---------------------------------------------------

    def handshake(self):
        """Disarm, then set and confirm both gains. Arming comes later."""
        # Generous: during a launch the Pi is busy starting every other node.
        if not self.wait_for(READY, timeout=10.0):
            raise BridgeError('serial_keeper did not start')

        # Ends any partial line left in the firmware's buffer, which would
        # otherwise swallow the first E,0. The firmware ignores empty lines.
        self.write_line('')

        self.write_line('E,0')
        if not self.wait_for('S,DISARMED'):
            self.get_logger().warning('first E,0 unanswered, retrying once')
            self.write_line('E,0')
            if not self.wait_for('S,DISARMED'):
                raise BridgeError('no S,DISARMED: is the Nucleo connected?')

        # Gains boot at 0 and are accepted only while disarmed.
        for tag, value in (('K', self.kp), ('I', self.ki)):
            self.write_line('%s,%.2f' % (tag, value))
            if not self.wait_for('A,%s,%.2f' % (tag, value)):
                raise BridgeError('gain %s,%.2f not acknowledged' % (tag, value))

    def arm_board(self):
        """Send E,1 once, arm_delay seconds after start-up."""
        self.arm_timer.cancel()
        # Never wait for the reply here: blocking the executor is what tripped
        # the watchdog in HB1. S,ARMED arrives through read_serial, and
        # send_goal checks that it came.
        self.write_line('E,1')
        self.arm_sent_time = time.monotonic()
        if self.bias is None:
            self.get_logger().warning(
                'gyro bias not measured before arming: /imu/data_raw stays '
                'silent. Relaunch with the robot standing still.')

    def stop_board(self):
        """Zero the wheels, disarm and end the keeper. Safe to call twice."""
        if self.keeper.stdin.closed:
            return
        try:
            self.write_line('C,0,0,0,0')
            self.write_line('E,0')
        except BridgeError:
            pass  # the keeper disarms before it exits
        self.keeper.stdin.close()  # the keeper takes this as "exit"
        try:
            self.keeper.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            # Without its heartbeat the firmware watchdog disarms in 300 ms.
            self.keeper.kill()
            self.keeper.wait()

    def set_state(self, state):
        """Publish the board state on /nucleo_status when it changes."""
        if state == self.state:
            return
        self.state = state
        self.status_pub.publish(String(data=state))

    # ----- ROS callbacks ----------------------------------------------------

    def on_cmd(self, msg):
        """Store the newest wheel command; send_goal decides what is used."""
        self.target = [msg.front_left, msg.front_right,
                       msg.rear_left, msg.rear_right]
        self.target_time = time.monotonic()

    def send_goal(self):
        """Give the keeper the wheel goal, and warn if the board stops answering."""
        now = time.monotonic()
        # No S,ARMED in time: a BridgeError raised in a callback ends spin(),
        # main() stops the board, and the whole launch shuts down.
        if (self.arm_sent_time is not None and self.state != 'ARMED'
                and self.state != 'TIMEOUT'
                and now - self.arm_sent_time > self.ack_timeout):
            raise BridgeError('no S,ARMED reply to E,1')
        goal = command_goal(self.state == 'ARMED', self.target, self.target_time,
                            now, self.cmd_timeout)
        # Sent even when nothing changed: it is also the keeper's proof that
        # this process is alive.
        self.write_line('C,%.3f,%.3f,%.3f,%.3f' % tuple(goal))

        # The firmware acks every valid C line, armed or not, so silence means
        # a garbled link, wrong firmware or a hung board. Warn once per spell.
        if not self.ack_warned and now - self.last_ack_time > self.ack_timeout:
            self.ack_warned = True
            self.get_logger().warning(
                'no velocity ack for %.1f s: is the board still answering?'
                % (now - self.last_ack_time)
            )

    def read_serial(self):
        """Route each complete line from the board to its handler."""
        for line in self.read_lines():
            if line.startswith('V,'):
                self.publish_measured(line)
            elif line.startswith('A,'):
                self.note_ack(line)
            elif line.startswith('S,'):
                self.on_status(line)
            elif line.startswith('M,'):
                self.on_imu(line)

    def publish_measured(self, line):
        """Publish one V line on /wheel_speeds and on /joint_states."""
        values = parse_four(line, 'V')
        if values is None:
            return  # garbled; the next line arrives in 20 ms
        out = WheelSpeeds()
        out.front_left, out.front_right, out.rear_left, out.rear_right = values
        self.pub.publish(out)

        self.angles = integrate_angles(self.angles, values, FIRMWARE_TICK)
        js = JointState()
        # The board sends no time: stamp with the same Pi clock as /odom.
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(WHEEL_JOINTS)
        js.position = list(self.angles)
        js.velocity = list(values)
        self.joint_pub.publish(js)

    def on_imu(self, line):
        """Measure the gyro bias from the first M lines, then publish each one."""
        values = parse_imu(line)
        if values is None:
            return  # garbled; the next line arrives in 20 ms
        gx, gy, gz, ax, ay, az = values

        if self.bias is None:
            # Once E,1 is out the wheels can turn the robot, and a slow
            # steady turn would pass for bias. No data is safer than a
            # wrong bias that looks normal.
            if self.arm_sent_time is not None:
                return
            self.bias_samples.append((gx, gy, gz))
            if len(self.bias_samples) < BIAS_SAMPLES:
                return
            self.bias = gyro_bias(self.bias_samples)
            self.bias_samples = []
            if self.bias is None:
                self.get_logger().warning(
                    'robot moved during gyro calibration, measuring again')
            else:
                self.get_logger().info(
                    'gyro bias %.1f, %.1f, %.1f counts' % self.bias)
            return

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        # Element 0 = -1 is the sensor_msgs convention for "no orientation".
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity_covariance = diagonal3(GYRO_VARIANCE)
        msg.linear_acceleration_covariance = diagonal3(ACCEL_VARIANCE)
        msg.angular_velocity.x = gyro_to_rad_s(gx, self.bias[0])
        msg.angular_velocity.y = gyro_to_rad_s(gy, self.bias[1])
        msg.angular_velocity.z = gyro_to_rad_s(gz, self.bias[2])
        msg.linear_acceleration.x = accel_to_m_s2(ax)
        msg.linear_acceleration.y = accel_to_m_s2(ay)
        msg.linear_acceleration.z = accel_to_m_s2(az)
        self.imu_pub.publish(msg)

    def note_ack(self, line):
        """Restart the ack clock on a velocity ack."""
        if parse_four(line, 'A') is None:
            return
        self.last_ack_time = time.monotonic()
        if self.ack_warned:
            self.ack_warned = False
            self.get_logger().info('velocity acks resumed')

    def on_status(self, line):
        """Handle an S line: publish it, and log anything unexpected."""
        state = parse_status(line)
        if state is None:
            return
        if state == 'TIMEOUT':
            self.get_logger().error(
                'Nucleo watchdog fired (S,TIMEOUT): motors disarmed. '
                'Restart the bridge to re-arm.'
            )
        elif state == 'ARMED':
            self.get_logger().info('nucleo_bridge armed')
        elif state == 'DISARMED' and self.state == 'ARMED':
            # Not sent from here while running: the keeper lost contact with
            # this process for too long.
            self.get_logger().warning('board disarmed by the keeper')
        self.set_state(state)


def main(args=None):
    """Run the bridge; return 0 on a normal stop, 1 on a bridge failure."""
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = NucleoBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except BridgeError as err:
        # Logger by name: the node may never have been created.
        rclpy.logging.get_logger('nucleo_bridge').error(str(err))
        exit_code = 1
    finally:
        if node is not None:
            node.stop_board()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
