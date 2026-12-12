#!/usr/bin/env python3
"""
ROS 2 <-> Teensy bridge (UART, skid steer) with a telemetry server for live plots on a laptop.

Subscribes to /cmd_vel (geometry_msgs/Twist), converts it to four wheel rpm values
and sends them to the Teensy firmware over serial as:   s <M0> <M1> <M2> <M3>

Wheel order: M0 front-left, M1 front-right, M2 rear-left, M3 rear-right.
Positive rpm = wheel turning forward (the firmware handles motor/encoder polarity).

Publishes measured wheel rpm on /wheel_rpm_actual (std_msgs/Float32MultiArray, [M0..M3]).
Service /clear_faults (std_srvs/Trigger) sends 'c' to clear a Teensy motor fault.

Telemetry server: listens on 127.0.0.1:<telemetry_port> (default 5555) on the Jetson only.
It streams every Teensy line (D,... telemetry and # messages) to connected clients and accepts
tuning commands (kp, ki, kd, acc, c, ?) from them. Reach it from your laptop through an SSH tunnel:
    ssh -L 5555:localhost:5555 <user>@<jetson-ip>
then run motor_plot.py on the laptop.

Run:
  python3 teensy_bridge.py
  python3 teensy_bridge.py --ros-args -p track_width:=0.55      (override any parameter)
"""
import math
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger
import serial


class TelemetryServer:
    """Tiny TCP server bound to localhost: streams lines to clients, accepts a few tuning commands."""
    ALLOWED = ('kp', 'ki', 'kd', 'acc', 'c', '?')   # 'e'/'x' are pointless here: the bridge keeps sending /cmd_vel

    def __init__(self, port, on_cmd):
        self.on_cmd = on_cmd
        self.clients = []
        self.lock = threading.Lock()
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(('127.0.0.1', port))
        self.srv.listen(2)
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            c.settimeout(0.2)
            with self.lock:
                self.clients.append(c)
            threading.Thread(target=self._read, args=(c,), daemon=True).start()

    def _read(self, c):
        buf = b''
        while True:
            try:
                data = c.recv(256)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                line = line.decode(errors='ignore').strip()
                if line and line.split()[0] in self.ALLOWED:
                    self.on_cmd(line)
        self._drop(c)

    def _drop(self, c):
        with self.lock:
            if c in self.clients:
                self.clients.remove(c)
        try:
            c.close()
        except OSError:
            pass

    def broadcast(self, line):
        with self.lock:
            clients = list(self.clients)
        if not clients:
            return
        data = (line + '\n').encode()
        for c in clients:
            try:
                c.sendall(data)
            except (OSError, socket.timeout):
                self._drop(c)

    def close(self):
        try:
            self.srv.close()
        except OSError:
            pass
        with self.lock:
            clients = list(self.clients)
        for c in clients:
            self._drop(c)


class TeensyBridge(Node):
    def __init__(self):
        super().__init__('teensy_bridge')

        # ---- parameters (override with --ros-args -p name:=value) ----
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('port', '/dev/ttyTHS1')        # Jetson header pins 8/10  <->  Teensy pins 34/35
        self.declare_parameter('baud', 115200)
        self.declare_parameter('drive_mode', 'skid')          # 'skid' or 'mecanum'
        self.declare_parameter('wheel_radius_front', 0.11)    # m
        self.declare_parameter('wheel_radius_rear', 0.11)     # m
        self.declare_parameter('wheelbase', 0.50)             # m, only used for mecanum
        self.declare_parameter('track_width', 0.60)           # m, left wheel to right wheel  <-- PLACEHOLDER, measure yours
        self.declare_parameter('max_rpm_front', 50.0)
        self.declare_parameter('max_rpm_rear', 100.0)
        self.declare_parameter('cmd_timeout', 1.0)            # s without /cmd_vel -> ramp to stop (0 = disabled)
        self.declare_parameter('send_rate', 20.0)             # Hz (keep >= 5: the Teensy stops if the link goes quiet for 0.5 s)
        self.declare_parameter('lateral_sign', 1.0)           # mecanum only
        self.declare_parameter('yaw_sign', 1.0)               # set -1.0 if rotation goes the wrong way
        self.declare_parameter('telemetry_port', 5555)        # 0 = disable the laptop plot server

        p = lambda n: self.get_parameter(n).value
        self.port = p('port')
        self.baud = int(p('baud'))
        self.mode = p('drive_mode')
        self.radii = [p('wheel_radius_front')] * 2 + [p('wheel_radius_rear')] * 2
        self.max_rpm = [p('max_rpm_front')] * 2 + [p('max_rpm_rear')] * 2
        self.wheelbase = p('wheelbase')
        self.track = p('track_width')
        self.timeout = p('cmd_timeout')
        self.lat_sign = p('lateral_sign')
        self.yaw_sign = p('yaw_sign')

        # ---- state ----
        self.ser = None
        self.tx_lock = threading.Lock()
        self.buf = b''
        self.last_try = 0.0
        self.cmd = (0.0, 0.0, 0.0)            # vx, vy, wz
        self.last_cmd = self.get_clock().now()

        # ---- telemetry server for the laptop plot ----
        self.tele = None
        tport = int(p('telemetry_port'))
        if tport > 0:
            try:
                self.tele = TelemetryServer(tport, lambda line: self.send(line + '\n'))
                self.get_logger().info(f'Telemetry server on 127.0.0.1:{tport} (use an SSH tunnel from the laptop)')
            except OSError as e:
                self.get_logger().warn(f'Telemetry server disabled: {e}')

        # ---- ROS interfaces ----
        self.create_subscription(Twist, p('cmd_vel_topic'), self.cmd_cb, 10)
        self.rpm_pub = self.create_publisher(Float32MultiArray, 'wheel_rpm_actual', 10)
        self.create_service(Trigger, 'clear_faults', self.clear_cb)
        self.create_timer(1.0 / float(p('send_rate')), self.loop)

        self.get_logger().info(
            f"Teensy bridge: {p('cmd_vel_topic')} -> {self.port} ({self.mode}), "
            f"wheel radius F/R = {self.radii[0]}/{self.radii[2]} m")

    # ------------------------------------------------------------ ROS side
    def cmd_cb(self, msg: Twist):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd = self.get_clock().now()

    def clear_cb(self, _req, res):
        res.success = self.send('c\n')
        res.message = 'sent clear-faults command' if res.success else 'serial port not available'
        return res

    # ------------------------------------------------------- kinematics
    def wheel_rpms(self, vx, vy, wz):
        """Body twist -> [M0, M1, M2, M3] rpm, scaled down uniformly if any wheel would exceed its limit."""
        vy *= self.lat_sign
        wz *= self.yaw_sign
        if self.mode == 'mecanum':
            k = (self.wheelbase + self.track) / 2.0
            v = [vx - vy - k * wz,      # front-left
                 vx + vy + k * wz,      # front-right
                 vx + vy - k * wz,      # rear-left
                 vx - vy + k * wz]      # rear-right
        else:                           # skid steer: vy is ignored
            half = self.track / 2.0
            left, right = vx - half * wz, vx + half * wz
            v = [left, right, left, right]

        rpm = [vi / ri * 60.0 / (2.0 * math.pi) for vi, ri in zip(v, self.radii)]

        scale = 1.0
        for r, m in zip(rpm, self.max_rpm):
            if abs(r) > m:
                scale = min(scale, m / abs(r))
        if scale < 1.0:
            self.get_logger().warn(f'Command exceeds wheel limits, scaled to {scale * 100:.0f}%',
                                   throttle_duration_sec=2.0)
        return [r * scale for r in rpm]

    # ------------------------------------------------------------ serial
    def open_port(self):
        now = time.monotonic()
        if now - self.last_try < 1.0:
            return False
        self.last_try = now
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0, write_timeout=0.2)
            self.buf = b''
            self.get_logger().info(f'Opened {self.port}')
            return True
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'Cannot open {self.port}: {e}', throttle_duration_sec=5.0)
            return False

    def drop_port(self, why):
        self.get_logger().error(f'Serial link lost ({why}); will retry')
        try:
            self.ser.close()
        except Exception:
            pass
        self.ser = None

    def send(self, text):
        ser = self.ser
        if ser is None:
            return False
        try:
            with self.tx_lock:
                ser.write(text.encode())
            return True
        except (serial.SerialException, OSError) as e:
            self.drop_port(e)
            return False

    def read_serial(self):
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
        except (serial.SerialException, OSError) as e:
            self.drop_port(e)
            return
        if len(self.buf) > 8192:
            self.buf = self.buf[-2048:]
        while b'\n' in self.buf:
            line, self.buf = self.buf.split(b'\n', 1)
            self.handle_line(line.decode(errors='ignore').strip())

    def handle_line(self, line):
        # forward to the laptop plot (skip the per-command acks, they arrive 20x per second)
        if self.tele is not None and line and not line.startswith('# target'):
            self.tele.broadcast(line)

        if line.startswith('D,'):
            try:
                v = [float(x) for x in line.split(',')[1:]]
            except ValueError:
                return
            if len(v) != 17:
                return
            # per motor: target, ramped setpoint, actual rpm, duty  (starting at index 1)
            msg = Float32MultiArray()
            msg.data = [v[1 + 4 * i + 2] for i in range(4)]
            self.rpm_pub.publish(msg)
        elif line.startswith('#'):
            if 'FAULT' in line:
                self.get_logger().error(line)
            elif 'clamped' in line or 'EMERGENCY' in line:
                self.get_logger().warn(line)
            else:
                self.get_logger().debug(line)

    # --------------------------------------------------------- main loop
    def loop(self):
        if self.ser is None and not self.open_port():
            return
        self.read_serial()
        if self.ser is None:
            return

        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        vx, vy, wz = self.cmd
        if self.timeout > 0.0 and age > self.timeout:
            vx = vy = wz = 0.0
        self.send('s %.2f %.2f %.2f %.2f\n' % tuple(self.wheel_rpms(vx, vy, wz)))

    def shutdown(self):
        if self.tele is not None:
            self.tele.close()
        if self.ser is not None:
            try:
                self.ser.write(b'x\n')      # ramp to stop
                time.sleep(0.1)
                self.ser.close()
            except Exception:
                pass


def main():
    rclpy.init()
    node = TeensyBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
