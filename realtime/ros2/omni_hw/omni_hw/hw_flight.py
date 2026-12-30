#!/usr/bin/env python3
"""Real-hardware flight node: 6-DoF cascade on the companion computer, PX4 used
as allocator (OffboardControlMode.thrust_and_torque).

Mission 'hover' (default): climb from the take-off point to hover_alt, hold,
descend to 10 cm, then sink at land_speed until touch-down (vertical thrust
< 0.5 m g and no motion for 0.5 s; independent of the drifting height estimate),
disarm. Arming and the switch to Offboard are done
by the PILOT (RC) unless auto_arm:=true (SITL only). Any safety violation
(stale odometry, geofence, attitude/position/rate error, loop overrun) =>
immediate disarm (vehicle tethered). If the pilot leaves Offboard, the node
stops commanding and waits.

  ros2 run omni_hw hw_flight --ros-args -p tmax:=<measured N> -p hover_alt:=0.4
"""
import csv
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from px4_msgs.msg import (OffboardControlMode, VehicleCommand, VehicleCommandAck,
                          VehicleOdometry, VehicleStatus, VehicleThrustSetpoint,
                          VehicleTorqueSetpoint)

from omni_offboard.controller import Cascade, q2R
from omni_offboard.offboard_6dof import enu2frd, ned2enu_p, ned2enu_q
from omni_hw.config import REALTIME, load_profile
from omni_hw.safety import SafetyMonitor

NAV_OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
ARMED = VehicleStatus.ARMING_STATE_ARMED
FORCE_DISARM = 21196.0


def min_jerk(t, T):
    x = min(max(t / T, 0.0), 1.0)
    s = 10 * x**3 - 15 * x**4 + 6 * x**5
    sd = (30 * x**2 - 60 * x**3 + 30 * x**4) / T if 0 < x < 1 else 0.0
    sdd = (60 * x - 180 * x**2 + 120 * x**3) / T**2 if 0 < x < 1 else 0.0
    return s, sd, sdd


def yaw_only(q):
    """ENU quaternion [w x y z] -> quaternion with the same yaw, level."""
    w, x, y, z = q
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


class HwFlight(Node):
    def __init__(self):
        super().__init__('omni_hw_flight')
        P = dict(gains_file=os.path.join(REALTIME, 'config', 'gains_omni360_hw.json'),
                 tmax=0.0, hover_alt=0.4, climb_speed=0.2, hold_time=10.0, descend_speed=0.2, land_speed=0.15, land_timeout=8.0,
                 v_max=0.5, w_max=3.0, auto_arm=False, rate_hz=200.0,
                 odom_timeout=0.10, fence_xy=0.8, fence_up=1.0, fence_down=0.3,
                 max_att_err_deg=25.0, max_rate=4.0, max_pos_err=0.4,
                 log_dir=os.path.join(REALTIME, 'logs'))
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in P}
        if self.p['tmax'] <= 0.0:
            raise SystemExit('set -p tmax:=<measured max thrust per rotor [N]> (bench/thrust_fit.py)')
        self.prof = load_profile(self.p['gains_file'], self.p['v_max'], self.p['w_max'])
        if abs(self.p['tmax'] - self.prof['Tmax_model']) > 0.15 * self.prof['Tmax_model']:
            self.get_logger().warn(f"tmax {self.p['tmax']} N differs >15 % from the tuning model "
                                   f"({self.prof['Tmax_model']} N): re-run run_phase1 + export_gains_json")
        self.ctrl = Cascade(self.prof)
        self.safety = SafetyMonitor(self.p['odom_timeout'], self.p['fence_xy'], self.p['fence_up'],
                                    self.p['fence_down'], self.p['max_att_err_deg'],
                                    self.p['max_rate'], self.p['max_pos_err'],
                                    loop_overrun=5.0 / self.p['rate_hz'])
        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=10)
        self.p_ocm = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.p_thr = self.create_publisher(VehicleThrustSetpoint, '/fmu/in/vehicle_thrust_setpoint', qos)
        self.p_trq = self.create_publisher(VehicleTorqueSetpoint, '/fmu/in/vehicle_torque_setpoint', qos)
        self.p_cmd = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command_v1', qos)
        self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.on_odom, qos)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v5', self.on_status, qos)
        self.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack_v2', self.on_ack, qos)

        os.makedirs(self.p['log_dir'], exist_ok=True)
        fn = os.path.join(self.p['log_dir'], f'hw_{time.strftime("%Y%m%d_%H%M%S")}.csv')
        self.csv = open(fn, 'w', newline='')
        self.log = csv.writer(self.csv)
        self.log.writerow(['t', 'wall', 'phase', 'px', 'py', 'pz', 'vx', 'vy', 'vz', 'qw', 'qx', 'qy', 'qz',
                           'wx', 'wy', 'wz', 'rx', 'ry', 'rz', 'thr_x', 'thr_y', 'thr_z',
                           'trq_x', 'trq_y', 'trq_z', 'rotor_max_frac', 'dt'])
        self.get_logger().info(f'log {fn} | tmax {self.p["tmax"]} N | thrust_scale '
                               f'{np.round(self.prof["thrust_scale"], 4)} torque_scale {np.round(self.prof["torque_scale"], 4)}')

        self.odom = None
        self.odom_t = None
        self.nav = self.arm = None
        self.phase = 'wait'
        self.t_phase = time.monotonic()
        self.t_prev = None
        self.t0 = time.monotonic()
        self.home = self.q_home = None
        self.last_cmd = 0.0
        self.last_info = 0.0
        self.sat_warned = False
        self.touch_t = None
        self.create_timer(1.0 / self.p['rate_hz'], self.loop)

    # ---------------------------------------------------------------- io
    def on_odom(self, m):
        self.odom, self.odom_t = m, time.monotonic()

    def on_status(self, m):
        self.nav, self.arm = m.nav_state, m.arming_state

    def on_ack(self, m):
        if m.result != 0:
            self.get_logger().warn(f'command {m.command} rejected (result {m.result})')

    def us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def cmd(self, c, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.timestamp = self.us()
        m.command, m.param1, m.param2 = c, float(p1), float(p2)
        m.target_system = m.target_component = m.source_system = m.source_component = 1
        m.from_external = True
        self.p_cmd.publish(m)

    def publish(self, thr, trq):
        ts = self.us()
        o = OffboardControlMode()
        o.timestamp = ts
        o.thrust_and_torque = True
        self.p_ocm.publish(o)
        a, b = VehicleThrustSetpoint(), VehicleTorqueSetpoint()
        a.timestamp = a.timestamp_sample = b.timestamp = b.timestamp_sample = ts
        a.xyz = [float(x) for x in thr]
        b.xyz = [float(x) for x in trq]
        self.p_thr.publish(a)
        self.p_trq.publish(b)

    def state(self):
        o = self.odom
        return (ned2enu_p(o.position), ned2enu_p(o.velocity), ned2enu_q(np.array(o.q, float)),
                ned2enu_p(o.angular_velocity))

    def goto(self, phase, why=''):
        self.get_logger().info(f'{self.phase} -> {phase} {why}')
        self.phase, self.t_phase = phase, time.monotonic()

    def disarm(self, reason):
        self.get_logger().error(f'SAFETY DISARM: {reason}')
        self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, FORCE_DISARM)
        self.goto('disarmed', reason)

    # ---------------------------------------------------------- reference
    def reference(self, tp):
        """(p_ref, v_ref, a_ref) ENU for the current phase; tp = time in phase."""
        h, z0 = self.p['hover_alt'], self.home[2]
        up = np.array([0.0, 0.0, 1.0])
        if self.phase == 'climb':
            T = max(h / self.p['climb_speed'], 1.0)
            s, sd, sdd = min_jerk(tp, T)
            return self.home + up * h * s, up * h * sd, up * h * sdd, tp >= T
        if self.phase == 'hold':
            return self.home + up * h, np.zeros(3), np.zeros(3), tp >= self.p['hold_time']
        if self.phase == 'descend':          # down to 10 cm above the take-off point
            d = h - 0.10
            T = max(d / self.p['descend_speed'], 1.0)
            s, sd, sdd = min_jerk(tp, T)
            return self.home + up * (h - d * s), -up * d * sd, -up * d * sdd, tp >= T
        if self.phase == 'land':             # keep sinking until the ground stops us
            vl = self.p['land_speed']
            return self.home + up * (0.10 - vl * tp), -up * vl, np.zeros(3), tp >= self.p['land_timeout']
        raise ValueError(self.phase)

    # --------------------------------------------------------------- loop
    def loop(self):
        now = time.monotonic()
        dt = now - self.t_prev if self.t_prev else 1.0 / self.p['rate_hz']
        self.t_prev = now
        flying = self.phase in ('climb', 'hold', 'descend', 'land')

        if self.phase == 'disarmed':
            self.publish(np.zeros(3), np.zeros(3))
            if self.arm == ARMED and now - self.last_cmd > 0.2:
                self.last_cmd = now
                self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, FORCE_DISARM)
            return

        if flying and (self.arm != ARMED or self.nav != NAV_OFFBOARD):
            self.get_logger().warn(f'left offboard/armed (nav {self.nav}, arm {self.arm}): stop commanding')
            self.goto('done' if self.arm != ARMED else 'pilot')
            return

        if self.phase in ('wait', 'pilot', 'done'):
            self.publish(np.zeros(3), np.zeros(3))     # keeps PX4 Offboard available
            if self.phase == 'wait' and self.odom is not None:
                if self.p['auto_arm'] and now - self.last_cmd > 0.5 and now - self.t0 > 2.0:
                    self.last_cmd = now
                    self.cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                    self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                if self.arm == ARMED and self.nav == NAV_OFFBOARD:
                    if self.odom_t is None or now - self.odom_t > self.p['odom_timeout']:
                        self.disarm('no odometry at take-off')
                        return
                    p, _, q, _ = self.state()
                    self.home, self.q_home = p.copy(), yaw_only(q)
                    self.ctrl.reset()
                    self.goto('climb', f'home {np.round(p, 2)}')
            if now - self.last_info > 2.0:
                self.last_info = now
                self.get_logger().info(f'[{self.phase}] nav {self.nav} arm {self.arm} odom {"ok" if self.odom else "none"}')
            return

        # ---- flying
        p, v, q, w = self.state()
        tp = now - self.t_phase
        p_ref, v_ref, a_ref, finished = self.reference(tp)
        # while landing the reference goes through the ground: no tracking-error check
        reason = self.safety.check(now, self.odom_t, p, self.home, p if self.phase == 'land' else p_ref,
                                   q, self.q_home, w, dt)
        if reason:
            self.disarm(reason)
            return
        F_b, tau_b = self.ctrl.step(p, v, q, w, p_ref, v_ref, self.q_home, np.zeros(3), a_ref, dt)
        f_rot = self.prof['Bpinv_frd'] @ np.concatenate([enu2frd(F_b), enu2frd(tau_b)])
        frac = float(np.max(np.abs(f_rot))) / self.p['tmax']
        if frac > 1.0 and not self.sat_warned:
            self.sat_warned = True
            self.get_logger().warn(f'rotor saturation: {frac:.2f} x Tmax')
        thr = np.clip(enu2frd(F_b) / self.p['tmax'] * self.prof['thrust_scale'], -4.0, 4.0)
        trq = np.clip(enu2frd(tau_b) / self.p['tmax'] * self.prof['torque_scale'], -4.0, 4.0)
        self.publish(thr, trq)
        self.log.writerow([f'{now - self.t0:.4f}', f'{time.time():.3f}', self.phase, *p, *v, *q, *w, *p_ref, *thr, *trq,
                           f'{frac:.3f}', f'{dt:.4f}'])

        if self.phase == 'climb' and finished:
            self.goto('hold')
        elif self.phase == 'hold' and finished:
            self.goto('descend')
        elif self.phase == 'descend' and finished:
            self.touch_t = None
            self.goto('land')
        elif self.phase == 'land':
            fz = float((q2R(q) @ F_b)[2])               # world vertical thrust [N]
            still = fz < 0.5 * self.prof['M'] * 9.81 and np.linalg.norm(v) < 0.10
            self.touch_t = (self.touch_t or now) if still and tp > 0.5 else None
            if (self.touch_t and now - self.touch_t > 0.5) or finished:
                self.get_logger().info('touch-down' if not finished else 'land timeout')
                self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, FORCE_DISARM)
                self.goto('disarmed', 'landed')

    def close(self):
        self.csv.close()


def main(args=None):
    rclpy.init(args=args)
    n = HwFlight()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.close()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
