#!/usr/bin/env python3
"""Gamepad flight of the 6-DoF omnicopter (PX4 thrust_and_torque offboard).

  left stick   up/down: climb/sink rate   left/right: yaw rate
  right stick  translate while staying level (velocity if PX4 has horizontal velocity,
               otherwise horizontal acceleration, damped by a leaky integral of the
               accelerometer so the vehicle slows down when the stick is released)
Sticks centred = hold: height always (PX4 height estimate), horizontal position too when
PX4 has a horizontal position. Moving a stick moves the held point at the commanded speed.
  LB held      right stick tilts the body instead (roll/pitch), no lateral force
  START 1 s with left stick fully down: Offboard + arm
  B            KILL (force disarm), any time
Motors stay off after arming until the left stick is pushed up. Touch-down (stick down,
vertical thrust < 0.5 mg, no motion) disarms. Gamepad lost in flight: level, sink at
0.3 m/s, disarm on touch-down (or after failsafe_timeout).
  ros2 run omni_hw teleop_flight --ros-args -p tmax:=<measured N>
"""
import csv
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from px4_msgs.msg import (OffboardControlMode, VehicleCommand, VehicleCommandAck, VehicleLocalPosition,
                          SensorCombined, VehicleOdometry, VehicleStatus, VehicleThrustSetpoint,
                          VehicleTorqueSetpoint)
from sensor_msgs.msg import Joy

from omni_offboard.controller import Cascade, q2R, qmul
from omni_offboard.offboard_6dof import enu2frd, ned2enu_p, ned2enu_q
from omni_hw.config import REALTIME, load_profile
from omni_hw.gamepad import Gamepad

NAV_OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
ARMED = VehicleStatus.ARMING_STATE_ARMED
FORCE = 21196.0
G = 9.81


def quat_axis(axis, ang):
    s = math.sin(ang / 2)
    return np.array([math.cos(ang / 2), axis[0] * s, axis[1] * s, axis[2] * s])


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Teleop(Node):
    def __init__(self):
        super().__init__('omni_teleop')
        P = dict(gains_file=os.path.join(REALTIME, 'config', 'gains_omni360_hw.json'),
                 joy_map=os.path.join(REALTIME, 'config', 'joy_map.json'), joy_source='dev',
                 tmax=0.0, rate_hz=200.0, vz_max=0.5, v_xy_max=0.5, a_xy_max=1.0,
                 yaw_rate_max=60.0, tilt_max=20.0, deadzone=0.2, acc_damp=1.5, acc_leak_tau=1.5,
                 odom_timeout=0.10, max_att_err_deg=35.0, max_rate=5.0, fence_up=1.5,
                 failsafe_sink=0.3, failsafe_timeout=8.0, log_dir=os.path.join(REALTIME, 'logs'))
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in P}
        if self.p['tmax'] <= 0:
            raise SystemExit('set -p tmax:=<measured max thrust per rotor [N]>')
        self.prof = load_profile(self.p['gains_file'], v_max=1.0, w_max=3.0)
        self.ctrl = Cascade(self.prof)
        self.m = self.prof['M']
        if self.p['joy_source'] == 'dev':
            self.pad = Gamepad(self.p['joy_map'], deadzone=self.p['deadzone'])
            self.stale = None
        else:
            self.pad = Gamepad(deadzone=self.p['deadzone'])
            self.stale = 0.5
            self.create_subscription(Joy, '/omni/joy_cmd', self.pad.from_joy_msg, 10)

        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=10)
        self.p_ocm = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.p_thr = self.create_publisher(VehicleThrustSetpoint, '/fmu/in/vehicle_thrust_setpoint', qos)
        self.p_trq = self.create_publisher(VehicleTorqueSetpoint, '/fmu/in/vehicle_torque_setpoint', qos)
        self.p_cmd = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command_v1', qos)
        self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.on_odom, qos)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v5', self.on_status, qos)
        # validity flags: vehicle_odometry reports drifting, unaided estimates as numbers, not NaN
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos, qos)
        self.create_subscription(SensorCombined, '/fmu/out/sensor_combined', self.on_imu, qos)
        self.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack_v2', self.on_ack, qos)

        os.makedirs(self.p['log_dir'], exist_ok=True)
        fn = os.path.join(self.p['log_dir'], f'teleop_{time.strftime("%Y%m%d_%H%M%S")}.csv')
        self.csv = open(fn, 'w', newline='')
        self.log = csv.writer(self.csv)
        self.log.writerow(['t', 'wall', 'phase', 'px', 'py', 'pz', 'vx', 'vy', 'vz', 'qw', 'qx', 'qy', 'qz',
                           'wx', 'wy', 'wz', 'lx', 'ly', 'rx', 'ry', 'LB', 'xy_mode', 'thr_x', 'thr_y', 'thr_z',
                           'trq_x', 'trq_y', 'trq_z', 'rotor_max_frac', 'dt'])
        self.get_logger().info(f'log {fn} | joystick {self.p["joy_source"]} | tmax {self.p["tmax"]} N')

        self.odom = self.odom_t = None
        self.valid = dict(xy=False, z=False, v_xy=False, v_z=False)
        self.lpos_t = None
        self.v_hp = np.zeros(2)       # leaky-integrated horizontal velocity from the accelerometer
        self.imu_t = None
        self.nav = self.arm = None
        self.phase = 'idle'           # idle -> arming -> ground -> fly -> (failsafe) -> idle
        self.t_phase = self.t0 = time.monotonic()
        self.t_prev = None
        self.start_t = None
        self.touch_t = None
        self.last_cmd = self.last_info = 0.0
        self.yaw_ref = 0.0
        self.p_hold = None
        self.z_arm = 0.0
        self.create_timer(1.0 / self.p['rate_hz'], self.loop)

    # ------------------------------------------------------------------ io
    def on_odom(self, m):
        self.odom, self.odom_t = m, time.monotonic()

    def on_lpos(self, m):
        self.valid = dict(xy=m.xy_valid and not m.dead_reckoning, z=m.z_valid,
                          v_xy=m.v_xy_valid and not m.dead_reckoning, v_z=m.v_z_valid)
        self.lpos_t = time.monotonic()

    def on_imu(self, m):
        if self.odom is None:
            return
        now = time.monotonic()
        dt = min(now - self.imu_t, 0.05) if self.imu_t else 0.0
        self.imu_t = now
        q = ned2enu_q(np.array(self.odom.q, float))
        if not np.all(np.isfinite(q)):
            return
        f_b = ned2enu_p(m.accelerometer_m_s2)            # FRD -> FLU specific force
        a_w = q2R(q) @ f_b - np.array([0.0, 0.0, G])      # world (z up) acceleration
        self.v_hp += (a_w[:2] - self.v_hp / self.p['acc_leak_tau']) * dt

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

    def goto(self, ph, why=''):
        self.get_logger().info(f'{self.phase} -> {ph} {why}')
        self.phase, self.t_phase = ph, time.monotonic()

    def kill(self, why):
        self.get_logger().error(f'KILL: {why}')
        self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, FORCE)
        self.goto('idle', why)

    # ---------------------------------------------------------- control
    def control(self, s, dt, failsafe=False):
        o = self.odom
        p, v = ned2enu_p(o.position), ned2enu_p(o.velocity)
        q, w = ned2enu_q(np.array(o.q, float)), ned2enu_p(o.angular_velocity)
        fresh = self.lpos_t is not None and time.monotonic() - self.lpos_t < 0.5
        ok = {k: fresh and v_ for k, v_ in self.valid.items()}
        if not (np.all(np.isfinite(q)) and np.all(np.isfinite(w)) and ok['v_z'] and math.isfinite(v[2])):
            return None, 'attitude / vertical velocity not valid'
        xy_vel = ok['v_xy'] and bool(np.all(np.isfinite(v[:2])))
        xy_pos = xy_vel and ok['xy'] and bool(np.all(np.isfinite(p[:2])))
        if failsafe:
            s = dict(s, lx=0.0, ly=-self.p['failsafe_sink'] / self.p['vz_max'], rx=0.0, ry=0.0, LB=False)
        # yaw reference follows the stick, kept within 30 deg of the vehicle
        yaw = yaw_of(q)
        yaw_rate = -s['lx'] * math.radians(self.p['yaw_rate_max'])
        self.yaw_ref = yaw + max(-0.17, min(0.17, wrap(self.yaw_ref + yaw_rate * dt - yaw)))
        q_ref = quat_axis((0, 0, 1), self.yaw_ref)
        c, sn = math.cos(self.yaw_ref), math.sin(self.yaw_ref)
        fwd, left = np.array([c, sn, 0.0]), np.array([-sn, c, 0.0])
        v_sp = np.array([0.0, 0.0, s['ly'] * self.p['vz_max']])
        a_ff = np.zeros(3)
        if s['LB']:                         # tilt mode: right stick = roll / pitch
            tm = math.radians(self.p['tilt_max'])
            q_ref = qmul(q_ref, qmul(quat_axis((0, 1, 0), s['ry'] * tm), quat_axis((1, 0, 0), s['rx'] * tm)))
        elif xy_vel:                        # translate, velocity loop
            v_sp += (s['ry'] * fwd - s['rx'] * left) * self.p['v_xy_max']
        else:                               # translate, no horizontal velocity: acceleration
            a_ff = (s['ry'] * fwd - s['rx'] * left) * self.p['a_xy_max']
            a_ff[:2] -= self.p['acc_damp'] * self.v_hp
        v_use = v.copy()
        if not xy_vel:
            v_use[:2] = v_sp[:2]            # no horizontal velocity feedback
        # position hold on the axes PX4 estimates: the held point moves with v_sp and is
        # kept within 0.3 m of the vehicle (no wind-up when a limit or the ground blocks it)
        valid = np.isfinite(p) & np.array([xy_pos, xy_pos, ok['z']])
        p_use = np.where(valid, p, 0.0)
        if self.p_hold is None:
            self.p_hold = p_use.copy()
        self.p_hold = np.where(valid, np.clip(self.p_hold + v_sp * dt, p_use - 0.3, p_use + 0.3), p_use)
        w_ref = q2R(q).T @ np.array([0.0, 0.0, yaw_rate])
        F_b, tau_b = self.ctrl.step(p_use, v_use, q, w, self.p_hold, v_sp, q_ref, w_ref, a_ff, dt)
        return (p, v, q, w, q_ref, F_b, tau_b, 'pos' if xy_pos else 'vel' if xy_vel else 'acc'), None

    # --------------------------------------------------------------- loop
    def loop(self):
        now = time.monotonic()
        dt = now - self.t_prev if self.t_prev else 1.0 / self.p['rate_hz']
        self.t_prev = now
        s = self.pad.read(self.stale)
        armed = self.arm == ARMED
        flying = self.phase in ('ground', 'fly', 'failsafe')

        if s['B'] and (armed or flying):
            self.kill('B pressed')
        if flying and (not armed or self.nav != NAV_OFFBOARD):
            self.get_logger().warn(f'not armed/offboard any more (nav {self.nav}, arm {self.arm})')
            self.goto('idle')
            flying = False

        # START held 1 s with left stick fully down -> arm
        if self.phase == 'idle' and s['ok'] and s['START'] and s['ly'] < -0.8:
            self.start_t = self.start_t or now
            if now - self.start_t > 1.0:
                self.start_t = None
                self.goto('arming')
        elif not s['START']:
            self.start_t = None

        if self.phase in ('idle', 'arming'):
            self.publish(np.zeros(3), np.zeros(3))     # keeps Offboard selectable; motors off
            if self.phase == 'arming':
                if now - self.last_cmd > 0.3:
                    self.last_cmd = now
                    self.cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                    self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                if armed and self.nav == NAV_OFFBOARD:
                    if self.odom_t is None or now - self.odom_t > self.p['odom_timeout']:
                        self.kill('no odometry')
                        return
                    self.z_arm = float(ned2enu_p(self.odom.position)[2]) if math.isfinite(self.odom.position[2]) else 0.0
                    self.yaw_ref = yaw_of(ned2enu_q(np.array(self.odom.q, float)))
                    self.ctrl.reset()
                    self.goto('ground', 'armed: push left stick up to take off')
                elif now - self.t_phase > 3.0:
                    self.get_logger().warn('arming failed (pre-flight checks?)')
                    self.goto('idle')
            if now - self.last_info > 3.0:
                self.last_info = now
                self.get_logger().info(f'[{self.phase}] nav {self.nav} arm {self.arm} pad {"ok" if s["ok"] else "LOST"} '
                                       f'odom {"ok" if self.odom_t and now - self.odom_t < 0.2 else "none"}')
            return

        # ---- armed
        if self.odom_t is None or now - self.odom_t > self.p['odom_timeout']:
            self.kill('odometry stale')
            return
        if dt > 5.0 / self.p['rate_hz']:
            self.kill(f'loop overrun {dt * 1e3:.0f} ms')
            return
        if self.phase == 'ground':
            if not s['ok']:
                self.kill('gamepad lost on the ground')
                return
            self.publish(np.zeros(3), np.zeros(3))     # motors off until the pilot asks
            self.ctrl.reset()
            self.p_hold = None
            self.v_hp[:] = 0.0
            self.yaw_ref = yaw_of(ned2enu_q(np.array(self.odom.q, float)))
            if s['ly'] > 0.3:
                self.goto('fly')
            return
        if self.phase == 'fly' and not s['ok']:
            self.goto('failsafe', 'gamepad lost: level, sinking')
        out, err = self.control(s, dt, failsafe=self.phase == 'failsafe')
        if err:
            self.kill(err)
            return
        p, v, q, w, q_ref, F_b, tau_b, xy_mode = out
        d = abs(float(np.dot(q, q_ref)))
        att_err = math.degrees(2 * math.acos(min(1.0, d)))
        if att_err > self.p['max_att_err_deg']:
            self.kill(f'attitude error {att_err:.0f} deg')
            return
        if float(np.linalg.norm(w)) > self.p['max_rate']:
            self.kill(f'body rate {np.linalg.norm(w):.1f} rad/s')
            return
        if math.isfinite(p[2]) and p[2] - self.z_arm > self.p['fence_up']:
            self.kill(f'height fence {p[2] - self.z_arm:.2f} m')
            return
        f_rot = self.prof['Bpinv_frd'] @ np.concatenate([enu2frd(F_b), enu2frd(tau_b)])
        frac = float(np.max(np.abs(f_rot))) / self.p['tmax']
        thr = np.clip(enu2frd(F_b) / self.p['tmax'] * self.prof['thrust_scale'], -4, 4)
        trq = np.clip(enu2frd(tau_b) / self.p['tmax'] * self.prof['torque_scale'], -4, 4)
        self.publish(thr, trq)
        self.log.writerow([f'{now - self.t0:.4f}', f'{time.time():.3f}', self.phase, *p, *v, *q, *w,
                           s['lx'], s['ly'], s['rx'], s['ry'], int(s['LB']), xy_mode,
                           *thr, *trq, f'{frac:.3f}', f'{dt:.4f}'])
        # touch-down: sinking command, low vertical thrust, no motion
        fz = float((q2R(q) @ F_b)[2])
        # (not the vertical-velocity estimate: without GNSS it drifts once on the ground; 1 s
        #  at < 0.5 g of thrust while commanded down is impossible in the air at these heights)
        sinking = self.phase == 'failsafe' or s['ly'] < -0.5
        still = fz < 0.5 * self.m * G
        self.touch_t = (self.touch_t or now) if (sinking and still) else None
        if self.touch_t and now - self.touch_t > 1.0:
            self.get_logger().info('touch-down: disarm')
            self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, FORCE)
            self.goto('idle', 'landed')
        elif self.phase == 'failsafe' and now - self.t_phase > self.p['failsafe_timeout']:
            self.kill('failsafe timeout')

    def close(self):
        self.csv.close()


def main(args=None):
    rclpy.init(args=args)
    n = Teleop()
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
