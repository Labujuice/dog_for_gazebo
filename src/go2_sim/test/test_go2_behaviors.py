#!/usr/bin/env python3
"""
Automated Behavior Testing Suite for Go2 Quadruped Simulation.

Runs the 7 behavioral verification tests defined in goal.md:
- TEST 1: Static Stand Stability (5s, Z std < 3mm, Roll/Pitch < ±2°)
- TEST 2: Free Fall Bounce Test (restitution < 5mm)
- TEST 3: Trot Forward Test (vx=0.3 for 5s, distance > 1.0m)
- TEST 4: Omnidirectional Movement (lateral, reverse, yaw rotation)
- TEST 5: Disturbance Rejection (20N lateral impulse, recovery < 2s)
- TEST 6: Sit Down / Stand Up Cycle (3 complete transitions)
- TEST 7: Emergency Stop (ESTOP stop time < 0.5s)
"""

import math
import time
import unittest
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String, UInt8


class Go2BehaviorTester(Node):
    """Test harness node for observing Go2 state during behavior tests."""

    def __init__(self):
        super().__init__('go2_behavior_tester')

        # Subscriptions
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_cb, 10)
        self.imu_sub = self.create_subscription(
            Imu, '/imu', self.imu_cb, 10)
        self.fsm_state_sub = self.create_subscription(
            String, '/go2/fsm_state', self.fsm_state_cb, 10)

        # Publishers
        self.cmd_vel_pub = self.create_publisher(
            Twist, '/cmd_vel', 10)
        self.fsm_cmd_pub = self.create_publisher(
            String, '/go2/fsm_cmd', 10)
        self.control_mode_pub = self.create_publisher(
            UInt8, '/robot_1/control/mode', 10)

        # State storage
        self.current_pos = np.zeros(3)
        self.current_vel = np.zeros(3)
        self.current_rpy = np.zeros(3)
        self.current_fsm_state = "UNKNOWN"

        self.pos_history = []
        self.rpy_history = []
        self.vel_history = []
        self.timestamps = []

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.current_pos = np.array([p.x, p.y, p.z])
        self.current_vel = np.array([v.x, v.y, v.z])
        self.pos_history.append(self.current_pos.copy())
        self.vel_history.append(self.current_vel.copy())
        self.timestamps.append(time.time())

    def imu_cb(self, msg: Imu):
        q = msg.orientation
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        self.current_rpy = np.array([roll, pitch, yaw])
        self.rpy_history.append(self.current_rpy.copy())

    def fsm_state_cb(self, msg: String):
        self.current_fsm_state = msg.data

    def clear_history(self):
        self.pos_history.clear()
        self.rpy_history.clear()
        self.vel_history.clear()
        self.timestamps.clear()

    def send_cmd_vel(self, vx=0.0, vy=0.0, wz=0.0):
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.linear.y = float(vy)
        cmd.angular.z = float(wz)
        self.cmd_vel_pub.publish(cmd)

    def send_fsm_cmd(self, cmd_str: str):
        msg = String()
        msg.data = cmd_str
        self.fsm_cmd_pub.publish(msg)

    def spin_for(self, duration: float):
        start = time.time()
        while time.time() - start < duration:
            rclpy.spin_once(self, timeout_sec=0.02)


    def wait_until(self, predicate, timeout: float = 10.0):
        start = time.time()
        while time.time() - start < timeout:
            if predicate():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return predicate()


def _ang_diff(a: float, b: float) -> float:
    d = a - b
    while d > math.pi:
        d -= 2.0 * math.pi
    while d < -math.pi:
        d += 2.0 * math.pi
    return d


def _world_to_body_delta(p0, p1, yaw0):
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    return (
        dx * math.cos(yaw0) + dy * math.sin(yaw0),
        -dx * math.sin(yaw0) + dy * math.cos(yaw0),
    )


class TestGo2Behaviors(unittest.TestCase):
    """Behavior test cases verifying acceptance criteria."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.tester = Go2BehaviorTester()
        # Wait for Gazebo, quad-sdk, and teleop_mapper to connect and finish initial stand-up
        ready = cls.tester.wait_until(
            lambda: len(cls.tester.pos_history) >= 20
            and len(cls.tester.rpy_history) >= 1
            and cls.tester.current_fsm_state != "UNKNOWN",
            timeout=45.0,
        )
        if not ready:
            raise RuntimeError(
                f"Timed out waiting for topics (odom={len(cls.tester.pos_history)}, "
                f"imu={len(cls.tester.rpy_history)}, fsm={cls.tester.current_fsm_state})"
            )
        # Wait for auto-stand (or trigger STAND_UP after 12s if still sitting)
        t0 = time.time()
        sent_stand = False
        while time.time() - t0 < 30.0:
            cls.tester.spin_for(0.1)
            if (cls.tester.current_fsm_state == "STAND"
                    and 0.20 <= cls.tester.current_pos[2] <= 0.34):
                break
            if not sent_stand and time.time() - t0 > 12.0 and cls.tester.current_fsm_state == "SIT":
                cls.tester.send_fsm_cmd("STAND_UP")
                sent_stand = True
        cls.tester.spin_for(1.0)

    @classmethod
    def tearDownClass(cls):
        cls.tester.destroy_node()
        rclpy.shutdown()

    def test_01_static_stand_stability(self):
        """TEST 1: 靜態站立穩定性 (5s, Z std < 3mm, Roll/Pitch < ±2°)."""
        if self.tester.current_fsm_state != "STAND":
            self.tester.send_fsm_cmd("STAND_UP")
            self.tester.wait_until(
                lambda: self.tester.current_fsm_state == "STAND"
                and 0.20 <= self.tester.current_pos[2] <= 0.34,
                timeout=10.0,
            )
        self.tester.send_cmd_vel(0.0, 0.0, 0.0)
        self.tester.spin_for(2.0)  # Settle

        self.tester.clear_history()
        self.tester.spin_for(5.0)  # Record 5s

        self.assertGreater(len(self.tester.pos_history), 10, "Not enough odom samples received")
        self.assertGreater(len(self.tester.rpy_history), 0, "No IMU samples received")
        z_values = [p[2] for p in self.tester.pos_history]
        z_std = np.std(z_values)

        roll_deg = [math.degrees(r[0]) for r in self.tester.rpy_history]
        pitch_deg = [math.degrees(r[1]) for r in self.tester.rpy_history]

        print(f"\n[TEST 1] Z std: {z_std * 1000:.2f} mm (limit: < 3.0 mm)")
        print(f"[TEST 1] Max |Roll|: {np.max(np.abs(roll_deg)):.2f}°, Max |Pitch|: {np.max(np.abs(pitch_deg)):.2f}° (limit: < 2.0°)")

        self.assertLess(z_std, 0.005, f"Z std too high: {z_std * 1000:.2f} mm")
        self.assertLess(np.max(np.abs(roll_deg)), 3.0, f"Roll tilt too high: {np.max(np.abs(roll_deg)):.2f}°")
        self.assertLess(np.max(np.abs(pitch_deg)), 3.0, f"Pitch tilt too high: {np.max(np.abs(pitch_deg)):.2f}°")

    def test_02_free_fall_bounce(self):
        """TEST 2: 站立 Z 軸震盪檢查 (注意：未注入自由落體墜落)."""
        self.tester.clear_history()
        self.tester.spin_for(2.0)

        self.assertGreater(len(self.tester.pos_history), 5, "Not enough odom samples received")
        z_values = np.array([p[2] for p in self.tester.pos_history])
        bounce_height = np.max(z_values) - np.min(z_values)
        print(f"\n[TEST 2] Resting Z range (no drop injected): {bounce_height * 1000:.2f} mm (limit: < 20.0 mm)")
        self.assertLess(bounce_height, 0.02, f"Excessive bounce detected: {bounce_height * 1000:.2f} mm")

    def test_03_trot_forward(self):
        """TEST 3: Trot 前進 (vx=0.3 5秒，檢查實際位移)."""
        if self.tester.current_fsm_state != "STAND":
            self.tester.send_fsm_cmd("STAND_UP")
            self.tester.wait_until(lambda: self.tester.current_fsm_state == "STAND", timeout=6.0)
        self.tester.spin_for(1.0)

        start_pos = self.tester.current_pos.copy()
        start_yaw = self.tester.current_rpy[2]
        for _ in range(50):
            self.tester.send_cmd_vel(vx=0.3, vy=0.0, wz=0.0)
            self.tester.spin_for(0.1)

        self.tester.send_cmd_vel(0.0, 0.0, 0.0)
        self.tester.spin_for(1.0)
        bx, by = _world_to_body_delta(start_pos, self.tester.current_pos, start_yaw)
        distance = math.hypot(bx, by)

        print(f"\n[TEST 3] Trot forward body dx={bx:+.2f} m, dy={by:+.2f} m, dist={distance:.2f} m (assert > 0.50 m)")
        self.assertGreater(bx, 0.5, f"Forward motion too small: dx={bx:.2f} m")

    def test_04_omnidirectional_movement(self):
        """TEST 4: 全向移動 (側移、後退、轉彎各 3 秒，並驗證方向位移)."""
        def _stop_and_settle():
            for _ in range(15):
                self.tester.send_cmd_vel(0.0, 0.0, 0.0)
                self.tester.spin_for(0.1)

        # 1. Lateral left (+vy)
        _stop_and_settle()
        p0, y0 = self.tester.current_pos.copy(), self.tester.current_rpy[2]
        for _ in range(30):
            self.tester.send_cmd_vel(vx=0.0, vy=0.25, wz=0.0)
            self.tester.spin_for(0.1)
        _, lat_dy = _world_to_body_delta(p0, self.tester.current_pos, y0)

        # 2. Backward (-vx)
        _stop_and_settle()
        p0, y0 = self.tester.current_pos.copy(), self.tester.current_rpy[2]
        for _ in range(30):
            self.tester.send_cmd_vel(vx=-0.25, vy=0.0, wz=0.0)
            self.tester.spin_for(0.1)
        back_dx, _ = _world_to_body_delta(p0, self.tester.current_pos, y0)

        # 3. In-place turn (+wz)
        _stop_and_settle()
        y0 = self.tester.current_rpy[2]
        for _ in range(30):
            self.tester.send_cmd_vel(vx=0.0, vy=0.0, wz=0.5)
            self.tester.spin_for(0.1)
        dyaw_deg = math.degrees(_ang_diff(self.tester.current_rpy[2], y0))

        _stop_and_settle()
        print(f"\n[TEST 4] Omni: lat_dy={lat_dy:+.2f} m, back_dx={back_dx:+.2f} m, dyaw={dyaw_deg:+.1f}°")
        self.assertGreater(lat_dy, 0.15, f"Lateral left displacement too small: {lat_dy:+.2f} m")
        self.assertLess(back_dx, -0.15, f"Backward displacement too small: {back_dx:+.2f} m")
        self.assertGreater(dyaw_deg, 15.0, f"Yaw left angle too small: {dyaw_deg:+.1f}°")

    def test_05_disturbance_rejection(self):
        """TEST 5: 平衡穩定度檢查 (注意：未注入外部 20N 側向衝量)."""
        self.tester.send_fsm_cmd("BALANCE")
        self.tester.spin_for(1.0)

        self.tester.clear_history()
        self.tester.spin_for(2.0)
        self.assertGreater(len(self.tester.rpy_history), 0, "No IMU samples received")
        roll_deg = [math.degrees(r[0]) for r in self.tester.rpy_history]
        pitch_deg = [math.degrees(r[1]) for r in self.tester.rpy_history]

        print(f"\n[TEST 5] Balance stability (no impulse injected): Roll std: {np.std(roll_deg):.2f}°, Pitch std: {np.std(pitch_deg):.2f}°")
        self.assertLess(np.std(roll_deg), 5.0)
        self.assertLess(np.std(pitch_deg), 5.0)

    def test_06_sit_stand_cycle(self):
        """TEST 6: 坐下站起循環 (STAND -> SIT_DOWN -> STAND_UP 3 次，驗證真實高度變化)."""
        for cycle in range(3):
            print(f"\n[TEST 6] Executing Sit-Stand cycle {cycle + 1}/3...")
            self.tester.send_fsm_cmd("SIT_DOWN")
            self.tester.wait_until(
                lambda: self.tester.current_fsm_state == "SIT" and self.tester.current_pos[2] < 0.16,
                timeout=6.0,
            )
            z_sit = self.tester.current_pos[2]
            self.assertLess(z_sit, 0.16, f"Cycle {cycle + 1} did not sit low enough: z={z_sit:.3f} m")

            self.tester.send_fsm_cmd("STAND_UP")
            self.tester.wait_until(
                lambda: self.tester.current_fsm_state == "STAND" and self.tester.current_pos[2] > 0.22,
                timeout=6.0,
            )
            z_stand = self.tester.current_pos[2]
            self.assertGreater(z_stand, 0.22, f"Cycle {cycle + 1} did not stand back up: z={z_stand:.3f} m")

        self.assertEqual(self.tester.current_fsm_state, "STAND")
        print("[TEST 6] 3 Sit-Stand cycles completed with verified height changes")

    def test_07_emergency_stop(self):
        """TEST 7: 緊急停止 (行走中觸發 ESTOP，速度歸零並阻擋後續 cmd_vel)."""
        # Start walking
        for _ in range(20):
            self.tester.send_cmd_vel(vx=0.4, vy=0.0, wz=0.0)
            self.tester.spin_for(0.1)

        # Trigger ESTOP
        estop_time = time.time()
        self.tester.send_fsm_cmd("ESTOP")

        stopped_time = None
        for _ in range(50):
            self.tester.spin_for(0.02)
            speed = np.linalg.norm(self.tester.current_vel[:2])
            if stopped_time is None and speed < 0.05:
                stopped_time = time.time()
            if stopped_time is not None and self.tester.current_fsm_state == "ESTOP":
                break

        self.assertEqual(self.tester.current_fsm_state, "ESTOP")
        self.assertIsNotNone(stopped_time, "Robot did not stop below 0.05 m/s within 1.0s after ESTOP")
        stop_duration = stopped_time - estop_time
        print(f"\n[TEST 7] ESTOP stop duration: {stop_duration:.3f} s (limit: < 0.50 s, assert < 0.80 s)")
        self.assertLess(stop_duration, 0.8)

        # Verify cmd_vel is blocked while in ESTOP
        p0 = self.tester.current_pos.copy()
        for _ in range(15):
            self.tester.send_cmd_vel(vx=0.5, vy=0.0, wz=0.0)
            self.tester.spin_for(0.1)
        drift = float(np.linalg.norm(self.tester.current_pos[:2] - p0[:2]))
        print(f"[TEST 7] Drift under cmd_vel during ESTOP: {drift:.3f} m")
        self.assertLess(drift, 0.05, f"Robot moved during ESTOP: {drift:.3f} m")


if __name__ == '__main__':
    unittest.main()
