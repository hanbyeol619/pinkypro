#!/usr/bin/env python3
"""제자리 360° 회전 테스트 (Docs/문제해결_1.html): 오도메트리 · IMU · 라이다(스캔 비교) 각도 비교.
핑키 위에서 실행. 결과는 JSON 한 줄씩 stdout 에.
안전: 시작 전 주변 장애물 거리 확인, 회전 시간 상한, 끝나면/에러 나면 정지."""
import json, math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32

TESTS = [(0.3, +1), (1.0, +1), (0.3, -1)]  # (속도 rad/s, 방향 +1 = 반시계)
MIN_CLEAR = 0.13  # [m] 라이다 기준 이보다 가까운 물체가 있으면 회전 안 함


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def unwrap(prev_raw, raw, acc):
    d = raw - prev_raw
    d = (d + math.pi) % (2 * math.pi) - math.pi
    return acc + d


class T(Node):
    def __init__(self):
        super().__init__("hotpinky_rot_test")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)
        self.create_subscription(Imu, "/imu_raw", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32, "/battery/percent", self.on_bat, 10)
        self.odom_raw = self.odom_acc = None
        self.imu_raw = self.imu_acc = None
        self.gyro_acc = 0.0
        self.gyro_t = None
        self.imu_n = 0
        self.scans = []
        self.bat = None

    def on_odom(self, m):
        y = yaw_of(m.pose.pose.orientation)
        if self.odom_raw is None:
            self.odom_acc = 0.0
        else:
            self.odom_acc = unwrap(self.odom_raw, y, self.odom_acc)
        self.odom_raw = y

    def on_imu(self, m):
        self.imu_n += 1
        y = yaw_of(m.orientation)
        if self.imu_raw is None:
            self.imu_acc = 0.0
        else:
            self.imu_acc = unwrap(self.imu_raw, y, self.imu_acc)
        self.imu_raw = y
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.gyro_t is not None and 0 < t - self.gyro_t < 0.5:
            self.gyro_acc += m.angular_velocity.z * (t - self.gyro_t)
        self.gyro_t = t

    def on_scan(self, m):
        r = np.array(m.ranges, dtype=float)
        r[~np.isfinite(r) | (r < m.range_min) | (r > m.range_max)] = np.nan
        self.scans.append((m.angle_min, m.angle_increment, r))
        self.scans = self.scans[-10:]

    def on_bat(self, m):
        self.bat = float(m.data)

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, w):
        t = Twist()
        t.angular.z = float(w)
        self.pub.publish(t)

    def stop(self):
        for _ in range(5):
            self.pub.publish(Twist())
            self.spin_for(0.05)

    def ref_scan(self):
        self.scans = []
        self.spin_for(1.2)
        rs = [s[2] for s in self.scans[-5:]]
        n = min(len(r) for r in rs)
        return self.scans[-1][0], self.scans[-1][1], np.nanmedian(np.stack([r[:n] for r in rs]), axis=0)


def scan_shift(a, b, inc, max_deg=45):
    """b(φ) ≈ a(φ + δ) 인 δ [rad] 찾기 (원형 이동, 0.25 칸 단위 보간)"""
    n = len(a)
    best = (1e9, 0.0)
    kmax = int(math.radians(max_deg) / inc)
    idx = np.arange(n)
    for k4 in range(-4 * kmax, 4 * kmax + 1):
        k = k4 / 4.0
        sh = np.interp((idx + k) % n, idx, a, period=n)
        d = np.abs(b - sh)
        ok = np.isfinite(d)
        if ok.sum() < n * 0.3:
            continue
        cost = np.nanmedian(d[ok])
        if cost < best[0]:
            best = (cost, k * inc)
    return best[1], best[0]


def main():
    rclpy.init()
    n = T()
    out = lambda **kw: print(json.dumps(kw, ensure_ascii=False), flush=True)
    try:
        n.spin_for(3.0)
        if n.odom_raw is None or not n.scans:
            out(error="odom 또는 scan 이 안 들어옴", odom=n.odom_raw is not None, scans=len(n.scans), imu=n.imu_n)
            return
        out(stage="start", battery=n.bat, imu_msgs=n.imu_n, scan_points=len(n.scans[-1][2]), angle_inc_deg=round(math.degrees(n.scans[-1][1]), 3))
        # 부호 정하기: 작게 0.5 rad 돌려서 스캔 이동 방향 확인 (작은 각도라 오도메트리 오차는 무시할 만함)
        _, inc, a = n.ref_scan()
        if np.nanmin(a) < MIN_CLEAR:
            out(error=f"주변 물체가 너무 가까움 ({np.nanmin(a):.3f} m) → 회전 안 함")
            return
        o0 = n.odom_acc
        t0 = time.monotonic()
        while n.odom_acc - o0 < 0.5 and time.monotonic() - t0 < 6:
            n.drive(0.3); n.spin_for(0.05)
        n.stop(); n.spin_for(1.0)
        _, _, b = n.ref_scan()
        d_small, _ = scan_shift(a, b, inc, max_deg=60)
        th = n.odom_acc - o0
        conv = 1.0 if d_small * th > 0 else -1.0
        out(stage="sign", odom_deg=round(math.degrees(th), 2), scan_deg=round(math.degrees(d_small), 2), conv=conv)
        o0 = n.odom_acc
        t0 = time.monotonic()
        while n.odom_acc - o0 > -th and time.monotonic() - t0 < 6:
            n.drive(-0.3); n.spin_for(0.05)
        n.stop(); n.spin_for(1.0)
        for w, sgn in TESTS:
            _, inc, a = n.ref_scan()
            near = np.nanmin(a)
            if not np.isfinite(near) or near < MIN_CLEAR:
                out(error=f"주변 물체가 너무 가까움 ({near:.3f} m) → 회전 안 함")
                return
            o0, i0, g0 = n.odom_acc, n.imu_acc, n.gyro_acc
            target = 2 * math.pi
            t0 = time.monotonic()
            limit = target / w * 2.5 + 3
            while abs(n.odom_acc - o0) < target:
                if time.monotonic() - t0 > limit:
                    n.stop()
                    out(error="시간 초과 (바퀴가 안 돌거나 막힘)", speed=w, odom_deg=round(math.degrees(n.odom_acc - o0), 1))
                    return
                n.drive(sgn * w)
                n.spin_for(0.05)
            n.stop()
            n.spin_for(1.5)  # 완전히 멈추고 센서 안정
            _, _, b = n.ref_scan()
            d_odom = n.odom_acc - o0
            d_imu = None if i0 is None else n.imu_acc - i0
            d_gyro = n.gyro_acc - g0
            delta, cost = scan_shift(a, b, inc)
            # 실제 회전 = sgn·360° + δ (라이다가 yaw π 로 달려 있어도 회전 크기는 같음, 부호는 아래에서 odom 에 맞춰 판단)
            true = sgn * 2 * math.pi + conv * delta
            out(stage="result", speed=w, direction="CCW" if sgn > 0 else "CW", duration_s=round(time.monotonic() - t0, 1),
                odom_deg=round(math.degrees(d_odom), 2),
                imu_deg=None if d_imu is None else round(math.degrees(d_imu), 2),
                gyro_deg=round(math.degrees(d_gyro), 2),
                scan_residual_deg=round(math.degrees(delta), 2), scan_match_cost_m=round(float(cost), 4),
                lidar_true_deg=round(math.degrees(true), 2),
                odom_err_deg=round(math.degrees(d_odom - true), 2),
                imu_err_deg=None if d_imu is None else round(math.degrees(d_imu - true), 2),
                gyro_err_deg=round(math.degrees(d_gyro - true), 2))
            n.spin_for(1.0)
        out(stage="done", battery=n.bat)
    except Exception as e:
        out(error=repr(e))
    finally:
        n.stop()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
