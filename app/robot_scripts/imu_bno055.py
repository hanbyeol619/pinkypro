"""핑키에서 실행하는 ROS2 노드: IMU (BNO055) → /imu_raw (sensor_msgs/Imu).

제조사 드라이버(pinky_imu_bno055) 대신 쓰는 이유 (Docs/문제해결_1.html):
  제조사 드라이버는 시작할 때 칩에 리셋(SYS_TRIGGER = RST_SYS) 을 보내는데,
  그 뒤로 칩이 I2C 에서 사라짐 (라즈베리파이 I2C 400 kHz + BNO055 클럭 스트레칭 추정).
  → 이 노드는 리셋 없이 "설정 모드 → IMU 모드" 로만 바꿔서 측정.

BNO055 IMU 모드(0x08): 자이로 + 가속도를 칩 안에서 합쳐 방향(쿼터니언) 계산, 자기장은 안 씀 (모터 자기장에 안 흔들림).
실행: ROS_DOMAIN_ID=<로봇> python3 imu_bno055.py   (토픽 이름 · 좌표계는 제조사 드라이버와 같게: imu_raw, imu_link)
"""  # 모듈 설명 (docstring)

import math  # 도(°) → 라디안 변환
import struct  # 바이트 → 숫자 (부호 있는 16비트)
import time  # 기다리기

import rclpy  # ROS2 파이썬
from rclpy.executors import ExternalShutdownException  # pkill -INT 로 끌 때 rclpy 가 내는 예외
from rclpy.node import Node  # 노드 기본 클래스
from sensor_msgs.msg import Imu  # IMU 메시지 (방향 · 각속도 · 가속도)
from smbus2 import SMBus  # I2C 통신 (핑키에 설치돼 있음)

ADDR = 0x28  # BNO055 I2C 주소
REG_CHIP_ID = 0x00  # 칩 ID 레지스터 (정상: 0xA0)
REG_DATA = 0x08  # 측정값 시작 주소 (가속도 → 자기장 → 자이로 → 오일러 → 쿼터니언, 32바이트)
REG_CALIB = 0x35  # 보정 상태 (시스템 · 자이로 · 가속도 · 자기장, 각 0~3)
REG_SYS_STATUS = 0x39  # 시스템 상태 (5 = 합치기 동작 중)
REG_SYS_ERR = 0x3A  # 오류 코드
REG_OPR_MODE = 0x3D  # 동작 모드
REG_PWR_MODE = 0x3E  # 전원 모드
MODE_CONFIG = 0x00  # 설정 모드 (측정 안 함, 설정 바꿀 때)
MODE_IMU = 0x08  # IMU 모드 (자이로 + 가속도 합치기)
PWR_NORMAL = 0x00  # 일반 전원

ACC_LSB = 100.0  # 가속도: 100 LSB = 1 m/s² (기본 단위 설정)
GYRO_LSB = 16.0  # 자이로: 16 LSB = 1 °/s
QUAT_LSB = 16384.0  # 쿼터니언: 2^14 LSB = 1


class ImuNode(Node):  # BNO055 를 읽어서 /imu_raw 로 내보내는 노드
    def __init__(self):  # 노드 만들 때 1번
        super().__init__("hotpinky_imu_bno055")  # 노드 이름
        self.declare_parameter("bus", 0)  # I2C 버스 번호 (/dev/i2c-0)
        self.declare_parameter("rate", 50.0)  # [Hz] 읽는 주기 (칩 내부 합치기는 100 Hz)
        self.declare_parameter("frame_id", "imu_link")  # 좌표계 이름 (URDF 에 있음: base_link 에서 뒤 4.4 cm, 위 5.25 cm)
        self.declare_parameter("yaw_scale", 1.0)  # 방향(yaw) 변화에 곱할 배율 (로봇마다 회전 테스트로 맞춤, robot_calib.json 의 imu_yaw_scale)
        self.yaw_scale = float(self.get_parameter("yaw_scale").value)  # 배율 (1.0 = 그대로)
        self.yaw_raw = None  # 지난번 칩 방향 [rad] (한 바퀴 넘어갈 때 이어 붙이기용)
        self.yaw_sum = 0.0  # 시작부터 돈 각도 (칩 값, 이어 붙임) [rad]
        self.frame_id = self.get_parameter("frame_id").value  # 좌표계 이름
        self.bus = SMBus(int(self.get_parameter("bus").value))  # I2C 버스 열기
        self.pub = self.create_publisher(Imu, "imu_raw", 10)  # 보낼 토픽 (제조사 드라이버와 같은 이름)
        self.errors = 0  # 연속 읽기 실패 수
        self.count = 0  # 보낸 메시지 수 (상태 로그용)
        self.setup()  # 칩을 측정 모드로
        self.create_timer(1.0 / float(self.get_parameter("rate").value), self.on_timer)  # 주기마다 읽기
        self.create_timer(10.0, self.on_status)  # 10초마다 상태 로그

    def setup(self):  # 리셋 없이 측정 모드로 바꾸기
        for _ in range(20):  # 칩이 대답할 때까지 최대 약 2초
            try:  # 읽기 실패 대비
                if self.bus.read_byte_data(ADDR, REG_CHIP_ID) == 0xA0:  # BNO055 맞으면
                    break  # 다음
            except OSError:  # 아직 대답 없음
                pass  # 다시
            time.sleep(0.1)  # 기다림
        else:  # 2초 동안 대답이 없으면
            raise RuntimeError("BNO055 가 응답하지 않아요 (I2C 0x28). 핑키 전원을 껐다 켜 보세요.")  # 중단
        self.bus.write_byte_data(ADDR, REG_OPR_MODE, MODE_CONFIG)  # 설정 모드 (모드를 바꾸려면 먼저 설정 모드로)
        time.sleep(0.03)  # 모드 전환 시간 (데이터시트: 19 ms 이상)
        self.bus.write_byte_data(ADDR, REG_PWR_MODE, PWR_NORMAL)  # 일반 전원
        time.sleep(0.01)  # 잠깐
        self.bus.write_byte_data(ADDR, REG_OPR_MODE, MODE_IMU)  # IMU 모드 (리셋은 안 보냄!)
        for _ in range(30):  # 합치기가 시작될 때까지 최대 약 3초
            time.sleep(0.1)  # 기다림
            if self.bus.read_byte_data(ADDR, REG_SYS_STATUS) == 0x05:  # 5 = 합치기 동작 중
                break  # 준비 완료
        else:  # 3초가 지나도 안 되면
            raise RuntimeError("BNO055 가 IMU 모드로 안 바뀌어요 (상태 %#x)" % self.bus.read_byte_data(ADDR, REG_SYS_STATUS))  # 중단
        self.get_logger().info(f"BNO055 IMU 모드 시작 (리셋 없이, yaw 배율 {getattr(self, 'yaw_scale', 1.0)})")  # 로그

    def on_timer(self):  # 주기마다: 측정값 읽기 → 메시지 보내기
        try:  # I2C 읽기 실패 대비
            raw = bytes(self.bus.read_i2c_block_data(ADDR, REG_DATA, 32))  # 0x08 부터 32바이트 한 번에 (값이 같은 순간의 것)
        except OSError as e:  # 읽기 실패
            self.errors += 1  # 실패 수
            if self.errors in (1, 10, 100):  # 로그가 너무 많지 않게
                self.get_logger().warning(f"I2C 읽기 실패 {self.errors}번째: {e}")  # 로그
            return  # 이번 주기는 건너뜀
        self.errors = 0  # 성공하면 초기화
        v = struct.unpack("<16h", raw)  # 부호 있는 16비트 16개 (작은 쪽 바이트가 먼저: little-endian)
        msg = Imu()  # 메시지
        msg.header.stamp = self.get_clock().now().to_msg()  # 지금 시각
        msg.header.frame_id = self.frame_id  # 좌표계
        msg.linear_acceleration.x = v[0] / ACC_LSB  # 가속도 x [m/s²] (0x08) — 중력 포함 (ROS 규칙)
        msg.linear_acceleration.y = v[1] / ACC_LSB  # 가속도 y
        msg.linear_acceleration.z = v[2] / ACC_LSB  # 가속도 z (평평하면 약 +9.8)
        # v[3:6] = 자기장 (0x0E, IMU 모드에서는 안 씀)
        msg.angular_velocity.x = math.radians(v[6] / GYRO_LSB)  # 각속도 x [rad/s] (0x14)
        msg.angular_velocity.y = math.radians(v[7] / GYRO_LSB)  # 각속도 y
        msg.angular_velocity.z = math.radians(v[8] / GYRO_LSB)  # 각속도 z (위에서 볼 때 반시계 +)
        # v[9:12] = 오일러 각 (0x1A, 쿼터니언과 같은 정보라 안 씀)
        qw, qx, qy, qz = (v[12] / QUAT_LSB, v[13] / QUAT_LSB, v[14] / QUAT_LSB, v[15] / QUAT_LSB)  # 칩 방향 쿼터니언 (0x20)
        if self.yaw_scale != 1.0:  # 배율 보정이 있으면: 기울기(roll, pitch) 는 그대로, yaw 만 바꿈
            roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))  # 좌우 기울기
            pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))  # 앞뒤 기울기
            yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))  # 방향 (−π ~ π)
            if self.yaw_raw is not None:  # 지난 값이 있으면
                self.yaw_sum += (yaw - self.yaw_raw + math.pi) % (2 * math.pi) - math.pi  # 이번에 돈 만큼 (−π~π 경계를 넘어도 이어짐)
            else:  # 처음
                self.yaw_sum = yaw  # 시작 방향
            self.yaw_raw = yaw  # 기억
            yaw = self.yaw_sum * self.yaw_scale  # 배율을 곱한 방향
            cr, sr, cp, sp, cy, sy = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2)  # 반각
            qw, qx, qy, qz = cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy  # 다시 쿼터니언 (ZYX)
        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = qw, qx, qy, qz  # 방향
        msg.orientation_covariance[0] = msg.orientation_covariance[4] = msg.orientation_covariance[8] = 0.0025  # 방향 불확실성 (약 3°)²
        msg.angular_velocity_covariance[0] = msg.angular_velocity_covariance[4] = msg.angular_velocity_covariance[8] = 0.0004  # 각속도 불확실성 (약 1 °/s)²
        msg.linear_acceleration_covariance[0] = msg.linear_acceleration_covariance[4] = msg.linear_acceleration_covariance[8] = 0.04  # 가속도 불확실성 (0.2 m/s²)²
        self.pub.publish(msg)  # 보내기
        self.count += 1  # 보낸 수

    def on_status(self):  # 10초마다: 상태 · 보정 로그
        try:  # 읽기 실패 대비
            st = self.bus.read_byte_data(ADDR, REG_SYS_STATUS)  # 시스템 상태
            cal = self.bus.read_byte_data(ADDR, REG_CALIB)  # 보정 상태 (2비트씩: 시스템 · 자이로 · 가속도 · 자기장)
        except OSError:  # 실패
            return  # 다음에
        self.get_logger().info(f"상태 {st:#x} · 보정 sys{cal >> 6 & 3} gyr{cal >> 4 & 3} acc{cal >> 2 & 3} · 보낸 메시지 {self.count}")  # 로그
        if st != 0x05:  # 합치기가 멈췄으면 (전원 흔들림 등)
            self.get_logger().warning("IMU 모드가 풀렸어요 → 다시 설정")  # 로그
            try:  # 다시 설정
                self.setup()  # 리셋 없이 다시 IMU 모드
            except Exception as e:  # 실패
                self.get_logger().error(str(e))  # 로그


def main():  # 실행 시작점
    rclpy.init()  # ROS2 시작
    node = ImuNode()  # 노드 (칩 설정까지)
    try:  # Ctrl+C · pkill 까지
        rclpy.spin(node)  # 콜백 돌리기
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · pkill -INT
        pass  # 정상 종료
    finally:  # 끝날 때
        node.bus.close()  # I2C 닫기
        node.destroy_node()  # 노드 정리
        rclpy.try_shutdown()  # ROS2 종료


if __name__ == "__main__":  # 직접 실행했을 때만
    main()  # 시작
