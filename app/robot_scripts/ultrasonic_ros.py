"""핑키에서 실행하는 ROS2 노드: 초음파 거리 → /ultrasonic (sensor_msgs/Range).

실제 핑키 bringup 에는 초음파 토픽이 없음 (시뮬레이션에만 있었음) → pinkylib.Ultrasonic 으로 읽어서 내보냄.
센서: I2C 버스 1 · 주소 0x08 (ADC 칩, 배터리 프로그램과 같은 칩 → 가끔 읽기가 엇갈릴 수 있어서 3번 읽어 가운데값)
서버(app/ros_bridge.py) 가 받아서: 순찰 다가가기(19단계), 벽에 붙어 맴돌 때 뒤로 빼기(main.py unstick)
실행: ROS_DOMAIN_ID=<로봇> python3 ultrasonic_ros.py
"""  # 모듈 설명 (docstring)

import statistics  # 가운데값

import rclpy  # ROS2 파이썬
from pinkylib import Ultrasonic  # 핑키 초음파 (I2C)
from rclpy.executors import ExternalShutdownException  # pkill -INT 로 끌 때 rclpy 가 내는 예외
from rclpy.node import Node  # 노드 기본 클래스
from rclpy.qos import qos_profile_sensor_data  # 센서용 QoS (서버 구독과 같게: BEST_EFFORT)
from sensor_msgs.msg import Range  # 거리 센서 메시지

MIN_RANGE, MAX_RANGE = 0.02, 1.0  # [m] 믿을 수 있는 범위 (pinkylib: ADC/4096 − 0.03 → 최대 약 0.97 m)


class UltrasonicNode(Node):  # 초음파를 읽어서 /ultrasonic 으로 내보내는 노드
    def __init__(self):  # 노드 만들 때 1번
        super().__init__("hotpinky_ultrasonic")  # 노드 이름
        self.declare_parameter("rate", 10.0)  # [Hz] 읽는 주기
        self.declare_parameter("frame_id", "ultrasonic_link")  # 좌표계 이름 (로봇 앞쪽)
        self.frame_id = self.get_parameter("frame_id").value  # 좌표계
        self.sensor = Ultrasonic()  # 센서 준비 (I2C 버스 열기)
        self.pub = self.create_publisher(Range, "/ultrasonic", qos_profile_sensor_data)  # 보낼 토픽
        self.create_timer(1.0 / float(self.get_parameter("rate").value), self.on_timer)  # 주기마다 읽기
        self.get_logger().info("초음파 시작 (/ultrasonic)")  # 로그

    def on_timer(self):  # 주기마다: 3번 읽기 → 가운데값 → 보내기
        vals = [v for v in (self.sensor.get_dist() for _ in range(3)) if v is not None]  # 3번 읽기 (실패한 것은 빼고)
        if not vals:  # 다 실패하면
            return  # 이번은 건너뜀
        d = statistics.median(vals)  # 가운데값 (배터리 읽기와 엇갈린 튀는 값 제거)
        msg = Range()  # 메시지
        msg.header.stamp = self.get_clock().now().to_msg()  # 지금 시각
        msg.header.frame_id = self.frame_id  # 좌표계
        msg.radiation_type = Range.ULTRASOUND  # 초음파
        msg.field_of_view = 0.5  # [rad] 대략 ±15° 원뿔
        msg.min_range, msg.max_range = MIN_RANGE, MAX_RANGE  # 범위
        msg.range = float(d) if MIN_RANGE <= d <= MAX_RANGE else float("inf")  # 범위 밖은 "앞에 없음" (서버가 inf 로 처리)
        self.pub.publish(msg)  # 보내기


def main():  # 실행 시작점
    rclpy.init()  # ROS2 시작
    node = UltrasonicNode()  # 노드
    try:  # Ctrl+C · pkill 까지
        rclpy.spin(node)  # 콜백 돌리기
    except (KeyboardInterrupt, ExternalShutdownException):  # 끔
        pass  # 정상 종료
    finally:  # 끝날 때
        node.sensor.close()  # I2C 닫기
        node.destroy_node()  # 노드 정리
        rclpy.try_shutdown()  # ROS2 종료


if __name__ == "__main__":  # 직접 실행했을 때만
    main()  # 시작
