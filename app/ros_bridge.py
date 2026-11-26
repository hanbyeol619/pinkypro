import math  # atan2: 쿼터니언 → 방향 각도
from collections import deque  # 18단계: 최근 위치 기록 (오래된 것은 자동으로 버림)
import threading  # 스레드(동시에 도는 작업 흐름)와 Lock(자물쇠)
import time  # time.monotonic(): 경과 시간 측정용 시계 (프레임 신선도 검사)

import cv2  # OpenCV: 이미지 크기 조절, JPEG 압축
import numpy as np  # 숫자 배열 계산 (라이다 거리 → 점 좌표)
import rclpy  # ROS2 파이썬 클라이언트 라이브러리
from cv_bridge import CvBridge  # ROS 이미지 메시지 ↔ OpenCV 배열 변환기
from rclpy.executors import SingleThreadedExecutor  # 콜백을 실행해 주는 ROS 실행기
from rclpy.node import Node  # 모든 ROS2 노드의 부모 클래스
from rclpy.action import ActionClient  # 액션(오래 걸리는 요청: 보내고 → 진행 상황 → 결과) 보내는 쪽
from action_msgs.msg import GoalStatus  # 액션 결과 상태 번호 (성공 · 취소 · 실패)
from nav2_msgs.action import NavigateToPose  # Nav2 "여기로 가" 액션 타입
from rclpy.qos import qos_profile_sensor_data  # 센서용 통신 설정 (최신 데이터 우선, 늦은 건 버림)
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # 지도용 통신 설정 (늦게 구독해도 마지막 지도를 받음)
from rclpy.signals import SignalHandlerOptions  # rclpy 가 Ctrl+C 신호를 가로챌지 정하는 옵션
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist  # 위치 + 불확실성 메시지 타입 (/initialpose: AMCL 시작 위치), 속도 명령 메시지 타입 (/cmd_vel: 직진 속도 + 회전 속도)
from nav_msgs.msg import OccupancyGrid, Odometry  # 지도 메시지 타입 (/map), 바퀴 회전으로 계산한 위치 메시지 타입 (/odom)
from tf2_msgs.msg import TFMessage  # 좌표 변환 메시지 타입 (/tf: SLAM 이 보내는 map → odom)
import os  # 19단계: 초음파 토픽 이름 (환경변수)
from sensor_msgs.msg import Image, LaserScan, Range  # 카메라 이미지, 라이다 스캔, 초음파 거리 메시지 타입
from std_msgs.msg import Float32  # 실수 1개 메시지 타입 (/battery/percent)


class CameraBridge(Node):  # 카메라 토픽을 받아 최신 JPEG 1장을 보관하는 ROS2 노드
    def __init__(self, context=None, topic: str = "/camera/image_raw"):  # context: 어느 도메인의 ROS 통신에 붙을지, topic: 구독할 카메라 토픽 이름
        super().__init__("hotpinky119_api_bridge", context=context)  # 노드 이름 (ros2 node list 에 표시), 도메인마다 따로 만듦
        self.cv_bridge = CvBridge()  # 메시지 → OpenCV 배열 변환기
        self.lock = threading.Lock()  # ROS 스레드와 FastAPI 스레드가 동시에 접근하지 못하게 막는 자물쇠
        self.latest_jpeg: bytes | None = None  # 가장 최근 프레임의 JPEG 바이트, 아직 없으면 None
        self.frame_count = 0  # 지금까지 받은 프레임 수 (확인용)
        self.latest_time = 0.0  # 마지막 프레임을 받은 시각 (monotonic 초), 구독 시작 전에 만들어 둠
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)  # 이미지가 올 때마다 on_image 호출
        self.latest_scan: tuple | None = None  # 최신 라이다 스캔 (angle_min, angle_increment, ranges 배열), 아직 없으면 None
        self.scan_time = 0.0  # 마지막 스캔을 받은 시각 (monotonic 초)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)  # 라이다 스캔이 올 때마다 on_scan 호출
        self.pose: tuple | None = None  # 최신 위치 (x [m], y [m], theta [rad]), 아직 없으면 None
        self.pose_time = 0.0  # 마지막 /odom 을 받은 시각 (monotonic 초)
        self.pose_log: deque = deque(maxlen=200)  # 18단계: 최근 /odom 위치 (시각, x, y, theta), 움직이는 중인지 판단용
        self.battery: float | None = None  # 최신 배터리 [%], 아직 없으면 None
        self.battery_time = 0.0  # 마지막 배터리 값을 받은 시각
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)  # 위치가 올 때마다 on_odom 호출 (bringup 이 약 20~50Hz 로 보냄)
        self.filtered_time = 0.0  # 마지막 /odometry/filtered 를 받은 시각 (EKF 가 살아 있는지)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom_filtered, 10)  # 핑키 안의 EKF 결과 (바퀴 + IMU, robot_shell.ekf_start) — 있으면 이걸 씀
        self.create_subscription(Float32, "/battery/percent", self.on_battery, 10)  # 배터리가 올 때마다 on_battery 호출 (5초마다)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)  # 바퀴 속도 명령 보내기 (핑키 bringup 이 받아서 모터 구동)
        self.manual = False  # 수동 조작 On/Off (Off 면 속도 명령을 받지 않음)
        self.cmd = (0.0, 0.0)  # 지금 보낼 (직진 m/s, 회전 rad/s)
        self.cmd_deadline = 0.0  # 이 시각(monotonic) 까지만 cmd 를 보냄 → 지나면 자동 정지 (안전장치)
        self.zero_left = 0  # 정지 명령을 몇 번 더 보낼지 (한 번 놓쳐도 멈추게 여러 번)
        self.create_timer(0.1, self.on_cmd_timer)  # 0.1초마다 속도 명령 보내기 (핑키는 마지막 명령을 계속 따르므로 서버가 직접 관리)
        self.map_msg: OccupancyGrid | None = None  # 최신 지도 (SLAM 을 꺼도 마지막 지도는 남김 → 저장 가능)
        self.map_odom: tuple | None = None  # map → odom 변환 (x, y, theta): odom 원점이 지도의 어디인지 (SLAM 이 계속 보정)
        self.map_odom_time = 0.0  # 마지막 map → odom 을 받은 시각
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # slam_toolbox 와 같은 설정 (마지막 지도를 보관해 두었다가 새 구독자에게도 줌)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)  # 지도가 올 때마다 on_map 호출 (map_update_interval 마다)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 50)  # 좌표 변환이 올 때마다 on_tf 호출 (그중 map → odom 만 사용)
        self.us_range: float | None = None  # 19단계: 최신 초음파 거리 [m] (inf = 앞에 없음), 아직 없으면 None
        self.us_time = 0.0  # 마지막 초음파를 받은 시각
        self.create_subscription(Range, os.environ.get("PINKY_ULTRASONIC_TOPIC", "/ultrasonic"), self.on_ultrasonic, qos_profile_sensor_data)  # 초음파 (시뮬: /ultrasonic, 실물 토픽 이름은 확인 필요)
        self.static_yaw: dict[str, tuple] = {}  # 19단계: 고정 부품 변환 {자식 프레임: (부모 프레임, 돌아간 각도 rad)} → 라이다가 로봇에 몇 도 돌려 달렸는지
        static_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # /tf_static 은 한 번만 보내고 보관 → 늦게 구독해도 받게
        self.create_subscription(TFMessage, "/tf_static", self.on_tf_static, static_qos)  # 부품 위치 (robot_state_publisher 가 URDF 로 보냄)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")  # Nav2(bt_navigator) 에 목표를 보내는 통로
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)  # 17단계: AMCL 에 "로봇이 지금 여기 있어" 알려 주기 (RViz 의 2D Pose Estimate 와 같은 토픽)
        self.points: list[dict] = []  # 17단계: 지도에 찍은 포인트 {"id", "x", "y", "status"} (status: waiting 대기 · going 이동 중 · done 도착 · failed 실패)
        self.point_id = 0  # 포인트 번호 (찍을 때마다 +1, 모두 지우면 0부터)
        self.point_nav_seq: int | None = None  # 지금 이동 중인 포인트를 보낸 목표 번호 (nav_seq 와 같아야 그 포인트의 결과)
        self.create_timer(0.5, self.on_point_timer)  # 0.5초마다: 도착했으면 다음 포인트 보내기
        self.tour_center: tuple | None = None  # 18단계: 출동 기준점 (출동 시작 때 핑키 위치, 반시계 순서의 중심)
        self.tour_angle = 0.0  # 18단계: 방금 고른 포인트의 각도 (기준점에서 본 방향 [rad])
        self.on_point_event = None  # 18단계: 포인트 일이 생기면 부를 함수 (포인트 복사본, "arrived" · "done" · "failed"), 관제 서버가 넣어 줌
        self.home: tuple | None = None  # 19단계: 홈(출발 위치) (x, y, theta) 지도 좌표, 관제 서버가 넣어 줌 (지도에 🏠 표시)
        self.markers: list[dict] = []  # 18단계: 지도에 그릴 발견 지점 {"kind": fire · person, "x", "y", "active"} (관제 서버가 넣어 줌)
        self.nav_goal: tuple | None = None  # 지금 목표 (x, y, theta), 없으면 None
        self.nav_handle = None  # Nav2 가 받아 준 목표의 손잡이 (취소할 때 필요)
        self.nav_state = "idle"  # idle(없음) · sending(보내는 중) · active(가는 중) · succeeded(도착) · aborted(실패) · canceled(취소) · rejected(거절)
        self.nav_remaining: float | None = None  # 남은 거리 [m] (Nav2 진행 상황)
        self.nav_seq = 0  # 목표 번호 (예전 목표의 늦은 결과가 새 목표 상태를 덮지 않게)
        self.frontiers: list[dict] = []  # 마지막으로 찾은 프론티어 (지도 그림에 하늘색 점)

    def on_image(self, msg: Image):  # 콜백: 카메라 메시지 1개가 도착할 때마다 ROS 스레드에서 실행
        frame = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")  # ROS 메시지 → OpenCV 배열 (rgb8 → bgr8 색 순서)
        frame = cv2.resize(frame, (640, 360))  # 1280×720 → 640×360 으로 축소 (전송량 절약)
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])  # JPEG 압축 (품질 70), ok: 성공 여부
        if ok:  # 압축에 성공했으면
            with self.lock:  # 자물쇠를 잡은 동안만
                self.latest_jpeg = buf.tobytes()  # numpy 배열 → bytes 로 바꿔 저장
                self.latest_time = time.monotonic()  # 받은 시각 기록 (신선도 검사용)
                self.frame_count += 1  # 받은 프레임 수 증가

    def get_jpeg(self, max_age: float = 2.0) -> bytes | None:  # FastAPI 쪽에서 최신 프레임을 꺼낼 때 사용, max_age: 허용하는 최대 나이(초)
        with self.lock:  # 쓰는 도중에 읽지 않도록 자물쇠
            if self.latest_jpeg is None or time.monotonic() - self.latest_time > max_age:  # 한 장도 없거나 2초보다 오래된 사진이면
                return None  # "없음" 으로 처리 (카메라 끊김 → 사진 API 503, 영상은 멈춤)
            return self.latest_jpeg  # 신선한 최신 JPEG

    def on_scan(self, msg: LaserScan):  # 콜백: 라이다 스캔 1개가 도착할 때마다 (보통 초당 5~10번)
        ranges = np.array(msg.ranges, dtype=np.float32)  # 각도별 거리 [m] 목록 → numpy 배열
        ranges[(ranges < msg.range_min) | (ranges > msg.range_max)] = np.nan  # 측정 범위 밖(너무 가깝거나 먼 값)은 없음 처리, inf 도 여기서 걸러짐
        with self.lock:  # 자물쇠를 잡은 동안만
            self.latest_scan = (msg.angle_min + self.frame_yaw(msg.header.frame_id), msg.angle_increment, ranges)  # 19단계: 각도 0 = 로봇 앞이 되게 보정해서 저장 (핑키 라이다는 180° 돌려 달려서 원래 0 = 뒤)
            self.scan_time = time.monotonic()  # 받은 시각 기록

    def on_odom(self, msg: Odometry):  # 콜백: 바퀴 오도메트리 1개가 도착할 때마다
        if time.monotonic() - self.filtered_time < 0.5:  # EKF 결과가 들어오고 있으면 (odom TF 도 EKF 가 보냄)
            return  # 그쪽을 씀 (둘이 섞이면 위치가 튐)
        self.set_pose(msg)  # EKF 가 없으면 바퀴 값으로

    def on_odom_filtered(self, msg: Odometry):  # 콜백: EKF 결과 1개가 도착할 때마다
        self.filtered_time = time.monotonic()  # 받은 시각
        self.set_pose(msg)  # 저장

    def set_pose(self, msg: Odometry):  # 위치 메시지 → self.pose (바퀴 /odom 또는 EKF /odometry/filtered)
        p = msg.pose.pose.position  # 위치 (x, y, z) [m]
        q = msg.pose.pose.orientation  # 방향 (쿼터니언 x, y, z, w)
        theta = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))  # 쿼터니언 → 바닥 위 회전 각도 [rad] (yaw)
        with self.lock:  # 자물쇠
            self.pose = (p.x, p.y, theta)  # 저장
            self.pose_time = time.monotonic()  # 받은 시각
            self.pose_log.append((self.pose_time, p.x, p.y, theta))  # 18단계: 기록

    def on_battery(self, msg: Float32):  # 콜백: 배터리 값이 도착할 때마다
        with self.lock:  # 자물쇠
            self.battery = min(max(float(msg.data), 0.0), 100.0)  # 0~100 사이로 잘라서 저장 (센서 오차로 100 을 넘을 수 있음)
            self.battery_time = time.monotonic()  # 받은 시각

    def on_cmd_timer(self):  # 0.1초마다: 유효한 명령이면 보내고, 시간이 지났으면 정지 명령
        with self.lock:  # 자물쇠
            if time.monotonic() < self.cmd_deadline:  # 아직 유효한 명령이면 (대시보드가 0.15초마다 갱신)
                lin, ang = self.cmd  # 보낼 속도
                self.zero_left = 3  # 나중에 멈출 때 정지 명령 3번
            elif self.zero_left > 0:  # 명령이 끊겼고 정지 명령이 남아 있으면 (키를 뗐거나 브라우저 · 네트워크가 끊김)
                lin, ang = 0.0, 0.0  # 정지
                self.zero_left -= 1  # 1번 보냄
            else:  # 보낼 것 없음
                return  # 아무것도 안 보냄 (다른 프로그램의 /cmd_vel 을 방해하지 않게)
        msg = Twist()  # 속도 메시지
        msg.linear.x = lin  # 앞(+) / 뒤(-) 속도 [m/s]
        msg.angular.z = ang  # 왼쪽(+) / 오른쪽(-) 회전 속도 [rad/s]
        self.cmd_pub.publish(msg)  # 보내기

    def set_manual(self, enabled: bool):  # 수동 조작 켜기 / 끄기
        with self.lock:  # 자물쇠
            self.manual = enabled  # 저장
        if enabled:  # 켜면
            self.nav_cancel()  # Nav2 목표 취소 (수동 명령과 Nav2 명령이 /cmd_vel 에서 싸우지 않게)
        else:  # 끄면
            self.stop()  # 바로 정지

    def drive(self, linear: float, angular: float, hold: float = 0.5) -> tuple:  # 속도 명령 (hold 초 동안만 유효) → 실제로 쓴 값
        linear = max(-0.2, min(0.2, linear))  # 직진 속도 제한 ±0.2 m/s (작은 로봇이라 안전하게)
        angular = max(-1.5, min(1.5, angular))  # 회전 속도 제한 ±1.5 rad/s
        with self.lock:  # 자물쇠
            if not self.manual:  # 수동 조작이 꺼져 있으면
                raise RuntimeError("수동 조작이 Off 입니다.")  # 거부
            self.cmd = (linear, angular)  # 저장 (타이머가 보냄)
            self.cmd_deadline = time.monotonic() + hold  # 0.5초 안에 새 명령이 없으면 자동 정지
        return linear, angular  # 제한 적용된 값

    def auto_drive(self, linear: float, angular: float, hold: float = 0.5):  # 자율 기능용 속도 명령 (수동 조작 스위치와 상관없이, hold 초 동안만 유효)
        with self.lock:  # 자물쇠
            self.cmd = (max(-0.15, min(0.15, linear)), max(-1.0, min(1.0, angular)))  # 제한 (자율이라 수동보다 느리게)
            self.cmd_deadline = time.monotonic() + hold  # 새 명령이 끊기면 자동 정지 (안전장치는 수동과 같음)

    def stop(self):  # 즉시 정지 (수동 조작 On/Off 상관없이)
        with self.lock:  # 자물쇠
            self.cmd = (0.0, 0.0)  # 속도 0
            self.cmd_deadline = 0.0  # 유효 시간 끝
            self.zero_left = 3  # 정지 명령 3번 (타이머가 이어서 보냄)
        self.cmd_pub.publish(Twist())  # 지금 바로 한 번 (Twist() 는 모든 값이 0)

    def get_live(self) -> dict:  # 상태 카드용 실시간 값 (오래된 값은 None)
        now = time.monotonic()  # 지금 시각
        with self.lock:  # 자물쇠
            return {  # 결과 dict
                "pose": self.pose if now - self.pose_time < 3.0 else None,  # 3초 안에 받은 위치만
                "battery": self.battery if now - self.battery_time < 15.0 else None,  # 배터리는 5초마다 오니까 15초까지 인정
                "alive": now - max(self.pose_time, self.scan_time) < 3.0,  # 위치나 라이다가 3초 안에 왔으면 "연결됨"
            }  # 결과 끝

    def moved_recently(self, window: float = 1.0, max_turn: float = 0.15, max_move: float = 0.25) -> bool:  # 18단계: 최근 window 초 동안 max_turn [rad] 넘게 돌았거나 max_move [m] 넘게 움직였는지
        now = time.monotonic()  # 지금
        with self.lock:  # 자물쇠
            recent = [q for q in self.pose_log if now - q[0] <= window]  # 최근 기록만
        if len(recent) < 2:  # 기록이 거의 없으면 (odom 이 안 옴)
            return False  # 판단 못 함 → 움직이지 않은 것으로
        turn = max(abs((q[3] - recent[-1][3] + math.pi) % (2 * math.pi) - math.pi) for q in recent)  # 지금 방향과 가장 많이 다른 각도
        move = max(math.dist(q[1:3], recent[-1][1:3]) for q in recent)  # 지금 자리와 가장 먼 거리
        return turn > max_turn or move > max_move  # 많이 움직였으면 True

    def spinning_in_place(self, window: float = 5.0, min_turn: float = math.pi, max_move: float = 0.05) -> bool:  # 최근 window 초 동안 제자리에서 맴돌았는지 (합친 회전 > min_turn, 움직인 거리 < max_move)
        now = time.monotonic()  # 지금
        with self.lock:  # 자물쇠
            recent = [q for q in self.pose_log if now - q[0] <= window]  # 최근 기록만
        if len(recent) < 5 or recent[-1][0] - recent[0][0] < window * 0.8:  # 기록이 모자라면 (막 시작함)
            return False  # 판단 안 함
        turn = sum(abs((b[3] - a[3] + math.pi) % (2 * math.pi) - math.pi) for a, b in zip(recent, recent[1:]))  # 돈 각도를 다 더함 (왔다 갔다도 포함)
        move = max(math.dist(q[1:3], recent[-1][1:3]) for q in recent)  # 지금 자리와 가장 먼 거리
        return turn > min_turn and move < max_move  # 많이 돌았는데 거의 제자리면 True

    def min_range(self, bearing: float, half_width: float, max_age: float = 1.0) -> float | None:  # bearing 방향 ±half_width 안에서 가장 가까운 라이다 거리 [m] (뒤로 빼도 되는지 확인용), 모르면 None
        with self.lock:  # 자물쇠
            if self.latest_scan is None or time.monotonic() - self.scan_time > max_age:  # 없거나 오래됐으면
                return None  # 모름
            angle_min, inc, ranges = self.latest_scan  # 꺼내기
        angles = angle_min + inc * np.arange(len(ranges))  # 각도 목록 (0 = 로봇 앞)
        diff = np.abs((angles - bearing + math.pi) % (2 * math.pi) - math.pi)  # bearing 과의 차이
        near = ranges[(diff <= half_width) & ~np.isnan(ranges)]  # 그 부채꼴의 측정값
        return float(near.min()) if near.size else math.inf  # 가장 가까운 것 (아무것도 없으면 inf)

    def range_at(self, bearing: float, half_width: float = 0.06, max_age: float = 1.0) -> float | None:  # 18단계: 로봇 정면 기준 bearing [rad] 방향의 라이다 거리 [m] (±half_width 안의 가운데값), 모르면 None
        with self.lock:  # 자물쇠
            if self.latest_scan is None or time.monotonic() - self.scan_time > max_age:  # 없거나 오래됐으면
                return None  # 모름
            angle_min, inc, ranges = self.latest_scan  # 꺼내기
        angles = angle_min + inc * np.arange(len(ranges))  # 각도 목록 (0 = 로봇 앞)
        diff = np.abs((angles - bearing + math.pi) % (2 * math.pi) - math.pi)  # bearing 과의 각도 차이 (-π~π 로 감아서)
        near = ranges[(diff <= half_width) & ~np.isnan(ranges)]  # 그 방향 근처의 측정값
        return float(np.median(near)) if near.size else None  # 가운데값 (튀는 값에 강함)

    def get_scan_jpeg(self, max_range: float = 1.1, size: int = 360, max_age: float = 2.0) -> bytes | None:  # 라이다 스캔을 위에서 본 그림(JPEG)으로, 오래됐으면 None, max_range: 가장자리 거리 [m] (100cm 원 + 여유 10cm)
        with self.lock:  # 쓰는 도중에 읽지 않도록
            if self.latest_scan is None or time.monotonic() - self.scan_time > max_age:  # 없거나 2초보다 오래됐으면
                return None  # "없음"
            angle_min, inc, ranges = self.latest_scan  # 꺼내기 (그림은 자물쇠 밖에서 그림)
        img = np.full((size, size, 3), (36, 29, 43), dtype=np.uint8)  # 배경: 대시보드 카메라 배경과 같은 어두운 색 (BGR)
        c = size // 2  # 가운데 = 로봇 위치 (픽셀)
        scale = c / max_range  # 1 m 가 몇 픽셀인지 (1.1 m 가 가장자리)
        for cm in range(20, 101, 20):  # 20, 40, 60, 80, 100 cm 거리 원 (range 의 끝 101 은 포함 안 됨 → 100 까지)
            r = int(cm / 100 * scale)  # cm → m → 픽셀 반지름
            cv2.circle(img, (c, c), r, (90, 70, 100), 1, cv2.LINE_AA)  # 옅은 원
            cv2.putText(img, f"{cm}", (c + 4, c - r + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 130, 170), 1, cv2.LINE_AA)  # 거리 글자 (cm, 원 위쪽 안에 표시)
        angles = angle_min + inc * np.arange(len(ranges))  # 각 거리값의 각도 [rad] (0 = 로봇 앞)
        ok = ~np.isnan(ranges)  # 측정된 값만
        x = ranges[ok] * np.cos(angles[ok])  # 로봇 기준 앞(+) 거리 [m]
        y = ranges[ok] * np.sin(angles[ok])  # 로봇 기준 왼쪽(+) 거리 [m]
        px = (c - y * scale).astype(int)  # 화면 가로: 왼쪽 물체는 화면 왼쪽에
        py = (c - x * scale).astype(int)  # 화면 세로: 앞쪽 물체는 화면 위쪽에
        inside = (px >= 0) & (px < size) & (py >= 0) & (py < size)  # 그림 안에 들어오는 점만
        for u, v in zip(px[inside], py[inside]):  # 점마다
            cv2.circle(img, (int(u), int(v)), 2, (180, 105, 255), -1, cv2.LINE_AA)  # 핫핑크 점 (BGR)
        robot = np.array([[c, c - 10], [c - 7, c + 7], [c + 7, c + 7]], dtype=np.int32)  # 로봇 = 위를 향한 삼각형 (앞 방향 표시)
        cv2.fillPoly(img, [robot], (255, 255, 255), cv2.LINE_AA)  # 흰 삼각형
        ok_enc, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])  # JPEG 압축
        return buf.tobytes() if ok_enc else None  # bytes 로 반환

    def on_map(self, msg: OccupancyGrid):  # 콜백: 지도가 도착할 때마다 (SLAM 이 1초마다 보냄)
        with self.lock:  # 자물쇠
            self.map_msg = msg  # 저장 (그림은 요청이 올 때 그림)

    def on_tf(self, msg: TFMessage):  # 콜백: 좌표 변환 묶음이 도착할 때마다 (odom → base_footprint 등 여러 개가 섞여 옴)
        for t in msg.transforms:  # 변환마다
            if t.header.frame_id == "map" and t.child_frame_id == "odom":  # SLAM 이 보내는 map → odom 만
                q = t.transform.rotation  # 회전 (쿼터니언)
                theta = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))  # 바닥 위 회전 각도 [rad]
                with self.lock:  # 자물쇠
                    self.map_odom = (t.transform.translation.x, t.transform.translation.y, theta)  # 저장
                    self.map_odom_time = time.monotonic()  # 받은 시각

    def on_ultrasonic(self, msg: Range):  # 19단계: 콜백: 초음파 거리 1개
        with self.lock:  # 자물쇠
            self.us_range = msg.range if msg.min_range <= msg.range <= msg.max_range else math.inf  # 범위 밖은 "앞에 없음"
            self.us_time = time.monotonic()  # 받은 시각

    def ultrasonic(self, max_age: float = 0.5) -> float | None:  # 19단계: 최신 초음파 거리 [m] (오래됐거나 없으면 None, 앞에 없으면 inf)
        with self.lock:  # 자물쇠
            if self.us_range is None or time.monotonic() - self.us_time > max_age:  # 없거나 오래됨
                return None  # 모름
            return self.us_range  # 값

    def on_tf_static(self, msg: TFMessage):  # 19단계: 고정 부품 변환 기억 (바닥 위 회전 각도만)
        with self.lock:  # 자물쇠
            for t in msg.transforms:  # 변환마다
                q = t.transform.rotation  # 회전 (쿼터니언)
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))  # 바닥 위 회전 각도 [rad]
                self.static_yaw[t.child_frame_id] = (t.header.frame_id, yaw)  # 저장

    def frame_yaw(self, frame: str) -> float:  # 19단계: 그 프레임이 로봇 몸체(base) 기준 몇 rad 돌아 있는지 (lock 안에서 불러도 됨, 모르면 0)
        total, hops = 0.0, 0  # 합한 각도, 올라간 단계
        while frame in self.static_yaw and frame not in ("base_link", "base_footprint") and hops < 10:  # 몸체까지 부모를 따라 올라감
            frame, yaw = self.static_yaw[frame]  # 부모, 각도
            total += yaw  # 더함
            hops += 1  # 무한 반복 방지
        return total  # 결과 (핑키 rplidar_link → π)

    def clear_map(self):  # 새로 SLAM 을 시작할 때 이전 지도 지우기
        with self.lock:  # 자물쇠
            self.map_msg = None  # 지도 없음
            self.map_odom = None  # 변환 없음

    def get_map_pose(self) -> tuple | None:  # 지도 위 로봇 위치 (x, y, theta) = (map → odom) + (odom → 로봇)
        with self.lock:  # 자물쇠
            if self.map_odom is None or self.pose is None or time.monotonic() - self.map_odom_time > 3.0:  # 둘 중 하나라도 없거나 SLAM 이 멈췄으면
                return None  # 모름
            mx, my, mth = self.map_odom  # odom 원점이 지도의 어디인지
            ox, oy, oth = self.pose  # 로봇이 odom 원점에서 얼마나 움직였는지
        x = mx + ox * math.cos(mth) - oy * math.sin(mth)  # odom 좌표를 mth 만큼 돌리고 mx 만큼 옮김 (2D 회전 + 이동)
        y = my + ox * math.sin(mth) + oy * math.cos(mth)  # 같은 계산 (y)
        theta = math.atan2(math.sin(mth + oth), math.cos(mth + oth))  # 방향 = 두 각도의 합 (-π ~ π 로 정리)
        return x, y, theta  # 지도 좌표 위치

    def map_info(self) -> dict | None:  # 지도 크기 정보 (없으면 None)
        with self.lock:  # 자물쇠
            m = self.map_msg  # 최신 지도
        if m is None:  # 아직 없으면
            return None  # 없음
        i = m.info  # 지도 정보
        return {  # 결과
            "width": i.width, "height": i.height, "resolution": round(i.resolution, 4),  # 칸 수, 한 칸 크기 [m]
            "size_m": [round(i.width * i.resolution, 2), round(i.height * i.resolution, 2)],  # 실제 크기 [m]
            "origin": [round(i.origin.position.x, 3), round(i.origin.position.y, 3)],  # 지도 왼쪽 아래 칸의 좌표 [m]
        }  # 끝

    def get_map_jpeg(self, size: int = 480) -> bytes | None:  # 지도를 그림(JPEG)으로: 벽 핫핑크, 빈 곳 밝게, 모르는 곳 어둡게 + 로봇 위치
        with self.lock:  # 자물쇠
            m = self.map_msg  # 최신 지도
        if m is None:  # 아직 없으면
            return None  # 없음
        w, h, res = m.info.width, m.info.height, m.info.resolution  # 칸 수, 한 칸 크기
        ox, oy = m.info.origin.position.x, m.info.origin.position.y  # 왼쪽 아래 칸의 지도 좌표
        grid = np.array(m.data, dtype=np.int8).reshape(h, w)  # 1줄 목록 → 2차원 (행 = y, 열 = x), 값: -1 모름, 0 빈 곳 ~ 100 벽
        img = np.full((h, w, 3), (43, 29, 36), np.uint8)  # 모르는 곳: 대시보드 배경색 (BGR)
        img[(grid >= 0) & (grid < 25)] = (245, 238, 250)  # 빈 곳: 밝은 색
        img[grid >= 65] = (180, 105, 255)  # 벽 · 장애물: 핫핑크
        img = np.flipud(img).copy()  # 지도는 0행이 아래(y 작은 쪽) → 그림은 0행이 위라서 위아래 뒤집기
        scale = size / max(w, h)  # 긴 쪽이 size 픽셀이 되게
        img = cv2.resize(img, (max(1, int(w * scale)), max(1, int(h * scale))), interpolation=cv2.INTER_NEAREST)  # 칸을 크게 (경계가 흐려지지 않게 nearest)
        canvas = np.full((size, size, 3), (43, 29, 36), np.uint8)  # 정사각형 바탕 (라이다 그림과 같은 모양)
        top, left = (size - img.shape[0]) // 2, (size - img.shape[1]) // 2  # 가운데 놓기
        canvas[top:top + img.shape[0], left:left + img.shape[1]] = img  # 붙이기

        def to_px(x, y):  # 지도 좌표 [m] → 그림 픽셀
            return int(left + (x - ox) / res * scale), int(top + (h - (y - oy) / res) * scale)  # 아래가 y 작은 쪽

        cx, cy = to_px(0.0, 0.0)  # 지도 원점 (0, 0) = odom 원점 = bringup 을 켠 자리 (slam_toolbox 는 처음에 map 을 odom 에 맞춤)
        cv2.drawMarker(canvas, (cx, cy), (120, 200, 80), cv2.MARKER_CROSS, 14, 2)  # 초록 + 표시
        with self.lock:  # 자물쇠
            goal = self.nav_goal if self.nav_state in ("sending", "active") else None  # 가는 중인 목표만
            fronts = list(self.frontiers)  # 프론티어 복사
            markers = list(self.markers)  # 18단계: 발견 지점 복사
            home = self.home  # 19단계: 홈 위치
        if home:  # 19단계: 홈이 정해져 있으면 초록 집 모양 (지붕 삼각형 + 몸통 네모)
            hx, hy = to_px(home[0], home[1])  # 그림 위치
            cv2.rectangle(canvas, (hx - 6, hy - 2), (hx + 6, hy + 8), (90, 190, 90), -1, cv2.LINE_AA)  # 몸통
            cv2.fillPoly(canvas, [np.array([(hx - 9, hy - 1), (hx, hy - 10), (hx + 9, hy - 1)], np.int32)], (90, 190, 90), cv2.LINE_AA)  # 지붕
            cv2.rectangle(canvas, (hx - 2, hy + 2), (hx + 2, hy + 8), (40, 30, 40), -1)  # 문
        for f in fronts:  # 프론티어마다
            cv2.circle(canvas, to_px(f["x"], f["y"]), 4, (230, 200, 60), -1, cv2.LINE_AA)  # 하늘색 점 = 아직 안 가 본 경계
        for mk in markers:  # 18단계: 발견 지점마다 (화재 = 주황 마름모, 요구조자 = 빨강 동그라미 + 흰 십자, 끝난 것은 회색)
            mx, my = to_px(mk["x"], mk["y"])  # 그림 위치
            if mk["kind"] == "fire":  # 화재
                color = (0, 110, 255) if mk["active"] else (150, 150, 150)  # 주황 / 회색
                diamond = np.array([(mx, my - 8), (mx + 7, my), (mx, my + 8), (mx - 7, my)], np.int32)  # 마름모 꼭짓점
                cv2.fillPoly(canvas, [diamond], color, cv2.LINE_AA)  # 채우기
                cv2.polylines(canvas, [diamond], True, (40, 30, 40), 1, cv2.LINE_AA)  # 테두리
            else:  # 요구조자
                color = (60, 60, 230) if mk["active"] else (150, 150, 150)  # 빨강 / 회색
                cv2.circle(canvas, (mx, my), 7, color, -1, cv2.LINE_AA)  # 동그라미
                cv2.line(canvas, (mx - 4, my), (mx + 4, my), (255, 255, 255), 2, cv2.LINE_AA)  # 가로
                cv2.line(canvas, (mx, my - 4), (mx, my + 4), (255, 255, 255), 2, cv2.LINE_AA)  # 세로
        colors = {"waiting": (0, 140, 255), "going": (0, 215, 255), "acting": (220, 90, 200), "done": (90, 190, 90), "failed": (70, 70, 230)}  # 17단계: 포인트 색 (BGR): 대기 주황 · 이동 중 노랑 · 조치 중 보라 · 도착 초록 · 실패 빨강
        for p in self.get_points():  # 찍은 포인트마다
            cx, cy = to_px(p["x"], p["y"])  # 그림 위치
            cv2.circle(canvas, (cx, cy), 9, colors.get(p["status"], (200, 200, 200)), -1, cv2.LINE_AA)  # 색 동그라미
            cv2.putText(canvas, str(p["id"]), (cx - 4 - 4 * (p["id"] >= 10), cy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (40, 30, 40), 1, cv2.LINE_AA)  # 가운데 번호 (두 자리면 왼쪽으로)
        if goal:  # 목표가 있으면
            cv2.drawMarker(canvas, to_px(goal[0], goal[1]), (0, 215, 255), cv2.MARKER_TILTED_CROSS, 14, 2)  # 노란 × = Nav2 목표
        pose = self.get_map_pose()  # 지금 로봇 위치
        if pose:  # 알면
            x, y, th = pose  # 위치 · 방향
            tip = to_px(x + 0.08 * math.cos(th), y + 0.08 * math.sin(th))  # 삼각형 앞 꼭짓점 (8 cm 앞)
            l = to_px(x + 0.05 * math.cos(th + 2.5), y + 0.05 * math.sin(th + 2.5))  # 왼쪽 뒤
            r = to_px(x + 0.05 * math.cos(th - 2.5), y + 0.05 * math.sin(th - 2.5))  # 오른쪽 뒤
            cv2.fillPoly(canvas, [np.array([tip, l, r], np.int32)], (255, 255, 255), cv2.LINE_AA)  # 흰 삼각형 = 로봇 (뾰족한 쪽이 앞)
        ok, buf = cv2.imencode(".jpg", canvas, [cv2.IMWRITE_JPEG_QUALITY, 90])  # JPEG
        return buf.tobytes() if ok else None  # bytes

    def map_px_to_xy(self, u: float, v: float, size: int = 480) -> tuple | None:  # 17단계: 지도 그림(get_map_jpeg) 의 픽셀 (u, v) → 지도 좌표 (x, y) [m], 지도 밖이면 None
        with self.lock:  # 자물쇠
            m = self.map_msg  # 지금 지도 (그림을 그린 것과 같은 지도)
        if m is None:  # 아직 없으면
            return None  # 모름
        w, h, res = m.info.width, m.info.height, m.info.resolution  # 칸 수, 한 칸 크기
        ox, oy = m.info.origin.position.x, m.info.origin.position.y  # 왼쪽 아래 칸의 지도 좌표
        scale = size / max(w, h)  # get_map_jpeg 와 같은 확대 비율
        top, left = (size - max(1, int(h * scale))) // 2, (size - max(1, int(w * scale))) // 2  # get_map_jpeg 와 같은 가운데 놓기 여백
        cx, cy = (u - left) / scale, (v - top) / scale  # 픽셀 → 칸 단위 (cy 는 그림 위쪽부터)
        if not (0 <= cx < w and 0 <= cy < h):  # 지도 바깥 여백을 눌렀으면
            return None  # 지도 밖
        return ox + cx * res, oy + (h - cy) * res  # to_px 를 거꾸로: 그림은 아래로 갈수록 y 가 작아짐

    def set_initial_pose(self, x: float, y: float, theta: float):  # 17단계: AMCL 시작 위치 보내기 (위치 추정 모드에서 로봇이 어디 있는지 알려 줌)
        msg = PoseWithCovarianceStamped()  # 위치 + 불확실성
        msg.header.frame_id = "map"  # 지도 좌표
        msg.header.stamp = self.get_clock().now().to_msg()  # 지금 시각
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)  # 위치
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)  # 방향 (각도 → 쿼터니언)
        cov = [0.0] * 36  # 6×6 불확실성 표 (x, y, z, 롤, 피치, 요)
        cov[0] = cov[7] = 0.1 ** 2  # x, y 오차 약 10 cm (작은 경기장이라 좁게)
        cov[35] = 0.25 ** 2  # 방향 오차 약 15°
        msg.pose.covariance = cov  # 넣기 → AMCL 이 이 범위 안에 후보(파티클)를 뿌림
        self.init_pub.publish(msg)  # 보내기

    def match_scan(self, near: tuple | None = None, radius: float = 0.6, max_range: float = 2.0) -> dict | None:  # 지금 라이다 스캔이 지도의 어디에서 본 모습인지 찾기 → {"x", "y", "theta", "score"} (지도 · 스캔이 없으면 None), near: 이 근처(반경 radius [m])만 찾기 (None 이면 지도 전체)
        with self.lock:  # 자물쇠
            m, scan, age = self.map_msg, self.latest_scan, time.monotonic() - self.scan_time  # 지도, 최신 스캔, 스캔 나이
        if m is None or scan is None or age > 2.0:  # 지도가 없거나 스캔이 오래됐으면
            return None  # 못 찾음
        a0, da, ranges = scan  # 시작 각도 (0 = 로봇 앞), 각도 간격, 거리들
        ang = a0 + da * np.arange(len(ranges))  # 빔마다 각도
        ok = np.isfinite(ranges) & (ranges > 0.05) & (ranges < max_range)  # 쓸 수 있는 빔 (가까운 벽만: 먼 벽은 각도 오차에 민감)
        if ok.sum() < 30:  # 너무 적으면
            return None  # 못 찾음
        pts = np.stack([ranges[ok] * np.cos(ang[ok]), ranges[ok] * np.sin(ang[ok])], axis=1)  # 로봇 기준 벽 점들 (N, 2) [m]
        pts = pts[:: max(1, len(pts) // 120)]  # 약 120개만 (계산 절약)
        w, h, res = m.info.width, m.info.height, m.info.resolution  # 칸 수, 한 칸 크기
        ox, oy = m.info.origin.position.x, m.info.origin.position.y  # 왼쪽 아래 칸의 좌표
        grid = np.array(m.data, dtype=np.int16).reshape(h, w)  # -1 모름 · 0 빈 곳 · 100 벽
        wall_d = cv2.distanceTransform((grid < 50).astype(np.uint8), cv2.DIST_L2, 5) * res  # 칸마다 가장 가까운 벽까지 거리 [m]
        field = np.exp(-(wall_d / 0.05) ** 2 / 2).astype(np.float32)  # 벽 위 = 1, 5 cm 떨어지면 0.6, 멀면 0 (점수판)
        free_d = cv2.distanceTransform((grid == 0).astype(np.uint8), cv2.DIST_L2, 5) * res  # 빈 곳 안에서 벽 · 모르는 곳까지 거리

        def score(xs, ys, th):  # 후보 위치들 (K,) 과 방향 th 하나 → 후보마다 점수 (스캔 점이 지도 벽에 얹히는 정도, 0 ~ 1)
            c, s = math.cos(th), math.sin(th)  # 회전
            px = xs[:, None] + pts[:, 0] * c - pts[:, 1] * s  # 스캔 점들을 지도 좌표로 (K, N)
            py = ys[:, None] + pts[:, 0] * s + pts[:, 1] * c  # 같은 계산 (y)
            col, row = ((px - ox) / res).astype(int), ((py - oy) / res).astype(int)  # 칸 번호
            inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)  # 지도 안
            val = np.where(inside, field[np.clip(row, 0, h - 1), np.clip(col, 0, w - 1)], 0.0)  # 지도 밖은 0점
            return val.mean(axis=1)  # 평균

        step = 2  # 처음엔 2칸(4 cm) 간격으로
        rows, cols = np.mgrid[0:h:step, 0:w:step]  # 후보 칸들
        keep = free_d[rows, cols] >= 0.06  # 로봇이 설 수 있는 곳만 (벽에서 6 cm 이상)
        xs, ys = ox + (cols[keep] + 0.5) * res, oy + (rows[keep] + 0.5) * res  # 후보 좌표
        if near is not None:  # 근처만 찾기
            close = np.hypot(xs - near[0], ys - near[1]) <= radius  # 반경 안
            xs, ys = xs[close], ys[close]  # 줄임
        if len(xs) == 0:  # 후보가 없으면
            return None  # 못 찾음
        best = (-1.0, 0.0, 0.0, 0.0)  # (점수, x, y, 방향)
        for th in np.radians(np.arange(-180, 180, 3)):  # 1) 거칠게: 방향 3° 간격
            sc = score(xs, ys, th)  # 후보마다 점수
            k = int(np.argmax(sc))  # 가장 높은 곳
            if sc[k] > best[0]:  # 더 좋으면
                best = (float(sc[k]), float(xs[k]), float(ys[k]), float(th))  # 기억
        fx, fy = np.meshgrid(best[1] + np.arange(-0.04, 0.041, 0.01), best[2] + np.arange(-0.04, 0.041, 0.01))  # 2) 촘촘하게: 주변 ±4 cm 를 1 cm 간격
        fx, fy = fx.ravel(), fy.ravel()  # 한 줄로
        for th in best[3] + np.radians(np.arange(-3, 3.01, 0.5)):  # 방향 ±3° 를 0.5° 간격
            sc = score(fx, fy, th)  # 점수
            k = int(np.argmax(sc))  # 가장 높은 곳
            if sc[k] > best[0]:  # 더 좋으면
                best = (float(sc[k]), float(fx[k]), float(fy[k]), float(th))  # 기억
        return {"x": round(best[1], 3), "y": round(best[2], 3), "theta": round(math.atan2(math.sin(best[3]), math.cos(best[3])), 3), "score": round(best[0], 3)}  # 결과

    def get_map_files(self, name: str) -> tuple[bytes, str] | None:  # 지도 저장용 (pgm 바이트, yaml 글자): ROS map_saver 와 같은 형식 → Nav2 에서 그대로 사용
        with self.lock:  # 자물쇠
            m = self.map_msg  # 최신 지도
        if m is None:  # 없으면
            return None  # 없음
        w, h, i = m.info.width, m.info.height, m.info  # 크기, 정보
        grid = np.array(m.data, dtype=np.int8).reshape(h, w)  # 2차원
        pgm = np.full((h, w), 205, np.uint8)  # 모르는 곳: 회색 205
        pgm[(grid >= 0) & (grid <= 25)] = 254  # 빈 곳: 흰색 254
        pgm[grid >= 65] = 0  # 벽: 검정 0
        header = f"P5\n# HotPinky-119 map\n{w} {h}\n255\n".encode()  # PGM 머리말 (P5 = 흑백 바이너리)
        data = header + np.flipud(pgm).tobytes()  # 그림 파일은 위쪽 줄부터 → 뒤집어서 저장
        q = i.origin.orientation  # 원점 방향 (보통 0)
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))  # 각도
        yaml = (  # Nav2 map_server 가 읽는 설정
            f"image: {name}.pgm\n"  # 그림 파일 이름 (같은 폴더)
            f"mode: trinary\n"  # 빈 곳 / 벽 / 모름 3가지
            f"resolution: {i.resolution:.3f}\n"  # 한 칸 크기 [m]
            f"origin: [{i.origin.position.x:.3f}, {i.origin.position.y:.3f}, {yaw:.3f}]\n"  # 왼쪽 아래 칸의 좌표 [m, m, rad]
            f"negate: 0\n"  # 흰색 = 빈 곳
            f"occupied_thresh: 0.65\n"  # 이보다 진하면 벽
            f"free_thresh: 0.25\n"  # 이보다 옅으면 빈 곳
        )  # 끝
        return data, yaml  # 두 파일 내용

    def load_map_file(self, yaml_path) -> dict | None:  # 저장된 지도(pgm + yaml)를 읽어서 "지금 지도"로 바꾸기
        import yaml  # YAML 읽기 (PyYAML, 서버 venv 에 이미 있음)
        conf = yaml.safe_load(yaml_path.read_text())  # 설정: image, resolution, origin, 임계값
        img = cv2.imread(str(yaml_path.parent / conf["image"]), cv2.IMREAD_GRAYSCALE)  # 그림 (yaml 과 같은 폴더)
        if img is None:  # 그림이 없거나 깨졌으면
            raise FileNotFoundError(conf["image"])  # 서버에서 404 로 바꿈
        occ = (255 - img.astype(np.float32)) / 255.0  # 어두울수록 벽일 확률이 큼 (negate: 0 기준, 0~1)
        grid = np.full(img.shape, -1, np.int8)  # 기본: 모름 (-1)
        grid[occ > conf.get("occupied_thresh", 0.65)] = 100  # 진하면 벽
        grid[occ < conf.get("free_thresh", 0.25)] = 0  # 옅으면 빈 곳 (회색 205 는 모름으로 남음)
        grid = np.flipud(grid)  # 그림은 위쪽 줄부터, 지도는 아래(y 작은 쪽)부터 → 뒤집기
        ox, oy, yaw = conf["origin"]  # 왼쪽 아래 칸의 좌표 [m, m, rad]
        msg = OccupancyGrid()  # /map 과 같은 메시지로 만들어서 기존 그리기 코드를 그대로 사용
        msg.header.frame_id = "map"  # 좌표계
        msg.info.resolution = float(conf["resolution"])  # 한 칸 크기 [m]
        msg.info.height, msg.info.width = grid.shape  # 칸 수 (행, 열)
        msg.info.origin.position.x, msg.info.origin.position.y = float(ox), float(oy)  # 원점 위치
        msg.info.origin.orientation.z, msg.info.origin.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)  # 원점 방향 (각도 → 쿼터니언)
        msg.data = grid.flatten().tolist()  # 2차원 → 1줄 목록
        with self.lock:  # 자물쇠
            self.map_msg = msg  # 지금 지도 교체
        return self.map_info()  # 크기 정보

    # ------------------------------------------------------------- 16단계: Nav2 목표 보내기 · 취소 · 상태
    def nav_ready(self) -> bool:  # Nav2 가 목표를 받을 준비가 됐는지 (bt_navigator 액션 서버가 보이는지)
        return self.nav_client.server_is_ready()  # 보이면 True

    def nav_send(self, x: float, y: float, theta: float = 0.0):  # 지도 좌표 (x, y) [m] 로 가라 (theta: 도착 방향 [rad])
        goal = NavigateToPose.Goal()  # 목표 메시지
        goal.pose.header.frame_id = "map"  # SLAM 지도 좌표
        goal.pose.header.stamp = self.get_clock().now().to_msg()  # 지금 시각
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)  # 위치
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)  # 방향 (각도 → 쿼터니언)
        with self.lock:  # 자물쇠
            self.nav_seq += 1  # 새 목표 번호
            seq = self.nav_seq  # 이 목표의 번호 (콜백에서 비교)
            self.nav_goal, self.nav_state, self.nav_remaining, self.nav_handle = (x, y, theta), "sending", None, None  # 상태 초기화
        future = self.nav_client.send_goal_async(goal, feedback_callback=lambda fb: self.on_nav_feedback(seq, fb))  # 보내기 (기다리지 않음, 진행 상황은 콜백으로)
        future.add_done_callback(lambda f: self.on_nav_accepted(seq, f))  # Nav2 가 받아 줬는지 → 콜백

    def on_nav_accepted(self, seq: int, future):  # 콜백: Nav2 가 목표를 받았는지
        handle = future.result()  # 목표 손잡이
        with self.lock:  # 자물쇠
            if seq != self.nav_seq:  # 그 사이 새 목표가 왔으면
                return  # 무시
            if not handle.accepted:  # 거절 (지도 밖 등)
                self.nav_state = "rejected"  # 표시
                return  # 끝
            self.nav_handle, self.nav_state = handle, "active"  # 가는 중
        handle.get_result_async().add_done_callback(lambda f: self.on_nav_result(seq, f))  # 끝나면 → 콜백

    def on_nav_feedback(self, seq: int, fb):  # 콜백: 가는 동안 진행 상황 (약 10번/초)
        with self.lock:  # 자물쇠
            if seq == self.nav_seq:  # 지금 목표의 소식이면
                self.nav_remaining = fb.feedback.distance_remaining  # 남은 거리 [m]

    def on_nav_result(self, seq: int, future):  # 콜백: 목표가 끝남 (도착 · 실패 · 취소)
        status = future.result().status  # 결과 상태 번호
        names = {GoalStatus.STATUS_SUCCEEDED: "succeeded", GoalStatus.STATUS_ABORTED: "aborted", GoalStatus.STATUS_CANCELED: "canceled"}  # 번호 → 글자
        with self.lock:  # 자물쇠
            if seq == self.nav_seq:  # 지금 목표의 결과면
                self.nav_state, self.nav_handle = names.get(status, f"status_{status}"), None  # 저장
                if self.nav_state == "succeeded":  # 도착했으면
                    self.nav_remaining = 0.0  # 남은 거리 0

    def nav_cancel(self):  # 목표 취소 + 바로 정지
        with self.lock:  # 자물쇠
            handle = self.nav_handle  # 지금 목표 손잡이
            self.nav_seq += 1  # 늦게 오는 콜백 무시
            if self.nav_state in ("sending", "active"):  # 가는 중이었으면
                self.nav_state = "canceled"  # 취소 표시
            self.nav_handle = None  # 손잡이 버림
        if handle is not None:  # Nav2 가 받은 목표가 있으면
            handle.cancel_goal_async()  # Nav2 에 취소 요청
        self.stop()  # 속도 0 (Nav2 가 취소를 늦게 처리해도 멈추게)

    # ------------------------------------------------------------- 17단계: 포인트 찍기 / 18단계: 가까운 곳부터 반시계 순서
    def pick_next_point(self, pose) -> dict | None:  # 다음에 갈 포인트 고르기 (lock 안에서 호출)
        waiting = [p for p in self.points if p["status"] == "waiting"]  # 대기 중인 포인트들
        if not waiting:  # 없으면
            self.tour_center = None  # 출동 끝 → 기준점 초기화
            return None  # 갈 곳 없음
        if pose is None:  # 위치를 모르면
            return waiting[0]  # 찍은 순서대로
        if self.tour_center is None:  # 출동 시작
            self.tour_center = (pose[0], pose[1])  # 기준점 = 지금 핑키 위치
            cx, cy = self.tour_center  # 기준점 좌표
            nxt = min(waiting, key=lambda p: math.hypot(p["x"] - cx, p["y"] - cy))  # 가장 가까운 곳부터
        else:  # 출동 중
            cx, cy = self.tour_center  # 기준점 좌표
            nxt = min(  # 반시계로 가장 조금 돌아간 포인트
                waiting,  # 후보
                key=lambda p: (math.atan2(p["y"] - cy, p["x"] - cx) - self.tour_angle) % (2 * math.pi),  # 0 ~ 2π (반시계 = 각도 +)
            )  # min 끝
        self.tour_angle = math.atan2(nxt["y"] - cy, nxt["x"] - cx)  # 방금 고른 포인트의 각도 기억
        return nxt  # 결과

    def add_point(self, x: float, y: float, theta: float | None = None, kind: str | None = None, ref: int | None = None) -> dict:  # 포인트 추가 (보내는 건 on_point_timer 가 차례대로)
        with self.lock:  # 자물쇠
            self.point_id += 1  # 새 번호
            p = {  # 포인트
                "id": self.point_id, "x": round(x, 3), "y": round(y, 3), "status": "waiting",  # 대기 상태로
                "theta": theta,  # 18단계: 도착 방향 [rad] (None 이면 가는 방향 그대로)
                "kind": kind,  # 18단계: 무엇을 보러 가는지 (fire · person, 손으로 찍은 포인트는 None)
                "ref": ref,  # 18단계: 발견 지점 번호 (/fires 의 id, 손으로 찍은 포인트는 None)
                "result": None,  # 18단계: 도착해서 pinky2 카메라로 확인한 것 (["fire"] · ["person"] · [] 등)
                "act_until": None,  # 18단계: 조치(acting)가 끝나는 시각 (monotonic 초), 음성이 끝나야 정해짐
            }  # 포인트 끝
            self.points.append(p)  # 목록 끝에 (가는 순서는 pick_next_point 가 정함)
            return dict(p)  # 복사본

    def finish_point(self, point_id: int, after: float, result: list | None = None):  # 18단계: 조치 중인 포인트를 after 초 뒤에 끝내기 (음성이 끝난 뒤 관제 서버가 부름)
        with self.lock:  # 자물쇠
            for p in self.points:  # 그 포인트 찾기 (그 사이 모두 지우기를 했으면 없음)
                if p["id"] == point_id and p["status"] == "acting":  # 조치 중인 그 포인트
                    p["act_until"] = time.monotonic() + after  # 끝나는 시각
                    p["result"] = result  # 확인한 것

    def busy(self) -> bool:  # 18단계: 아직 남은 포인트가 있는지 (대기 · 이동 중 · 조치 중)
        with self.lock:  # 자물쇠
            return any(p["status"] in ("waiting", "going", "acting") for p in self.points)  # 하나라도 있으면 출동 중

    def get_points(self) -> list[dict]:  # 포인트 목록 (복사본)
        with self.lock:  # 자물쇠
            now = time.monotonic()  # 지금
            out = []  # 결과
            for p in self.points:  # 포인트마다
                q = {k: v for k, v in p.items() if k != "act_until"}  # 복사본 (밖에서 바꿔도 원본은 그대로, 내부 시계 값은 뺌)
                q["act_left"] = max(0, round(p["act_until"] - now)) if p["status"] == "acting" and p["act_until"] is not None else None  # 18단계: 조치 남은 초
                out.append(q)  # 추가
            return out  # 목록

    def clear_points(self):  # 모두 지우기: 목록 비우기 + 가는 중이면 멈춤
        with self.lock:  # 자물쇠
            self.points.clear()  # 비우기
            self.point_id, self.point_nav_seq = 0, None  # 번호도 처음부터
            self.tour_center = None  # 출동 기준점도 초기화
        self.nav_cancel()  # 목표 취소 + 정지

    def remove_points(self, refs: set) -> int:  # 19단계: 발견 지점 번호(ref)가 refs 에 있는 포인트만 지우기 → 지운 개수 (가는 중이었으면 멈추고 다음으로)
        with self.lock:  # 자물쇠
            going = any(p["ref"] in refs and p["status"] == "going" for p in self.points)  # 지울 것 중 지금 가는 중인 게 있는지
        if going:  # 가는 중이었으면 먼저 멈춤 (지운 뒤에 멈추면 그사이 타이머가 보낸 다음 목표까지 취소될 수 있음)
            self.nav_cancel()  # 목표 취소 + 정지 → 그 포인트는 failed 가 되지만 아래에서 지움
        with self.lock:  # 자물쇠
            gone = [p for p in self.points if p["ref"] in refs]  # 지울 포인트들
            self.points = [p for p in self.points if p["ref"] not in refs]  # 나머지만 남김
            if not any(p["status"] in ("waiting", "going", "acting") for p in self.points):  # 남은 일이 없으면
                self.tour_center = None  # 출동 기준점 초기화
        return len(gone)  # 지운 개수

    def on_point_timer(self):  # 0.5초마다: 이동 중 포인트의 결과 확인 → (조치 기다리기) → 다음 대기 포인트 보내기
        pose = self.get_map_pose()  # 지금 로봇 위치 (get_map_pose 도 lock 을 잡으므로 with 밖에서 먼저)
        events = []  # 이번에 생긴 일 (자물쇠를 푼 뒤에 알림: 받는 쪽이 오래 걸려도 ROS 가 안 멈추게)
        nxt = None  # 보낼 포인트
        with self.lock:  # 자물쇠
            nxt = self.step_points(pose, events)  # 상태 바꾸기 + 다음 포인트 고르기
        for p, event in events:  # 생긴 일마다
            if self.on_point_event is not None:  # 받을 함수가 있으면
                self.on_point_event(p, event)  # 알림 (관제 서버가 스레드로 처리)
        if nxt is None:  # 보낼 것 없음
            return  # 끝
        theta = nxt["theta"]  # 18단계: 정해진 도착 방향 (발견한 로봇이 바라보던 방향)
        if theta is None:  # 없으면 (손으로 찍은 포인트)
            theta = math.atan2(nxt["y"] - pose[1], nxt["x"] - pose[0]) if pose else 0.0  # 가는 방향 그대로 도착 (도착해서 쓸데없이 돌지 않게)
        self.nav_send(nxt["x"], nxt["y"], theta)  # 보내기 (nav_seq +1)
        with self.lock:  # 자물쇠
            nxt["status"] = "going"  # 이동 중
            self.point_nav_seq = self.nav_seq  # 이 포인트의 목표 번호 기억

    def step_points(self, pose, events: list) -> dict | None:  # on_point_timer 의 몸통 (lock 안에서 호출) → 이제 보낼 포인트 (없으면 None)
        cur = next((p for p in self.points if p["status"] == "going"), None)  # 지금 가는 포인트
        if cur is not None:  # 가는 중인 포인트가 있으면
            if self.nav_seq != self.point_nav_seq:  # 그 사이 다른 목표 · 취소가 있었으면 (수동 조작 켜기, 취소 버튼 등)
                cur["status"] = "failed"  # 이 포인트는 못 감
                events.append((dict(cur), "failed"))  # 알림
            elif self.nav_state == "succeeded":  # 도착
                cur["status"] = "acting" if self.on_point_event is not None else "done"  # 18단계: 받을 함수가 있으면 조치 시작 (확인 → 음성 → 30초), 없으면 바로 완료
                events.append((dict(cur), "arrived" if cur["status"] == "acting" else "done"))  # 알림
            elif self.nav_state in ("sending", "active"):  # 아직 가는 중
                return None  # 기다림
            else:  # aborted · rejected · canceled 등
                cur["status"] = "failed"  # 실패
                events.append((dict(cur), "failed"))  # 알림
        act = next((p for p in self.points if p["status"] == "acting"), None)  # 18단계: 조치 중인 포인트
        if act is not None:  # 있으면
            if act["act_until"] is None or time.monotonic() < act["act_until"]:  # 음성이 아직 안 끝났거나 30초가 안 지났으면
                return None  # 그 자리에서 기다림
            act["status"] = "done"  # 조치 끝
            events.append((dict(act), "done"))  # 알림
        if self.manual or not self.nav_ready():  # 수동 조작 중이거나 (두 명령이 /cmd_vel 에서 싸움) Nav2 가 꺼져 있으면
            return None  # 보내지 않음 (고르기 전에 확인: 고르면 tour_angle 이 바뀌니까)
        nxt = self.pick_next_point(pose)  # 다음 포인트 (가까운 곳부터 → 반시계)
        if nxt is not None:  # 보낼 게 있으면
            nxt["status"] = "going"  # 이동 중 (nav_send 는 lock 밖에서, 번호는 아래에서 기억)
        return nxt  # 결과

    def nav_status(self) -> dict:  # 대시보드 · API 용 상태
        with self.lock:  # 자물쇠
            return {  # 결과
                "state": self.nav_state,  # 상태 글자
                "goal": [round(v, 3) for v in self.nav_goal] if self.nav_goal else None,  # 목표 (x, y, theta)
                "distance_remaining": round(self.nav_remaining, 3) if self.nav_remaining is not None else None,  # 남은 거리 [m]
            }  # 끝

    # ------------------------------------------------------------- 16단계: 자율 탐색 2 (프론티어 찾기)
    def patrol_points(self, spacing: float = 0.45, clearance: float = 0.17, start: tuple | None = None, body: float = 0.07) -> list[dict]:  # 19단계: 지도 전체 순찰 지점 (빈 곳을 spacing 칸으로 나눠 칸마다 벽에서 가장 먼 곳 1개), start: 로봇 위치 (x, y) → 거기서 걸어갈 수 있는 곳만, body: 지나가려면 벽에서 이만큼은 떨어져야 함 [m]
        with self.lock:  # 자물쇠
            m = self.map_msg  # 최신 지도
        if m is None:  # 지도 없음
            return []  # 없음
        w, h, res = m.info.width, m.info.height, m.info.resolution  # 칸 수, 한 칸 크기
        ox, oy = m.info.origin.position.x, m.info.origin.position.y  # 왼쪽 아래 칸의 좌표
        grid = np.array(m.data, dtype=np.int16).reshape(h, w)  # -1 모름 · 0 빈 곳 · 100 벽
        free = (grid == 0).astype(np.uint8)  # 빈 곳만 1
        dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * res  # 칸마다 가장 가까운 벽 · 모르는 곳까지 거리 [m]
        if start is not None:  # 로봇 위치를 알면: 벽으로 막힌 바깥(지도에 흰색으로 그려진 경기장 밖 등)은 빼기
            n, labels = cv2.connectedComponents((dist >= body).astype(np.uint8))  # 로봇이 지나갈 수 있는 칸들을 이어진 덩어리로 나눔
            rr, cc = np.nonzero(labels)  # 덩어리에 속한 칸들
            if len(rr):  # 있으면
                sc, sr = (start[0] - ox) / res, (start[1] - oy) / res  # 로봇이 있는 칸 (열, 행)
                k = np.argmin((rr - sr) ** 2 + (cc - sc) ** 2)  # 로봇에서 가장 가까운 칸 (로봇이 벽에 붙어 있어도 되게)
                dist[labels != labels[rr[k], cc[k]]] = 0.0  # 로봇이 있는 덩어리가 아니면 못 가는 곳으로
        step = max(1, round(spacing / res))  # 나눌 칸 크기 (칸 수)
        out = []  # 결과
        for r0 in range(0, h, step):  # 세로로 나눔
            for c0 in range(0, w, step):  # 가로로 나눔
                block = dist[r0:r0 + step, c0:c0 + step]  # 한 칸
                r, c = np.unravel_index(np.argmax(block), block.shape)  # 그 안에서 벽에서 가장 먼 곳
                if block[r, c] >= clearance:  # 로봇이 서서 돌 수 있을 만큼 넓으면
                    out.append({"x": round(ox + (c0 + c + 0.5) * res, 3), "y": round(oy + (r0 + r + 0.5) * res, 3), "clear": round(float(block[r, c]), 3)})  # 지도 좌표
        keep = []  # 겹치는 것 빼기: 벽에서 먼(넓은) 곳부터 남기고, 이미 남긴 곳과 spacing 의 0.8 배보다 가까우면 버림 (이웃 칸이 같은 자리를 고르는 경우)
        for q in sorted(out, key=lambda q: -q["clear"]):  # 넓은 곳부터
            if all(math.hypot(q["x"] - k["x"], q["y"] - k["y"]) >= spacing * 0.8 for k in keep):  # 충분히 떨어져 있으면
                keep.append(q)  # 남김
        return keep  # 순찰 지점들

    def patrol_points_cover(self, start: tuple, view: float = 0.8, cover: float = 0.98, clearance: float = 0.15, body: float = 0.07, max_points: int = 15) -> list[dict]:  # 20단계: 순찰 지점을 "보이는 범위" 로 고르기 — 지점에서 view [m] 안에 벽에 안 가리고 보이는 칸들을 세서, 경기장의 cover 비율을 다 볼 때까지 가장 많이 새로 보이는 곳부터 고름 (칸으로 나누는 patrol_points 보다 지점이 적음)
        with self.lock:  # 자물쇠
            m = self.map_msg  # 최신 지도
        if m is None:  # 지도 없음
            return []  # 없음
        w, h, res = m.info.width, m.info.height, m.info.resolution  # 칸 수, 한 칸 크기
        ox, oy = m.info.origin.position.x, m.info.origin.position.y  # 왼쪽 아래 칸의 좌표
        grid = np.array(m.data, dtype=np.int16).reshape(h, w)  # -1 모름 · 0 빈 곳 · 100 벽
        free = grid == 0  # 빈 곳
        dist = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * res  # 칸마다 벽 · 모르는 곳까지 거리 [m]
        n, labels = cv2.connectedComponents((dist >= body).astype(np.uint8))  # 로봇이 지나갈 수 있는 칸들의 덩어리
        rr, cc = np.nonzero(labels)  # 덩어리에 속한 칸들
        if len(rr) == 0:  # 갈 수 있는 곳이 없음
            return []  # 없음
        k = np.argmin((rr - (start[1] - oy) / res) ** 2 + (cc - (start[0] - ox) / res) ** 2)  # 로봇에서 가장 가까운 칸
        reach = labels == labels[rr[k], cc[k]]  # 로봇이 갈 수 있는 칸들
        n2, labels2 = cv2.connectedComponents(free.astype(np.uint8), connectivity=4)  # 빈 곳 덩어리 (벽으로 막힌 바깥은 다른 덩어리)
        arena = labels2 == labels2[rr[k], cc[k]]  # 봐야 할 곳 = 로봇이 있는 경기장 안의 빈 칸 전부
        blocked = ~free  # 시야를 가리는 칸 (벽 · 모르는 곳)
        ang = np.linspace(0, 2 * math.pi, 360, endpoint=False)  # 시선 360개 (1° 간격)
        steps = np.arange(0, view / res, 0.5)  # 시선을 반 칸씩 따라감
        dr, dc = np.outer(np.sin(ang), steps), np.outer(np.cos(ang), steps)  # 시선마다 칸 이동량 (360, S)

        def visible(r0: int, c0: int) -> np.ndarray:  # 그 칸에 서서 보이는 경기장 칸들 (h, w)
            r = np.clip(np.rint(r0 + dr).astype(int), 0, h - 1)  # 시선이 지나는 행
            c = np.clip(np.rint(c0 + dc).astype(int), 0, w - 1)  # 시선이 지나는 열
            seen = np.cumsum(blocked[r, c], axis=1) == 0  # 벽을 만나기 전까지만 보임
            out = np.zeros((h, w), bool)  # 결과
            out[r[seen], c[seen]] = True  # 보이는 칸 표시
            return out & arena  # 경기장 안만

        cand = [(r, c) for r in range(0, h, 3) for c in range(0, w, 3) if reach[r, c] and dist[r, c] >= clearance]  # 설 수 있는 후보 (6 cm 간격, 서서 돌 만큼 넓은 곳)
        if not cand:  # 후보가 없으면
            return []  # 없음
        views = [visible(r, c) for r, c in cand]  # 후보마다 보이는 칸
        total, covered, picked = max(int(arena.sum()), 1), np.zeros((h, w), bool), []  # 봐야 할 칸 수, 이미 본 칸, 고른 지점
        while covered.sum() / total < cover and len(picked) < max_points:  # 다 볼 때까지
            gain = [int((v & ~covered).sum()) + dist[r, c] * 20 for v, (r, c) in zip(views, cand)]  # 새로 보이는 칸 수 (+ 비슷하면 벽에서 먼 곳)
            k = int(np.argmax(gain))  # 가장 많이 새로 보이는 곳
            if (views[k] & ~covered).sum() == 0:  # 더 볼 곳이 없으면
                break  # 끝
            covered |= views[k]  # 본 칸에 더함
            r, c = cand[k]  # 고른 칸
            picked.append({"x": round(ox + (c + 0.5) * res, 3), "y": round(oy + (r + 0.5) * res, 3), "clear": round(float(dist[r, c]), 3)})  # 지도 좌표
        return picked  # 순찰 지점들

    def line_free(self, x0: float, y0: float, x1: float, y1: float, stop_short: float = 0.12) -> bool:  # 21단계: (x0, y0) 에서 (x1, y1) 이 벽에 안 가리고 보이는지 (끝점 stop_short [m] 앞까지만 확인: 물체는 보통 벽에 붙어 있어서). 지도가 없으면 True
        with self.lock:  # 자물쇠
            m = self.map_msg  # 최신 지도
        if m is None:  # 지도 없음
            return True  # 모르면 보인다고 봄
        w, h, res = m.info.width, m.info.height, m.info.resolution  # 칸 수, 한 칸 크기
        ox, oy = m.info.origin.position.x, m.info.origin.position.y  # 왼쪽 아래 칸의 좌표
        length = math.hypot(x1 - x0, y1 - y0) - stop_short  # 확인할 길이
        if length <= 0:  # 아주 가까우면
            return True  # 보임
        s = np.arange(0.0, length, res / 2)  # 반 칸씩
        col = ((x0 + (x1 - x0) * s / (length + stop_short) - ox) / res).astype(int)  # 지나는 열
        row = ((y0 + (y1 - y0) * s / (length + stop_short) - oy) / res).astype(int)  # 지나는 행
        ok = (col >= 0) & (col < w) & (row >= 0) & (row < h)  # 지도 안
        grid = np.array(m.data, dtype=np.int16).reshape(h, w)  # -1 모름 · 0 빈 곳 · 100 벽
        return not bool((grid[row[ok], col[ok]] >= 50).any())  # 벽을 하나도 안 지나면 보임

    def nudge_clear(self, x: float, y: float, clear: float = 0.12, radius: float = 0.30) -> tuple:  # 21단계: (x, y) 가 벽에 너무 가까우면 근처(radius 안)에서 벽과 clear [m] 이상 떨어진 가장 가까운 자리로 옮김 → (x, y) (못 찾으면 그대로)
        with self.lock:  # 자물쇠
            m = self.map_msg  # 최신 지도
        if m is None:  # 지도 없음
            return x, y  # 그대로
        w, h, res = m.info.width, m.info.height, m.info.resolution  # 칸 수, 한 칸 크기
        ox, oy = m.info.origin.position.x, m.info.origin.position.y  # 왼쪽 아래 칸의 좌표
        grid = np.array(m.data, dtype=np.int16).reshape(h, w)  # -1 모름 · 0 빈 곳 · 100 벽
        dist = cv2.distanceTransform((grid == 0).astype(np.uint8), cv2.DIST_L2, 5) * res  # 칸마다 벽 · 모르는 곳까지 거리 [m]
        c0, r0 = int((x - ox) / res), int((y - oy) / res)  # 그 자리의 칸
        if 0 <= r0 < h and 0 <= c0 < w and dist[r0, c0] >= clear:  # 이미 충분히 떨어져 있으면
            return x, y  # 그대로
        rr, cc = np.nonzero(dist >= clear)  # 충분히 떨어진 칸들
        if len(rr) == 0:  # 없으면
            return x, y  # 그대로
        d2 = (rr - r0) ** 2 + (cc - c0) ** 2  # 그 자리에서 거리² (칸)
        k = int(np.argmin(d2))  # 가장 가까운 칸
        if math.sqrt(d2[k]) * res > radius:  # 너무 멀면 (엉뚱한 곳으로 가지 않게)
            return x, y  # 그대로
        return round(ox + (cc[k] + 0.5) * res, 3), round(oy + (rr[k] + 0.5) * res, 3)  # 옮긴 자리

    def find_frontiers(self, min_size_m: float = 0.10, clearance_m: float = 0.10) -> list[dict]:  # 프론티어 = 아는 빈 곳 중 모르는 곳과 맞닿은 칸들의 묶음
        with self.lock:  # 자물쇠
            m = self.map_msg  # 최신 지도
        if m is None:  # 지도가 없으면
            return []  # 없음
        w, h, res = m.info.width, m.info.height, m.info.resolution  # 칸 수, 한 칸 크기
        ox, oy = m.info.origin.position.x, m.info.origin.position.y  # 왼쪽 아래 칸의 좌표
        grid = np.array(m.data, dtype=np.int8).reshape(h, w)  # 2차원 (행 = y)
        occ = grid >= 65  # 벽
        free = ((grid >= 0) & (grid < 25)).astype(np.uint8)  # 빈 곳 (0/1)
        k3 = np.ones((3, 3), np.uint8)  # 3×3 칸 모양 (주변 8칸)
        free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, k3)  # 빈 곳 사이의 1~2칸짜리 구멍 메우기 (라이다 빔 사이 틈 → 가짜 프론티어 방지)
        free = free.astype(bool) & ~occ  # 벽은 다시 빼기
        unknown = (grid < 0) & ~free  # 진짜 모르는 곳
        near_unknown = cv2.dilate(unknown.astype(np.uint8), k3) > 0  # 모르는 곳 바로 옆 칸
        frontier = (free & near_unknown).astype(np.uint8)  # 프론티어 칸
        clear = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 3) * res  # 칸마다 가장 가까운 벽까지 거리 [m]
        safe_y, safe_x = np.nonzero(free & (clear >= clearance_m))  # 로봇이 서도 되는 칸 (벽에서 clearance_m 이상)
        n, labels, stats, cents = cv2.connectedComponentsWithStats(frontier, connectivity=8)  # 붙어 있는 프론티어 칸끼리 묶기
        out = []  # 결과
        for i in range(1, n):  # 묶음마다 (0 은 배경)
            size = int(stats[i, cv2.CC_STAT_AREA])  # 칸 수
            if size * res < min_size_m or len(safe_x) == 0:  # 너무 작으면 (잡음) 또는 설 곳이 없으면
                continue  # 버림
            cx, cy = cents[i]  # 묶음 가운데 (칸 좌표)
            d2 = (safe_x - cx) ** 2 + (safe_y - cy) ** 2  # 설 수 있는 칸까지 거리²
            j = int(np.argmin(d2))  # 가장 가까운 칸
            if d2[j] * res * res > 0.25 ** 2:  # 25 cm 안에 설 곳이 없으면 (벽 틈새 등)
                continue  # 버림
            out.append({"x": round(ox + (safe_x[j] + 0.5) * res, 3), "y": round(oy + (safe_y[j] + 0.5) * res, 3), "size": size})  # 목표 지점 (칸 가운데 좌표 [m])
        with self.lock:  # 자물쇠
            self.frontiers = out  # 그림용으로 저장
        return out  # 결과

    def publisher_counts(self, topics: list[str]) -> dict[str, int]:  # 토픽마다 "보내는 노드가 몇 개인지" 세기 (연결 확인용)
        return {t: self.count_publishers(t) for t in topics}  # {토픽 이름: 발행자 수}, 0 이면 그 토픽을 보내는 노드가 안 보임


def start_bridge(domain_id: int = 0):  # 서버가 시작될 때 로봇마다 호출 (lifespan), domain_id: 그 로봇의 ROS_DOMAIN_ID
    context = rclpy.Context()  # 도메인마다 독립된 ROS 통신 묶음 (한 프로그램에서 여러 도메인 사용 가능)
    rclpy.init(context=context, domain_id=domain_id, signal_handler_options=SignalHandlerOptions.NO)  # 이 도메인으로 ROS2 통신 초기화, Ctrl+C 처리는 uvicorn 에 맡김
    node = CameraBridge(context=context)  # 이 도메인에 노드 생성 → 구독 시작
    node.domain_id = domain_id  # 어느 도메인인지 기억 (연결 확인 API 에서 표시)
    executor = SingleThreadedExecutor(context=context)  # 이 도메인용 콜백 실행기
    executor.add_node(node)  # 실행기에 노드 등록
    node.spin_thread = threading.Thread(target=executor.spin, daemon=True)  # spin 을 돌릴 별도 스레드 (daemon: 서버 종료 시 함께 종료), 종료 때 기다리려고 노드에 보관
    node.spin_thread.start()  # 스레드 시작 → 이제부터 콜백이 실행됨
    return node, executor  # 나중에 쓰고 정리할 수 있게 돌려줌


def stop_bridge(node, executor):  # 서버가 꺼질 때 로봇마다 호출 (lifespan)
    node.nav_cancel()  # Nav2 목표 취소 (서버가 꺼진 뒤 혼자 계속 가지 않게), 안에서 stop() 도 함
    node.stop()  # 로봇 정지 명령 (서버가 꺼져도 마지막 속도로 계속 달리지 않게)
    executor.shutdown()  # 실행기 정지 → spin 루프 종료 요청
    node.spin_thread.join(timeout=5)  # spin 스레드가 실제로 끝날 때까지 기다림 (안 기다리면 종료 시 core dump)
    context = node.context  # 노드가 속한 도메인 통신 (destroy 전에 꺼내 둠)
    node.destroy_node()  # 노드 정리 (구독 해제)
    rclpy.try_shutdown(context=context)  # 이 도메인의 ROS2 통신 종료 (이미 꺼져 있어도 에러 안 남)
