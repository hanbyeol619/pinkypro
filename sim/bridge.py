#!/usr/bin/env python3
"""공식 pinky_mujoco 브리지를 그대로 실행하되, 촛불 사진만 '스스로 빛나게' 바꿔서 실행

왜: MuJoCo 조명을 받으면 촛불 사진이 어둡고 탁해져서 화재 YOLO 가 잘 못 알아봄.
     재질(material)에 emission=1 을 주면 조명과 상관없이 사진 색 그대로 보임 (실제 불꽃처럼 밝게).
어떻게: 공식 코드는 고치지 않고, 텍스처를 재질로 등록하는 함수(AssetRegistry.geom_attrs)만 감싸서
        이름에 'candle' 이 들어간 텍스처의 재질에만 emission 을 추가한다.
인자는 공식 브리지와 같다 (hotpinky_sim.launch.py 가 넘겨 줌).

19단계: 초음파 센서 추가 (공식 시뮬에는 없음)
  핑키 URDF 의 ultrasonic_link (로봇 앞, 바닥에서 약 3.7 cm) 에서 앞쪽 부채꼴로 레이 여러 개를 쏴서
  가장 가까운 거리를 /ultrasonic (sensor_msgs/Range) 로 라이다와 같은 주기(10 Hz)로 보냄.
  라이다(12.5 cm) 보다 낮아서 촛불 · 쓰러진 사람처럼 낮은 물체도 맞힘. 아무것도 없으면 range = inf.
"""
import math  # 각도 → 방향 벡터

import numpy as np  # 레이 방향 계산
from rclpy.qos import qos_profile_sensor_data  # 센서용 통신 설정 (라이다와 같음)
from sensor_msgs.msg import Range  # 초음파 · 적외선 거리 메시지

from pinky_mujoco import bridge, meshes  # 공식 브리지, 메시 · 텍스처 등록 코드

US_TOPIC = "/ultrasonic"  # 초음파 토픽 이름
US_FRAME = "ultrasonic_link"  # URDF 의 초음파 프레임
US_HALF_FOV = math.radians(15)  # 빔이 퍼지는 각도 절반 (HC-SR04 같은 초음파 ±15°)
US_MIN, US_MAX = 0.02, 2.0  # 잴 수 있는 거리 [m] (2 cm ~ 2 m: 작은 물체는 멀면 반사가 약해서 짧게 잡음)
US_YAWS = np.radians([-15, -10, -5, 0, 5, 10, 15])  # 좌우 레이 각도 (부채꼴)
US_PITCHES = np.radians([0, 5, 10])  # 위아래 레이 각도 (아래로 쏘면 3.7 cm 아래 바닥에 맞아서 수평 ~ 위로만)

original = meshes.AssetRegistry.geom_attrs  # 원래 함수 기억


def glowing_geom_attrs(self, part, *args, **kwargs):  # 원래 함수 + 촛불 재질만 빛나게
    attrs = original(self, part, *args, **kwargs)  # 원래대로 등록
    if "candle" in str(part.get("texture", "")):  # 촛불 사진이면
        for material in self.asset.iter("material"):  # 등록된 재질 중에서
            if material.get("name") == attrs.get("material"):  # 이 판의 재질을 찾아
                material.set("emission", "1")  # 스스로 빛남 → 조명 영향 없이 사진 색 그대로
                material.set("specular", "0")  # 반짝임 없음
    return attrs  # 판 속성 돌려주기


meshes.AssetRegistry.geom_attrs = glowing_geom_attrs  # 바꿔 끼우기 (world.py 도 같은 클래스를 씀)

original_init = bridge.Bridge.__init__  # 원래 노드 만들기 함수
original_advance = bridge.Bridge.advance  # 원래 한 칸 진행 함수


def init_with_ultrasonic(self, physics):  # 원래 노드 + 초음파 발행
    original_init(self, physics)  # 원래대로 (cmd_vel · odom · scan · camera)
    self.us_pub = self.create_publisher(Range, US_TOPIC, qos_profile_sensor_data)  # 초음파 보내기
    self.us_body = physics.model.body(US_FRAME).id  # 초음파 위치 (MuJoCo 몸체 번호)
    yaw, pitch = np.meshgrid(US_YAWS, US_PITCHES)  # 레이 각도 조합 (7 x 3 = 21개)
    self.us_rays = np.column_stack((  # 초음파 프레임 기준 방향 (x 앞, y 왼쪽, z 위)
        (np.cos(pitch) * np.cos(yaw)).ravel(), (np.cos(pitch) * np.sin(yaw)).ravel(), np.sin(pitch).ravel()))  # 단위 벡터들
    self.get_logger().info(f"ultrasonic: {len(self.us_rays)} rays ±{math.degrees(US_HALF_FOV):.0f}° on {US_TOPIC}")  # 안내


def ultrasonic_range(self) -> float:  # 가장 가까운 거리 [m] (없으면 inf)
    physics = self.physics  # 물리
    pos = physics.data.xpos[self.us_body]  # 초음파 위치 (월드 좌표)
    rot = physics.data.xmat[self.us_body].reshape(3, 3)  # 초음파 방향 (회전 행렬)
    rays = np.ascontiguousarray(self.us_rays @ rot.T)  # 월드 기준 레이 방향
    dist = np.empty(len(rays))  # 거리 결과
    geoms = np.empty(len(rays), dtype=np.int32)  # 맞은 물체 번호
    physics.mj.mj_multiRay(physics.model, physics.data, pos, rays.ravel(), physics.ray_group, True, -1,  # 라이다와 같은 물체 그룹 (벽 · 촛불 · 인형, 로봇 자신은 뺌)
                           geoms, dist, None, len(rays), US_MAX)  # 한 번에 쏘기
    hit = dist[(dist >= US_MIN) & (dist <= US_MAX)]  # 범위 안 값만
    return float(hit.min()) if hit.size else math.inf  # 가장 가까운 것 (초음파는 처음 돌아온 메아리를 잼)


def advance_with_ultrasonic(self):  # 원래 한 칸 + 라이다를 보낼 때 초음파도 보냄
    original_advance(self)  # 원래대로 (라이다를 보낼 차례면 그 안에서 mj_forward 가 이미 됨)
    if self.tick % self.scan_ticks == 0:  # 라이다와 같은 주기 (10 Hz)
        msg = Range()  # 메시지
        msg.header.stamp, msg.header.frame_id = bridge.stamp(self.physics.data.time), US_FRAME  # 시각 · 프레임
        msg.radiation_type = Range.ULTRASOUND  # 초음파
        msg.field_of_view = 2 * US_HALF_FOV  # 빔 각도 전체 [rad]
        msg.min_range, msg.max_range = US_MIN, US_MAX  # 잴 수 있는 범위
        msg.range = ultrasonic_range(self)  # 거리 (없으면 inf)
        self.us_pub.publish(msg)  # 보내기


bridge.Bridge.__init__ = init_with_ultrasonic  # 바꿔 끼우기
bridge.Bridge.advance = advance_with_ultrasonic  # 바꿔 끼우기

if __name__ == "__main__":
    bridge.main()  # 공식 브리지 실행
