from datetime import datetime  # 날짜·시간 타입 (updated_at 에 사용)
from enum import Enum  # 정해진 값만 허용하는 열거형의 기본 클래스

from pydantic import BaseModel, Field  # BaseModel: 데이터 모델의 부모 클래스 / Field: 필드에 규칙·설명 추가


class RobotRole(str, Enum):  # 로봇 역할. str 도 상속해서 JSON 에는 문자열로 나간다
    EXPLORER = "explorer"  # pinky1: 맵을 탐사하며 화재 지점을 찾음
    FIREFIGHTER = "firefighter"  # pinky2: 화재 지점으로 출동해서 불을 끔


class RobotState(str, Enum):  # 로봇의 현재 상태 (아래 값 중 하나만 가능)
    IDLE = "idle"  # 대기 중
    EXPLORING = "exploring"  # 탐색 중
    NAVIGATING = "navigating"  # 목표로 이동 중
    EXTINGUISHING = "extinguishing"  # 화재 지점에서 진화 중 (pinky2)
    STOPPED = "stopped"  # 정지 명령으로 멈춤
    ERROR = "error"  # 오류 발생


class Pose(BaseModel):  # 지도(map) 위에서 로봇의 위치와 방향
    x: float = Field(description="map 좌표 x [m]")  # x 좌표 (미터), 필수 값
    y: float = Field(description="map 좌표 y [m]")  # y 좌표 (미터), 필수 값
    theta: float = Field(description="방향 [rad]")  # 바라보는 방향 (라디안, 0 = x축 방향)


class RobotStatus(BaseModel):  # 로봇 한 대의 상태 전체 (GET /robots 의 응답 항목)
    id: str = Field(examples=["pinky1"])  # 로봇 이름 (ROS2 네임스페이스와 같게: pinky1, pinky2), examples 는 Swagger 예시
    role: RobotRole  # 역할: "explorer" 또는 "firefighter" 만 허용
    connected: bool  # 서버와 연결되어 있는지 (true / false)
    state: RobotState  # 현재 상태: RobotState 값 중 하나
    battery: float | None = Field(default=None, ge=0, le=100, description="배터리 [%], 모르면 null")  # 0~100 사이 숫자 또는 null, 안 주면 None
    pose: Pose | None = None  # 위치 (Pose 모델을 중첩) 또는 null, 안 주면 None
    updated_at: datetime  # 이 상태를 마지막으로 갱신한 시각


class Point(BaseModel):  # 지도 위 점 (물체에는 방향이 없어서 Pose 대신 x, y 만)
    x: float = Field(description="map 좌표 x [m]")  # x 좌표 (미터)
    y: float = Field(description="map 좌표 y [m]")  # y 좌표 (미터)


class FireStatus(str, Enum):  # 화재 지점의 진행 상태 (발견 → 배정 → 진화 중 → 완료 / 실패)
    DETECTED = "detected"  # pinky1 이 발견, 아직 출동 전
    ASSIGNED = "assigned"  # pinky2 출동 배정 (이동 중)
    EXTINGUISHING = "extinguishing"  # pinky2 가 도착해서 진화 중
    EXTINGUISHED = "extinguished"  # 진화 완료
    FAILED = "failed"  # 진화 실패 (도착 못 함 등)


class IncidentKind(str, Enum):  # 18단계: 발견한 것의 종류
    FIRE = "fire"  # 화재 (YOLO fire)
    PERSON = "person"  # 요구조자 (YOLO Emergency)


class FireCreate(BaseModel):  # 입력 모델: pinky1 이 POST /fires 로 보내는 내용
    robot_id: str = Field(examples=["pinky1"])  # 보고한 로봇 이름
    confidence: float = Field(ge=0, le=1, description="탐지 신뢰도 0~1")  # 0 이상 1 이하가 아니면 422
    position: Point = Field(description="발견 위치 (map 좌표)")  # 필수: 지도에 표시할 곳 (없으면 422)
    kind: IncidentKind = Field(default=IncidentKind.FIRE, description="fire: 화재 · person: 요구조자")  # 18단계: 안 주면 화재 (예전 요청과 호환)
    view: Pose | None = Field(default=None, description="발견할 때 로봇이 서 있던 위치 · 방향 (pinky2 가 여기로 가서 같은 방향을 봄)")  # 18단계: 없으면 position 으로 감


class FirePoint(FireCreate):  # 출력 모델: 입력 필드를 상속 + 서버가 관리하는 값
    id: int  # 화재 지점 번호 (서버가 매김)
    status: FireStatus  # 현재 진행 상태
    seen_count: int = Field(description="같은 불을 본 횟수")  # 0.5 m 안에서 다시 보고될 때마다 +1
    created_at: datetime  # 처음 발견한 시각
    last_seen: datetime  # 마지막으로 본 시각
    assigned_robot: str | None = None  # 출동한 로봇 이름 (아직 없으면 None, 8단계에서 사용)


# ----------------------------------------------------------------- 9단계: 블루투스 로봇 설정 (Pinky Studio 기능)
class SetupTarget(BaseModel):  # 설정 요청 공통: 어느 핑키(블루투스 주소)에 보낼지
    address: str = Field(examples=["D8:3A:DD:12:63:91"], description="핑키 블루투스 주소 (GET /setup/devices 로 찾음)")  # BLE 주소


class SetupWifi(SetupTarget):  # Wi-Fi 연결 요청 (address 상속)
    ssid: str = Field(examples=["fastcampus_13F"], description="연결할 Wi-Fi 이름")  # Wi-Fi 이름
    psk: str | None = Field(default=None, description="Wi-Fi 비밀번호, 오픈망이면 null")  # 비밀번호 (없으면 None)


class SetupDomain(SetupTarget):  # ROS 도메인 설정 요청 (address 상속)
    domain_id: int = Field(ge=0, le=232, examples=[11], description="ROS_DOMAIN_ID (0~232)")  # 도메인 번호


class SetupCamera(SetupTarget):  # 핑키 카메라 스트리머 켜기/끄기 요청 (address 상속)
    enabled: bool = Field(description="true: 켜기, false: 끄기")  # 켤지 끌지
    width: int = Field(default=640, description="가로 해상도")  # 영상 가로
    height: int = Field(default=480, description="세로 해상도")  # 영상 세로
    fps: int = Field(default=15, ge=1, le=30, description="초당 프레임 (1~30)")  # 초당 장 수


# ----------------------------------------------------------------- 11단계: 수동 조작 (/cmd_vel)
class ManualMode(BaseModel):  # 수동 조작 켜기/끄기 요청
    enabled: bool = Field(description="true: 수동 조작 On, false: Off (Off 하면 즉시 정지)")  # 켤지 끌지


class CmdVel(BaseModel):  # 속도 명령 요청 (0.5초 동안만 유효, 계속 보내야 계속 움직임)
    linear: float = Field(default=0.0, examples=[0.1], description="직진 속도 [m/s], 앞 + / 뒤 - (최대 ±0.2)")  # 직진
    angular: float = Field(default=0.0, examples=[0.0], description="회전 속도 [rad/s], 왼쪽 + / 오른쪽 - (최대 ±1.5)")  # 회전



# ----------------------------------------------------------------- 15단계: SLAM 지도 저장
class MapSave(BaseModel):  # 지도 저장 요청
    name: str = Field(pattern=r"^[A-Za-z0-9_-]{1,40}$", examples=["arena"], description="파일 이름 (영문 · 숫자 · _ · -), data/maps/<name>.pgm · .yaml 로 저장")  # 이름 (경로 문자 금지)
    overwrite: bool = Field(default=False, description="같은 이름이 있으면 덮어쓸지")  # 덮어쓰기


class MapLoad(BaseModel):  # 지도 불러오기 요청
    name: str = Field(pattern=r"^[A-Za-z0-9_-]{1,40}$", examples=["pinky_map_v3"], description="data/maps/<name>.yaml")  # 이름 (경로 문자 금지)


class Sighting(BaseModel):  # 18단계: 감지 서버가 "pinky1 카메라에 지금 보여요" 하고 보내는 내용 (위치는 관제 서버가 로봇 위치로 계산)
    kind: IncidentKind  # 종류
    confidence: float = Field(ge=0, le=1, description="탐지 신뢰도 0~1")  # 신뢰도
    bearing: float = Field(default=0.0, ge=-1.6, le=1.6, description="카메라 정면 기준 물체 방향 [rad] (왼쪽 +)")  # 박스 가운데가 화면 어디인지로 계산
    below: float | None = Field(default=None, ge=-1.0, le=1.0, description="박스 아랫변이 화면 가운데보다 아래로 몇 rad (+ 아래). 바닥까지 거리 계산용")  # 물체가 바닥에 닿은 곳의 각도


class NavPoint(BaseModel):  # 17단계: 지도에 찍은 포인트 (찍은 순서대로 찾아감)
    x: float = Field(examples=[0.3], description="지도 x [m]")  # 지도 좌표
    y: float = Field(examples=[-1.2], description="지도 y [m]")  # 지도 좌표


class NavGoal(BaseModel):  # Nav2 목표 (지도 좌표)
    x: float = Field(examples=[0.3], description="지도 x [m] (SLAM 지도 원점 = bringup 을 켠 자리)")  # 앞뒤
    y: float = Field(examples=[0.0], description="지도 y [m] (왼쪽 +)")  # 좌우
    theta: float = Field(default=0.0, ge=-3.1416, le=3.1416, description="도착 방향 [rad] (0 = 지도 x 방향)")  # 방향
