"""HotPinky-119 MuJoCo 시뮬레이션: 로봇 1대 (공식 pinky_mujoco 브리지 + robot_state_publisher)

공식 pinky_mujoco/launch/launch_sim.launch.py 와 같고, 두 가지만 다르다.
  physics_config:=<yaml>   로봇 시작 위치를 바꾼 물리 설정 (sim/make_world.py 가 만듦)
  robot:=pinky1            모델 파일을 로봇마다 다른 폴더에 만들어서, 2대를 동시에 켜도 안 겹치게
ROS 도메인은 이 launch 를 켜는 터미널의 ROS_DOMAIN_ID 로 정해진다 (sim/start_sim.sh 가 pinky1=3, pinky2=0 으로 켬).
"""
from pathlib import Path  # 파일 경로

from launch import LaunchDescription  # launch 파일의 결과물
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction  # 인자 선언, 프로그램 실행, 인자 값을 읽어서 노드 만들기
from launch.substitutions import LaunchConfiguration  # 인자 값
from launch_ros.actions import Node  # ROS 노드 실행


def setup(context):  # 인자 값을 실제 문자열로 읽은 뒤 노드를 만듦
    from pinky_mujoco.description import expand_urdf  # 공식 패키지: xacro → URDF 문자열

    arg = lambda name: LaunchConfiguration(name).perform(context)  # 인자 값 읽기 도우미
    urdf = expand_urdf(mappings={"cam_tilt_deg": arg("cam_tilt_deg"), "screen_tilt_deg": "-25"})  # 로봇 모델 (카메라 기울기 포함)
    model_dir = Path.home() / ".cache" / "hotpinky_sim" / arg("robot")  # 로봇마다 다른 모델 폴더
    model_dir.mkdir(parents=True, exist_ok=True)  # 폴더 만들기
    (model_dir / "robot.urdf").write_text(urdf)  # 브리지가 읽을 URDF 파일

    use_gpu = arg("use_gpu").lower() == "true"  # 그래픽 카드로 그릴지
    env = {} if use_gpu else {"MUJOCO_GL": "glfw", "LIBGL_ALWAYS_SOFTWARE": "1", "__GLX_VENDOR_LIBRARY_NAME": "mesa"}  # GPU 를 안 쓰면 CPU(소프트웨어) 렌더링 강제
    bridge_args = [  # 브리지 명령줄 인자
        "--urdf-file", str(model_dir / "robot.urdf"),  # 로봇 모델
        "--output-dir", str(model_dir),  # 변환한 메시를 둘 곳
        "--world", arg("world"),  # 경기장 파일
        "--physics-config", arg("physics_config"),  # 시작 위치를 바꾼 물리 설정
    ]
    if arg("viewer").lower() == "true":  # MuJoCo 창을 띄울지
        bridge_args.append("--viewer")
    bridge_args.append("--simple-render")  # 바닥 반사 · 그림자 끄기: 반사된 촛불이 겹쳐 보이면 화재 YOLO 신뢰도가 0.5 근처로 떨어짐 (끄면 0.8 이상)

    bridge_py = str(Path(__file__).resolve().parent / "bridge.py")  # 공식 브리지 + 촛불을 빛나게 (sim/bridge.py)
    return [  # 실행할 것 2개
        ExecuteProcess(  # 물리 + /scan · /odom · /camera 발행, /cmd_vel 구독
            cmd=["python3", bridge_py, *bridge_args, "--ros-args", "-r", "__node:=pinky_mujoco", "-p", "use_sim_time:=true"],
            output="screen", additional_env=env, name="bridge"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",  # 로봇 부품 위치(tf) 발행
             output="screen", parameters=[{"robot_description": urdf, "use_sim_time": True}]),
    ]


def generate_launch_description():  # ros2 launch 가 부르는 함수
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="pinky1", description="로봇 이름 (모델 폴더 구분용)"),
        DeclareLaunchArgument("world", description="경기장 파일 (sim/make_world.py 가 만든 arena.world)"),
        DeclareLaunchArgument("physics_config", description="물리 설정 yaml (시작 위치 포함)"),
        DeclareLaunchArgument("viewer", default_value="true", description="MuJoCo 창 띄우기"),
        DeclareLaunchArgument("use_gpu", default_value="true", description="true: 그래픽 카드로 그림 (빠름), false: CPU 소프트웨어 렌더링"),
        DeclareLaunchArgument("cam_tilt_deg", default_value="8", description="카메라 아래로 기울인 각도"),
        OpaqueFunction(function=setup),
    ])
