"""작업자용 웹 화면 (PC B) — 같은 네트워크의 태블릿 · 노트북에서 브라우저로 접속.

  ros2 launch repair_web web.launch.py [http_port:=8080]   → http://<PC B IP>:8080
  화면 미리보기 (ROS 없이 가짜 데이터): http://<PC B IP>:8080/?demo=1

- rosbridge(:9090)는 관제 인터페이스만 열어준다 (화이트리스트).
  태블릿이 /robotN/move_to 같은 로봇 명령을 직접 부를 수 없다 → "모든 통신은 관제를 거친다"
- 장소 · 로봇 · 품목은 repair_common yaml 을 실행할 때 config.json 으로 만들어 웹에 넘긴다 (중복 정의 없음).
"""
import json
import os
import shutil
import socket
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from repair_common import names
from repair_common import map_layout
from repair_common.config_loader import load_cctv, load_equipment, load_locations, load_robots

TOPICS = [names.SYSTEM_STATUS]
SERVICES = [names.WORK_REQUEST, names.WORK_DONE, names.TASK_CANCEL, names.SUMMON,
            names.INVENTORY_ADJUST, names.ESTOP, names.EQUIPMENT_COMMAND, names.OPS_COMMAND,
            names.OPERATOR_RECOVERY]


def _port_free(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(('0.0.0.0', port))
            return True
        except OSError:
            return False


def _setup(context):
    http_port = LaunchConfiguration('http_port').perform(context)
    ws_port = LaunchConfiguration('ws_port').perform(context)

    src = os.path.join(get_package_share_directory('repair_web'), 'web')
    demo_session = os.environ.get('REPAIR_DEMO_SESSION')
    out = os.path.join(demo_session or tempfile.gettempdir(), 'repair_web')
    shutil.rmtree(out, ignore_errors=True)
    shutil.copytree(src, out)
    map_json = LaunchConfiguration('map_json').perform(context)
    cfg = {'locations': load_locations(), 'robots': load_robots()['robots'], 'ws_port': int(ws_port),
           'equipment': load_equipment().get('equipment') or {},
           'routes': load_equipment().get('routes') or {},
           'cctv': load_cctv(), 'timeline_demo': bool(demo_session),
           'map': json.loads(map_json) if map_json else map_layout.build()}            # 지도: RMF lane · 구역 · 닫힌 lane 계산용 (repair_common/map_layout.py)
    with open(os.path.join(out, 'config.json'), 'w', encoding='utf-8') as f:
        json.dump(cfg, f, ensure_ascii=False)

    topic_globs = TOPICS + [str(camera['topic']) for camera in cfg['cctv'].get('cameras', [])]
    actions = []
    for port, what in ((int(http_port), 'http_port'), (int(ws_port), 'ws_port')):
        if not _port_free(port):
            actions.append(LogInfo(msg=f'[repair_web] {port} 포트를 이미 다른 프로그램이 사용 중 → '
                                       f'`ss -ltnp "sport = :{port}"` 로 확인 후 종료하거나 {what}:=다른번호'))
    actions.append(LogInfo(msg=f'[repair_web] 작업자 화면 → http://<이 PC IP>:{http_port}  (미리보기 ?demo=1)'))
    return actions + [
        Node(package='rosbridge_server', executable='rosbridge_websocket', output='screen',
             parameters=[{'port': int(ws_port),
                          'topics_glob': str(topic_globs),
                          'services_glob': str(SERVICES),
                          'params_glob': '[]'}]),
        ExecuteProcess(cmd=['python3', '-m', 'http.server', http_port, '--bind', '0.0.0.0', '--directory', out],
                       output='log'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('http_port', default_value='8080'),
        DeclareLaunchArgument('ws_port', default_value='9090'),
        DeclareLaunchArgument('map_json', default_value=''),
        OpaqueFunction(function=_setup),
    ])
