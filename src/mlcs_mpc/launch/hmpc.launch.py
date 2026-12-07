#!/usr/bin/env python3
"""
hmpc.launch.py — HyperMPC OCP 노드 + mocap_bridge.

  ros2 launch mlcs_mpc hmpc.launch.py bench:=true

★ 기본이 bench 다 (속도 항상 0). 달리려면 bench:=false 를 직접 줘야 한다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('mlcs_mpc')

    def _nodes(context, *_a, **_k):
        bench = LaunchConfiguration('bench').perform(context).lower() in ('1', 'true', 'yes')
        over = {'bench': bench, 'require_enable': True}
        track = LaunchConfiguration('track_csv').perform(context).strip()
        if track:       # 비우면 hmpc.yaml 을 따른다
            over['track_csv'] = track
        extra = LaunchConfiguration('extra_params').perform(context).strip()
        vmax = LaunchConfiguration('v_max').perform(context).strip()
        if vmax:
            over['v_max'] = float(vmax)
        src = LaunchConfiguration('source').perform(context).strip()
        if src == 'lidar':
            # 시작 위치 찍기(require_ready)는 끔 — Cartographer 가 출발 자리에서 알아서 잡는다 (2026-11-09).
            #   위치 튐도 정지하지 않고 무시 (stop_on_jump 끔). 위치가 끊기면(timeout) 여전히 정지.
            pin = LaunchConfiguration('map_pin').perform(context).lower() in ('1', 'true')
            bridge = Node(package='mlcs_mpc', executable='lidar_bridge', name='lidar_bridge',
                          output='screen', parameters=[{'require_ready': False,
                                                        'stop_on_jump': False,
                                                        'map_pin': pin}])
        else:
            vs = LaunchConfiguration('vel_source').perform(context)     # race.yaml vel_source (비우면 mocap.yaml)
            bridge = Node(package='mlcs_mpc', executable='mocap_bridge', name='mocap_bridge',
                          output='screen', parameters=[os.path.join(pkg, 'config', 'mocap.yaml')]
                          + ([{'vel_source': vs}] if vs else []))
        nodes = [bridge]
        obs_on = LaunchConfiguration('obstacles').perform(context).lower() in ('1', 'true')
        # 맵 고정 (map_pin) 도 lidar_obstacles 의 스캔 맞춤 (/loc/correction) 을 쓴다 — 장애물을 꺼도 띄운다
        if src == 'lidar' and (obs_on or LaunchConfiguration('map_pin').perform(context).lower() in ('1', 'true')):
            # 라이다 장애물 — 저장한 맵과 비교 (obstacle_detect.py). /obstacle/pose → opponent_topic
            # ★ 코어 0~3 (Cartographer 쪽). 런치 전체가 taskset -c 4 로 뜨므로 그대로 두면 hmpc_node 와
            #   같은 코어를 쓴다 — 실차 11-09 검출 7~18 ms/스캔 때 풀이 p95 33.7 → 49.8 ms.
            nodes.append(Node(package='mlcs_mpc', executable='lidar_obstacles', name='lidar_obstacles',
                              output='screen', prefix='taskset -c 0-3',
                              parameters=[{'map_yaml': LaunchConfiguration('map_yaml').perform(context),
                                           'track_csv': track}]))
        if track:
            # 12-03: RViz 에 트랙 좌우 경계 (/track/left_bound·right_bound). prep csv 의 w_left/w_right
            #   (없으면 track_width/2) 로 그린다. 런치 전체가 코어 4 (hmpc_node) 에 뜨므로 코어 0-3·nice 19.
            #   ★ 차 (/viz/car) 는 안 그린다 (draw_car false): /mpc/state 200 Hz 를 파이썬으로 받기만 해도
            #     그리기를 10 Hz 로 줄였을 때 코어 하나의 22 % (젯슨 실측). 경계만이면 5 초마다 한 번
            nodes.append(Node(package='mlcs_mpc', executable='track_viz', name='track_viz',
                              output='screen', prefix='taskset -c 0-3 nice -n 19',
                              parameters=[{'waypoint_file': track, 'show_safety': False,
                                           'draw_car': False, 'trail_len': 0}]))
        return nodes + [
            Node(package='mlcs_mpc', executable='hmpc_node', name='hmpc_node',
                 output='screen',
                 parameters=[os.path.join(pkg, 'config', 'hmpc.yaml')]
                 + ([extra] if extra else []) + [over]),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('bench', default_value='true',
                              description='true 면 속도 0. 거치대 확인용'),
        DeclareLaunchArgument('source', default_value='mocap',
                              description='위치 출처: mocap | lidar (Cartographer /tracked_pose)'),
        DeclareLaunchArgument('extra_params', default_value='',
                              description='hmpc.yaml 뒤에 덮어쓸 파라미터 파일 (race.sh 가 쓴다)'),
        DeclareLaunchArgument('v_max', default_value='',
                              description='속도 상한 m/s. 비우면 hmpc.yaml'),
        DeclareLaunchArgument('obstacles', default_value='false',
                              description='source lidar 에서 true 면 lidar_obstacles 를 띄운다'),
        DeclareLaunchArgument('map_yaml', default_value='', description='lidar_obstacles 가 쓸 맵 yaml'),
        DeclareLaunchArgument('vel_source', default_value='',
                              description='source mocap: sensor | kf (비우면 mocap.yaml)'),
        DeclareLaunchArgument('map_pin', default_value='false',
                              description='source lidar 에서 true 면 위치를 저장한 맵에 고정 (lidar_bridge + lidar_obstacles)'),
        DeclareLaunchArgument('track_csv', default_value='',
                              description='prep 형식 트랙 (절대경로). 비우면 hmpc.yaml'),
        OpaqueFunction(function=_nodes),
    ])
