#!/usr/bin/env python3
"""
trcbf.launch.py — TRCBF 실차 실험 (mocap 정답 + 주입 noise).

  ros2 launch trcbf_ros trcbf.launch.py [method:=trcbf|nominal|none|ball|mrcbf|cccbf|cccbf_eta|bcbf] [margin:=false]
                                        [margin_ref:=exp|compensated|linear|none] [meas_rate:=10]
                                        [noise:=iso|aniso] [seed:=0] [tag:=S1] [max_time:=60] [bench:=true]
                                        [v_dead:=0] [qv:=false]
                                        [gate_start:=true gate_idx:=190 gate_speed_frac:=0.9 gate_timeout:=30]

  기본값 = config/trcbf.yaml 의 조합 C (k_alpha 1, 후진, 0.75 m/s, 데드밴드, Q(v)). A·B 와 끄는 법은 그 파일 머리말.
    v_dead:=0     속도 데드밴드 끄기 (false 도 0, 숫자면 그 값 [m/s])
    qv:=false     EKF process noise 를 11-30 의 상수 Q 로 (config/qv_off.yaml 을 trcbf.yaml 위에)

  띄우는 것: mlcs_mpc mocap_bridge (mocap.yaml 그대로) + wheel_odom (drive.sh 처럼, 이미 떠 있으면
  건너뛴다 — mocap.yaml vel_source sensor 의 자이로 r), trcbf_node, 조이스틱 (mlcs_mpc
  joystick.launch.py: joy_node + joystick_teleop — 패치된 브링업에는 joy 노드가 없다),
  (선택) safety_node, track_viz, rviz. VESC 브링업과 natnet_ros2 는 따로 띄운다.

  /mpc/state 기준점: mocap.yaml 의 ref_point (11-26 부터 front = 앞축 중심) 를 trcbf_node 의
  state_ref 로 넘긴다 (race.sh 가 hmpc 에 하는 것과 같다). 노드는 받자마자 뒤축으로 바꾼다.
  - mocap:=true (기본): state_ref 인자가 mocap.yaml 과 다르면 띄우지 않는다.
  - mocap:=false (/mpc/state 를 다른 곳에서 낸다): state_ref:=front|rear 를 꼭 줘야 한다.
  - 기준점이 front 인데 mocap.yaml 과 trcbf.yaml 의 wheelbase 가 다르면 띄우지 않는다.

★ 기본은 정지 상태다. 출발: ./drive.sh go (/mpc/enabled=true) 뒤, 조이스틱이 수동 모드면 LB.
  정지: ./drive.sh halt 또는 조이스틱 START, 그다음 Ctrl+C. 킬스위치는 항상 손에.
  ./drive.sh stop 은 이 노드를 죽이지 않는다.
"""

import os
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# mlcs_mpc 의 hmpc.yaml 에서 가져오는 값 (조향 맵·서보 한계를 한 곳에서 관리)
FROM_HMPC = ('steer_map_cmd', 'steer_map_act', 'max_steer', 'max_steer_rate')
WHEELBASE_TOL = 1e-6        # mocap.yaml 과 trcbf.yaml 의 wheelbase 가 같아야 한다 [m]
# 문자열 파라미터: launch_ros 는 dict 의 문자열을 YAML 로 읽어서 tag:=2026 이 int, 1108_5 가 11085 가
# 된다 (노드 파라미터 타입 오류). 문자열로 고정한다.
STR_PARAMS = ('method', 'noise', 'waypoint_file', 'tag', 'state_ref', 'margin_ref', 'margin_bound')


def _ros_params(path):
    with open(path) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def _v_dead(x):
    """v_dead:= 인자: 0 / false / off / no = 데드밴드 끔, 아니면 숫자 [m/s]."""
    if x.lower() in ('false', 'off', 'no'):
        return 0.0
    try:
        return float(x)
    except ValueError:
        raise RuntimeError(f'v_dead:={x} — 숫자 [m/s] (0 또는 false = 끔)') from None


def generate_launch_description():
    mlcs = get_package_share_directory('mlcs_mpc')
    pkg = get_package_share_directory('trcbf_ros')
    trcbf_cfg = os.path.join(pkg, 'config', 'trcbf.yaml')
    mocap_cfg = os.path.join(mlcs, 'config', 'mocap.yaml')
    safety_cfg = os.path.join(mlcs, 'config', 'safety.yaml')
    track_cfg = os.path.join(mlcs, 'config', 'track.yaml')
    hmpc_cfg = os.path.join(mlcs, 'config', 'hmpc.yaml')

    # 빈 문자열 = trcbf.yaml 값을 따른다 (stanley.launch.py 와 같은 규칙)
    args = [
        DeclareLaunchArgument('method', default_value='',
                              description='none | nominal | trcbf | ball | mrcbf | cccbf | cccbf_eta | bcbf (pip install clarabel)'),
        DeclareLaunchArgument('w_omega', default_value='', description='steering cost weight'),
        DeclareLaunchArgument('reverse', default_value='', description='true: 후진 허용'),
        DeclareLaunchArgument('gamma', default_value='', description='confidence level (0.99 → η 11.34)'),
        DeclareLaunchArgument('margin', default_value='', description='true: Corollary 2 의 c(t)'),
        DeclareLaunchArgument('margin_ref', default_value='',
                              description='margin 의 reset reference ψ: exp (기본) | compensated | linear | none'),
        DeclareLaunchArgument('margin_bound', default_value='', description='c_max 식: v7 (기본, 2.0) | v6 (4.0)'),
        DeclareLaunchArgument('meas_rate', default_value='',
                              description='측정·EKF 갱신 주기 [Hz] (control_rate 50 의 약수: 50, 25, 10, 5, 2, 1)'),
        DeclareLaunchArgument('noise', default_value='', description='iso | aniso'),
        DeclareLaunchArgument('noise_scale', default_value='',
                              description='주입 noise 와 EKF 의 R 의 표준편차 (sigma_p, sigma_theta, sigma_par, sigma_perp) 에 곱하는 값'),
        DeclareLaunchArgument('seed', default_value='', description='noise seed (run k 는 seed+k)'),
        DeclareLaunchArgument('k_alpha', default_value=''),
        DeclareLaunchArgument('v_ref', default_value=''),
        DeclareLaunchArgument('lookahead', default_value='', description='pure pursuit L_d [m] (11-30 젯슨 제어판)'),
        DeclareLaunchArgument('v_dead', default_value='',
                              description='속도 데드밴드 [m/s]: 0 = 끔 (비우면 trcbf.yaml, 기본 0.105 켬)'),
        DeclareLaunchArgument('qv', default_value='',
                              description='false: Q(v) 끄고 11-30 상수 Q (config/qv_off.yaml). 비우거나 true 면 trcbf.yaml'),
        DeclareLaunchArgument('scenario', default_value='',
                              description='config/scenario_<이름>.yaml 을 trcbf.yaml 위에 (예: side1 = O자 직선, 경로 옆 0.4 m 장애물 1개)'),
        DeclareLaunchArgument('waypoints', default_value='', description='웨이포인트 CSV'),
        DeclareLaunchArgument('max_time', default_value='', description='run 길이 [s]'),
        DeclareLaunchArgument('tag', default_value=''),
        DeclareLaunchArgument('state_ref', default_value='',
                              description='/mpc/state 기준점 rear | front. mocap:=true 면 비울 것 '
                                          '(mocap.yaml ref_point), mocap:=false 면 필수'),
        DeclareLaunchArgument('obs_lateral', default_value='',
                              description='장애물 |d| [m]: 0 경로 위 ~ 0.5 옆'),
        DeclareLaunchArgument('bench', default_value='', description='true: 속도 0, 조향만 (비우면 yaml)'),
        # 12-19 게이트 출발 (trcbf_node.py 머리말). 비우면 trcbf.yaml (기본 끔)
        DeclareLaunchArgument('gate_start', default_value='', description='true: 게이트를 지날 때 run 시작'),
        DeclareLaunchArgument('gate_idx', default_value='', description='게이트 웨이포인트 번호'),
        DeclareLaunchArgument('gate_speed_frac', default_value='', description='게이트 통과 속도 ≥ 이것 × v_ref'),
        DeclareLaunchArgument('gate_half_width', default_value='', description='게이트 선분 반폭 [m]'),
        DeclareLaunchArgument('gate_timeout', default_value='', description='접근 시간 상한 [s]'),
        DeclareLaunchArgument('joystick', default_value='true',
                              description='mlcs_mpc joystick.launch.py (START 비상정지, LB 수동/자율)'),
        DeclareLaunchArgument('mocap', default_value='true', description='mocap_bridge 를 여기서 띄운다'),
        DeclareLaunchArgument('wheel_odom', default_value='true',
                              description='mocap:=true 일 때 mlcs_mpc wheel_odom 도 (이미 떠 있으면 건너뜀)'),
        DeclareLaunchArgument('safety', default_value='false',
                              description='mlcs_mpc safety_node (경계 감시, 래치 정지)'),
        DeclareLaunchArgument('viz', default_value='true', description='mlcs_mpc track_viz'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    def scen_files(name):
        """config/scenario_<name>.yaml (빈 이름이면 없음)."""
        if not name:
            return []
        sp = os.path.join(pkg, 'config', f'scenario_{name}.yaml')
        if not os.path.isfile(sp):
            raise RuntimeError(f'시나리오 파일이 없다: {sp} (config/scenario_<이름>.yaml, 새로 만들었으면 colcon build)')
        return [sp]

    def _nodes(context, *_a, **_k):
        def arg(name):
            return LaunchConfiguration(name).perform(context).strip()

        def truthy(s):
            return s.lower() in ('1', 'true', 'yes')

        hmpc = _ros_params(hmpc_cfg)
        over = {k: hmpc[k] for k in FROM_HMPC if k in hmpc}
        mocap_here = truthy(arg('mocap'))
        mocap_p = _ros_params(mocap_cfg)
        ref_yaml, ref_arg = str(mocap_p.get('ref_point', 'rear')), arg('state_ref')
        if mocap_here:
            if ref_arg and ref_arg != ref_yaml:
                raise RuntimeError(f'state_ref:={ref_arg} 이지만 여기서 띄우는 mocap_bridge 는 mocap.yaml '
                                   f'ref_point {ref_yaml} 로 보낸다 — 인자를 빼거나 mocap.yaml 을 고칠 것')
            over['state_ref'] = ref_yaml
        else:
            if not ref_arg:
                raise RuntimeError('mocap:=false — /mpc/state 를 내는 노드의 기준점을 state_ref:=front|rear 로 '
                                   f'줄 것 (mocap.yaml 을 쓰는 mocap_bridge 면 {ref_yaml})')
            over['state_ref'] = ref_arg
        wb_mocap = float(mocap_p.get('wheelbase', 0.33))
        wb_trcbf = float(_ros_params(trcbf_cfg)['wheelbase'])
        if over['state_ref'] == 'front' and abs(wb_mocap - wb_trcbf) > WHEELBASE_TOL:
            raise RuntimeError(f'wheelbase 불일치: mocap.yaml {wb_mocap} vs trcbf.yaml {wb_trcbf} '
                               '— 앞축→뒤축 변환 거리가 달라진다. 한쪽을 고칠 것')
        if arg('bench'):
            over['bench'] = truthy(arg('bench'))
        for name, conv in (('method', str), ('noise', str), ('waypoints', str), ('tag', str),
                           ('seed', int), ('k_alpha', float), ('v_ref', float), ('lookahead', float), ('max_time', float),
                           ('obs_lateral', float), ('w_omega', float), ('gamma', float),
                           ('v_dead', _v_dead), ('margin_ref', str), ('margin_bound', str), ('meas_rate', float),
                           ('gate_idx', int), ('gate_speed_frac', float), ('gate_half_width', float),
                           ('gate_timeout', float)):
            if arg(name):
                over['waypoint_file' if name == 'waypoints' else name] = conv(arg(name))
        if arg('noise_scale'):      # 01-01 시험: trcbf.yaml 의 표준편차에 곱한다 (주입 noise 와 EKF 의 R 이 같은 값을 쓴다)
            scale, base = float(arg('noise_scale')), _ros_params(trcbf_cfg)
            over.update({k: scale * float(base[k]) for k in ('sigma_p', 'sigma_theta', 'sigma_par', 'sigma_perp')})
        # 모든 방법이 같은 설정 (데드밴드 포함) 으로 돈다 (12-02부터 mrcbf, cccbf 도 데드밴드와 정지 후보를 쓴다)
        if arg('margin'):
            over['margin'] = truthy(arg('margin'))
        if arg('reverse'):
            over['reverse'] = truthy(arg('reverse'))
        if arg('gate_start'):
            over['gate_start'] = truthy(arg('gate_start'))
        # 시나리오: 옛 형식 (ROS 파라미터 덮어쓰기, scenario_side1.yaml) 은 그대로 넘기고, 새 형식 (경로 + 장애물,
        # trcbf_ros/core/scenario.py) 은 경로 파일과 obs_s/obs_d/obs_r 로 바꿔 넘긴다. 만든 경로는 csv 로 써서 track_viz 에도
        scen = scen_files(arg('scenario'))
        scen_over, scen_wp = {}, None
        if scen:
            from trcbf_ros.core.scenario import launch_params
            scen, scen_over, scen_wp = launch_params(scen[0], os.path.expanduser('~/.ros/trcbf_scenarios'))
            if scen_over:
                print(f"[trcbf.launch] 시나리오 {arg('scenario')}: 경로 {scen_wp}, 장애물 원 {len(scen_over['obs_s'])}개")
        waypoint = over.get('waypoint_file') or scen_wp or _ros_params(trcbf_cfg)['waypoint_file']
        if scen_over:
            scen_over['waypoint_file'] = ParameterValue(str(scen_over['waypoint_file']), value_type=str)
        for k in STR_PARAMS:
            if k in over:
                over[k] = ParameterValue(str(over[k]), value_type=str)

        mocap = Node(package='mlcs_mpc', executable='mocap_bridge', name='mocap_bridge',
                     output='screen', parameters=[mocap_cfg],
                     condition=IfCondition(LaunchConfiguration('mocap')))
        safety = Node(package='mlcs_mpc', executable='safety_node', name='safety_node',
                      output='screen', parameters=[safety_cfg, track_cfg],
                      condition=IfCondition(LaunchConfiguration('safety')))
        qv = arg('qv').lower()
        if qv not in ('', 'true', 'false', '1', '0', 'yes', 'no'):
            raise RuntimeError(f'qv:={arg("qv")} — true 또는 false')
        if qv and not truthy(qv):     # Q(v) 끔: 시나리오 뒤, 명령줄 인자 앞에 덮어쓴다
            qp = os.path.join(pkg, 'config', 'qv_off.yaml')
            if not os.path.isfile(qp):
                raise RuntimeError(f'qv:=false 인데 {qp} 가 없다 (colcon build)')
            scen.append(qp)
        trcbf = Node(package='trcbf_ros', executable='trcbf_node', name='trcbf_node',
                     output='screen', parameters=[trcbf_cfg] + ([scen_over] if scen_over else []) + scen + [over])
        viz = Node(package='mlcs_mpc', executable='track_viz', name='track_viz', output='screen',
                   parameters=[safety_cfg, track_cfg,
                               {'waypoint_file': ParameterValue(str(waypoint), value_type=str),
                                # 차 박스를 뒤축 기준으로 그리게 /mpc/state 기준점을 넘긴다 (trcbf_node 와 같은 값)
                                'state_ref': over['state_ref']}],   # 위에서 이미 ParameterValue(str)
                   condition=IfCondition(LaunchConfiguration('viz')))
        rviz = Node(package='rviz2', executable='rviz2', name='rviz2',
                    arguments=['-d', os.path.join(mlcs, 'launch', 'track.rviz')],
                    condition=IfCondition(LaunchConfiguration('rviz')))
        joystick = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(mlcs, 'launch', 'joystick.launch.py')),
            launch_arguments={'joy': 'true', 'start_auto': 'true'}.items(),   # 11-30: race.sh 처럼 자율로 시작 → B 하나로 출발
            condition=IfCondition(LaunchConfiguration('joystick')))
        nodes = [mocap, safety, trcbf, viz, rviz, joystick]
        if mocap_here and truthy(arg('wheel_odom')):
            running = subprocess.run(['pgrep', '-f', '/lib/mlcs_mpc/wheel_odom'],
                                     capture_output=True, check=False).returncode == 0
            if not running:     # drive.sh 와 같은 확인 — 두 개 뜨면 /odometry/filtered 가 겹친다
                nodes.append(Node(package='mlcs_mpc', executable='wheel_odom', name='wheel_odom',
                                  output='screen'))
        return nodes

    return LaunchDescription(args + [OpaqueFunction(function=_nodes)])
