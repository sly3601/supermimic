"""SYSU219 hardware with a checked local pure gait policy."""

import hashlib
import json
import os
import runpy
import sys
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def local_install():
    prefix = Path(get_package_prefix('sysu219_guide_controller')).resolve()
    for path in (prefix, *prefix.parents):
        if path.name == 'install':
            return path
    raise RuntimeError('无法识别本工程的安装目录。请在编译目录执行 source install/setup.bash。')


PURE_POLICIES = {
    'pure': ('pure_gait_ppo', 'sysu219.pure_gait50.v2', 50),
    'smooth': ('pure_smooth_gait_ppo', 'sysu219.pure_gait74.v1', 74),
    'local': ('pure_local_gait_ppo', 'sysu219.pure_local_gait71.v1', 71),
    'hybrid': ('pure_hybrid_gait_ppo', 'sysu219.pure_hybrid_gait74.v1', 74),
}

SUPERMIMIC_SLOTS = (3, 4)  # Slot 5 has its own flat_v1 preflight and gait clock.
SUPERMIMIC_ID = ('sysu219.supermimic_go2_key9_history10.v1', 740)
SUPERMIMIC_FINGERPRINT = '012512b8855a6d1b3b7bee6edb141c32fdcfab6d0a7e8f3f89ba594157f25ba2'


def require_policy_artifact(model, expected_identity, accepted=None, *, keyboard_slot=None):
    manifest = model.with_suffix('.json')
    if not model.is_file() or model.stat().st_size == 0 or not manifest.is_file():
        raise RuntimeError(f'真机启动前需要本工作区已导出的策略和清单：{model}、{manifest}。')
    try:
        info = json.loads(manifest.read_text(encoding='utf-8'))
        contract = info['contract']
        contract_bytes = json.dumps(contract, separators=(',', ':'), sort_keys=True).encode()
        identity = (contract['id'], contract['observation_width'])
        if accepted is not None:
            expected_identity = accepted.get(info['contract_sha256'])
        valid = (identity == expected_identity
                 and (keyboard_slot is None or info['keyboard_slot'] == keyboard_slot)
                 and contract['kp'] == [260.0] * 12 and contract['kd'] == [3.8] * 12
                 and hashlib.sha256(contract_bytes).hexdigest() == info['contract_sha256']
                 and hashlib.sha256(model.read_bytes()).hexdigest() == info['onnx_sha256'])
    except (KeyError, TypeError, ValueError) as error:
        raise RuntimeError(f'无法读取策略导出清单：{manifest}') from error
    if not valid:
        raise RuntimeError(f'策略与导出清单不匹配：{model}')


def require_pure_policy(model_dir, kind):
    name, contract_id, width = PURE_POLICIES[kind]
    identity = (contract_id, width)
    accepted = None
    if kind == 'hybrid':
        accepted = {
            'ef3bfbb7be7b1350eca8b7ef3211e9070947c6635f78384e936877da3fce1825': identity,
            '3320576f27f15e63d83b01b13b0f743e3f9c46b4e626a0e8adff40fc345c6d48': identity,
            '9f517ad3d0bf8e566e2d365d17c1a3a455db3c4c644ad8711d7eedbb0403c055': ('sysu219.pure_hybrid_gait77.v1', 77),
            '4e59ccf367ca6e9de22f18127448059f482187b8da137e26ea765398bc2b61bc': ('sysu219.pure_hybrid_gait77.v1', 77),
        }
    require_policy_artifact(model_dir / f'{name}.onnx', identity, accepted)
    if kind == 'hybrid':
        for slot in SUPERMIMIC_SLOTS:
            accepted = {SUPERMIMIC_FINGERPRINT: SUPERMIMIC_ID}
            require_policy_artifact(model_dir / f'pure_hybrid_gait_key{slot}.onnx', SUPERMIMIC_ID,
                                    accepted, keyboard_slot=slot)


def after_success(process, next_process):
    def handle_exit(event, _context):
        if event.returncode == 0:
            return [next_process]
        return [EmitEvent(event=Shutdown(reason=f'控制器加载失败，退出码 {event.returncode}。'))]
    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=handle_exit))



# Gazebo imports RUN005. Hardware shares its key 5 actor and keeps the flat_v1 ABI.
RUN005 = {
    'C-14200': (
        '653f65b88c9b9ae38437805a60a30701caa4556c3eabc4c2e6fcf784e03b9224',
        'f92db61b0cd01b7332f1cde403576fb338a6693b809f022e26f6f0fb2d908bd2'),
    'S-14450': (
        '7035e8f4dc1f0d9cd953cd8a015bd72068252376222496e946523d20ba7ec1ba',
        '3f55ad19c9b5675cb8d2aa248380df533903e20af246b9832db077ec6ca78efc'),
}


HARDWARE_PAIR = {
    'run006/B-14300': (
        'e7b63c5cc9477fa3b50323de42643b688c030c762323c84188171108aa19291a',
        'ee0cab45dc685dbff46f43ef9094f794910fede58e92582ebd3cec07482959a8'),
    'run005/S-14450': RUN005['S-14450'],
}


def require_hardware_pair(share, install):
    profile = runpy.run_path(str(share / 'launch' / 'flat_v1_profile.py'))
    for label, (checkpoint, onnx) in HARDWARE_PAIR.items():
        folder = share / 'model' / label
        profile['require_flat_v1'](folder)
        info = json.loads((folder / 'pure_hybrid_gait_key5.json').read_text())
        if (info['checkpoint_sha256'] != checkpoint or info['onnx_sha256'] != onnx or
                info['actor_history_length'] != 10):
            raise RuntimeError(f'{label} 的模型身份或历史长度不符')
    guide = 'sysu219_guide_controller'
    plugin = Path(get_package_prefix(guide)) / 'lib' / guide / ('lib' + guide + '.so')
    keyboard = Path(get_package_prefix('keyboard_input')) / 'lib/keyboard_input/keyboard_input'
    root = install.parent.parent if install.parent.name == 'ros2_ws' else install.parent
    recorder = root / 'flight_logs' / 'record_ab45.py'
    # A source-only sync can leave a stale binary selecting the old single actor.
    if (b'Hardware ready | 4 B-14300 | 5 S-14450' not in plugin.read_bytes() or
            'B-14300'.encode('utf-16-le') not in keyboard.read_bytes()):
        raise RuntimeError('本机主控和键盘尚未同时更新到真机 4 B-14300 / 5 S-14450，已取消启动')
    if not recorder.is_file():
        raise RuntimeError(f'缺少双键采集器 {recorder}')
    record = runpy.run_path(str(recorder))
    for key, (folder, (checkpoint, _)) in zip(('4', '5'), HARDWARE_PAIR.items()):
        label = Path(folder).name
        if record['SLOTS'].get(key) != label or record['PINNED'].get(label) != checkpoint:
            raise RuntimeError(f'真机 {key} 号采集身份与 {label} 不符')
    return recorder


def launch_setup(context):
    install = local_install()
    description_name = LaunchConfiguration('pkg_description').perform(context)
    requested = LaunchConfiguration('policy').perform(context)
    flat_v1 = requested == 'flat_v1'
    kind = 'hybrid' if flat_v1 else requested
    for name in dict.fromkeys(('sysu219_guide_controller', 'sysu219_description', description_name, 'hardware_sysu219')):
        prefix = Path(get_package_prefix(name)).resolve()
        if prefix != install and install not in prefix.parents:
            raise RuntimeError(f'{name} 解析到了其他工作区：{prefix}。请加载 {install}/local_setup.bash。')
    controller_share = Path(get_package_share_directory('sysu219_guide_controller'))
    if flat_v1:
        recorder = require_hardware_pair(controller_share, install)
    else:
        require_pure_policy(controller_share / 'model', kind)

    description = Path(get_package_share_directory(description_name))
    config = description / 'config'
    # robot.xacro defaults select hardware_sysu219 and its supplied hardware_config.yaml.
    robot_description = xacro.process_file(str(description / 'xacro/robot.xacro')).toxml()
    publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
        parameters=[{'publish_frequency': 20.0, 'use_tf_static': True, 'ignore_timestamp': True,
                     'robot_description': robot_description}], output='screen',
    )
    policy_config = f'{PURE_POLICIES[kind][0]}.yaml'
    hardware_parameters = [str(config / name) for name in ('robot_control.yaml', 'rl_policy.yaml')]
    # Match the original 500 Hz hardware read/write loop. The spawner applies
    # the policy override to the guide only, which runs at 250 Hz.
    guide_parameters = [*hardware_parameters, str(config / policy_config)]
    if flat_v1:
        guide_parameters.append(str(controller_share / 'launch' / 'flat_v1.yaml'))
    manager = Node(
        package='controller_manager', executable='ros2_control_node',
        parameters=hardware_parameters,
        remappings=[('~/robot_description', '/robot_description')], output='screen',
        additional_env={'SYSU219_RUN005_AB': 'B14300_S14450' if flat_v1 else '',
                        'LD_LIBRARY_PATH': os.pathsep.join(filter(None, (
            '/opt/onnxruntime/lib', os.environ.get('LD_LIBRARY_PATH'))))},
    )

    def spawner(controller, files=()):
        arguments = [controller, '--controller-manager', '/controller_manager']
        for path in files:
            arguments.extend(['--param-file', path])
        return Node(package='controller_manager', executable='spawner', output='screen', arguments=arguments)

    joints = spawner('joint_state_broadcaster')
    imu = spawner('imu_sensor_broadcaster')
    guide = spawner('sysu219_guide_controller', guide_parameters)
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz_ocs2', output='screen',
        arguments=['-d', str(config / 'visualize_urdf.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    actions = [
        after_success(joints, imu), after_success(imu, guide),
        publisher, manager, joints, TimerAction(period=8.0, actions=[rviz]),
    ]
    if flat_v1:
        # Independent observer only. No controller or spawner depends on its lifecycle.
        actions.append(ExecuteProcess(
            cmd=[sys.executable, '-Bu', str(recorder)], name='run005_passive_capture', output='screen',
        ))
    if kind == 'hybrid':
        # Resolve the source next to a symlinked launch file, plus regular package installs.
        script = Path(__file__).resolve().parents[1] / 'scripts' / 'capture_hybrid_hold.py'
        if not script.is_file():
            script = Path(get_package_prefix('sysu219_guide_controller')) / 'lib/sysu219_guide_controller/capture_hybrid_hold.py'
        if script.is_file():
            actions.append(ExecuteProcess(
                cmd=[sys.executable, str(script)], name='sysu219_hybrid_hold_capture', output='screen',
            ))
        else:
            actions.append(LogInfo(msg='SYSU219 原地踏步采集器未安装，跳过采集。'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pkg_description', default_value='sysu219_description'),
        DeclareLaunchArgument('policy', default_value='hybrid', choices=[*PURE_POLICIES, 'flat_v1']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=launch_setup),
    ])
