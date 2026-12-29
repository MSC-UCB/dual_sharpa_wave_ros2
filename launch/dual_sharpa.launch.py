"""Launch both Sharpa hands with either the mock or SDK backend."""

from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _preview_description(share: Path, side: str) -> str:
    root = ET.parse(share / 'urdf' / f'{side}_sharpa_wave_with_flange.urdf').getroot()
    ET.SubElement(root, 'link', name='preview_world')
    joint = ET.SubElement(root, 'joint', name=f'preview_{side}_mount', type='fixed')
    ET.SubElement(joint, 'parent', link='preview_world')
    ET.SubElement(joint, 'child', link=f'{side}_hand_flange')
    ET.SubElement(
        joint, 'origin',
        xyz=f'0 {0.15 if side == "left" else -0.15} 0',
        rpy='0 0 0',
    )
    return ET.tostring(root, encoding='unicode')


def _selected_sides(context):
    selected = LaunchConfiguration('hands', default='both').perform(context)
    if selected not in ('both', 'left', 'right'):
        raise ValueError('hands must be both, left or right')
    return ('left', 'right') if selected == 'both' else (selected,)


def _hand_actions(context, backend: str, config: Path):
    if not config.is_file():
        raise FileNotFoundError(f'config_file does not exist: {config}')
    rate = LaunchConfiguration('publish_rate_hz').perform(context)
    actions = []
    mode = LaunchConfiguration('control_mode', default='').perform(context)
    if mode not in ('', 'position', 'mit'):
        raise ValueError('control_mode must be position or mit')
    for side in _selected_sides(context):
        overrides = {'side': side, 'backend': backend}
        if mode:
            overrides['control_mode'] = mode
        read_only = LaunchConfiguration('read_only', default='false').perform(context)
        if read_only not in ('true', 'false'):
            raise ValueError('read_only must be true or false')
        overrides['read_only'] = read_only == 'true'
        if LaunchConfiguration('tactile_cuda_180', default='false').perform(context) == 'true':
            if backend != 'sharpa_sdk' or not overrides['read_only']:
                raise ValueError('tactile_cuda_180 requires backend:=sharpa_sdk and read_only:=true')
            overrides.update(tactile_enabled=True, tactile_cuda_180=True, tactile_publish_rate_hz=180.0)
        if rate:
            overrides['publish_rate_hz'] = float(rate)
        for name in ('mit_kp_ratio', 'mit_kd_ratio'):
            ratio = LaunchConfiguration(name, default='').perform(context)
            if ratio:
                overrides[name] = float(ratio)
        input_rate = LaunchConfiguration('input_rate_hz', default='').perform(context)
        if input_rate:
            overrides['input_rate_hz'] = float(input_rate)
        for argument, name in (('mit_feedforward', 'mit_feedforward'), ('friction_ff', 'friction_ff.enabled')):
            value = LaunchConfiguration(argument, default='').perform(context)
            if value not in ('', 'true', 'false'):
                raise ValueError(f'{argument} must be true or false')
            if value:
                overrides[name] = value == 'true'
        actions.append(Node(
            package='dual_sharpa_wave',
            executable='hand_node',
            namespace=f'sharpa/{side}_hand',
            name='hand_node',
            parameters=[str(config), overrides],
            output='screen',
        ))
    return actions


def _hardware_config(config: Path, sides=('left', 'right')) -> None:
    data = yaml.safe_load(config.read_text())
    serials = []
    for side in sides:
        name = f'/sharpa/{side}_hand/hand_node'
        try:
            serial = data[name]['ros__parameters']['serial_number']
        except (KeyError, TypeError):
            raise ValueError(
                f'{name} requires serial_number in {config}'
            ) from None
        if not isinstance(serial, str) or not serial.strip():
            raise ValueError(f'{name} requires an explicit serial_number')
        serials.append(serial.strip())
    if len(set(serials)) != len(serials):
        raise ValueError('left and right serial_number must be different')


def _preview_actions(context, share: Path):
    if LaunchConfiguration('use_rviz').perform(context).lower() != 'true':
        return []
    prefix = 'sharpa_preview/'
    sides = _selected_sides(context)
    actions = [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=f'sharpa/{side}_hand',
        name='preview_state_publisher',
        parameters=[{
            'robot_description': _preview_description(share, side),
            'frame_prefix': prefix,
        }],
        output='screen',
    ) for side in sides]
    actions.append(Node(
        package='rviz2',
        executable='rviz2',
        name='sharpa_preview_rviz',
        arguments=['-d', str(share / 'rviz' / (
            'dual_sharpa.rviz' if len(sides) == 2 else 'single_sharpa.rviz'))],
        remappings=[] if len(sides) == 2 else [
            ('/single_hand_description', f'/sharpa/{sides[0]}_hand/robot_description')],
        output='screen',
    ))
    return actions


def _actions(context):
    sides = _selected_sides(context)
    share = Path(get_package_share_directory('dual_sharpa_wave'))
    backend = LaunchConfiguration('backend').perform(context)
    if backend not in ('mock', 'sharpa_sdk'):
        raise ValueError("backend must be 'mock' or 'sharpa_sdk'")

    supplied_config = LaunchConfiguration('config_file').perform(context)
    if supplied_config:
        config = Path(supplied_config)
    else:
        mode = LaunchConfiguration('control_mode', default='').perform(context)
        filename = 'dual_sharpa_wave.yaml'
        if backend == 'sharpa_sdk':
            filename = 'dual_sharpa_hardware.yaml' if mode == 'position' else 'dual_sharpa_mit.yaml'
        config = share / 'config' / filename

    if backend == 'sharpa_sdk':
        _hardware_config(config, sides)
    return _hand_actions(context, backend, config) + _preview_actions(context, share)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'backend',
            default_value='mock',
            choices=['mock', 'sharpa_sdk'],
            description='Use mock or real Sharpa SDK backend',
        ),
        DeclareLaunchArgument(
            'control_mode', default_value='', choices=['', 'position', 'mit'],
            description='Hardware defaults to MIT, mock to position; custom YAML is preserved unless overridden',
        ),
        DeclareLaunchArgument(
            'hands', default_value='both', choices=['both', 'left', 'right'],
            description='Start both hand nodes or only the selected side',
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value='',
            description='Optional YAML config; defaults according to backend',
        ),
        DeclareLaunchArgument(
            'publish_rate_hz',
            default_value='',
            description='Optional publish-rate override',
        ),
        DeclareLaunchArgument(
            'mit_kp_ratio', default_value='',
            description='Startup Kp multiplier for both hands; blank uses YAML (default 0.6)',
        ),
        DeclareLaunchArgument(
            'mit_kd_ratio', default_value='',
            description='Startup Kd multiplier for both hands; blank uses YAML (default 0.6)',
        ),
        DeclareLaunchArgument(
            'input_rate_hz', default_value='',
            description='Rate of the command sender for 500 Hz interpolation; 0 writes commands directly',
        ),
        DeclareLaunchArgument(
            'mit_feedforward', default_value='', choices=['', 'true', 'false'],
            description='Accept velocity and torque feedforward in MIT; blank uses YAML (default false)',
        ),
        DeclareLaunchArgument(
            'friction_ff', default_value='', choices=['', 'true', 'false'],
            description='Add the friction torques from the YAML in MIT; blank uses YAML (default false)',
        ),
        DeclareLaunchArgument(
            'read_only', default_value='false', choices=['true', 'false'],
            description='Disable motion subscription and SDK control configuration',
        ),
        DeclareLaunchArgument(
            'tactile_cuda_180', default_value='false', choices=['true', 'false'],
            description='Request 180 Hz host tactile inference with the CUDA SDK in read-only mode',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            choices=['true', 'false'],
            description='Start RViz and preview state publishers for selected hands',
        ),
        OpaqueFunction(function=_actions),
    ])
