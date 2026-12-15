#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments
    linear_velocity_arg = DeclareLaunchArgument(
        'linear_velocity',
        default_value='0.1',
        description='Maximum linear velocity in m/s'
    )

    angular_velocity_arg = DeclareLaunchArgument(
        'angular_velocity',
        default_value='0.1',
        description='Maximum angular velocity in rad/s'
    )
    
    deadzone_arg = DeclareLaunchArgument(
        'deadzone',
        default_value='0.12',
        description='Joystick deadzone threshold'
    )

    velocity_step_arg = DeclareLaunchArgument(
        'velocity_step',
        default_value='0.05',
        description='Velocity adjustment step for X/Y/A/B buttons'
    )
    
    input_timeout_arg = DeclareLaunchArgument(
        'input_timeout',
        default_value='0.5',
        description='Safety timeout in seconds for auto-stop when no input'
    )
    
    device_arg = DeclareLaunchArgument(
        'device',
        default_value='/dev/input/js0',
        description='Joystick device path'
    )
    
    # Joy node - publishes gamepad input to /joy topic
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{
            'dev': LaunchConfiguration('device'),
            'deadzone': 0.05,
            'autorepeat_rate': 20.0,
        }],
        output='screen'
    )
    
    # Differential-drive teleop node - converts /joy to /cmd_vel (two-wheel robot)
    # Axis/button indices below are tuned for a DragonRise 0079:181c gamepad.
    # If a control is wrong, check `ros2 topic echo /joy` and override here.
    simple_gamepad_teleop_node = Node(
        package='gamepad',
        executable='gamepad_teleop',
        name='gamepad_teleop',
        parameters=[{
            'linear_velocity': LaunchConfiguration('linear_velocity'),
            'angular_velocity': LaunchConfiguration('angular_velocity'),
            'deadzone': LaunchConfiguration('deadzone'),
            'velocity_step': LaunchConfiguration('velocity_step'),
            'input_timeout': LaunchConfiguration('input_timeout'),
            'linear_axis': 1,           # Y (left stick Y)  -> forward/backward
            'angular_axis': 2,          # Z (right stick X) -> turn
            'invert_linear': False,     # set True if forward/back is reversed
            'invert_angular': False,    # set True if left/right turn is reversed
            'dpad_vertical_axis': 7,    # Hat0Y (D-pad up/down)  -> discrete drive
            'dpad_horizontal_axis': 6,  # Hat0X (D-pad left/right) -> discrete turn
            'button_a': 0,              # BtnA  -> decrease linear vel
            'button_b': 1,              # BtnB  -> increase angular vel
            'button_x': 3,              # BtnX  -> decrease angular vel
            'button_y': 4,              # BtnY  -> increase linear vel
            'button_turn_left': 6,      # BtnTL  (L1) -> turn left
            'button_turn_right': 7,     # BtnTR  (R1) -> turn right
            'button_estop_l': 8,        # BtnTL2 (L2) -> part of E-stop
            'button_estop_r': 9,        # BtnTR2 (R2) -> part of E-stop
        }],
        output='screen'
    )
    
    # Log info message
    log_info = LogInfo(
        msg=[
            '\n',
            '=' * 60, '\n',
            'DIFFERENTIAL-DRIVE (TWO-WHEEL) GAMEPAD TELEOP LAUNCHED\n',
            '=' * 60, '\n',
            'Controls:\n',
            '  Left Stick Y:  Forward / backward (linear.x)\n',
            '  Right Stick X: Turn left / right  (angular.z)\n',
            '  D-pad Up/Down: Discrete forward/backward\n',
            '  D-pad L/R:     Discrete turn\n',
            '  L1/R1:         Turn left / right\n',
            '  L2+R2:         Emergency stop\n',
            '  Y button: Increase linear velocity\n',
            '  A button: Decrease linear velocity\n',
            '  B button: Increase angular velocity\n',
            '  X button: Decrease angular velocity\n',
            '\n',
            'Note: two-wheel robot cannot strafe; sideways input is ignored.\n',
            '\n',
            'Safety Features:\n',
            '  Auto-stop timeout: When no input detected\n',
            '  Emergency stop: L2+R2 together\n',
            '\n',
            'Publishing to: /cmd_vel\n',
            'Subscribing to: /joy\n',
            '=' * 60, '\n'
        ]
    )

    return LaunchDescription([
        linear_velocity_arg,
        angular_velocity_arg,
        deadzone_arg,
        velocity_step_arg,
        input_timeout_arg,
        device_arg,
        log_info,
        joy_node,
        simple_gamepad_teleop_node,
    ])
