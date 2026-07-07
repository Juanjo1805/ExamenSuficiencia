from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    keyboard = Node(
        package="teleop_twist_keyboard",
        executable="teleop_twist_keyboard",
        name="teleop_twist_keyboard",
        output="screen",
        emulate_tty=True,
        prefix="bash -c 'exec < /dev/tty; exec \"$@\"' --",
    )

    adapter = Node(
        package="juanjo_bringup",
        executable="twist_key_to_stamped",
        name="twist_key_to_stamped",
        output="screen",
    )

    return LaunchDescription([adapter, keyboard])
