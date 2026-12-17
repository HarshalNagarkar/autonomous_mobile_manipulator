from launch import LaunchDescription
from launch.actions import ExecuteProcess
from pathlib import Path

def generate_launch_description():
    root=next(p for p in Path(__file__).resolve().parents if (p/'start.sh').exists())
    return LaunchDescription([ExecuteProcess(cmd=['bash',str(root/'start.sh')],output='screen')])
