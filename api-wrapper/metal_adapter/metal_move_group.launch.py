"""Use an explicitly selected per-arm model with the existing MoveIt config."""
import os
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    path = os.environ['METAL_MOVEIT_URDF_PATH']
    config = (MoveItConfigsBuilder('metal', package_name='metal_with_gripper_moveit')
              .robot_description(file_path=path).to_moveit_configs())
    return generate_move_group_launch(config)
