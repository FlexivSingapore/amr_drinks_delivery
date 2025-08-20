import math
from geometry_msgs.msg import Pose, Quaternion
import tf_transformations
import numpy as np

# Set this according to your robot/AGV geometry
BASE_OFFSET = np.array([-0.26, 0.0])  # robot base offset from AGV center
TCP_Z_OFFSET = 0.87                   # TCP height relative to robot base/AGV

def get_xy_angle(client_status, logger):
    location = client_status.get_robot_location()
    if location is None:
        logger.warning("AGV location not available.")
        return None, None, None

    x = location["x"]
    y = location["y"]
    angle = location["angle"]
    return x, y, angle


def tcp_base_to_world_frame(tcp_pose: Pose, agv_x: float, agv_y: float, theta: float) -> Pose:
    """
    Convert TCP pose from robot base frame to world frame.
    """
    # TCP position relative to robot base
    tcp_base_xy = np.array([tcp_pose.position.x, tcp_pose.position.y])

    # TCP position in AGV frame
    tcp_in_agv_frame = tcp_base_xy + BASE_OFFSET

    # Rotate/translate to world frame
    R_agv_to_world = np.array([[math.cos(theta), -math.sin(theta)],
                               [math.sin(theta),  math.cos(theta)]])
    tcp_in_world_xy = R_agv_to_world @ tcp_in_agv_frame + np.array([agv_x, agv_y])

    # Orientation: apply only AGV yaw to TCP
    q_base = [tcp_pose.orientation.x, tcp_pose.orientation.y,
              tcp_pose.orientation.z, tcp_pose.orientation.w]
    q_agv_world = tf_transformations.quaternion_from_euler(0, 0, theta)
    q_tcp_world = tf_transformations.quaternion_multiply(q_agv_world, q_base)

    # Build Pose message
    result_pose = Pose()
    result_pose.position.x = tcp_in_world_xy[0]
    result_pose.position.y = tcp_in_world_xy[1]
    result_pose.position.z = tcp_pose.position.z + TCP_Z_OFFSET
    result_pose.orientation = Quaternion(
        x=q_tcp_world[0],
        y=q_tcp_world[1],
        z=q_tcp_world[2],
        w=q_tcp_world[3]
    )

    return result_pose


def world_frame_to_tcp_base(pose_in_world: Pose, agv_x: float, agv_y: float, theta: float) -> Pose:
    """
    Convert TCP pose from world frame back to robot base frame.
    """
    # TCP position in world frame
    tcp_world_xy = np.array([pose_in_world.position.x, pose_in_world.position.y])

    # Transform to AGV frame
    relative_xy = tcp_world_xy - np.array([agv_x, agv_y])
    R_world_to_agv = np.array([[math.cos(theta), math.sin(theta)],
                               [-math.sin(theta), math.cos(theta)]])
    tcp_in_agv_frame = R_world_to_agv @ relative_xy

    # Subtract base offset to get robot base frame
    tcp_base_xy = tcp_in_agv_frame - BASE_OFFSET

    # Orientation: apply inverse yaw
    q_world = [pose_in_world.orientation.x, pose_in_world.orientation.y,
               pose_in_world.orientation.z, pose_in_world.orientation.w]
    q_world_agv = tf_transformations.quaternion_from_euler(0, 0, -theta)
    q_tcp_base = tf_transformations.quaternion_multiply(q_world_agv, q_world)

    # Build Pose message
    result_pose = Pose()
    result_pose.position.x = tcp_base_xy[0]
    result_pose.position.y = tcp_base_xy[1]
    result_pose.position.z = pose_in_world.position.z - TCP_Z_OFFSET + 0.04
    result_pose.orientation = Quaternion(
        x=q_tcp_base[0],
        y=q_tcp_base[1],
        z=q_tcp_base[2],
        w=q_tcp_base[3]
    )

    return result_pose
