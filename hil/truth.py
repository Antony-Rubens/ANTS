"""Ground-truth poses from the mock rovers, for tests only (4.4).

The camera path normally publishes poses. A test has no camera, so this helper
reads the mock rover's own position instead. The live stack never imports this
module.
"""

from perception.poses import VALID, PoseMessage


def publish_truth(manager, hil, now, robot_ids=None):
    """Push one valid pose per mock rover into the manager. Returns the count."""

    wanted = None if robot_ids is None else set(robot_ids)
    published = 0
    for node in hil.nodes:
        robot_id = node.rover.robot_id
        if wanted is not None and robot_id not in wanted:
            continue
        rover = node.rover
        manager.update_pose(
            PoseMessage(
                robot_id=f"r{robot_id}", x_m=rover.x, y_m=rover.y,
                theta_rad=rover.theta, t_host_acq=now, frame_seq=1,
                validity=VALID,
            ),
            now=now,
        )
        published += 1
    return published


def place_rover(hil, robot_id, x_m, y_m, theta_rad=0.0):
    """Put a mock rover at a known world pose, so truth matches the plan."""

    for node in hil.nodes:
        if node.rover.robot_id == robot_id:
            with node._lock:
                node.rover.x = x_m
                node.rover.y = y_m
                node.rover.theta = theta_rad
            return True
    return False
