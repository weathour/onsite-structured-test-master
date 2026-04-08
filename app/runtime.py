"""Runtime orchestration for the active real-car ROS loop."""

import time


def run_realcar_runtime() -> None:
    import rospy

    from adapters.ros.converters import (
        build_control_command,
        build_observation_from_ros,
    )
    from demo.DemoSenarioDict import DemoSenarioDict
    from demo.RosMsg import RosMsg
    from domain.services.path_service import PathService
    from domain.services.planning_service import PlanningService
    from domain.services.safety_service import SafetyService

    planning_service = PlanningService()
    safety_service = SafetyService()
    path_service = PathService()
    ros_msg = RosMsg()
    scene_info = DemoSenarioDict()
    scene_info.dict["task_info"]["waypoints"] = ros_msg.trajectory

    global_path_rviz = planning_service.initialize(scene_info.dict)
    best_path_rviz = []

    last_time = time.monotonic()
    last_ego_msg_count = -1
    last_stale_warn_time = 0.0
    rate = rospy.Rate(20)

    while not rospy.is_shutdown():
        if ros_msg.ego_msg_count == last_ego_msg_count:
            if ros_msg.ego_update_wall_time > 0 and (
                time.time() - ros_msg.ego_update_wall_time
            ) > 0.5:
                now = time.time()
                if now - last_stale_warn_time > 1.0:
                    print("waiting for fresh ego message...")
                    last_stale_warn_time = now
            rate.sleep()
            continue

        last_ego_msg_count = ros_msg.ego_msg_count

        print("---------------------------- P&C ----------------------------")
        if len(ros_msg.ego) != 0:
            observation = build_observation_from_ros(ros_msg.ego, ros_msg.obs)
            action, best_path_rviz, global_path_rviz = planning_service.plan(
                observation
            )
            command = build_control_command(
                action=action,
                speed=ros_msg.ego[3],
                light=planning_service.light,
            )
            command = safety_service.apply(command)
            global_path_rviz, best_path_rviz = path_service.prepare(
                global_path_rviz, best_path_rviz
            )
            print(command)
            ros_msg.PubControl(command, global_path_rviz, best_path_rviz)

        current_time = time.monotonic()
        _delta_time = current_time - last_time
        last_time = current_time
        rate.sleep()
