from launch import LaunchDescription
from launch.actions import LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessIO
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    distance_node = Node(
        package="bot",
        executable="distance",
        name="distance_reached",
        output="screen",
    )

    robo_control_node = Node(
        package="bot",
        executable="robo_control",
        name="robo_control",
        output="screen",
    )

    obj_det_node = Node(
        package="bot",
        executable="obj_det",
        name="object_detection",
        output="screen",
    )

    obj_search_node = Node(
        package="bot",
        executable="obj_search",
        name="object_search",
        output="screen",
    )

    obj_follow_node = Node(
        package="bot",
        executable="obj_follow",
        name="object_follow",
        output="screen",
    )

    state = {
        "follow_started": False,
    }

    def on_obj_search_output(event):
        text = event.text.decode(errors="ignore").lower()
        if state["follow_started"]:
            return []

        if "object detected" in text:
            state["follow_started"] = True
            return [
                LogInfo(msg="Object found by obj_search. Starting obj_follow."),
                obj_follow_node,
            ]

        return []

    return LaunchDescription(
        [
            LogInfo(msg="Starting obj_det, obj_search, distance, and robo_control. Run obj_sel separately."),
            obj_det_node,
            obj_search_node,
            distance_node,
            robo_control_node,
            RegisterEventHandler(
                OnProcessIO(
                    target_action=obj_search_node,
                    on_stdout=on_obj_search_output,
                )
            ),
        ]
    )