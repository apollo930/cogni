from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessIO
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    allowed = {"bottle", "cup", "ball"}
    selected = ""
    while selected not in allowed:
        selected = input("Enter object (bottle/cup/ball): ").strip().lower()
        if selected not in allowed:
            print("Invalid input. Please enter one of: bottle, cup, ball")

    obj_sel_node = Node(
        package="bot",
        executable="obj_sel",
        name="object_selector",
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

    publish_selected_object = ExecuteProcess(
        cmd=[
            "ros2",
            "topic",
            "pub",
            "--once",
            "--qos-durability",
            "transient_local",
            "/obj",
            "std_msgs/msg/String",
            f"{{data: '{selected}'}}",
        ],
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
            LogInfo(msg=f"Selected object '{selected}'. Starting obj_det and obj_search."),
            obj_sel_node,
            obj_det_node,
            obj_search_node,
            TimerAction(period=1.0, actions=[publish_selected_object]),
            RegisterEventHandler(
                OnProcessIO(
                    target_action=obj_search_node,
                    on_stdout=on_obj_search_output,
                )
            ),
        ]
    )