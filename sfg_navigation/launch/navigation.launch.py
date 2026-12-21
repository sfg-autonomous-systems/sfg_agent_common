import launch
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode, ParameterFile
from sfg_utils.fqn import Component, Resource, RosFqnBuilder, RosFqnSegment, Scope

local_namespace = (
    RosFqnBuilder().scope(Scope.Local).agent().component(Component.Navigation)
)
global_namespace = (
    RosFqnBuilder().scope(Scope.Global).agent().component(Component.Navigation)
)


def generate_launch_description() -> launch.LaunchDescription:
    parameter_file_argument = DeclareLaunchArgument(
        "parameter_file", description="Path to the Nav2 parameter file."
    )
    parameter_file = ParameterFile(
        LaunchConfiguration(parameter_file_argument.name), allow_substs=True
    )

    behavior_server_node = ComposableNode(
        package="nav2_behaviors",
        plugin="behavior_server::BehaviorServer",
        name="behavior_server",
        parameters=[parameter_file],
        remappings=[("cmd_vel", "cmd_vel_nav")],
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Component),
    )

    bt_navigator_node = ComposableNode(
        package="nav2_bt_navigator",
        plugin="nav2_bt_navigator::BtNavigator",
        name="bt_navigator",
        parameters=[parameter_file],
        remappings=[
            # The internal BT action clients inherit the remappings of this node, but not
            # the container's global arguments.
            (
                "follow_path",
                global_namespace.resource(Resource.FollowPath).build(),
            ),
        ],
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Component),
    )

    collision_monitor_node = ComposableNode(
        package="nav2_collision_monitor",
        plugin="nav2_collision_monitor::CollisionMonitor",
        name="collision_monitor",
        parameters=[parameter_file],
        remappings=[],
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Component),
    )

    controller_server_node = ComposableNode(
        package="nav2_controller",
        plugin="nav2_controller::ControllerServer",
        name="controller_server",
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Component),
        parameters=[parameter_file],
        remappings=[
            ("cmd_vel", "cmd_vel_nav"),
            # Must match the 'follow_path' remapping of 'bt_navigator'.
            (
                "follow_path",
                global_namespace.resource(Resource.FollowPath).build(),
            ),
        ],
    )

    planner_server_node = ComposableNode(
        package="nav2_planner",
        plugin="nav2_planner::PlannerServer",
        name="planner_server",
        parameters=[parameter_file],
        remappings=[],
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Component),
    )

    smoother_server_node = ComposableNode(
        package="nav2_smoother",
        plugin="nav2_smoother::SmootherServer",
        name="smoother_server",
        parameters=[parameter_file],
        remappings=[],
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Component),
    )

    velocity_smoother_node = ComposableNode(
        package="nav2_velocity_smoother",
        plugin="nav2_velocity_smoother::VelocitySmoother",
        name="velocity_smoother",
        parameters=[parameter_file],
        remappings=[("cmd_vel", "cmd_vel_nav")],
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Component),
    )

    waypoint_follower_node = ComposableNode(
        package="nav2_waypoint_follower",
        plugin="nav2_waypoint_follower::WaypointFollower",
        name="waypoint_follower",
        parameters=[parameter_file],
        remappings=[],
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Component),
    )

    lifecycle_manager_node = ComposableNode(
        package="nav2_lifecycle_manager",
        plugin="nav2_lifecycle_manager::LifecycleManager",
        name="lifecycle_manager_navigation",
        parameters=[parameter_file],
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Component),
    )

    return launch.LaunchDescription(
        [
            parameter_file_argument,
            ComposableNodeContainer(
                package="rclcpp_components",
                executable="component_container",
                namespace=local_namespace.build(
                    RosFqnSegment.Scope, RosFqnSegment.Component
                ),
                name="nav2_container",
                output="screen",
                arguments=[
                    "--executor-type",
                    "multi-threaded",
                ],
                parameters=[parameter_file],
                composable_node_descriptions=[
                    behavior_server_node,
                    bt_navigator_node,
                    collision_monitor_node,
                    controller_server_node,
                    planner_server_node,
                    smoother_server_node,
                    velocity_smoother_node,
                    waypoint_follower_node,
                    lifecycle_manager_node,
                ],
            ),
        ]
    )
