import launch
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from rospkg import get_package_name
from sfg_utils.fqn import (
    Resource,
    RosFqnBuilder,
    RosFqnSegment,
    Scope,
)

package_name = get_package_name(__file__)
local_namespace = RosFqnBuilder().scope(Scope.Local).agent()
global_namespace = RosFqnBuilder().scope(Scope.Global).agent()


def generate_launch_description() -> launch.LaunchDescription:
    coverage_client_node = ComposableNode(
        package="sfg_nav2",
        plugin="sfg_nav2::CoverageClient",
        name="coverage_client",
        namespace=local_namespace.build(RosFqnSegment.Scope, RosFqnSegment.Agent),
        parameters=[
            {
                "action_name": LaunchConfiguration("action_name"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "controller_id": LaunchConfiguration("controller_id"),
                "coverage_action_name": LaunchConfiguration("coverage_action_name"),
                "follow_path": LaunchConfiguration("follow_path"),
                "frame_id": LaunchConfiguration("frame_id"),
                "generate_headland": LaunchConfiguration("generate_headland"),
                "goal_checker_id": LaunchConfiguration("goal_checker_id"),
                "polygon": LaunchConfiguration("polygon"),
                "path_topic": LaunchConfiguration("path_topic"),
                "path_spacing": LaunchConfiguration("path_spacing"),
            }
        ],
        extra_arguments=[{"use_intra_process_comms": True}],
    )

    return launch.LaunchDescription(
        [
            DeclareLaunchArgument("action_name", default_value="/follow_path"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("controller_id", default_value="FollowPath"),
            DeclareLaunchArgument(
                "coverage_action_name", default_value="compute_coverage_path"
            ),
            DeclareLaunchArgument("follow_path", default_value="false"),
            DeclareLaunchArgument("frame_id", default_value="sfg_tb4_03/odom"),
            DeclareLaunchArgument("generate_headland", default_value="false"),
            DeclareLaunchArgument(
                "goal_checker_id", default_value="general_goal_checker"
            ),
            DeclareLaunchArgument(
                "polygon", default_value="[-3.0, -2.0, 3.0, -2.0, 3.0, 2.0, -3.0, 2.0]"
            ),
            DeclareLaunchArgument(
                "path_topic",
                default_value=local_namespace.resource(
                    Resource.Custom, "coverage_path"
                ).build(RosFqnSegment.Scope, RosFqnSegment.Agent),
            ),
            DeclareLaunchArgument("path_spacing", default_value="0.05"),
            ComposableNodeContainer(
                package="rclcpp_components",
                executable="component_container_mt",
                name="coverage_container",
                namespace=local_namespace.build(
                    RosFqnSegment.Scope, RosFqnSegment.Agent
                ),
                output="screen",
                composable_node_descriptions=[coverage_client_node],
            ),
        ]
    )
