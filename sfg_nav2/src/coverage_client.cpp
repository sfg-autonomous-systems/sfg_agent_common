#include "sfg_nav2/coverage_client.hpp"

#include <chrono>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <opennav_coverage_msgs/msg/coordinate.hpp>
#include <opennav_coverage_msgs/msg/coordinates.hpp>

#include "sfg_utils/ros_utils.hpp"

namespace sfg_nav2
{
    CoverageClient::CoverageClient(const rclcpp::NodeOptions &options)
        : Node("coverage_client", options)
    {
        m_action_name = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "action_name",
            "follow_path",
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The name of the FollowPath action to use."));
        m_coverage_action_name = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "coverage_action_name",
            "compute_coverage_path",
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The name of the ComputeCoveragePath action to use."));
        m_controller_id = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "controller_id",
            "",
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The ID of the controller to use."));
        m_follow_path = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "follow_path",
            false,
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("Whether to follow the generated path."));
        m_frame_id = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "frame_id",
            "map",
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The frame ID for the coverage path."));
        m_generate_headland = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "generate_headland",
            false,
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("Whether to generate a headland for the coverage path."));
        m_goal_checker_id = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "goal_checker_id",
            "",
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The ID of the goal checker to use."));
        m_path_spacing = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "path_spacing",
            0.05,
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The distance between points in the densified path. 0 = no densification."));
        m_path_topic = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "path_topic",
            "/coverage_path",
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The topic to publish the coverage path to."));
        m_polygon = sfg_utils::ros_utils::declare_parameter_if_not_declared(
            *this,
            "polygon",
            std::vector<double>{-3.0, -2.0, 3.0, -2.0, 3.0, 2.0, -3.0, 2.0},
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The polygon for the coverage path."));

        m_path_publisher = create_publisher<nav_msgs::msg::Path>(m_path_topic, 10);
        m_coverage_client = rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(this, m_coverage_action_name);
        m_follow_client = rclcpp_action::create_client<nav2_msgs::action::FollowPath>(this, m_action_name);
        m_timer = create_wall_timer(std::chrono::milliseconds(500), std::bind(&CoverageClient::run, this));
    }

    void CoverageClient::run()
    {
        if (m_polygon.size() < 6 || m_polygon.size() % 2 != 0)
        {
            RCLCPP_ERROR(get_logger(), "polygon requires at least 3 points (x,y pairs) and must have an even number of values.");
            m_timer->cancel();
            return;
        }

        if (!m_coverage_client->action_server_is_ready())
        {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for action server '%s'.", m_coverage_action_name.c_str());
            return;
        }

        m_timer->cancel();

        auto action = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
        action.frame_id = m_frame_id;
        action.generate_headland = m_generate_headland;
        action.generate_route = true;
        action.generate_path = true;

        opennav_coverage_msgs::msg::Coordinates polygon;

        for (size_t i = 0; i + 1 < m_polygon.size(); i += 2)
        {
            opennav_coverage_msgs::msg::Coordinate coord;
            coord.axis1 = m_polygon[i];
            coord.axis2 = m_polygon[i + 1];
            polygon.coordinates.push_back(coord);
        }

        // Polygon schließen
        if (polygon.coordinates.front().axis1 != polygon.coordinates.back().axis1 ||
            polygon.coordinates.front().axis2 != polygon.coordinates.back().axis2)
        {
            polygon.coordinates.push_back(polygon.coordinates.front());
        }

        action.polygons.push_back(polygon);

        auto send_goal_options = rclcpp_action::Client<opennav_coverage_msgs::action::ComputeCoveragePath>::SendGoalOptions();
        send_goal_options.result_callback = std::bind(&CoverageClient::onCoverageResult, this, std::placeholders::_1);

        m_coverage_client->async_send_goal(action, send_goal_options);
    }

    void CoverageClient::onCoverageResult(const rclcpp_action::ClientGoalHandle<opennav_coverage_msgs::action::ComputeCoveragePath>::WrappedResult &result)
    {
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED)
        {
            RCLCPP_ERROR(get_logger(), "Calculation of coverage path failed (code %d)", static_cast<int>(result.code));
            return;
        }

        nav_msgs::msg::Path path = result.result->nav_path;

        if (path.poses.empty())
        {
            RCLCPP_ERROR(get_logger(), "Empty path (polygon too small or parameters inappropriate).");
            return;
        }

        m_path_publisher->publish(path);

        if (m_follow_path)
        {
            if(m_path_spacing > 0.0f)
            {
                nav_msgs::msg::Path dense_path;

                for (size_t i = 0; i < path.poses.size(); i++)
                {
                    if (i == 0)
                    {
                        dense_path.poses.push_back(path.poses[0]);
                        continue;
                    }

                    const auto &last_pose = path.poses[i - 1];
                    const auto &pose = path.poses[i];
                    const double delta_x = pose.pose.position.x - last_pose.pose.position.x;
                    const double delta_y = pose.pose.position.y - last_pose.pose.position.y;
                    const double distance = std::hypot(delta_x, delta_y);

                    if (distance < 1e-4f)
                    {
                        continue;
                    }

                    const size_t step_count = std::max<size_t>(1, static_cast<size_t>(std::ceil(distance / m_path_spacing)));

                    const auto orientation = pose.pose.orientation;
                    const auto last_orientation = last_pose.pose.orientation;
                    const double yaw = std::atan2(2.0 * (orientation.w * orientation.z + orientation.x * orientation.y), 1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z));
                    const double last_yaw = std::atan2(2.0 * (last_orientation.w * last_orientation.z + last_orientation.x * last_orientation.y), 1.0 - 2.0 * (last_orientation.y * last_orientation.y + last_orientation.z * last_orientation.z));
                    const double delta_yaw = std::atan2(std::sin(yaw - last_yaw), std::cos(yaw - last_yaw));

                    for (size_t step = 1; step <= step_count; step++)
                    {
                        const double step_amount = static_cast<double>(step) / static_cast<float>(step_count);
                        const double interpolated_yaw = last_yaw + step_amount * delta_yaw;

                        geometry_msgs::msg::PoseStamped pose;
                        pose.header = path.header;
                        pose.pose.position.x = last_pose.pose.position.x + step_amount * delta_x;
                        pose.pose.position.y = last_pose.pose.position.y + step_amount * delta_y;
                        pose.pose.orientation.z = std::sin(interpolated_yaw / 2.0);
                        pose.pose.orientation.w = std::cos(interpolated_yaw / 2.0);
                        dense_path.poses.push_back(pose);
                    }
                }

                RCLCPP_INFO(get_logger(), "Densified path published on %s", m_path_topic.c_str());
                followPath(dense_path);
            }
            else
            {
                RCLCPP_INFO(get_logger(), "path_spacing <= 0.0, Path not densified.");
                followPath(path);
            }
        }
        else
        {
            RCLCPP_INFO(get_logger(), "follow_path=false. Path only published on %s", m_path_topic.c_str());
        }
    }

    void CoverageClient::followPath(const nav_msgs::msg::Path &path)
    {
        if (!m_follow_client->action_server_is_ready())
        {
            RCLCPP_ERROR(get_logger(), "Action Action server '%s' is not ready.", m_action_name.c_str());
            return;
        }

        nav2_msgs::action::FollowPath::Goal follow_path_goal;
        follow_path_goal.path = path;
        follow_path_goal.path.header.frame_id = m_frame_id;
        follow_path_goal.controller_id = m_controller_id;
        follow_path_goal.goal_checker_id = m_goal_checker_id;

        auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::FollowPath>::SendGoalOptions();

        send_goal_options.feedback_callback = [this](auto, const std::shared_ptr<const nav2_msgs::action::FollowPath::Feedback> feedback)
        {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Remaining distance %.2f m, speed %.2f m/s.", feedback->distance_to_goal, feedback->speed);
        };

        send_goal_options.result_callback = [this](const rclcpp_action::ClientGoalHandle<nav2_msgs::action::FollowPath>::WrappedResult &result)
        {
            RCLCPP_INFO(get_logger(), "FollowPath finished (code %d).", static_cast<int>(result.code));
        };

        m_follow_client->async_send_goal(follow_path_goal, send_goal_options);
        RCLCPP_INFO(get_logger(), "FollowPath started.");
    }
}
