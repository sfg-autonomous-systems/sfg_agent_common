#pragma once

#include <nav2_msgs/action/follow_path.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opennav_coverage_msgs/action/compute_coverage_path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>
#include <vector>

namespace sfg_nav2
{
    class CoverageClient : public rclcpp::Node
    {
    public:
        CoverageClient(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    private:
        void run();
        void onCoverageResult(const rclcpp_action::ClientGoalHandle<opennav_coverage_msgs::action::ComputeCoveragePath>::WrappedResult &result);
        void followPath(const nav_msgs::msg::Path &path);

        // ROS parameters
        std::string m_action_name;
        std::string m_controller_id;
        std::string m_coverage_action_name;
        std::string m_frame_id;
        std::string m_goal_checker_id;
        std::string m_path_topic;
        std::vector<double> m_polygon;
        float m_path_spacing;
        bool m_generate_headland;
        bool m_follow_path;

        rclcpp_action::Client<opennav_coverage_msgs::action::ComputeCoveragePath>::SharedPtr m_coverage_client;
        rclcpp_action::Client<nav2_msgs::action::FollowPath>::SharedPtr m_follow_client;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_publisher;
        rclcpp::TimerBase::SharedPtr m_timer;
    };
} // namespace sfg_nav2
