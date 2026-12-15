#pragma once

#include <mutex>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_costmap_2d/layer.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace sfg_costmap_plugins
{
    /**
     * Costmap layer that adds a Wi-Fi connectivity penalty on top of the costs of all previous layers.
     *
     * The penalty is read from a nav_msgs/OccupancyGrid whose cells hold a normalized penalty q in [0, 100]
     * (0 = connectivity requirement met, 100 = not met, -1 = unknown). Each master cell below
     * INSCRIBED_INFLATED_OBSTACLE becomes
     *
     *     min(cost + weight * q / 100 * MAX_NON_OBSTACLE, MAX_NON_OBSTACLE)
     *
     * Cells that are obstacles, inscribed or unknown are never modified, and the layer never creates an
     * obstacle. Load it as the last plugin of the costmap so that it sees the final obstacle and inflation
     * costs. With weight = 0 the costmap is identical to the one without this layer.
     */
    class WifiLayer : public nav2_costmap_2d::Layer
    {
    public:
        WifiLayer() = default;
        ~WifiLayer() override = default;

        void onInitialize() override;
        void deactivate() override;
        void reset() override;
        bool isClearable() override { return false; }

        void updateBounds(double robot_x, double robot_y, double robot_yaw, double *min_x, double *min_y, double *max_x, double *max_y) override;
        void updateCosts(nav2_costmap_2d::Costmap2D &master_grid, int min_i, int min_j, int max_i, int max_j) override;

    private:
        void on_penalty_grid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid);
        rcl_interfaces::msg::SetParametersResult on_set_parameters(const std::vector<rclcpp::Parameter> &parameters);

        /// Penalty in [0, 1] at a world position. Unknown and outside cells return m_unknown_penalty.
        double penalty_at(double world_x, double world_y) const;

        // ROS parameters
        std::string m_map_topic;
        bool m_map_subscribe_transient_local{true};
        double m_weight{0.5};
        double m_unknown_penalty{1.0};

        std::mutex m_mutex;
        nav_msgs::msg::OccupancyGrid::ConstSharedPtr m_grid;
        bool m_needs_full_update{false};

        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr m_grid_subscription;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr m_parameter_callback_handle;
    };
}
