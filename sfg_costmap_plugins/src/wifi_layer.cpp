#include "sfg_costmap_plugins/wifi_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <stdexcept>
#include <string>

namespace sfg_costmap_plugins
{
    void WifiLayer::onInitialize()
    {
        auto node = node_.lock();
        if (!node)
        {
            throw std::runtime_error{"Failed to lock node"};
        }

        const auto description = [](const char *text)
        {
            return rcl_interfaces::msg::ParameterDescriptor().set__description(text);
        };

        enabled_ = node->declare_or_get_parameter(
            getFullName("enabled"),
            true,
            description("Whether the Wi-Fi layer adds its penalty to the costmap."));
        m_map_topic = node->declare_or_get_parameter(
            getFullName("map_topic"),
            std::string("wifi_penalty"),
            description("Topic of the Wi-Fi penalty grid (nav_msgs/OccupancyGrid, 0..100, -1 = unknown)."));
        m_weight = node->declare_or_get_parameter(
            getFullName("weight"),
            0.5,
            description("Weight of the Wi-Fi penalty: adds weight * penalty * 252 to a cell cost, capped below lethal. "
                        "0 disables the effect; values < 0 are treated as 0."));
        m_unknown_penalty = node->declare_or_get_parameter(
            getFullName("unknown_penalty"),
            1.0,
            description("Penalty in [0, 1] for unknown cells and cells outside the penalty grid. Clamped to [0, 1]."));

        if (m_weight < 0.0)
        {
            RCLCPP_WARN(logger_, "%s: weight must be >= 0, got %f. Using 0.", name_.c_str(), m_weight);
            m_weight = 0.0;
        }

        m_unknown_penalty = std::clamp(m_unknown_penalty, 0.0, 1.0);

        m_grid_subscription = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
            m_map_topic, std::bind(&WifiLayer::on_penalty_grid, this, std::placeholders::_1), rclcpp::QoS(10).reliable().transient_local());

        RCLCPP_INFO(logger_, "%s: subscribed to '%s', weight %.3f, unknown penalty %.3f.", name_.c_str(), m_map_topic.c_str(), m_weight, m_unknown_penalty);

        // The layer has no notion of stale data. Before the first grid arrives it simply adds nothing.
        current_ = true;
    }

    void WifiLayer::reset()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_needs_full_update = true;
        current_ = true;
    }

    void WifiLayer::on_penalty_grid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid)
    {
        const auto &global_frame = layered_costmap_->getGlobalFrameID();
        if (!grid->header.frame_id.empty() && grid->header.frame_id != global_frame)
        {
            RCLCPP_WARN(logger_, "%s: penalty grid is in frame '%s', but the costmap is in '%s'. Ignoring it.", name_.c_str(), grid->header.frame_id.c_str(), global_frame.c_str());
            return;
        }

        const auto &orientation = grid->info.origin.orientation;
        if (std::abs(orientation.x) > 1e-6 || std::abs(orientation.y) > 1e-6 || std::abs(orientation.z) > 1e-6)
        {
            RCLCPP_WARN(logger_, "%s: rotated penalty grids are not supported. Ignoring it.", name_.c_str());
            return;
        }

        const auto expected_size = static_cast<std::size_t>(grid->info.width) * grid->info.height;
        if (grid->info.resolution <= 0.0F || grid->data.size() != expected_size)
        {
            RCLCPP_WARN(logger_, "%s: malformed penalty grid. Ignoring it.", name_.c_str());
            return;
        }

        std::lock_guard<std::mutex> lock(m_mutex);
        m_grid = grid;
        m_needs_full_update = true;
    }

    void WifiLayer::updateBounds(double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/, double *min_x, double *min_y, double *max_x, double *max_y)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_grid)
        {
            return;
        }

        // A rolling window costmap is re-assembled every cycle, so it always needs the whole grid. A static one only
        // after a new grid or a reset.
        if (!layered_costmap_->isRolling() && !m_needs_full_update)
        {
            return;
        }

        if (!enabled_ && !m_needs_full_update)
        {
            return;
        }

        const auto &info = m_grid->info;
        const double origin_x = info.origin.position.x;
        const double origin_y = info.origin.position.y;
        *min_x = std::min(*min_x, origin_x);
        *min_y = std::min(*min_y, origin_y);
        *max_x = std::max(*max_x, origin_x + info.width * info.resolution);
        *max_y = std::max(*max_y, origin_y + info.height * info.resolution);
        m_needs_full_update = false;
    }

    void WifiLayer::updateCosts(nav2_costmap_2d::Costmap2D &master_grid, int min_i, int min_j, int max_i, int max_j)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!enabled_ || !m_grid || m_weight <= 0.0)
        {
            return;
        }

        for (int j = min_j; j < max_j; ++j)
        {
            for (int i = min_i; i < max_i; ++i)
            {
                const unsigned char cost = master_grid.getCost(i, j);
                // Leaves lethal, inscribed and unknown cells (253, 254, 255) untouched.
                if (cost > nav2_costmap_2d::MAX_NON_OBSTACLE)
                {
                    continue;
                }

                double world_x = 0.0;
                double world_y = 0.0;
                master_grid.mapToWorld(i, j, world_x, world_y);

                const double penalty = penalty_at(world_x, world_y);
                if (penalty <= 0.0)
                {
                    continue;
                }

                const double new_cost = std::min(static_cast<double>(cost) + std::round(m_weight * static_cast<double>(nav2_costmap_2d::MAX_NON_OBSTACLE) * penalty), static_cast<double>(nav2_costmap_2d::MAX_NON_OBSTACLE));
                master_grid.setCost(i, j, static_cast<unsigned char>(new_cost));
            }
        }
    }

    double WifiLayer::penalty_at(double world_x, double world_y) const
    {
        const auto &info = m_grid->info;
        const double grid_x = std::floor((world_x - info.origin.position.x) / info.resolution);
        const double grid_y = std::floor((world_y - info.origin.position.y) / info.resolution);
        if (grid_x < 0.0 || grid_y < 0.0 || grid_x >= info.width || grid_y >= info.height)
        {
            return m_unknown_penalty;
        }

        const auto index = static_cast<std::size_t>(grid_y) * info.width + static_cast<std::size_t>(grid_x);
        const std::int8_t value = m_grid->data[index];
        if (value < 0)
        {
            return m_unknown_penalty;
        }
        return std::min<double>(value, 100.0) / 100.0;
    }
}

PLUGINLIB_EXPORT_CLASS(sfg_costmap_plugins::WifiLayer, nav2_costmap_2d::Layer)
