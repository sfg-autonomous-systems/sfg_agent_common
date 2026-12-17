#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <thread>

// Forward declare the client so we don't need ViconDataStreamSDK_CPP as a public dependency.
namespace ViconDataStreamSDK::CPP
{
    class Client;
}

namespace sfg_hardware_interface
{
    class ViconLocalizer final : public rclcpp::Node
    {
    public:
        ViconLocalizer(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
        ViconLocalizer(const ViconLocalizer &) = delete;
        ViconLocalizer &operator=(const ViconLocalizer &) = delete;
        ViconLocalizer(ViconLocalizer &&) = delete;
        ViconLocalizer &operator=(ViconLocalizer &&) = delete;
        ~ViconLocalizer() override;

    private:
        void initialize_client();
        void poll_client();
        void process_frame();

        // ROS parameters
        std::string m_server_address;
        std::uint32_t m_buffer_size;
        std::string m_subject_name;
        std::string m_map_frame_id;
        std::string m_odom_frame_id;
        std::string m_marker_frame_id;
        std::string m_base_link_frame_id;

        std::unique_ptr<ViconDataStreamSDK::CPP::Client> m_client;
        std::thread m_client_polling_thread;
        std::atomic<bool> m_done;

        std::unique_ptr<tf2_ros::Buffer> m_transform_buffer;
        std::unique_ptr<tf2_ros::TransformListener> m_transform_listener;
        std::unique_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    };
}
