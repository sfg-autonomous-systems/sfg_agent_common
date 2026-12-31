#include "sfg_hardware_interface/locomotion_controller_base.hpp"

#include <cmath>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "sfg_utils/agent_utils.hpp"
#include "sfg_utils/fqn/ros_fqn_builder.hpp"

namespace sfg_hardware_interface
{
    template <typename VectorType>
    bool is_finite(const VectorType &vector)
    {
        return std::isfinite(vector.x) && std::isfinite(vector.y) && std::isfinite(vector.z);
    }

    LocomotionControllerBase::LocomotionControllerBase(const std::string &name, const rclcpp::NodeOptions &options) : Node(name, options)
    {
        // Declare and retrieve ROS parameters.
        m_cmd_timeout = declare_parameter(
            "cmd_timeout",
            0.25f,
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description(
                    "Messages that have been received with a timestamp older "
                    "than this value will be ignored. Unit is [s]."));

        // The trailing return type is required because else Eigen returns a lazily evaluated expression that relies on the local matrix 'parsed_ranges'.
        auto declare_ranges_parameter = [this](
                                            const std::string &parameter_name,
                                            const std::string &description,
                                            const std::vector<double> &default_values) -> RangesMatrix
        {
            auto descriptor = rcl_interfaces::msg::ParameterDescriptor();
            descriptor.set__read_only(true);
            descriptor.set__description(description);
            descriptor.set__additional_constraints(
                std::to_string(RangesMatrix::ColsAtCompileTime) + " values per axis (order: x, y, z), ordered: negative value <= 0 <= positive value.");

            const auto raw_ranges = declare_parameter(parameter_name, default_values, descriptor);
            if (raw_ranges.size() != static_cast<size_t>(RangesMatrix::SizeAtCompileTime))
            {
                throw std::runtime_error("The parameter '" + parameter_name + "' must contain exactly " + std::to_string(RangesMatrix::SizeAtCompileTime) + " values.");
            }

            const auto parsed_ranges = Eigen::Matrix<double, RangesMatrix::ColsAtCompileTime, RangesMatrix::RowsAtCompileTime>(raw_ranges.data()).transpose().eval();
            if (!parsed_ranges.allFinite())
            {
                throw std::runtime_error("The parameter '" + parameter_name + "' must contain only finite values.");
            }

            if ((parsed_ranges.col(0).array() > 0.0).any() || (parsed_ranges.col(1).array() < 0.0).any())
            {
                throw std::runtime_error("The parameter '" + parameter_name + "' must satisfy: " + descriptor.additional_constraints);
            }
            return parsed_ranges.cast<float>();
        };

        auto validate_dead_bands = [](const std::string &kind, const RangesMatrix &dead_bands, const RangesMatrix &limits)
        {
            if ((dead_bands.col(0).array() < limits.col(0).array()).any() || (dead_bands.col(1).array() > limits.col(1).array()).any())
            {
                throw std::runtime_error("The parameter '" + kind + "_dead_bands' must lie within '" + kind + "_limits'.");
            }
        };

        m_linear_dead_bands = declare_ranges_parameter(
            "linear_dead_bands",
            "Linear velocity dead band along each axis in [m/s]: [negative edge, positive edge]. "
            "Incoming command values inside the dead band become 0.",
            std::vector<double>{
                -0.05, 0.05,
                -0.05, 0.05,
                -0.05, 0.05});

        m_linear_limits = declare_ranges_parameter(
            "linear_limits",
            "Signed linear velocity limits along each axis in [m/s]: [max negative speed, max positive speed]. "
            "The final command is clamped to these limits.",
            std::vector<double>{
                -0.5, 0.5,
                -0.5, 0.5,
                -0.5, 0.5});

        m_angular_dead_bands = declare_ranges_parameter(
            "angular_dead_bands",
            "Angular velocity dead band around each axis in [rad/s]: [negative edge, positive edge]. "
            "Incoming command values inside the dead band become 0.",
            std::vector<double>{
                -0.05, 0.05,
                -0.05, 0.05,
                -0.05, 0.05});

        m_angular_limits = declare_ranges_parameter(
            "angular_limits",
            "Signed angular velocity limits around each axis in [rad/s]: [max negative speed, max positive speed]. "
            "The final command is clamped to these limits.",
            std::vector<double>{
                -1.0, 1.0,
                -1.0, 1.0,
                -1.0, 1.0});

        validate_dead_bands("linear", m_linear_dead_bands, m_linear_limits);
        validate_dead_bands("angular", m_angular_dead_bands, m_angular_limits);

        m_odom_frame_id = declare_parameter<std::string>(
            "odom_frame_id",
            sfg_utils::agent_utils::sanitize_agent_name(sfg_utils::agent_utils::get_agent_name()) + "/odom",
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The frame ID of the odometry frame."));

        m_base_link_frame_id = declare_parameter<std::string>(
            "base_link_frame_id",
            sfg_utils::agent_utils::sanitize_agent_name(sfg_utils::agent_utils::get_agent_name()) + "/base_link",
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The frame ID of the robot base link."));

        m_action_map = {
            {"arm", std::bind(&LocomotionControllerBase::arm, this)},
            {"disarm", std::bind(&LocomotionControllerBase::disarm, this)},
            {"emergency_stop", std::bind(&LocomotionControllerBase::emergency_stop, this)},
        };

        using namespace sfg_utils::fqn;

        // Set up interfaces.
        m_cmd_vel_subscriber = create_subscription<geometry_msgs::msg::TwistStamped>(
            RosFqnBuilder().resource(Resource::CmdVel).build(RosFqnSegment::Resource),
            rclcpp::SensorDataQoS(),
            std::bind(&LocomotionControllerBase::cmd_vel_callback, this, std::placeholders::_1));
        m_cmd_vel_reset_timer = create_wall_timer(
            std::chrono::duration<float>(m_cmd_timeout),
            std::bind(&LocomotionControllerBase::reset_cmd_callback, this));
        m_odometry_publisher = create_publisher<nav_msgs::msg::Odometry>(RosFqnBuilder().resource(Resource::Odom).build(RosFqnSegment::Resource), 10);
        m_tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        m_trigger_action_service = create_service<sfg_hardware_interface_msgs::srv::TriggerAction>(
            RosFqnBuilder().resource(Resource::TriggerAction).build(RosFqnSegment::Resource),
            std::bind(&LocomotionControllerBase::trigger_action_callback, this, std::placeholders::_1, std::placeholders::_2));
    }

    void LocomotionControllerBase::arm()
    {
        throw UnsupportedActionException();
    }

    void LocomotionControllerBase::disarm()
    {
        throw UnsupportedActionException();
    };

    void LocomotionControllerBase::emergency_stop()
    {
        throw UnsupportedActionException();
    };

    void LocomotionControllerBase::adjust_cmd(geometry_msgs::msg::TwistStamped &cmd)
    {
        (void)cmd;
    }

    void LocomotionControllerBase::add_action(const std::string &name, std::function<void()> function)
    {
        if (m_action_map.find(name) != m_action_map.end())
        {
            RCLCPP_ERROR(get_logger(), "Cannot add action '%s' because it is already registered.", name.c_str());
            return;
        }
        m_action_map[name] = function;
    }

    bool LocomotionControllerBase::try_publish_odometry(
        const rclcpp::Time &stamp,
        const geometry_msgs::msg::PoseWithCovariance &pose,
        const geometry_msgs::msg::TwistWithCovariance &twist)
    {
        const auto quaternion_norm = std::sqrt(
            pose.pose.orientation.x * pose.pose.orientation.x +
            pose.pose.orientation.y * pose.pose.orientation.y +
            pose.pose.orientation.z * pose.pose.orientation.z +
            pose.pose.orientation.w * pose.pose.orientation.w);

        constexpr auto quaternion_norm_tolerance = 4e-3;

        if (!std::isfinite(quaternion_norm) || std::abs(quaternion_norm - 1.0) > quaternion_norm_tolerance)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Ignoring odometry message with a non-normalized orientation (norm: %f).", quaternion_norm);
            return false;
        }

        if (!is_finite(pose.pose.position) || !is_finite(twist.twist.linear) || !is_finite(twist.twist.angular))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Ignoring odometry message with non-finite values.");
            return false;
        }

        auto msg = std::make_unique<nav_msgs::msg::Odometry>();
        msg->header.stamp = stamp;
        msg->header.frame_id = m_odom_frame_id;
        msg->child_frame_id = m_base_link_frame_id;
        msg->pose = pose;
        msg->twist = twist;

        geometry_msgs::msg::TransformStamped transform;
        transform.header = msg->header;
        transform.child_frame_id = msg->child_frame_id;
        transform.transform.translation.x = pose.pose.position.x;
        transform.transform.translation.y = pose.pose.position.y;
        transform.transform.translation.z = pose.pose.position.z;
        transform.transform.rotation = pose.pose.orientation;

        m_odometry_publisher->publish(std::move(msg));
        m_tf_broadcaster->sendTransform(transform);
        return true;
    }

    void LocomotionControllerBase::cmd_vel_callback(const geometry_msgs::msg::TwistStamped::ConstSharedPtr &msg)
    {
        if (std::abs((now() - msg->header.stamp).seconds()) >= m_cmd_timeout)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Received command message outside the accepted time window. Ignoring.");
            return;
        }

        auto cmd = *msg;

        try
        {
            cmd.twist.linear = apply_dead_bands(cmd.twist.linear, m_linear_dead_bands);
            cmd.twist.angular = apply_dead_bands(cmd.twist.angular, m_angular_dead_bands);
            adjust_cmd(cmd);

            if (!is_finite(cmd.twist.linear) || !is_finite(cmd.twist.angular))
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Received command message with non-finite values. Ignoring.");
                return;
            }

            cmd.header = msg->header;
            cmd.twist.linear = apply_limits(cmd.twist.linear, m_linear_limits);
            cmd.twist.angular = apply_limits(cmd.twist.angular, m_angular_limits);
            apply_cmd(cmd);
        }
        catch (const std::exception &exception)
        {
            RCLCPP_ERROR(get_logger(), "Failed to apply command message: %s", exception.what());
        }
        m_cmd_vel_reset_timer->reset();
    }

    void LocomotionControllerBase::reset_cmd_callback()
    {
        auto msg = geometry_msgs::msg::TwistStamped();
        msg.header.stamp = now();

        try
        {
            apply_cmd(msg);
            m_cmd_vel_reset_timer->cancel();
        }
        catch (const std::exception &exception)
        {
            RCLCPP_ERROR(get_logger(), "Failed to apply command message: %s", exception.what());
        }
    }

    void LocomotionControllerBase::trigger_action_callback(
        const std::shared_ptr<sfg_hardware_interface_msgs::srv::TriggerAction::Request> request,
        std::shared_ptr<sfg_hardware_interface_msgs::srv::TriggerAction::Response> response)
    {
        auto iterator = m_action_map.find(request->action);

        if (iterator == m_action_map.end())
        {
            response->message = "Failed to trigger action: The action '" + request->action + "' is unknown.\n";
            response->message += "Available actions are: ";

            for (const auto &pair : m_action_map)
            {
                response->message += pair.first + ", ";
            }
            response->message = response->message.substr(0, response->message.size() - 2);
            response->result = sfg_hardware_interface_msgs::srv::TriggerAction::Response::UNSUPPORTED;
            return;
        }

        try
        {
            iterator->second();
        }
        catch (const UnsupportedActionException &exception)
        {
            response->message = "Failed to trigger action: The action '" + request->action + "' is not supported by this locomotion controller.";
            response->result = sfg_hardware_interface_msgs::srv::TriggerAction::Response::UNSUPPORTED;
            return;
        }
        catch (const std::exception &exception)
        {
            response->message = "Failed to trigger action: The action '" + request->action + "' threw an exception: ";
            response->message += exception.what();
            response->result = sfg_hardware_interface_msgs::srv::TriggerAction::Response::FAILURE;
            return;
        }
        response->result = sfg_hardware_interface_msgs::srv::TriggerAction::Response::SUCCESS;
    }

    geometry_msgs::msg::Vector3 LocomotionControllerBase::apply_dead_bands(const geometry_msgs::msg::Vector3 &velocity, const RangesMatrix &dead_bands)
    {
        Eigen::Array3f dead_banded_velocity(
            static_cast<float>(velocity.x),
            static_cast<float>(velocity.y),
            static_cast<float>(velocity.z));

        dead_banded_velocity = (dead_banded_velocity >= dead_bands.array().col(0) && dead_banded_velocity <= dead_bands.array().col(1)).select(0.0f, dead_banded_velocity);

        geometry_msgs::msg::Vector3 result;
        result.x = dead_banded_velocity.x();
        result.y = dead_banded_velocity.y();
        result.z = dead_banded_velocity.z();
        return result;
    }

    geometry_msgs::msg::Vector3 LocomotionControllerBase::apply_limits(const geometry_msgs::msg::Vector3 &velocity, const RangesMatrix &limits)
    {
        Eigen::Array3f limited_velocity(
            static_cast<float>(velocity.x),
            static_cast<float>(velocity.y),
            static_cast<float>(velocity.z));

        // 1. Clamp each axis to its max negative/positive speed.
        limited_velocity = limited_velocity.max(limits.array().col(0)).min(limits.array().col(1));

        // 2. Limit the total speed to the largest configured max speed.
        const float max_speed = limits.array().abs().maxCoeff();
        const float speed = limited_velocity.matrix().norm();

        if (speed > max_speed)
        {
            limited_velocity *= max_speed / speed;
        }

        geometry_msgs::msg::Vector3 result;
        result.x = limited_velocity.x();
        result.y = limited_velocity.y();
        result.z = limited_velocity.z();
        return result;
    }
}
