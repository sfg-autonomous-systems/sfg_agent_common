#pragma once

#include <magic_enum/magic_enum.hpp>

namespace sfg_utils::fqn
{
    enum class Resource
    {
        AgentHeartbeat,
        CameraInfo,
        CmdVel,
        ImageCompressed,
        ImageRaw,
        Imu,
        JointStates,
        LinkStatus,
        Odom,
        PointCloud,
        RobotDescription,
        TriggerAction,

        // Must remain the last value, see the specialization below.
        Custom
    };
}

template <>
struct magic_enum::customize::enum_range<sfg_utils::fqn::Resource>
{
    static constexpr int min = 0;
    static constexpr int max = static_cast<int>(sfg_utils::fqn::Resource::Custom);
};
