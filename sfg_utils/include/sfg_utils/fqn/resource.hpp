#pragma once

#include <cctype>
#include <magic_enum/magic_enum_flags.hpp>

namespace sfg_utils::fqn
{
    enum class Resource : std::uint64_t
    {
        AgentHeartbeat = 1 << 1,
        CameraInfo = 1 << 2,
        CmdVel = 1 << 3,
        FollowPath = 1 << 4,
        ImageCompressed = 1 << 5,
        ImageRaw = 1 << 6,
        Imu = 1 << 7,
        JointStates = 1 << 8,
        LinkStatus = 1 << 9,
        Odom = 1 << 10,
        PointCloud = 1 << 11,
        RobotDescription = 1 << 12,
        TriggerAction = 1 << 13,

        None = 0,
        Custom = 1,
        All = ~None
    };
}

template <>
struct magic_enum::customize::enum_range<sfg_utils::fqn::Resource>
{
    static constexpr auto is_flags = true;
};