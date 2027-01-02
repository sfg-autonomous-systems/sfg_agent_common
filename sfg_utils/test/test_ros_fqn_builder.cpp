#include <gtest/gtest.h>
#include <stdexcept>
#include <string>

#include "sfg_utils/fqn/ros_fqn_builder.hpp"

using namespace sfg_utils::fqn;

class RosFQNBuilderTest : public ::testing::Test
{
protected:
    // Returns the message of the 'std::runtime_error' thrown by 'build()', or an empty string if nothing was thrown.
    static std::string get_build_error(const RosFqnBuilder &builder)
    {
        try
        {
            static_cast<void>(builder.build());
        }
        catch (const std::runtime_error &error)
        {
            return error.what();
        }
        return "";
    }

    RosFqnBuilder scope_builder = RosFqnBuilder().scope(Scope::Global);
    RosFqnBuilder agent_builder = scope_builder.agent("robot");
    RosFqnBuilder component_builder = agent_builder.component(Component::Camera, "front");
    RosFqnBuilder stream_builder = component_builder.stream(Stream::Color);
};

TEST_F(RosFQNBuilderTest, AllowedResourcesAreBuilt)
{
    EXPECT_EQ(scope_builder.resource(Resource::AgentHeartbeat).build(), "/global/agent_heartbeat");
    EXPECT_EQ(agent_builder.resource(Resource::RobotDescription).build(), "/global/robot/robot_description");
    EXPECT_EQ(component_builder.resource(Resource::CameraInfo).build(), "/global/robot/camera_front/camera_info");
    EXPECT_EQ(component_builder.resource(Resource::TriggerAction).build(), "/global/robot/camera_front/trigger_action");
    EXPECT_EQ(stream_builder.resource(Resource::ImageRaw).build(), "/global/robot/camera_front/color/image_raw");
    EXPECT_EQ(stream_builder.resource(Resource::ImageRaw, "left").build(), "/global/robot/camera_front/color/image_raw_left");
}

TEST_F(RosFQNBuilderTest, CustomResourceIsAllowedAfterEverySegment)
{
    EXPECT_EQ(scope_builder.resource(Resource::Custom, "foo").build(), "/global/foo");
    EXPECT_EQ(agent_builder.resource(Resource::Custom, "foo").build(), "/global/robot/foo");
    EXPECT_EQ(component_builder.resource(Resource::Custom, "foo").build(), "/global/robot/camera_front/foo");
    EXPECT_EQ(stream_builder.resource(Resource::Custom, "foo").build(), "/global/robot/camera_front/color/foo");
}

TEST_F(RosFQNBuilderTest, DisallowedResourcesAreRejected)
{
    EXPECT_THROW(static_cast<void>(scope_builder.resource(Resource::RobotDescription).build()), std::runtime_error);
    EXPECT_THROW(static_cast<void>(scope_builder.resource(Resource::CmdVel).build()), std::runtime_error);
    EXPECT_THROW(static_cast<void>(agent_builder.resource(Resource::AgentHeartbeat).build()), std::runtime_error);
    EXPECT_THROW(static_cast<void>(agent_builder.resource(Resource::CmdVel).build()), std::runtime_error);

    for (const auto &builder : {component_builder, stream_builder})
    {
        EXPECT_THROW(static_cast<void>(builder.resource(Resource::AgentHeartbeat).build()), std::runtime_error);
        EXPECT_THROW(static_cast<void>(builder.resource(Resource::RobotDescription).build()), std::runtime_error);
    }
}

TEST_F(RosFQNBuilderTest, ErrorMessageListsAllowedResources)
{
    const auto agent_error = get_build_error(agent_builder.resource(Resource::CmdVel));
    EXPECT_NE(agent_error.find("Resource 'CmdVel' is not allowed for the segment 'Agent'."), std::string::npos) << agent_error;
    EXPECT_NE(agent_error.find("Allowed resources are 'RobotDescription|Custom'."), std::string::npos) << agent_error;

    const auto component_error = get_build_error(component_builder.resource(Resource::RobotDescription));
    EXPECT_NE(component_error.find("Resource 'RobotDescription' is not allowed for the segment 'Component'."), std::string::npos) << component_error;
    EXPECT_NE(component_error.find("CameraInfo|CmdVel"), std::string::npos) << component_error;
    EXPECT_EQ(component_error.find("AgentHeartbeat"), std::string::npos) << component_error;
}

TEST_F(RosFQNBuilderTest, InvalidResourceArgumentsAreRejected)
{
    EXPECT_THROW(scope_builder.resource(Resource::Custom), std::invalid_argument);
    // This value has several bits set and does not name an enumerator.
    EXPECT_THROW(scope_builder.resource(static_cast<Resource>(0xFFF0)), std::invalid_argument);
}

TEST_F(RosFQNBuilderTest, PartialNamesAreBuilt)
{
    // The preceding segment is not part of the range, so every resource is allowed.
    EXPECT_EQ(RosFqnBuilder().resource(Resource::CmdVel).build(RosFqnSegment::Resource), "cmd_vel");
    EXPECT_EQ(scope_builder.resource(Resource::CmdVel).build(RosFqnSegment::Resource), "cmd_vel");
    EXPECT_EQ(stream_builder.resource(Resource::ImageRaw).build(RosFqnSegment::Component, RosFqnSegment::Resource), "camera_front/color/image_raw");
    EXPECT_EQ(stream_builder.build(RosFqnSegment::Scope, RosFqnSegment::Agent), "/global/robot");

    EXPECT_THROW(
        static_cast<void>(component_builder.resource(Resource::RobotDescription).build(RosFqnSegment::Component, RosFqnSegment::Resource)),
        std::runtime_error);
}

TEST_F(RosFQNBuilderTest, ResetRemovesResource)
{
    const auto builder = agent_builder.resource(Resource::RobotDescription);

    EXPECT_THROW(static_cast<void>(builder.reset(RosFqnSegment::Resource).build()), std::runtime_error);
    EXPECT_THROW(static_cast<void>(builder.reset().build()), std::runtime_error);
    EXPECT_EQ(builder.reset(RosFqnSegment::Resource).resource(Resource::Custom, "foo").build(), "/global/robot/foo");
    // The builder is immutable, so the original is unaffected.
    EXPECT_EQ(builder.build(), "/global/robot/robot_description");
}

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
