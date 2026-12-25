// Copyright 2026 Logivations GmbH. All Rights Reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <librealsense2/hpp/rs_internal.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "base_realsense_node.h"

using namespace std::chrono_literals;

namespace
{
const char* const CAMERA = "static_tf_camera";
const std::string INFRA_FRAME = std::string(CAMERA) + "_infra1_frame";
const std::string DEPTH_FRAME = std::string(CAMERA) + "_depth_frame";

// librealsense's software device in place of a camera: a stereo module with depth and infra1.
rs2::software_device makeDevice()
{
    rs2::software_device dev;
    dev.register_info(RS2_CAMERA_INFO_NAME, "Software D415");
    dev.register_info(RS2_CAMERA_INFO_SERIAL_NUMBER, "000000000001");
    dev.register_info(RS2_CAMERA_INFO_PHYSICAL_PORT, "none");
    dev.register_info(RS2_CAMERA_INFO_FIRMWARE_VERSION, "0.0.0.0");
    dev.register_info(RS2_CAMERA_INFO_PRODUCT_ID, "0AD3");
    auto stereo = dev.add_sensor("Stereo Module");
    stereo.add_read_only_option(RS2_OPTION_DEPTH_UNITS, 0.001f);
    const rs2_intrinsics intrinsics{848, 480, 424.f, 240.f, 420.f, 420.f, RS2_DISTORTION_BROWN_CONRADY, {0, 0, 0, 0, 0}};
    auto depth = stereo.add_video_stream({RS2_STREAM_DEPTH, 0, 1, 848, 480, 6, 2, RS2_FORMAT_Z16, intrinsics}, true);
    auto infra = stereo.add_video_stream({RS2_STREAM_INFRARED, 1, 2, 848, 480, 6, 1, RS2_FORMAT_Y8, intrinsics}, true);
    depth.register_extrinsics_to(infra, {{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0.f, 0.f, 0.f}});
    return dev;
}

// child frame -> stamp of its transform
using Frames = std::map<std::string, rclcpp::Time>;
}  // namespace

class StaticTfPublisher : public ::testing::Test
{
protected:
    void SetUp() override
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides({{"camera_name", CAMERA},
                                     {"base_frame_id", "link"},
                                     {"tf_publish_rate", 20.0},
                                     {"enable_infra1", false}});
        _node = std::make_shared<rclcpp::Node>(CAMERA, options);
        _observer = std::make_shared<rclcpp::Node>("static_tf_observer");
        _executor.add_node(_node);
        _executor.add_node(_observer);
        _spinner = std::thread([this]() { _executor.spin(); });
        _camera = std::make_unique<realsense2_camera::BaseRealSenseNode>(
            *_node, makeDevice(), std::make_shared<realsense2_camera::Parameters>(*_node));
        _camera->publishTopics();
    }

    void TearDown() override
    {
        _camera.reset();
        _executor.cancel();
        _spinner.join();
    }

    static bool waitFor(const std::function<bool()>& condition, std::chrono::seconds timeout = 10s)
    {
        const auto end = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < end)
        {
            if (condition())
                return true;
            std::this_thread::sleep_for(5ms);
        }
        return condition();
    }

    // Ids of the camera's /tf_static publishers seen in the ROS graph during `duration`.
    std::set<std::vector<uint8_t>> publishersDuring(std::chrono::milliseconds duration)
    {
        std::set<std::vector<uint8_t>> ids;
        const auto end = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < end)
        {
            for (const auto& info : _observer->get_publishers_info_by_topic("/tf_static"))
                if (info.node_name() == CAMERA)
                    ids.emplace(info.endpoint_gid().begin(), info.endpoint_gid().end());
            std::this_thread::sleep_for(5ms);
        }
        return ids;
    }

    // Transforms of the first message a subscriber gets that joins now.
    Frames lateJoiner()
    {
        auto frames = std::make_shared<Frames>();
        auto done = std::make_shared<std::atomic<bool>>(false);
        auto subscription = _observer->create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf_static", rclcpp::QoS(100).transient_local(),
            [frames, done](tf2_msgs::msg::TFMessage::ConstSharedPtr msg)
            {
                for (const auto& tf : msg->transforms)
                    if (!*done && tf.child_frame_id.rfind(CAMERA, 0) == 0)
                        frames->emplace(tf.child_frame_id, rclcpp::Time(tf.header.stamp));
                if (!frames->empty())
                    *done = true;
            });
        waitFor([done]() { return done->load(); });
        return *done ? *frames : Frames();
    }

    std::shared_ptr<rclcpp::Node> _node, _observer;
    rclcpp::executors::MultiThreadedExecutor _executor;
    std::thread _spinner;
    std::unique_ptr<realsense2_camera::BaseRealSenseNode> _camera;
};

// With tf_publish_rate > 0 every period created a new /tf_static publisher: each one is a change of
// the ROS graph for every process. The transforms still have to be repeated, for rosbags that are
// played from the middle.
TEST_F(StaticTfPublisher, repeats_the_transforms_on_the_same_publisher)
{
    ASSERT_TRUE(waitFor([this]() { return !publishersDuring(10ms).empty(); }));
    EXPECT_EQ(1u, publishersDuring(1000ms).size());

    const Frames first = lateJoiner();
    ASSERT_EQ(1u, first.count(DEPTH_FRAME));
    EXPECT_TRUE(waitFor([&]()
    {
        const Frames later = lateJoiner();
        return later.count(DEPTH_FRAME) && later.at(DEPTH_FRAME) > first.at(DEPTH_FRAME);
    }));
}

// A subscriber that joins after a stream was switched on or off gets the transforms of the streams
// that are enabled now, not those of an earlier set.
TEST_F(StaticTfPublisher, late_joiner_gets_the_transforms_of_the_enabled_streams)
{
    ASSERT_EQ(0u, lateJoiner().count(INFRA_FRAME));

    ASSERT_TRUE(_node->set_parameter({"enable_infra1", true}).successful);
    EXPECT_TRUE(waitFor([this]() { return lateJoiner().count(INFRA_FRAME) == 1u; }));

    ASSERT_TRUE(_node->set_parameter({"enable_infra1", false}).successful);
    EXPECT_TRUE(waitFor([this]()
    {
        const Frames frames = lateJoiner();
        return frames.count(DEPTH_FRAME) == 1u && frames.count(INFRA_FRAME) == 0u;
    }));
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
