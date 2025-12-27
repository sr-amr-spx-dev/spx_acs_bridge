/**
 * @file acs_bridge_node_exe.cpp
 * @brief ACS Bridge Node executable entry point
 * @author SPX Development Team
 * @date 2025-12-27
 *
 * @copyright Copyright (c) 2025 Syscon Robotics
 * @license Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0
 */

#include <spx_acs_bridge/acs_bridge_node.hpp>
#include <spx_common/ros/spx_node.hpp>
#include <spx_common/ros/spx_logging.hpp>

int main(int argc, char* argv[])
{
#if defined(SPX_ROS1)
    ros::init(argc, argv, "acs_bridge_node");
    spx::NodeHandle nh;
    spx::NodeHandle private_nh("~");
#elif defined(SPX_ROS2)
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("acs_bridge_node");
    spx::NodeHandle& nh = *node;
    spx::NodeHandle& private_nh = *node;
#endif

    SPX_INFO("ACS Bridge Node starting...");

    spx_acs_bridge::AcsBridgeNode bridge_node(nh, private_nh);

    if (!bridge_node.initialize()) {
        SPX_ERROR("Failed to initialize ACS Bridge Node");
        return 1;
    }

    if (!bridge_node.start()) {
        SPX_ERROR("Failed to start ACS Bridge Node");
        return 1;
    }

#if defined(SPX_ROS1)
    bridge_node.spin();
#elif defined(SPX_ROS2)
    rclcpp::spin(node);
#endif

    bridge_node.stop();
    bridge_node.cleanup();

#if defined(SPX_ROS2)
    rclcpp::shutdown();
#endif

    SPX_INFO("ACS Bridge Node shutdown complete");
    return 0;
}
