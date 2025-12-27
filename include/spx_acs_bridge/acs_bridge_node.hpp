/**
 * @file acs_bridge_node.hpp
 * @brief ACS Bridge Node - Multi-protocol MQTT bridge for ACS systems
 * @author SPX Development Team
 * @date 2025-12-27
 *
 * @copyright Copyright (c) 2025 Syscon Robotics
 * @license Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0
 */

#pragma once

// System and third-party headers (must be before namespace declaration)
#include <boost/asio.hpp>
#include <pluginlib/class_loader.h>

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// ROS headers
#include <spx_common/ros/spx_node.hpp>
#include <spx_common/ros/spx_logging.hpp>

// Message headers
#include <spx_task_msgs/TaskGoal.h>
#include <spx_task_msgs/TaskFeedback.h>
#include <spx_task_msgs/TaskResult.h>
#include <spx_task_msgs/TaskPause.h>
#include <spx_task_msgs/TaskResume.h>
#include <spx_task_msgs/TaskCancel.h>
#include <sensor_msgs/BatteryState.h>
#include <geometry_msgs/Pose2D.h>
#include <std_srvs/Trigger.h>

// Package headers
#include <spx_acs_bridge/mqtt_client.hpp>
#include <spx_acs_bridge/internal_command.hpp>
#include <spx_acs_bridge/protocol_plugin_interface.hpp>

namespace spx_acs_bridge {

/**
 * @brief Configuration structure for ACS Bridge
 */
struct AcsBridgeConfig {
    // MQTT settings
    std::string broker_uri{"tcp://localhost:1883"};
    std::string mqtt_username;
    std::string mqtt_password;
    int mqtt_keepalive{60};
    int mqtt_reconnect_delay{5};
    
    // Robot settings
    std::string robot_id;
    
    // Timing settings
    double status_report_rate{3.33};  ///< Status report rate in Hz (300ms default)
    double heartbeat_timeout{10.0};   ///< Heartbeat timeout in seconds
    
    // Protocol plugins
    std::vector<std::string> protocol_plugins;
};

/**
 * @brief Current robot state for status reporting
 */
struct RobotState {
    ::geometry_msgs::Pose2D pose;
    ::sensor_msgs::BatteryState battery;
    ::spx_task_msgs::TaskFeedback task_feedback;
    bool has_pose{false};
    bool has_battery{false};
    bool has_feedback{false};
    mutable std::mutex mutex;
};

/**
 * @brief ACS Bridge Node
 *
 * Multi-protocol MQTT bridge that connects ACS systems to the Task Scheduler.
 * Supports multiple protocol plugins for different ACS implementations.
 *
 * Features:
 * - Multi-protocol support via pluginlib
 * - Automatic MQTT reconnection
 * - Topic-to-protocol routing
 * - Periodic status reporting
 *
 * ROS Interfaces:
 * - ServiceClients: /spx/task/goal, /spx/task/pause, /spx/task/resume, /spx/task/cancel
 * - Subscribers: /spx/task/feedback, /spx/task/result, /bms/state, /robot_pose
 */
class AcsBridgeNode {
public:
    /**
     * @brief Construct a new ACS Bridge Node
     * @param nh Global node handle
     * @param private_nh Private node handle for parameters
     */
    explicit AcsBridgeNode(spx::NodeHandle& nh, spx::NodeHandle& private_nh);

    /**
     * @brief Destructor
     */
    ~AcsBridgeNode();

    // Non-copyable, non-movable
    AcsBridgeNode(const AcsBridgeNode&) = delete;
    AcsBridgeNode& operator=(const AcsBridgeNode&) = delete;
    AcsBridgeNode(AcsBridgeNode&&) = delete;
    AcsBridgeNode& operator=(AcsBridgeNode&&) = delete;

    /**
     * @brief Initialize the node
     * @return true if initialization succeeded
     */
    bool initialize();

    /**
     * @brief Start the node
     * @return true if start succeeded
     */
    bool start();

    /**
     * @brief Stop the node
     */
    void stop();

    /**
     * @brief Cleanup resources
     */
    void cleanup();

    /**
     * @brief Main spin loop
     */
    void spin();

    // Test accessors
    bool isConfigured() const { return is_configured_.load(); }
    bool isActive() const { return is_active_.load(); }
    bool isMqttConnected() const;

private:
    // Node handles
    spx::NodeHandle& nh_;
    spx::NodeHandle& private_nh_;

    // State management
    std::atomic<bool> is_configured_{false};
    std::atomic<bool> is_active_{false};
    std::atomic<bool> stop_requested_{false};

    // Configuration
    AcsBridgeConfig config_;

    // Boost.Asio for async operations
    boost::asio::io_context io_context_;
    boost::asio::executor_work_guard<boost::asio::io_context::executor_type> work_guard_;
    std::thread io_thread_;

    // MQTT client
    std::unique_ptr<MqttClient> mqtt_client_;

    // Protocol plugins
    std::unique_ptr<pluginlib::ClassLoader<ProtocolPluginInterface>> protocol_loader_;
    std::vector<std::shared_ptr<ProtocolPluginInterface>> protocol_plugins_;
    
    // Topic to protocol mapping
    std::map<std::string, std::shared_ptr<ProtocolPluginInterface>> topic_to_protocol_;
    mutable std::mutex protocol_mutex_;

    // Robot state
    RobotState robot_state_;

    // ROS Service Clients
    spx::ServiceClient<::spx_task_msgs::TaskGoal> task_goal_client_;
    spx::ServiceClient<::spx_task_msgs::TaskPause> task_pause_client_;
    spx::ServiceClient<::spx_task_msgs::TaskResume> task_resume_client_;
    spx::ServiceClient<::spx_task_msgs::TaskCancel> task_cancel_client_;

    // ROS Subscribers
    spx::Subscriber<::spx_task_msgs::TaskFeedback> feedback_sub_;
    spx::Subscriber<::spx_task_msgs::TaskResult> result_sub_;
    spx::Subscriber<::sensor_msgs::BatteryState> bms_sub_;
    spx::Subscriber<::geometry_msgs::Pose2D> pose_sub_;

    // Timers
    spx::Timer status_timer_;

    // Configuration loading
    void loadConfiguration();

    // ROS interface setup
    void setupRosInterfaces();
    void setupTimers();

    // Protocol plugin management
    bool loadProtocolPlugins();
    void buildTopicMapping();
    std::shared_ptr<ProtocolPluginInterface> findProtocolForTopic(const std::string& topic);

    // MQTT callbacks
    void onMqttMessage(const std::string& topic, const std::string& payload);
    void onMqttConnected();
    void onMqttDisconnected(const std::string& reason);

    // Internal command handling
    bool handleInternalCommand(const InternalCommand& cmd,
                               std::shared_ptr<ProtocolPluginInterface> source_protocol);
    bool handleTaskOrder(const InternalCommand& cmd,
                         std::shared_ptr<ProtocolPluginInterface> protocol);
    bool handleTaskStart(const InternalCommand& cmd,
                         std::shared_ptr<ProtocolPluginInterface> protocol);
    bool handlePause(const InternalCommand& cmd,
                     std::shared_ptr<ProtocolPluginInterface> protocol);
    bool handleResume(const InternalCommand& cmd,
                      std::shared_ptr<ProtocolPluginInterface> protocol);
    bool handleCancel(const InternalCommand& cmd,
                      std::shared_ptr<ProtocolPluginInterface> protocol);
    bool handleHeartbeat(const InternalCommand& cmd,
                         std::shared_ptr<ProtocolPluginInterface> protocol);
    bool handleGetStatus(const InternalCommand& cmd,
                         std::shared_ptr<ProtocolPluginInterface> protocol);

    // ROS callbacks
    void onTaskFeedback(const ::spx_task_msgs::TaskFeedback::ConstPtr& msg);
    void onTaskResult(const ::spx_task_msgs::TaskResult::ConstPtr& msg);
    void onBmsState(const ::sensor_msgs::BatteryState::ConstPtr& msg);
    void onPose(const ::geometry_msgs::Pose2D::ConstPtr& msg);

    // Timer callbacks
    void onStatusTimer();

    // Status publishing
    void publishStatusToAllProtocols();
    void sendAck(std::shared_ptr<ProtocolPluginInterface> protocol,
                 InternalCommandType cmd_type,
                 bool success,
                 const std::string& message = "");
};

}  // namespace spx_acs_bridge
