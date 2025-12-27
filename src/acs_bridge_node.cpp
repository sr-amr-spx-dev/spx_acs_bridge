/**
 * @file acs_bridge_node.cpp
 * @brief ACS Bridge Node implementation
 * @author SPX Development Team
 * @date 2025-12-27
 *
 * @copyright Copyright (c) 2025 Syscon Robotics
 * @license Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0
 */

#include <spx_acs_bridge/acs_bridge_node.hpp>
#include <cstdlib>

namespace spx_acs_bridge {

AcsBridgeNode::AcsBridgeNode(spx::NodeHandle& nh, spx::NodeHandle& private_nh)
    : nh_(nh)
    , private_nh_(private_nh)
    , work_guard_(boost::asio::make_work_guard(io_context_))
{
    SPX_INFO("AcsBridgeNode: Constructing");
}

AcsBridgeNode::~AcsBridgeNode()
{
    SPX_INFO("AcsBridgeNode: Destructing");
    cleanup();
}

bool AcsBridgeNode::initialize()
{
    SPX_INFO("AcsBridgeNode: Initializing");

    try {
        // Load configuration
        loadConfiguration();

        // Setup ROS interfaces
        setupRosInterfaces();

        // Load protocol plugins
        if (!loadProtocolPlugins()) {
            SPX_ERROR("AcsBridgeNode: Failed to load protocol plugins");
            return false;
        }

        // Build topic mapping
        buildTopicMapping();

        // Create MQTT client
        MqttConfig mqtt_config;
        mqtt_config.broker_uri = config_.broker_uri;
        mqtt_config.client_id = config_.robot_id + "_acs_bridge";
        mqtt_config.username = config_.mqtt_username;
        mqtt_config.password = config_.mqtt_password;
        mqtt_config.keepalive_interval = config_.mqtt_keepalive;
        mqtt_config.reconnect_delay = config_.mqtt_reconnect_delay;
        mqtt_config.auto_reconnect = true;

        mqtt_client_ = std::make_unique<MqttClient>(io_context_, mqtt_config);

        // Set MQTT callbacks
        mqtt_client_->setMessageCallback(
            [this](const std::string& topic, const std::string& payload) {
                onMqttMessage(topic, payload);
            });

        mqtt_client_->setConnectionCallback(
            [this]() {
                onMqttConnected();
            });

        mqtt_client_->setDisconnectionCallback(
            [this](const std::string& reason) {
                onMqttDisconnected(reason);
            });

        is_configured_ = true;
        SPX_INFO("AcsBridgeNode: Initialization complete");
        return true;

    } catch (const std::exception& e) {
        SPX_ERROR("AcsBridgeNode: Initialization failed: %s", e.what());
        return false;
    }
}

bool AcsBridgeNode::start()
{
    if (!is_configured_) {
        SPX_ERROR("AcsBridgeNode: Cannot start - not configured");
        return false;
    }

    SPX_INFO("AcsBridgeNode: Starting");

    // Start io_context thread
    io_thread_ = std::thread([this]() {
        SPX_INFO("AcsBridgeNode: io_context thread started");
        io_context_.run();
        SPX_INFO("AcsBridgeNode: io_context thread stopped");
    });

    // Connect to MQTT broker
    if (!mqtt_client_->connect()) {
        SPX_ERROR("AcsBridgeNode: Failed to initiate MQTT connection");
        return false;
    }

    // Setup timers
    setupTimers();

    is_active_ = true;
    SPX_INFO("AcsBridgeNode: Started successfully");
    return true;
}

void AcsBridgeNode::stop()
{
    SPX_INFO("AcsBridgeNode: Stopping");

    stop_requested_ = true;
    is_active_ = false;

    // Stop timers
    spx::stopTimer(status_timer_);

    // Disconnect MQTT
    if (mqtt_client_) {
        mqtt_client_->disconnect();
    }

    // Stop io_context
    work_guard_.reset();
    io_context_.stop();

    if (io_thread_.joinable()) {
        io_thread_.join();
    }

    SPX_INFO("AcsBridgeNode: Stopped");
}

void AcsBridgeNode::cleanup()
{
    SPX_INFO("AcsBridgeNode: Cleaning up");

    if (is_active_) {
        stop();
    }

    // Clear protocol plugins
    {
        std::lock_guard<std::mutex> lock(protocol_mutex_);
        topic_to_protocol_.clear();
        protocol_plugins_.clear();
    }

    mqtt_client_.reset();
    protocol_loader_.reset();

    is_configured_ = false;
    SPX_INFO("AcsBridgeNode: Cleanup complete");
}

void AcsBridgeNode::spin()
{
    SPX_INFO("AcsBridgeNode: Entering spin loop");
    spx::spin();
}

bool AcsBridgeNode::isMqttConnected() const
{
    return mqtt_client_ && mqtt_client_->isConnected();
}

void AcsBridgeNode::loadConfiguration()
{
    SPX_INFO("AcsBridgeNode: Loading configuration");

    // MQTT settings
    spx::getParam(private_nh_, "mqtt/broker_uri", config_.broker_uri, 
                  std::string("tcp://localhost:1883"));
    spx::getParam(private_nh_, "mqtt/username", config_.mqtt_username, std::string(""));
    spx::getParam(private_nh_, "mqtt/password", config_.mqtt_password, std::string(""));
    spx::getParam(private_nh_, "mqtt/keepalive", config_.mqtt_keepalive, 60);
    spx::getParam(private_nh_, "mqtt/reconnect_delay", config_.mqtt_reconnect_delay, 5);

    // Robot ID from parameter or environment
    std::string default_robot_id = "R_001";
    const char* env_hostname = std::getenv("ROS_HOSTNAME");
    if (env_hostname) {
        default_robot_id = env_hostname;
    }
    spx::getParam(private_nh_, "robot_id", config_.robot_id, default_robot_id);

    // Timing settings
    spx::getParam(private_nh_, "status_report_rate", config_.status_report_rate, 3.33);
    spx::getParam(private_nh_, "heartbeat_timeout", config_.heartbeat_timeout, 10.0);

    // Protocol plugins
    spx::getParam(private_nh_, "protocol_plugins", config_.protocol_plugins, 
                  std::vector<std::string>{});

    SPX_INFO("AcsBridgeNode: Configuration loaded - robot_id=%s, broker=%s",
             config_.robot_id.c_str(), config_.broker_uri.c_str());
}

void AcsBridgeNode::setupRosInterfaces()
{
    SPX_INFO("AcsBridgeNode: Setting up ROS interfaces");

    // Service clients for Task Scheduler
    task_goal_client_ = spx::createClient<::spx_task_msgs::TaskGoal>(
        nh_, "/spx/task/goal");
    task_pause_client_ = spx::createClient<::spx_task_msgs::TaskPause>(
        nh_, "/spx/task/pause");
    task_resume_client_ = spx::createClient<::spx_task_msgs::TaskResume>(
        nh_, "/spx/task/resume");
    task_cancel_client_ = spx::createClient<::spx_task_msgs::TaskCancel>(
        nh_, "/spx/task/cancel");

    // Subscribers
    feedback_sub_ = spx::createSubscriber<::spx_task_msgs::TaskFeedback>(
        nh_, "/spx/task/feedback", 10,
        [this](const ::spx_task_msgs::TaskFeedback::ConstPtr& msg) {
            onTaskFeedback(msg);
        });

    result_sub_ = spx::createSubscriber<::spx_task_msgs::TaskResult>(
        nh_, "/spx/task/result", 10,
        [this](const ::spx_task_msgs::TaskResult::ConstPtr& msg) {
            onTaskResult(msg);
        });

    bms_sub_ = spx::createSubscriber<::sensor_msgs::BatteryState>(
        nh_, "/bms/state", 10,
        [this](const ::sensor_msgs::BatteryState::ConstPtr& msg) {
            onBmsState(msg);
        });

    pose_sub_ = spx::createSubscriber<::geometry_msgs::Pose2D>(
        nh_, "/robot_pose", 10,
        [this](const ::geometry_msgs::Pose2D::ConstPtr& msg) {
            onPose(msg);
        });

    SPX_INFO("AcsBridgeNode: ROS interfaces setup complete");
}

void AcsBridgeNode::setupTimers()
{
    SPX_INFO("AcsBridgeNode: Setting up timers");

    double status_period = 1.0 / config_.status_report_rate;
    auto nh_ptr = std::make_shared<spx::NodeHandle>(nh_);
    status_timer_ = spx::createTimer(
        nh_ptr, status_period,
        [this]() { onStatusTimer(); });

    SPX_INFO("AcsBridgeNode: Timers setup complete (status period=%.3fs)", status_period);
}

bool AcsBridgeNode::loadProtocolPlugins()
{
    SPX_INFO("AcsBridgeNode: Loading protocol plugins");

    try {
        protocol_loader_ = std::make_unique<pluginlib::ClassLoader<ProtocolPluginInterface>>(
            "spx_acs_bridge", "spx_acs_bridge::ProtocolPluginInterface");
    } catch (const pluginlib::PluginlibException& e) {
        SPX_ERROR("AcsBridgeNode: Failed to create plugin loader: %s", e.what());
        return false;
    }

    if (config_.protocol_plugins.empty()) {
        SPX_WARN("AcsBridgeNode: No protocol plugins configured");
        return true;
    }

    for (const auto& plugin_name : config_.protocol_plugins) {
        try {
            // ROS1 pluginlib uses createInstance which returns boost::shared_ptr
            boost::shared_ptr<ProtocolPluginInterface> plugin_boost = 
                protocol_loader_->createInstance(plugin_name);
            
            // Convert to std::shared_ptr for storage
            auto plugin = std::shared_ptr<ProtocolPluginInterface>(
                plugin_boost.get(), [plugin_boost](ProtocolPluginInterface*) mutable {
                    plugin_boost.reset();
                });
            
            // Initialize with empty config (protocol-specific config can be added later)
            ProtocolConfig empty_config;
            if (!plugin->initialize(config_.robot_id, empty_config)) {
                SPX_ERROR("AcsBridgeNode: Failed to initialize plugin: %s", plugin_name.c_str());
                continue;
            }

            protocol_plugins_.push_back(plugin);
            SPX_INFO("AcsBridgeNode: Loaded protocol plugin: %s (version %s)",
                     plugin->getName().c_str(), plugin->getVersion().c_str());

        } catch (const pluginlib::PluginlibException& e) {
            SPX_ERROR("AcsBridgeNode: Failed to load plugin %s: %s", 
                      plugin_name.c_str(), e.what());
        }
    }

    SPX_INFO("AcsBridgeNode: Loaded %zu protocol plugins", protocol_plugins_.size());
    return true;
}

void AcsBridgeNode::buildTopicMapping()
{
    SPX_INFO("AcsBridgeNode: Building topic mapping");

    std::lock_guard<std::mutex> lock(protocol_mutex_);
    topic_to_protocol_.clear();

    for (auto& plugin : protocol_plugins_) {
        if (!plugin->isEnabled()) {
            continue;
        }

        auto topics = plugin->getSubscribeTopics();
        for (const auto& topic : topics) {
            topic_to_protocol_[topic] = plugin;
            SPX_INFO("AcsBridgeNode: Mapped topic '%s' to protocol '%s'",
                     topic.c_str(), plugin->getName().c_str());
        }
    }
}

std::shared_ptr<ProtocolPluginInterface> AcsBridgeNode::findProtocolForTopic(
    const std::string& topic)
{
    std::lock_guard<std::mutex> lock(protocol_mutex_);
    
    auto it = topic_to_protocol_.find(topic);
    if (it != topic_to_protocol_.end()) {
        return it->second;
    }

    // Try to find a protocol that can parse this topic
    for (auto& plugin : protocol_plugins_) {
        if (plugin->isEnabled() && plugin->canParse(topic, "")) {
            return plugin;
        }
    }

    return nullptr;
}

void AcsBridgeNode::onMqttMessage(const std::string& topic, const std::string& payload)
{
    SPX_DEBUG("AcsBridgeNode: Received MQTT message on topic '%s'", topic.c_str());

    auto protocol = findProtocolForTopic(topic);
    if (!protocol) {
        SPX_WARN("AcsBridgeNode: No protocol found for topic '%s'", topic.c_str());
        return;
    }

    if (!protocol->canParse(topic, payload)) {
        SPX_WARN("AcsBridgeNode: Protocol '%s' cannot parse message on topic '%s'",
                 protocol->getName().c_str(), topic.c_str());
        return;
    }

    auto cmd = protocol->parseCommand(topic, payload);
    if (!cmd.has_value()) {
        SPX_WARN("AcsBridgeNode: Failed to parse command from topic '%s'", topic.c_str());
        return;
    }

    if (!cmd->isValid()) {
        SPX_WARN("AcsBridgeNode: Invalid command received on topic '%s'", topic.c_str());
        return;
    }

    SPX_INFO("AcsBridgeNode: Received command %s from protocol %s",
             toString(cmd->type).c_str(), protocol->getName().c_str());

    handleInternalCommand(cmd.value(), protocol);
}

void AcsBridgeNode::onMqttConnected()
{
    SPX_INFO("AcsBridgeNode: MQTT connected");

    // Subscribe to all protocol topics
    std::lock_guard<std::mutex> lock(protocol_mutex_);
    for (const auto& [topic, protocol] : topic_to_protocol_) {
        mqtt_client_->subscribe(topic);
        SPX_INFO("AcsBridgeNode: Subscribed to topic '%s'", topic.c_str());
    }
}

void AcsBridgeNode::onMqttDisconnected(const std::string& reason)
{
    SPX_WARN("AcsBridgeNode: MQTT disconnected: %s", reason.c_str());
}

bool AcsBridgeNode::handleInternalCommand(
    const InternalCommand& cmd,
    std::shared_ptr<ProtocolPluginInterface> source_protocol)
{
    switch (cmd.type) {
        case InternalCommandType::TASK_ORDER:
            return handleTaskOrder(cmd, source_protocol);
        case InternalCommandType::TASK_START:
            return handleTaskStart(cmd, source_protocol);
        case InternalCommandType::PAUSE:
            return handlePause(cmd, source_protocol);
        case InternalCommandType::RESUME:
            return handleResume(cmd, source_protocol);
        case InternalCommandType::CANCEL:
            return handleCancel(cmd, source_protocol);
        case InternalCommandType::HEARTBEAT:
            return handleHeartbeat(cmd, source_protocol);
        case InternalCommandType::GET_STATUS:
            return handleGetStatus(cmd, source_protocol);
        default:
            SPX_WARN("AcsBridgeNode: Unhandled command type: %s", toString(cmd.type).c_str());
            sendAck(source_protocol, cmd.type, false, "Unsupported command");
            return false;
    }
}

bool AcsBridgeNode::handleTaskOrder(
    const InternalCommand& cmd,
    std::shared_ptr<ProtocolPluginInterface> protocol)
{
    SPX_INFO("AcsBridgeNode: Handling TASK_ORDER");

    if (!cmd.task.has_value()) {
        SPX_ERROR("AcsBridgeNode: TASK_ORDER missing task data");
        sendAck(protocol, cmd.type, false, "Missing task data");
        return false;
    }

    ::spx_task_msgs::TaskGoal srv;
    srv.request.task_id = cmd.task->task_id;
    srv.request.loop_flag = cmd.task->loop_flag;
    srv.request.missions = cmd.task->missions;

    if (task_goal_client_.call(srv)) {
        sendAck(protocol, cmd.type, srv.response.success, srv.response.message);
        return srv.response.success;
    } else {
        SPX_ERROR("AcsBridgeNode: Failed to call TaskGoal service");
        sendAck(protocol, cmd.type, false, "Service call failed");
        return false;
    }
}

bool AcsBridgeNode::handleTaskStart(
    const InternalCommand& cmd,
    std::shared_ptr<ProtocolPluginInterface> protocol)
{
    SPX_INFO("AcsBridgeNode: Handling TASK_START");
    (void)cmd;  // Unused parameter
    // Task start is typically handled as part of TASK_ORDER
    sendAck(protocol, InternalCommandType::TASK_START, true, "Task start acknowledged");
    return true;
}

bool AcsBridgeNode::handlePause(
    const InternalCommand& cmd,
    std::shared_ptr<ProtocolPluginInterface> protocol)
{
    SPX_INFO("AcsBridgeNode: Handling PAUSE");
    (void)cmd;  // Unused parameter

    ::spx_task_msgs::TaskPause srv;
    if (task_pause_client_.call(srv)) {
        sendAck(protocol, cmd.type, srv.response.success, srv.response.message);
        return srv.response.success;
    } else {
        SPX_ERROR("AcsBridgeNode: Failed to call TaskPause service");
        sendAck(protocol, cmd.type, false, "Service call failed");
        return false;
    }
}

bool AcsBridgeNode::handleResume(
    const InternalCommand& cmd,
    std::shared_ptr<ProtocolPluginInterface> protocol)
{
    SPX_INFO("AcsBridgeNode: Handling RESUME");
    (void)cmd;  // Unused parameter

    ::spx_task_msgs::TaskResume srv;
    if (task_resume_client_.call(srv)) {
        sendAck(protocol, cmd.type, srv.response.success, srv.response.message);
        return srv.response.success;
    } else {
        SPX_ERROR("AcsBridgeNode: Failed to call TaskResume service");
        sendAck(protocol, cmd.type, false, "Service call failed");
        return false;
    }
}

bool AcsBridgeNode::handleCancel(
    const InternalCommand& cmd,
    std::shared_ptr<ProtocolPluginInterface> protocol)
{
    SPX_INFO("AcsBridgeNode: Handling CANCEL");
    (void)cmd;  // Unused parameter

    ::spx_task_msgs::TaskCancel srv;
    if (task_cancel_client_.call(srv)) {
        sendAck(protocol, cmd.type, srv.response.success, srv.response.message);
        return srv.response.success;
    } else {
        SPX_ERROR("AcsBridgeNode: Failed to call TaskCancel service");
        sendAck(protocol, cmd.type, false, "Service call failed");
        return false;
    }
}

bool AcsBridgeNode::handleHeartbeat(
    const InternalCommand& cmd,
    std::shared_ptr<ProtocolPluginInterface> protocol)
{
    SPX_DEBUG("AcsBridgeNode: Handling HEARTBEAT");
    (void)cmd;  // Unused parameter
    sendAck(protocol, InternalCommandType::HEARTBEAT, true, "");
    return true;
}

bool AcsBridgeNode::handleGetStatus(
    const InternalCommand& cmd,
    std::shared_ptr<ProtocolPluginInterface> protocol)
{
    SPX_DEBUG("AcsBridgeNode: Handling GET_STATUS");
    (void)cmd;  // Unused parameter
    
    // Send current status
    std::lock_guard<std::mutex> lock(robot_state_.mutex);
    std::string status_msg = protocol->createStatusMessage(
        robot_state_.task_feedback,
        robot_state_.pose,
        robot_state_.battery);
    
    if (!status_msg.empty() && mqtt_client_) {
        mqtt_client_->publish(protocol->getPublishTopic(), status_msg);
    }
    
    return true;
}

void AcsBridgeNode::onTaskFeedback(const ::spx_task_msgs::TaskFeedback::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(robot_state_.mutex);
    robot_state_.task_feedback = *msg;
    robot_state_.has_feedback = true;
}

void AcsBridgeNode::onTaskResult(const ::spx_task_msgs::TaskResult::ConstPtr& msg)
{
    SPX_INFO("AcsBridgeNode: Task result received - task_id=%s, success=%d",
             msg->task_id.c_str(), msg->success);

    // Broadcast completion to all enabled protocols
    std::lock_guard<std::mutex> lock(protocol_mutex_);
    for (auto& plugin : protocol_plugins_) {
        if (!plugin->isEnabled()) continue;

        std::string complete_msg = plugin->createCompleteMessage(
            msg->task_id, msg->success, msg->error_code);
        
        if (!complete_msg.empty() && mqtt_client_) {
            mqtt_client_->publish(plugin->getPublishTopic(), complete_msg);
        }
    }
}

void AcsBridgeNode::onBmsState(const ::sensor_msgs::BatteryState::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(robot_state_.mutex);
    robot_state_.battery = *msg;
    robot_state_.has_battery = true;
}

void AcsBridgeNode::onPose(const ::geometry_msgs::Pose2D::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(robot_state_.mutex);
    robot_state_.pose = *msg;
    robot_state_.has_pose = true;
}

void AcsBridgeNode::onStatusTimer()
{
    if (!is_active_ || !mqtt_client_ || !mqtt_client_->isConnected()) {
        return;
    }

    publishStatusToAllProtocols();
}

void AcsBridgeNode::publishStatusToAllProtocols()
{
    std::lock_guard<std::mutex> lock(protocol_mutex_);
    
    for (auto& plugin : protocol_plugins_) {
        if (!plugin->isEnabled()) continue;

        std::string status_msg;
        {
            std::lock_guard<std::mutex> state_lock(robot_state_.mutex);
            status_msg = plugin->createStatusMessage(
                robot_state_.task_feedback,
                robot_state_.pose,
                robot_state_.battery);
        }

        if (!status_msg.empty()) {
            mqtt_client_->publish(plugin->getPublishTopic(), status_msg);
        }
    }
}

void AcsBridgeNode::sendAck(
    std::shared_ptr<ProtocolPluginInterface> protocol,
    InternalCommandType cmd_type,
    bool success,
    const std::string& message)
{
    if (!protocol || !mqtt_client_) return;

    std::string ack_msg = protocol->createAckMessage(cmd_type, success, message);
    if (!ack_msg.empty()) {
        mqtt_client_->publish(protocol->getPublishTopic(), ack_msg);
    }
}

}  // namespace spx_acs_bridge
