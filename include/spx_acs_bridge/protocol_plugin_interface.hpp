/**
 * @file protocol_plugin_interface.hpp
 * @brief Protocol plugin interface for multi-protocol ACS support
 * @author SPX Development Team
 * @date 2025-12-27
 *
 * @copyright Copyright (c) 2025 Syscon Robotics
 * @license Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0
 */

#pragma once

#include <spx_acs_bridge/internal_command.hpp>
#include <spx_task_msgs/Task.h>
#include <spx_task_msgs/TaskFeedback.h>
#include <geometry_msgs/Pose2D.h>
#include <sensor_msgs/BatteryState.h>

#include <string>
#include <vector>
#include <optional>
#include <memory>
#include <map>

namespace spx_acs_bridge {

/// Configuration map type for protocol plugins
using ProtocolConfig = std::map<std::string, std::string>;

/**
 * @brief Protocol plugin interface for ACS Bridge
 * 
 * This interface defines the contract for protocol plugins that convert
 * between ACS-specific message formats and the internal command format.
 * 
 * Each protocol plugin handles:
 * - Parsing incoming messages from a specific ACS protocol
 * - Generating outgoing status/response messages
 * - Managing protocol-specific topic names
 * 
 * Supported protocols can include:
 * - H-ACS (Hyundai ACS)
 * - VDA5050 (Industry standard)
 * - Custom protocols
 */
class ProtocolPluginInterface {
public:
    virtual ~ProtocolPluginInterface() = default;

    /**
     * @brief Initialize the protocol plugin
     * @param robot_id Robot identifier (e.g., "R_001")
     * @param config Configuration map for protocol-specific settings
     * @return true if initialization succeeded
     */
    virtual bool initialize(const std::string& robot_id,
                           const ProtocolConfig& config) = 0;

    /**
     * @brief Check if this plugin can parse a message from the given topic
     * @param topic MQTT topic the message was received on
     * @param payload Message payload
     * @return true if this plugin can handle the message
     */
    virtual bool canParse(const std::string& topic,
                          const std::string& payload) const = 0;

    /**
     * @brief Get list of MQTT topics this plugin subscribes to
     * @return Vector of topic names (may contain {RID} placeholder)
     */
    virtual std::vector<std::string> getSubscribeTopics() const = 0;

    /**
     * @brief Get the MQTT topic for publishing responses
     * @return Topic name (may contain {RID} placeholder)
     */
    virtual std::string getPublishTopic() const = 0;

    /**
     * @brief Parse an incoming message into an InternalCommand
     * @param topic MQTT topic the message was received on
     * @param payload Message payload
     * @return Parsed InternalCommand, or nullopt if parsing failed
     */
    virtual std::optional<InternalCommand> parseCommand(
        const std::string& topic,
        const std::string& payload) = 0;

    /**
     * @brief Create a status message for the ACS
     * @param feedback Current task feedback
     * @param pose Current robot pose
     * @param battery Current battery state
     * @return Formatted status message string
     */
    virtual std::string createStatusMessage(
        const spx_task_msgs::TaskFeedback& feedback,
        const geometry_msgs::Pose2D& pose,
        const sensor_msgs::BatteryState& battery) = 0;

    /**
     * @brief Create an acknowledgment message
     * @param cmd_type Command type being acknowledged
     * @param success Whether the command was successful
     * @param message Optional message/reason
     * @return Formatted ACK message string
     */
    virtual std::string createAckMessage(
        InternalCommandType cmd_type,
        bool success,
        const std::string& message = "") = 0;

    /**
     * @brief Create a task completion message
     * @param task_id ID of the completed task
     * @param success Whether the task completed successfully
     * @param error_code Error code if failed (0 for success)
     * @return Formatted completion message string
     */
    virtual std::string createCompleteMessage(
        const std::string& task_id,
        bool success = true,
        int error_code = 0) = 0;

    /**
     * @brief Get the protocol name
     * @return Protocol name (e.g., "hacs", "vda5050")
     */
    virtual std::string getName() const = 0;

    /**
     * @brief Get the protocol version
     * @return Protocol version string
     */
    virtual std::string getVersion() const = 0;

    /**
     * @brief Check if the protocol is enabled
     * @return true if enabled
     */
    virtual bool isEnabled() const = 0;

    /**
     * @brief Enable or disable the protocol
     * @param enabled New enabled state
     */
    virtual void setEnabled(bool enabled) = 0;

    /**
     * @brief Get the robot ID
     * @return Robot ID string
     */
    virtual std::string getRobotId() const = 0;
};

/**
 * @brief Base class for protocol plugins with common functionality
 * 
 * Provides default implementations for common methods and
 * manages the enabled state and robot ID.
 */
class ProtocolPluginBase : public ProtocolPluginInterface {
public:
    ~ProtocolPluginBase() override = default;

    bool isEnabled() const override { return enabled_; }
    void setEnabled(bool enabled) override { enabled_ = enabled; }
    std::string getRobotId() const override { return robot_id_; }

protected:
    /**
     * @brief Replace {RID} placeholder with actual robot ID
     * @param topic Topic string with potential {RID} placeholder
     * @return Topic string with robot ID substituted
     */
    std::string substituteRobotId(const std::string& topic) const {
        std::string result = topic;
        const std::string placeholder = "{RID}";
        size_t pos = result.find(placeholder);
        while (pos != std::string::npos) {
            result.replace(pos, placeholder.length(), robot_id_);
            pos = result.find(placeholder, pos + robot_id_.length());
        }
        return result;
    }

    std::string robot_id_;
    bool enabled_{true};
};

}  // namespace spx_acs_bridge
