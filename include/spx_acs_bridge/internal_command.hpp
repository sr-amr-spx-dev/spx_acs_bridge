/**
 * @file internal_command.hpp
 * @brief Protocol-independent internal command definitions for ACS Bridge
 * @author SPX Development Team
 * @date 2025-12-27
 *
 * @copyright Copyright (c) 2025 Syscon Robotics
 * @license Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0
 */

#pragma once

#include <string>
#include <map>
#include <optional>
#include <chrono>

#include <spx_task_msgs/Task.h>
#include <geometry_msgs/Pose2D.h>

namespace spx_acs_bridge {

/**
 * @brief Protocol-independent internal command types
 * 
 * These command types are used internally by the ACS Bridge to represent
 * commands from various ACS protocols (H-ACS, VDA5050, etc.) in a unified way.
 */
enum class InternalCommandType {
    TASK_ORDER,        ///< Task order with full task data (AR in H-ACS)
    TASK_START,        ///< Start task execution (AS in H-ACS)
    PAUSE,             ///< Pause current task (AP in H-ACS)
    RESUME,            ///< Resume paused task (AP in H-ACS)
    CANCEL,            ///< Cancel current task (AC in H-ACS)
    LIFT,              ///< Lift control command (AL in H-ACS)
    CHARGE,            ///< Charging command (AG in H-ACS)
    JOG,               ///< Jog movement command (AJ in H-ACS)
    HEARTBEAT,         ///< Heartbeat/keepalive (AHB in H-ACS)
    GET_STATUS,        ///< Status query (GQ in H-ACS)
    SET_INITIAL_POSE,  ///< Set initial pose (SI in H-ACS)
    UNKNOWN            ///< Unknown or unsupported command
};

/**
 * @brief Convert InternalCommandType to string for logging
 * @param type Command type to convert
 * @return String representation of the command type
 */
inline std::string toString(InternalCommandType type) {
    switch (type) {
        case InternalCommandType::TASK_ORDER:       return "TASK_ORDER";
        case InternalCommandType::TASK_START:       return "TASK_START";
        case InternalCommandType::PAUSE:            return "PAUSE";
        case InternalCommandType::RESUME:           return "RESUME";
        case InternalCommandType::CANCEL:           return "CANCEL";
        case InternalCommandType::LIFT:             return "LIFT";
        case InternalCommandType::CHARGE:           return "CHARGE";
        case InternalCommandType::JOG:              return "JOG";
        case InternalCommandType::HEARTBEAT:        return "HEARTBEAT";
        case InternalCommandType::GET_STATUS:       return "GET_STATUS";
        case InternalCommandType::SET_INITIAL_POSE: return "SET_INITIAL_POSE";
        case InternalCommandType::UNKNOWN:          return "UNKNOWN";
        default:                                    return "INVALID";
    }
}

/**
 * @brief Protocol-independent internal command structure
 * 
 * This structure represents a command from any ACS protocol in a unified format.
 * Protocol plugins convert their specific message formats to this structure,
 * and the ACS Bridge processes commands using this common interface.
 */
struct InternalCommand {
    /// Command type (protocol-independent)
    InternalCommandType type{InternalCommandType::UNKNOWN};
    
    /// Source protocol name (e.g., "hacs", "vda5050", "custom")
    std::string source_protocol;
    
    /// Original raw payload for debugging/logging
    std::string raw_payload;
    
    /// Task data (used for TASK_ORDER command)
    std::optional<spx_task_msgs::Task> task;
    
    /// Generic key-value parameters for protocol-specific data
    std::map<std::string, std::string> params;
    
    /// Pose data (used for JOG, SET_INITIAL_POSE commands)
    std::optional<geometry_msgs::Pose2D> pose;
    
    /// Lift height in mm (used for LIFT command)
    std::optional<int> lift_height;
    
    /// Lift action type (used for LIFT command: 0=down, 1=up, etc.)
    std::optional<int> lift_action;
    
    /// Charge action type (used for CHARGE command)
    std::optional<int> charge_action;
    
    /// Job ID for task tracking
    std::optional<std::string> job_id;
    
    /// Timestamp when command was received
    std::chrono::steady_clock::time_point timestamp{std::chrono::steady_clock::now()};
    
    /**
     * @brief Check if this is a valid command
     * @return true if command type is not UNKNOWN
     */
    bool isValid() const {
        return type != InternalCommandType::UNKNOWN;
    }
    
    /**
     * @brief Check if this command requires task data
     * @return true if command type is TASK_ORDER
     */
    bool requiresTaskData() const {
        return type == InternalCommandType::TASK_ORDER;
    }
    
    /**
     * @brief Check if this command requires pose data
     * @return true if command type is JOG or SET_INITIAL_POSE
     */
    bool requiresPoseData() const {
        return type == InternalCommandType::JOG || 
               type == InternalCommandType::SET_INITIAL_POSE;
    }
    
    /**
     * @brief Get a parameter value by key
     * @param key Parameter key
     * @return Parameter value if found, empty optional otherwise
     */
    std::optional<std::string> getParam(const std::string& key) const {
        auto it = params.find(key);
        if (it != params.end()) {
            return it->second;
        }
        return std::nullopt;
    }
    
    /**
     * @brief Get a parameter value as integer
     * @param key Parameter key
     * @param default_value Default value if not found or conversion fails
     * @return Parameter value as integer
     */
    int getParamInt(const std::string& key, int default_value = 0) const {
        auto val = getParam(key);
        if (val.has_value()) {
            try {
                return std::stoi(val.value());
            } catch (...) {
                return default_value;
            }
        }
        return default_value;
    }
    
    /**
     * @brief Get a parameter value as double
     * @param key Parameter key
     * @param default_value Default value if not found or conversion fails
     * @return Parameter value as double
     */
    double getParamDouble(const std::string& key, double default_value = 0.0) const {
        auto val = getParam(key);
        if (val.has_value()) {
            try {
                return std::stod(val.value());
            } catch (...) {
                return default_value;
            }
        }
        return default_value;
    }
    
    /**
     * @brief Create an empty/invalid command
     * @return InternalCommand with UNKNOWN type
     */
    static InternalCommand invalid() {
        return InternalCommand{};
    }
    
    /**
     * @brief Create a TASK_ORDER command
     * @param protocol Source protocol name
     * @param task Task data
     * @return InternalCommand with TASK_ORDER type
     */
    static InternalCommand taskOrder(const std::string& protocol, 
                                     const spx_task_msgs::Task& task) {
        InternalCommand cmd;
        cmd.type = InternalCommandType::TASK_ORDER;
        cmd.source_protocol = protocol;
        cmd.task = task;
        return cmd;
    }
    
    /**
     * @brief Create a simple command (PAUSE, RESUME, CANCEL, etc.)
     * @param type Command type
     * @param protocol Source protocol name
     * @return InternalCommand with specified type
     */
    static InternalCommand simple(InternalCommandType type, 
                                  const std::string& protocol) {
        InternalCommand cmd;
        cmd.type = type;
        cmd.source_protocol = protocol;
        return cmd;
    }
};

}  // namespace spx_acs_bridge
