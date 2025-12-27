/**
 * @file mqtt_client.hpp
 * @brief MQTT client wrapper using Eclipse Paho C++ library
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
#include <vector>
#include <functional>
#include <memory>
#include <atomic>
#include <mutex>
#include <thread>

#include <boost/asio.hpp>

// Forward declarations for Paho MQTT
namespace mqtt {
    class async_client;
    class connect_options;
    class message;
}

namespace spx_acs_bridge {

/**
 * @brief MQTT connection configuration
 */
struct MqttConfig {
    std::string broker_uri{"tcp://localhost:1883"};  ///< Broker URI (tcp://host:port)
    std::string client_id;                            ///< Client ID (must be unique)
    std::string username;                             ///< Username for authentication (optional)
    std::string password;                             ///< Password for authentication (optional)
    int keepalive_interval{60};                       ///< Keepalive interval in seconds
    int connect_timeout{30};                          ///< Connection timeout in seconds
    int reconnect_delay{5};                           ///< Delay between reconnection attempts in seconds
    int max_reconnect_attempts{-1};                   ///< Max reconnection attempts (-1 = infinite)
    int qos{1};                                       ///< Default QoS level (0, 1, or 2)
    bool clean_session{true};                         ///< Clean session flag
    bool auto_reconnect{true};                        ///< Enable automatic reconnection
};

/**
 * @brief Callback types for MQTT events
 */
using MessageCallback = std::function<void(const std::string& topic, const std::string& payload)>;
using ConnectionCallback = std::function<void()>;
using DisconnectionCallback = std::function<void(const std::string& reason)>;

/**
 * @brief MQTT client wrapper with automatic reconnection and multi-topic support
 * 
 * This class wraps the Eclipse Paho C++ MQTT library and provides:
 * - Automatic reconnection with configurable retry logic
 * - Multi-topic subscription support
 * - Thread-safe message publishing
 * - Integration with Boost.Asio for callback dispatching
 */
class MqttClient {
public:
    /**
     * @brief Construct MQTT client
     * @param io_context Boost.Asio io_context for callback dispatching
     * @param config MQTT configuration
     */
    explicit MqttClient(boost::asio::io_context& io_context, const MqttConfig& config);
    
    /**
     * @brief Destructor - disconnects and cleans up
     */
    ~MqttClient();
    
    // Non-copyable, non-movable
    MqttClient(const MqttClient&) = delete;
    MqttClient& operator=(const MqttClient&) = delete;
    MqttClient(MqttClient&&) = delete;
    MqttClient& operator=(MqttClient&&) = delete;
    
    /**
     * @brief Connect to MQTT broker
     * @return true if connection initiated successfully
     */
    bool connect();
    
    /**
     * @brief Disconnect from MQTT broker
     */
    void disconnect();
    
    /**
     * @brief Check if connected to broker
     * @return true if connected
     */
    bool isConnected() const;
    
    /**
     * @brief Subscribe to a single topic
     * @param topic Topic to subscribe to
     * @param qos QoS level (default: use config default)
     * @return true if subscription initiated successfully
     */
    bool subscribe(const std::string& topic, int qos = -1);
    
    /**
     * @brief Subscribe to multiple topics
     * @param topics Vector of topics to subscribe to
     * @param qos QoS level (default: use config default)
     * @return true if subscriptions initiated successfully
     */
    bool subscribe(const std::vector<std::string>& topics, int qos = -1);
    
    /**
     * @brief Unsubscribe from a topic
     * @param topic Topic to unsubscribe from
     * @return true if unsubscription initiated successfully
     */
    bool unsubscribe(const std::string& topic);
    
    /**
     * @brief Publish a message to a topic
     * @param topic Topic to publish to
     * @param payload Message payload
     * @param qos QoS level (default: use config default)
     * @param retained Retain flag
     * @return true if publish initiated successfully
     */
    bool publish(const std::string& topic, const std::string& payload, 
                 int qos = -1, bool retained = false);
    
    /**
     * @brief Set callback for incoming messages
     * @param callback Function to call when message is received
     */
    void setMessageCallback(MessageCallback callback);
    
    /**
     * @brief Set callback for successful connection
     * @param callback Function to call when connected
     */
    void setConnectionCallback(ConnectionCallback callback);
    
    /**
     * @brief Set callback for disconnection
     * @param callback Function to call when disconnected
     */
    void setDisconnectionCallback(DisconnectionCallback callback);
    
    /**
     * @brief Get current configuration
     * @return Reference to configuration
     */
    const MqttConfig& getConfig() const { return config_; }
    
    /**
     * @brief Get list of subscribed topics
     * @return Vector of subscribed topic names
     */
    std::vector<std::string> getSubscribedTopics() const;

private:
    // Paho callback handlers
    void onConnected(const std::string& cause);
    void onConnectionLost(const std::string& cause);
    void onMessageArrived(const std::string& topic, const std::string& payload);
    void onDeliveryComplete(int token);
    
    // Reconnection logic
    void scheduleReconnect();
    void attemptReconnect();
    
    // Resubscribe to all topics after reconnection
    void resubscribeAll();
    
    boost::asio::io_context& io_context_;
    MqttConfig config_;
    
    // Paho client (pimpl pattern to avoid header dependency)
    class PahoClientImpl;
    std::unique_ptr<PahoClientImpl> paho_impl_;
    
    // Callbacks
    MessageCallback message_callback_;
    ConnectionCallback connection_callback_;
    DisconnectionCallback disconnection_callback_;
    
    // State
    std::atomic<bool> connected_{false};
    std::atomic<bool> connecting_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<int> reconnect_attempts_{0};
    
    // Subscribed topics (for resubscription after reconnect)
    mutable std::mutex topics_mutex_;
    std::vector<std::string> subscribed_topics_;
    
    // Reconnection timer
    std::unique_ptr<boost::asio::steady_timer> reconnect_timer_;
};

}  // namespace spx_acs_bridge
