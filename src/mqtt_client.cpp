/**
 * @file mqtt_client.cpp
 * @brief MQTT client implementation using Eclipse Paho C++ library
 * @author SPX Development Team
 * @date 2025-12-27
 *
 * @copyright Copyright (c) 2025 Syscon Robotics
 * @license Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0
 */

#include "spx_acs_bridge/mqtt_client.hpp"

#include <iostream>
#include <sstream>
#include <algorithm>

#ifndef SPX_NO_PAHO_MQTT
#include <mqtt/async_client.h>
#include <mqtt/callback.h>
#include <mqtt/connect_options.h>
#endif

namespace spx_acs_bridge {

#ifndef SPX_NO_PAHO_MQTT

class MqttClient::PahoClientImpl : public mqtt::callback {
public:
    explicit PahoClientImpl(MqttClient& owner, const MqttConfig& config)
        : owner_(owner), client_(config.broker_uri, config.client_id)
    {
        client_.set_callback(*this);
    }
    
    ~PahoClientImpl() {
        try {
            if (client_.is_connected()) client_.disconnect()->wait();
        } catch (...) {}
    }
    
    mqtt::async_client& client() { return client_; }
    
    void connected(const std::string& cause) override { owner_.onConnected(cause); }
    void connection_lost(const std::string& cause) override { owner_.onConnectionLost(cause); }
    void message_arrived(mqtt::const_message_ptr msg) override {
        if (msg) owner_.onMessageArrived(msg->get_topic(), msg->to_string());
    }
    void delivery_complete(mqtt::delivery_token_ptr token) override {
        if (token) owner_.onDeliveryComplete(token->get_message_id());
    }

private:
    MqttClient& owner_;
    mqtt::async_client client_;
};

MqttClient::MqttClient(boost::asio::io_context& io_context, const MqttConfig& config)
    : io_context_(io_context), config_(config)
    , paho_impl_(std::make_unique<PahoClientImpl>(*this, config))
    , reconnect_timer_(std::make_unique<boost::asio::steady_timer>(io_context)) {}

MqttClient::~MqttClient() {
    stop_requested_ = true;
    reconnect_timer_->cancel();
    disconnect();
}

bool MqttClient::connect() {
    if (connected_ || connecting_) return true;
    connecting_ = true;
    reconnect_attempts_ = 0;
    try {
        mqtt::connect_options opts;
        opts.set_clean_session(config_.clean_session);
        opts.set_keep_alive_interval(config_.keepalive_interval);
        opts.set_connect_timeout(config_.connect_timeout);
        opts.set_automatic_reconnect(false);
        if (!config_.username.empty()) {
            opts.set_user_name(config_.username);
            opts.set_password(config_.password);
        }
        paho_impl_->client().connect(opts)->wait();
        return true;
    } catch (const mqtt::exception& e) {
        std::cerr << "[MqttClient] Connection failed: " << e.what() << std::endl;
        connecting_ = false;
        if (config_.auto_reconnect) scheduleReconnect();
        return false;
    }
}

void MqttClient::disconnect() {
    stop_requested_ = true;
    reconnect_timer_->cancel();
    if (!connected_ && !connecting_) return;
    try {
        if (paho_impl_->client().is_connected())
            paho_impl_->client().disconnect()->wait_for(std::chrono::seconds(5));
    } catch (const mqtt::exception& e) {
        std::cerr << "[MqttClient] Disconnect error: " << e.what() << std::endl;
    }
    connected_ = false;
    connecting_ = false;
}

bool MqttClient::isConnected() const {
    return connected_ && paho_impl_->client().is_connected();
}

bool MqttClient::subscribe(const std::string& topic, int qos) {
    if (!isConnected()) return false;
    int actual_qos = (qos >= 0) ? qos : config_.qos;
    try {
        paho_impl_->client().subscribe(topic, actual_qos)->wait();
        std::lock_guard<std::mutex> lock(topics_mutex_);
        if (std::find(subscribed_topics_.begin(), subscribed_topics_.end(), topic) == subscribed_topics_.end())
            subscribed_topics_.push_back(topic);
        return true;
    } catch (const mqtt::exception& e) {
        std::cerr << "[MqttClient] Subscribe failed: " << e.what() << std::endl;
        return false;
    }
}

bool MqttClient::subscribe(const std::vector<std::string>& topics, int qos) {
    bool ok = true;
    for (const auto& t : topics) if (!subscribe(t, qos)) ok = false;
    return ok;
}

bool MqttClient::unsubscribe(const std::string& topic) {
    if (!isConnected()) return false;
    try {
        paho_impl_->client().unsubscribe(topic)->wait();
        std::lock_guard<std::mutex> lock(topics_mutex_);
        subscribed_topics_.erase(std::remove(subscribed_topics_.begin(), subscribed_topics_.end(), topic), subscribed_topics_.end());
        return true;
    } catch (const mqtt::exception& e) {
        std::cerr << "[MqttClient] Unsubscribe failed: " << e.what() << std::endl;
        return false;
    }
}

bool MqttClient::publish(const std::string& topic, const std::string& payload, int qos, bool retained) {
    if (!isConnected()) return false;
    int actual_qos = (qos >= 0) ? qos : config_.qos;
    try {
        auto msg = mqtt::make_message(topic, payload);
        msg->set_qos(actual_qos);
        msg->set_retained(retained);
        paho_impl_->client().publish(msg);
        return true;
    } catch (const mqtt::exception& e) {
        std::cerr << "[MqttClient] Publish failed: " << e.what() << std::endl;
        return false;
    }
}

void MqttClient::onConnected(const std::string&) {
    connected_ = true;
    connecting_ = false;
    reconnect_attempts_ = 0;
    resubscribeAll();
    if (connection_callback_)
        boost::asio::post(io_context_, [this]() { if (connection_callback_) connection_callback_(); });
}

void MqttClient::onConnectionLost(const std::string& cause) {
    connected_ = false;
    connecting_ = false;
    if (disconnection_callback_)
        boost::asio::post(io_context_, [this, cause]() { if (disconnection_callback_) disconnection_callback_(cause); });
    if (config_.auto_reconnect && !stop_requested_) scheduleReconnect();
}

void MqttClient::onMessageArrived(const std::string& topic, const std::string& payload) {
    if (message_callback_)
        boost::asio::post(io_context_, [this, topic, payload]() { if (message_callback_) message_callback_(topic, payload); });
}

void MqttClient::scheduleReconnect() {
    if (stop_requested_) return;
    if (config_.max_reconnect_attempts >= 0 && reconnect_attempts_ >= config_.max_reconnect_attempts) return;
    reconnect_attempts_++;
    reconnect_timer_->expires_after(std::chrono::seconds(config_.reconnect_delay));
    reconnect_timer_->async_wait([this](const boost::system::error_code& ec) {
        if (echo "=== All spx_task_scheduler tests ===" && /spx_ws/devel/.private/spx_task_scheduler/lib/spx_task_scheduler/test_state_machine 2>&1 | tail -5 && /spx_ws/devel/.private/spx_task_scheduler/lib/spx_task_scheduler/test_state_machine_properties 2>&1 | tail -5 && /spx_ws/devel/.private/spx_task_scheduler/lib/spx_task_scheduler/test_scheduler_properties 2>&1 | tail -5 && !stop_requested_) attemptReconnect();
    });
}

void MqttClient::attemptReconnect() {
    if (stop_requested_ || connected_) return;
    connecting_ = true;
    try {
        mqtt::connect_options opts;
        opts.set_clean_session(config_.clean_session);
        opts.set_keep_alive_interval(config_.keepalive_interval);
        opts.set_connect_timeout(config_.connect_timeout);
        if (!config_.username.empty()) {
            opts.set_user_name(config_.username);
            opts.set_password(config_.password);
        }
        paho_impl_->client().connect(opts)->wait();
    } catch (const mqtt::exception&) {
        connecting_ = false;
        if (config_.auto_reconnect && !stop_requested_) scheduleReconnect();
    }
}

void MqttClient::resubscribeAll() {
    std::vector<std::string> topics;
    { std::lock_guard<std::mutex> lock(topics_mutex_); topics = subscribed_topics_; }
    for (const auto& t : topics) {
        try { paho_impl_->client().subscribe(t, config_.qos)->wait(); }
        catch (const mqtt::exception& e) { std::cerr << "[MqttClient] Resubscription failed: " << e.what() << std::endl; }
    }
}

#else  // SPX_NO_PAHO_MQTT

class MqttClient::PahoClientImpl {
public:
    explicit PahoClientImpl(MqttClient&, const MqttConfig&) {
        std::cerr << "[MqttClient] WARNING: Built without Paho MQTT support." << std::endl;
    }
    ~PahoClientImpl() = default;
};

MqttClient::MqttClient(boost::asio::io_context& io_context, const MqttConfig& config)
    : io_context_(io_context), config_(config)
    , paho_impl_(std::make_unique<PahoClientImpl>(*this, config))
    , reconnect_timer_(std::make_unique<boost::asio::steady_timer>(io_context)) {}

MqttClient::~MqttClient() { stop_requested_ = true; }
bool MqttClient::connect() { return false; }
void MqttClient::disconnect() { connected_ = false; connecting_ = false; }
bool MqttClient::isConnected() const { return false; }
bool MqttClient::subscribe(const std::string&, int) { return false; }
bool MqttClient::subscribe(const std::vector<std::string>&, int) { return false; }
bool MqttClient::unsubscribe(const std::string&) { return false; }
bool MqttClient::publish(const std::string&, const std::string&, int, bool) { return false; }
void MqttClient::onConnected(const std::string&) {}
void MqttClient::onConnectionLost(const std::string&) {}
void MqttClient::onMessageArrived(const std::string&, const std::string&) {}
void MqttClient::scheduleReconnect() {}
void MqttClient::attemptReconnect() {}
void MqttClient::resubscribeAll() {}

#endif  // SPX_NO_PAHO_MQTT

void MqttClient::setMessageCallback(MessageCallback cb) { message_callback_ = std::move(cb); }
void MqttClient::setConnectionCallback(ConnectionCallback cb) { connection_callback_ = std::move(cb); }
void MqttClient::setDisconnectionCallback(DisconnectionCallback cb) { disconnection_callback_ = std::move(cb); }
void MqttClient::onDeliveryComplete(int) {}

std::vector<std::string> MqttClient::getSubscribedTopics() const {
    std::lock_guard<std::mutex> lock(topics_mutex_);
    return subscribed_topics_;
}

}  // namespace spx_acs_bridge
