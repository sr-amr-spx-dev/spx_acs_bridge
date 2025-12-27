/**
 * @file test_mqtt_client.cpp
 * @brief Unit tests for MqttClient
 * @author SPX Development Team
 * @date 2025-12-27
 *
 * @copyright Copyright (c) 2025 Syscon Robotics
 * @license Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0
 */

#include <gtest/gtest.h>
#include <spx_acs_bridge/mqtt_client.hpp>

namespace spx_acs_bridge {
namespace test {

/**
 * @brief Test MqttConfig default values
 */
TEST(MqttClientTest, ConfigDefaults)
{
    MqttConfig config;
    
    EXPECT_EQ(config.broker_uri, "tcp://localhost:1883");
    EXPECT_TRUE(config.client_id.empty());
    EXPECT_TRUE(config.username.empty());
    EXPECT_TRUE(config.password.empty());
    EXPECT_EQ(config.keepalive_interval, 60);
    EXPECT_EQ(config.connect_timeout, 30);
    EXPECT_EQ(config.reconnect_delay, 5);
    EXPECT_EQ(config.max_reconnect_attempts, -1);
    EXPECT_EQ(config.qos, 1);
    EXPECT_TRUE(config.clean_session);
    EXPECT_TRUE(config.auto_reconnect);
}

/**
 * @brief Test MqttClient construction
 */
TEST(MqttClientTest, Construction)
{
    boost::asio::io_context io_context;
    MqttConfig config;
    config.client_id = "test_client";
    
    // Should not throw
    EXPECT_NO_THROW({
        MqttClient client(io_context, config);
    });
}

/**
 * @brief Test MqttClient initial state
 */
TEST(MqttClientTest, InitialState)
{
    boost::asio::io_context io_context;
    MqttConfig config;
    config.client_id = "test_client";
    
    MqttClient client(io_context, config);
    
    EXPECT_FALSE(client.isConnected());
    EXPECT_TRUE(client.getSubscribedTopics().empty());
}

/**
 * @brief Test MqttClient configuration access
 */
TEST(MqttClientTest, ConfigAccess)
{
    boost::asio::io_context io_context;
    MqttConfig config;
    config.client_id = "test_client";
    config.broker_uri = "tcp://test.broker:1883";
    config.qos = 2;
    
    MqttClient client(io_context, config);
    
    const auto& retrieved_config = client.getConfig();
    EXPECT_EQ(retrieved_config.client_id, "test_client");
    EXPECT_EQ(retrieved_config.broker_uri, "tcp://test.broker:1883");
    EXPECT_EQ(retrieved_config.qos, 2);
}

// Note: Integration tests requiring actual MQTT broker connection
// should be in a separate test file or marked as integration tests

}  // namespace test
}  // namespace spx_acs_bridge

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
