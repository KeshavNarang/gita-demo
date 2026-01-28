/**
 * \file gita_test_node.hpp
 * \brief Provides a test utility for controlling a ros2-foxy-enabled robot over the network
 *
 * \copyright
 * Copyright (c) 2025 Piaggio Fast Forward (PFF), Inc.
 * All Rights Reserved. Reproduction, publication,
 * or re-transmittal not allowed without written permission of PFF, Inc.
 */

#pragma once

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "example_interfaces/msg/bool.hpp"
#include <shared_mutex>
#include "get_current_key.hpp"

#include <chrono>

using std::placeholders::_1;



class AccelLimiter {
  public:
    /**
     * @brief Construct a new Accel Limiter object
     *
     * @param max_accel the maximum acceleration
     */
    AccelLimiter(float max_accel) {
        m_accel_limit = std::abs(max_accel);
        m_last_output = 0;
    }

    /**
     * @brief the acceleration limited output
     *
     * @param nominal_output the requested output
     * @return the rate limited output
     */
    float limitOutput(float nominal_output) {

        // get the current time
        std::chrono::time_point<std::chrono::steady_clock, std::chrono::nanoseconds> input_time = std::chrono::steady_clock::now();

        std::chrono::duration<float> elapsed_duration = (input_time - m_last_output_time);
        float elapsed_time = elapsed_duration.count();
        m_last_output_time = input_time;

        std::unique_lock output_lock(output_mutex);

        // get the change in value and the sign of the change in value
        float change = nominal_output - m_last_output;
        float sign   = change >= 0.0f ? 1.0f : -1.0f;

        // if the change in the output value is greater than permitted by our acceleration limit
        if (std::abs(change) > (m_accel_limit * elapsed_time)) {
            // enforce our acceleration limit
            change = sign * (m_accel_limit * elapsed_time);
        }
        // update our rate-limited output value
        m_last_output = m_last_output + change;

        return m_last_output;
    }

    /**
     * @brief Get the last output from the filter
     * 
     * @return the last output of the filter
     */
    float getOutput() {
        std::shared_lock output_lock(output_mutex);
        return m_last_output;
    }

    /**
     * @brief reset the limiter to 0
     */
    void reset() {
        std::unique_lock output_lock(output_mutex);
        m_last_output = 0.0;
    }

  private:

    float m_accel_limit;  ///< acceleration limit
    float m_last_output;  ///< last output

    std::shared_mutex output_mutex; ///< mutex to protect command output

    std::chrono::time_point<std::chrono::steady_clock, std::chrono::nanoseconds> m_last_output_time = std::chrono::steady_clock::now();
};

/**
 * @brief Defines a class that uses the agreed upon interface for sending commands and controlling feedback from a ros2-foxy-enbaled robot
 */
class gitaTest : public rclcpp::Node {
  public:
    /**
     * @brief gita test node constructor
     */
    gitaTest();

    /**
     * @brief Destroy test node
     */
    ~gitaTest();

    /**
     * @brief run the gita test
     */
    void run();

    /**
     * @brief shutdown the gita test
     */
    void shutdown();

  private:

  // Added by Ashmitha
    std::atomic<bool> m_circle_active{false};
    double m_circle_radius = 2.0;
    double m_circle_speed = 0.5;
    double m_circle_ang_speed =0.25;

    double m_circle_start_yaw = 0.0;
    double m_current_yaw = 0.0;

    /**
     * @brief callback for robot twist
     *
     * @param msg shared pointer to receieved message
     */
    void robotTwistCallback(const geometry_msgs::msg::Twist::SharedPtr msg) const {
        //RCLCPP_INFO(this->get_logger(), "Received robot twist: linear x: '%.2f'", msg->linear.x);
        (void)(msg);
    }

    /**
     * @brief callback for robot pose
     *
     * @param msg shared pointer to receieved message
     */

    //  commented code
    // void robotPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg) const {
    //     //RCLCPP_INFO(this->get_logger(), "Received robot pose: ('%.2f', '%.2f', '%.2f') ", msg->position.x, msg->position.y, msg->orientation.z * 180/M_PI);
    //     (void)(msg);
    // }

    void robotPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        const auto& q = msg->orientation;
        double siny_cosp = 2.0 * (q.w*q.z + q.x*q.y);
        double cosy_cosp = 1 - 2.0 * (q.y*q.y + q.z*q.z);

        // Store yaw (rad)
        m_current_yaw = std::atan2(siny_cosp, cosy_cosp);

        // Optional debug
        RCLCPP_DEBUG(
            this->get_logger(),
            "Yaw: %.3f rad (%.1f deg)",
            m_current_yaw,
            m_current_yaw * 180.0 / M_PI
        );
    }


    /**
     * @brief callback for track position
     *
     * @param msg shared pointer to receieved message
     */
    void trackPositionCallback(const geometry_msgs::msg::Point::SharedPtr msg) const {
        //RCLCPP_INFO(this->get_logger(), "Received track pose: ('%.2f', '%.2f') ", msg->x, msg->y);
        (void)(msg);
    }

    /**
     * @brief callback for robot standing state
     *
     * @param msg shared pointer to receieved message
     */
    void robotStandingCallback(const example_interfaces::msg::Bool::SharedPtr msg) const {
        RCLCPP_INFO(this->get_logger(), "Received robot Standing status: '%.2d'", msg->data);
    }

    /**
     * @brief callback for robot paired state
     *
     * @param msg shared pointer to receieved message
     */
    void robotPairingCallback(const example_interfaces::msg::Bool::SharedPtr msg) const {
        //RCLCPP_INFO(this->get_logger(), "Received robot Paired status: '%.2d'", msg->data);
        (void)(msg);
    }

    /**
     * @brief Get commands from the keyboard
     */
    void getKeyboardCommands();

    std::unique_ptr<CurrentKeyGetter> m_key_getter;  ///< getter for keyboard keys

    std::chrono::milliseconds m_command_loop_period;  ///< command acquisition loop frequency
    std::thread               m_command_acquisition_thread;  ///< thread for managing command acquisition
    std::shared_mutex         m_twist_mutex;  ///< twist command mutex
    float                     m_linear_velocity_cmd  = 0;  ///< the linear velocity cmd [m/s]
    float                     m_angular_velocity_cmd = 0;  ///< the angular velocity cmd [rad/s]

    std::unique_ptr<AccelLimiter> m_lin_accel_limiter; ///< limiter for linear acceleration [m/s]
    std::unique_ptr<AccelLimiter> m_ang_accel_limiter; ///< limiter for angular acceleration [rad/s]
    float m_max_lin_speed; ///< maximum linear speed [m/s]
    float m_max_ang_speed; ///< maximum angular speed [rad/s]

    // also need a timeout on the last key output
    std::atomic<bool> m_shutdown{ false };  ///< whether the comms test node has been shutdown

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr     m_twist_command_pub;  ///< publisher for twist commands
    rclcpp::Publisher<example_interfaces::msg::Bool>::SharedPtr m_standing_command_pub;  ///< publisher for standing commands
    rclcpp::Publisher<example_interfaces::msg::Bool>::SharedPtr m_pairing_command_pub;  ///< publisher for pairing commands
    rclcpp::Publisher<example_interfaces::msg::Bool>::SharedPtr m_source_command_pub;  ///< publisher for twist source commands

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr     m_twist_feedback_sub;  ///< subscriber for twist feedback
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr      m_robot_pose_feedback_sub;  ///< subscriber for pose feedback
    rclcpp::Subscription<example_interfaces::msg::Bool>::SharedPtr m_standing_feedback_sub;  ///< subscriber for standing state feedback
    rclcpp::Subscription<example_interfaces::msg::Bool>::SharedPtr m_pairing_feedback_sub;  ///< subscriber for paired state feedback
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr     m_track_position_feedback_sub;  ///< subscriber for track position feedback

    rclcpp::TimerBase::SharedPtr m_main_loop_timer;  ///< timer for rate-disciplined execution of main loop ros2-style
};