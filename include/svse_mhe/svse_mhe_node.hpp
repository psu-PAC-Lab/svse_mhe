#ifndef SVSE_MHE_NODE_HPP__
#define SVSE_MHE_NODE_HPP__

#include <chrono>
#include <memory>
#include <functional>
#include <sstream>
#include <exception>
#include <utility>
#include <map>
#include <string>

#include "ZonoOpt.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"

using namespace std::chrono_literals;

class SVSE_MHE_Node : public rclcpp::Node 
{
    public:
        SVSE_MHE_Node();

    private:
        // subscribers
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub;

        // subscriber callbacks
        void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
        void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);

        // timer
        rclcpp::TimerBase::SharedPtr timer;
        void timer_callback();

        // parameters
        double loop_time = 0.1; // default time step in seconds
        std::string imu_topic = "imu";
        std::string odometry_topic = "odometry";

        // fields
        std::shared_ptr<sensor_msgs::msg::Imu> latest_imu_msg;
        std::shared_ptr<nav_msgs::msg::Odometry> latest_odometry_msg;

};



#endif // SVSE_MHE_NODE_HPP__   