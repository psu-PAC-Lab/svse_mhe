#include "svse_mhe_node.hpp"

// main function
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SVSE_MHE_Node>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

// constructor implementation
SVSE_MHE_Node::SVSE_MHE_Node() : Node("svse_mhe")
{
    // declare parameters
    this->declare_parameter<double>("loop_time", this->loop_time);

    // get parameters
    this->get_parameter("loop_time", this->loop_time);

    // create subscribers
    this->imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
        "imu", 10, std::bind(&SVSE_MHE_Node::imu_callback, this, std::placeholders::_1));
    this->odometry_sub = this->create_subscription<nav_msgs::msg::Odometry>(
        "odometry", 10, std::bind(&SVSE_MHE_Node::odometry_callback, this, std::placeholders::_1));

    // start timer
    this->timer = this->create_wall_timer(static_cast<std::chrono::duration<double>>(this->loop_time), std::bind(&SVSE_MHE_Node::timer_callback, this));

    // logging
    RCLCPP_INFO(this->get_logger(), "svse_mhe node created.");
}

// timer callback
void SVSE_MHE_Node::timer_callback()
{
    // TO DO
}

// subscriber callbacks
void SVSE_MHE_Node::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    this->latest_imu_msg = msg;
    RCLCPP_INFO(this->get_logger(), "Received IMU data.");
}

void SVSE_MHE_Node::odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    this->latest_odometry_msg = msg;
    RCLCPP_INFO(this->get_logger(), "Received Odometry data.");
}
