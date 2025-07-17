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
    this->declare_parameter<std::string>("imu_topic", this->imu_topic);
    this->declare_parameter<std::string>("odometry_topic", this->odometry_topic);
    this->declare_parameter<double>("heading_init", this->heading_init);
    this->declare_parameter<double>("heading_init_max_error", this->heading_init_max_error); // 10 degrees in radians
    this->declare_parameter<int>("horizon", this->horizon);

    // get parameters
    this->get_parameter("loop_time", this->loop_time);
    this->get_parameter("imu_topic", this->imu_topic);
    this->get_parameter("odometry_topic", this->odometry_topic);
    this->get_parameter("heading_init", this->heading_init);
    this->get_parameter("heading_init_max_error", this->heading_init_max_error);
    this->get_parameter("horizon", this->horizon);

    // logging
    RCLCPP_INFO(this->get_logger(), "Loop time: %f seconds", this->loop_time);
    RCLCPP_INFO(this->get_logger(), "IMU topic: %s", this->imu_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Odometry topic: %s", this->odometry_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Heading init: %f radians", this->heading_init);
    RCLCPP_INFO(this->get_logger(), "Heading init max error: %f radians", this->heading_init_max_error);
    RCLCPP_INFO(this->get_logger(), "MHE horizon: %d", this->horizon);

    // create subscribers
    this->imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
        this->imu_topic, 10, std::bind(&SVSE_MHE_Node::imu_callback, this, std::placeholders::_1));
    this->odometry_sub = this->create_subscription<nav_msgs::msg::Odometry>(
        this->odometry_topic, 10, std::bind(&SVSE_MHE_Node::odometry_callback, this, std::placeholders::_1));

    // start timer
    this->timer = this->create_wall_timer(static_cast<std::chrono::duration<double>>(this->loop_time), std::bind(&SVSE_MHE_Node::timer_callback, this));

    // logging
    RCLCPP_INFO(this->get_logger(), "svse_mhe node created.");
}

// timer callback
void SVSE_MHE_Node::timer_callback()
{
    // wait for messages
    if (!this->latest_imu_msg || !this->latest_odometry_msg)
    {
        RCLCPP_WARN(this->get_logger(), "Waiting for IMU and Odometry data.");
        return;
    }

    // process measurements
    this->process_measurements();

    

}

// subscriber callbacks
void SVSE_MHE_Node::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    if (!this->first_imu_msg_received)
    {
        this->delta_heading = 2 * std::asin(msg->orientation.z) - this->heading_init;
        this->first_imu_msg_received = true;
        RCLCPP_INFO(this->get_logger(), "First IMU message received, delta_heading = %f", this->delta_heading);
    }

    this->latest_imu_msg = msg;
    RCLCPP_INFO(this->get_logger(), "Received IMU data.");
}

void SVSE_MHE_Node::odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    this->latest_odometry_msg = msg;
    RCLCPP_INFO(this->get_logger(), "Received Odometry data.");
}

// utilities
void SVSE_MHE_Node::process_measurements()
{
    // get heading
    double psi = 2 * std::asin(this->latest_imu_msg->orientation.z) - this->delta_heading;
    if (psi > M_PI)
    {
        psi -= 2 * M_PI;
    }
    else if (psi < -M_PI)
    {
        psi += 2 * M_PI;
    }

    // get linear acceleration
    double ax_b = this->latest_imu_msg->linear_acceleration.x; // body frame
    double ay_b = this->latest_imu_msg->linear_acceleration.y; // body frame
    double xddot = ax_b * std::cos(psi) + ay_b * std::sin(psi);
    double yddot = -ax_b * std::sin(psi) + ay_b * std::cos(psi);

    // get linear velocity
    double vx = this->latest_odometry_msg->twist.twist.linear.x;
    double vy = this->latest_odometry_msg->twist.twist.linear.y;    
    double xdot = vx * std::cos(psi) + vy * std::sin(psi);
    double ydot = -vx * std::sin(psi) + vy * std::cos(psi);

    // push measurements to queues
    this->acc_queue.push(std::make_pair(xddot, yddot));
    this->vel_queue.push(std::make_pair(xdot, ydot));

    if (this->acc_queue.size() > this->horizon)
    {
        this->acc_queue.pop();
    }

    if (this->vel_queue.size() > this->horizon)
    {
        this->vel_queue.pop();
    }
}