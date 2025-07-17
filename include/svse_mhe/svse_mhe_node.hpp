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
#include <cmath>
#include <queue>

#include "ZonoOpt.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

using namespace std::chrono_literals;

struct Measurement_XY
{
    double m_x, m_y, sigma_x, sigma_y;
};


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

        // publisher
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub;

        // timer
        rclcpp::TimerBase::SharedPtr timer;
        void timer_callback();

        // parameters
        double loop_time = 0.1; // default time step in seconds
        double heading_init = 0.0; // initial heading in radians
        double heading_init_max_error = 0.175; // maximum error in initial heading in radians (10 degrees)
        std::string imu_topic = "imu";
        std::string odometry_topic = "odometry";
        std::string pose_topic = "pose";
        int horizon = 15; // mhe horizon 

        // fields
        std::shared_ptr<sensor_msgs::msg::Imu> latest_imu_msg;
        std::shared_ptr<nav_msgs::msg::Odometry> latest_odometry_msg;

        // internal variables
        double delta_heading;
        bool first_imu_msg_received = false, first = true;
        std::queue<Measurement_XY> acc_queue, vel_queue;

        // utilities
        void process_measurements();

        
};



#endif // SVSE_MHE_NODE_HPP__   