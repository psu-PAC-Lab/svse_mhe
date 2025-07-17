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
    double m_x, m_y;
    double sigma_x, sigma_y;
};

struct StateInit
{
    double x, y, psi, vx, vy; // position and heading
    double e_x_max, e_y_max, e_psi_max, e_vx_max, e_vy_max; // maximum errors in position and heading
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
        StateInit state_init;
        std::string imu_topic = "imu";
        std::string odometry_topic = "odometry";
        std::string pose_topic = "pose";
        int horizon = 15; // mhe horizon 
        int n_sides_circle = 8; // number of sides for the circle approximation

        // fields
        std::shared_ptr<sensor_msgs::msg::Imu> latest_imu_msg;
        std::shared_ptr<nav_msgs::msg::Odometry> latest_odometry_msg;

        // internal variables
        double delta_heading;
        bool first_imu_msg_received = false, first = true;
        std::queue<Measurement_XY> acc_queue, vel_queue;
        ZonoOpt::ZonoPtrD Z_Nm1;

        // utilities
        void process_measurements();

        
};



#endif // SVSE_MHE_NODE_HPP__   