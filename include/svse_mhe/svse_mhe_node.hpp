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
#include <vector>
#include <numeric>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "zono_msgs/msg/conzono_stamped.hpp"
#include "zono_msgs/msg/point_stamped.hpp"

#define zono_float double
#include "ZonoOpt.hpp"

using namespace std::chrono_literals;

// structs and utility classes
struct Measurement_XY
{
    double m_x, m_y;
    double sigma_x, sigma_y;
};

struct StateInit
{
    double psi, e_psi_max;
};

class MeasurementBuffer
{
public:
    MeasurementBuffer() = default;

    void init(int size)
    {
        this->data.clear();
        this->data.reserve(size);
        this->size = size;
    }

    void push(const Measurement_XY& measurement)
    {
        if (this->data.size() >= this->size)
        {
            this->data.erase(this->data.begin());
        }
        this->data.push_back(measurement);
    }

    const std::vector<Measurement_XY>& get_data() const
    {
        return this->data;
    }

    int get_size() const
    {
        return static_cast<int>(this->data.size());
    }

private:
    int size=0;
    std::vector<Measurement_XY> data;
};


// node
class SVSE_MHE_Node : public rclcpp::Node 
{
    public:
        SVSE_MHE_Node();

    private:
        // static member variables
        static constexpr int nx = 4; // state dimension
        static constexpr int nu = 2; // input dimension

        // subscribers
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub;
        rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub;

        // subscriber callbacks
        void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
        void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
        void pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

        // publishers
        rclcpp::Publisher<zono_msgs::msg::ConzonoStamped>::SharedPtr svse_pub;
        rclcpp::Publisher<zono_msgs::msg::PointStamped>::SharedPtr mhe_pub;

        // publish functions
        void publish_svse() const;
        void publish_mhe() const;

        // timer
        rclcpp::TimerBase::SharedPtr timer;
        void timer_callback();

        // parameters
        double loop_time = 0.1; // default time step in seconds
        StateInit state_init;
        std::string imu_topic = "imu";
        std::string odometry_topic = "odometry";
        std::string pose_topic = "pose";
        std::string svse_topic = "svse";
        std::string mhe_topic = "mhe";
        int horizon = 15; // mhe horizon 
        int n_sides_circle = 8; // number of sides for the circle approximation
        int n_iter_bounding_box = 10; // use bounding box approximation every n_iter_bounding_box iterations
        int imu_bias_cycles = 10; // number of cycles to average IMU bias
        bool use_empirical_noise = false; // measure IMU noise prior to starting

        // fields
        std::shared_ptr<sensor_msgs::msg::Imu> latest_imu_msg;
        std::shared_ptr<nav_msgs::msg::Odometry> latest_odometry_msg;
        std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped> latest_pose_msg;

        // internal variables
        int count = 0, imu_bias_count = 0;
        double delta_heading=0, ax_bias=0, ay_bias=0;
        bool imu_bias_corrected = false, first = true, infeasible=false, converged=true;
        MeasurementBuffer acc_buffer, vel_buffer, pos_buffer;
        ZonoOpt::ZonoPtr Z_mN, Z_0, S;
        Eigen::SparseMatrix<double> A, B, BTBinv, Pinv_mN;
        Eigen::Vector<double, nx> xhat;
        std::vector<double> ax_meas, ay_meas;
        double sigma_ax, sigma_ay; // IMU noise parameters

        // core functions
        void process_measurements();
        void svse_mhe(const std::chrono::time_point<std::chrono::high_resolution_clock>& start_time);

        // utilities
        template <typename T>
        static void get_triplets_offset(const Eigen::SparseMatrix<T> &mat, std::vector<Eigen::Triplet<T>> &triplets, 
                    int i_offset, int j_offset)
        {
            // check validity
            if (i_offset < 0 || j_offset < 0)
            {
                throw std::invalid_argument("get_triplets_offset: offsets must be non-negative.");
            }

            // get triplets
            for (int k=0; k<mat.outerSize(); ++k)
            {
                for (typename Eigen::SparseMatrix<T>::InnerIterator it(mat, k); it; ++it)
                {
                    triplets.push_back(Eigen::Triplet<T>(it.row() + i_offset, it.col() + j_offset, it.value()));
                }
            }
        }

        template <typename T>
        static void sparse_matrix_2_msg(const Eigen::SparseMatrix<T> &mat, zono_msgs::msg::SparseMatrix &msg)
        {
            msg.rows = mat.rows();
            msg.cols = mat.cols();
            msg.triplets.clear();

            for (int k=0; k<mat.outerSize(); ++k)
            {
                for (typename Eigen::SparseMatrix<T>::InnerIterator it(mat, k); it; ++it)
                {
                    zono_msgs::msg::Triplet triplet;
                    triplet.row = it.row();
                    triplet.col = it.col();
                    triplet.value = it.value();
                    msg.triplets.push_back(triplet);
                }
            }
        }

        template <typename T>
        static void vector_2_msg(const Eigen::Vector<T, -1>& vec, std::vector<T>& msg)
        {
            msg.clear();
            msg.reserve(vec.size());
            for (int i = 0; i < vec.size(); ++i)
            {
                msg.push_back(vec(i));
            }
        }
        
};



#endif // SVSE_MHE_NODE_HPP__   