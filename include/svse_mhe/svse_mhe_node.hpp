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
#include <array>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "zono_msgs/msg/conzono_stamped.hpp"
#include "zono_msgs/msg/point_stamped.hpp"
#include "zono_msgs/msg/opt_solution.hpp"
#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

#include "ZonoOpt.hpp"

using namespace std::chrono_literals;

// structs and utility classes
struct MeasurementZono
{
    ZonoOpt::Point m_pt;
    ZonoOpt::ZonoPtr m_uncertainty_set;
    Eigen::SparseMatrix<double> inv_cov;

    // constructor
    MeasurementZono(const ZonoOpt::Point& pt, const ZonoOpt::ZonoPtr& uncertainty_set, const Eigen::SparseMatrix<double>& inv_cov)
    {
        this->m_pt = pt;
        this->m_uncertainty_set.reset(uncertainty_set->clone());
        this->inv_cov = inv_cov;
    }

    // copy constructor
    MeasurementZono(const MeasurementZono& other)
    {
        this->m_pt = other.m_pt;
        this->m_uncertainty_set.reset(other.m_uncertainty_set->clone());
        this->inv_cov = other.inv_cov;
    }

    // move assignment
    MeasurementZono& operator=(MeasurementZono&& other)
    {
        if (this != &other)
        {
            this->m_pt = std::move(other.m_pt);
            this->m_uncertainty_set = std::move(other.m_uncertainty_set);
            this->inv_cov = std::move(other.inv_cov);
        }
        return *this;
    }

    // copy assignment
    MeasurementZono& operator=(const MeasurementZono& other)
    {
        if (this != &other)
        {
            this->m_pt = other.m_pt;
            this->m_uncertainty_set.reset(other.m_uncertainty_set->clone());
            this->inv_cov = other.inv_cov;
        }
        return *this;
    }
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

    void push(MeasurementZono&& measurement)
    {
        if (static_cast<int>(this->data.size()) >= this->size)
        {
            this->data.erase(this->data.begin());
        }
        this->data.emplace_back(std::move(measurement));
    }

    const std::vector<MeasurementZono>& get_data() const
    {
        return this->data;
    }

    int get_size() const
    {
        return static_cast<int>(this->data.size());
    }

private:
    int size=0;
    std::vector<MeasurementZono> data;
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
        rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr wheel_fbk_sub;
        rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub;

        // subscriber callbacks
        void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
        void wheel_fbk_callback(const control_msgs::msg::DynamicJointState::SharedPtr msg);
        void pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

        // publishers
        rclcpp::Publisher<zono_msgs::msg::ConzonoStamped>::SharedPtr svse_pub;
        rclcpp::Publisher<zono_msgs::msg::PointStamped>::SharedPtr mhe_pub;
        rclcpp::Publisher<zono_msgs::msg::PointStamped>::SharedPtr msmt_pub;
        rclcpp::Publisher<zono_msgs::msg::OptSolution>::SharedPtr solver_info_pub;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr reach_time_pub;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr bounding_box_time_pub;

        // publish functions
        void publish_svse(const std_msgs::msg::Header& header) const;
        void publish_mhe(const std_msgs::msg::Header& header) const;
        void publish_msmt(const std_msgs::msg::Header& header) const;
        void publish_solver_info(const ZonoOpt::OptSolution& sol) const;
        
        // parameters
        int n_imu_fbk_cycles_per_iteration = 1; // number of wheel feedback cycles per iteration
        StateInit state_init;
        std::string imu_topic = "imu";
        double imu_fbk_freq = 100.0; // frequency of IMU feedback messages [Hz]
        double imu_orientation_max_error = 0.1; // max error for IMU orientation [rad]
        int n_imu_cal_cycles = 10; // number of IMU calibration cycles
        std::string wheel_fbk_topic = "wheel_fbk";
        std::string pose_topic = "pose";
        std::string svse_topic = "svse";
        std::string mhe_topic = "mhe";
        std::string msmt_logging_topic = "msmt"; // topic for publishing measurement messages
        std::string solver_info_topic = "solver_info"; // topic for publishing solver info
        std::string reach_time_topic = "reach_time"; // topic for publishing reach time
        std::string bounding_box_time_topic = "bounding_box_time"; // topic for publishing bounding box computation time
        std::string fl_wheel_name = "fl_wheel_joint"; // front left wheel name
        std::string fr_wheel_name = "fr_wheel_joint"; // front right wheel
        std::string rl_wheel_name = "rl_wheel_joint"; // rear left wheel name
        std::string rr_wheel_name = "rr_wheel_joint"; // rear right wheel
        std::string wheel_velocity_name = "velocity"; // name of the wheel velocity in dynamic joint states
        double wheel_velocity_max_error = 0;
        double eps_wheel_velocity = 1e-3; // minimum uncertainty as fraction of max uncertainty for numerical stability
        double acceleration_max_uncertainty = 0.0; // additive uncertainty to account for model error [m/s^2]
        int horizon = 15; // mhe horizon 
        int n_sides_circle = 8; // number of sides for the circle approximation
        int n_iter_bounding_box = 10; // use bounding box approximation every n_iter_bounding_box iterations
        double wheel_diam = 1; // wheel diameter in meters
        ZonoOpt::OptSettings solver_settings; // solver settings

        // fields
        std::shared_ptr<sensor_msgs::msg::Imu> latest_imu_msg;
        std::shared_ptr<control_msgs::msg::DynamicJointState> latest_wheel_fbk_msg;
        std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped> latest_pose_msg;

        // internal variables
        double loop_time = 0.1; // default time step in seconds
        int count = 0, imu_fbk_count = 0; // iteration counts
        bool imu_calibrated = false;
        double delta_heading=0; // heading delta
        bool first = true, infeasible=false, converged=true;
        int admm_iter = 0;
        MeasurementBuffer Bu_buffer, y_buffer;
        ZonoOpt::ZonoPtr Z_mN, Z_0, S;
        Eigen::SparseMatrix<double> A, B, Pinv_mN;
        Eigen::Vector<double, nx> xhat;
        double vx_b, ax_b, ay_b;
        double delta_ax_b=0, delta_ay_b=0; // delta accelerations (from calibration)

        // core functions
        void core();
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
        static Eigen::SparseMatrix<T> diag(const std::vector<const Eigen::SparseMatrix<T>*>& mats)
        {
            std::vector<Eigen::Triplet<T>> triplets;
            int n_cols = 0;
            int n_rows = 0;
            for (const auto& mat : mats)
            {
                get_triplets_offset(*mat, triplets, n_rows, n_cols);
                n_rows += mat->rows();
                n_cols += mat->cols();
            }
            Eigen::SparseMatrix<T> result(n_rows, n_cols);
            result.setFromTriplets(triplets.begin(), triplets.end());
            return result;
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
        
        static double quat_2_heading(const geometry_msgs::msg::Quaternion &q)
        {
            // convert quaternion to heading
            return std::atan2(2.0 * (q.z * q.w + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        }

        static ZonoOpt::Interval sine_interval(double psi, double e_psi, bool use_cosine = false)
        {
            // make sure psi in [-pi, pi]
            while (psi < -M_PI || psi > M_PI)
            {
                if (psi < -M_PI)
                {
                    psi += 2 * M_PI;
                }
                if (psi > M_PI)
                {
                    psi -= 2 * M_PI;
                }
            }

            // make sure e_psi is positive
            e_psi = std::abs(e_psi);

            // declare interval bounds
            double trig_psi_min, trig_psi_max;

            // trival case
            if (2*e_psi > M_PI)
            {
                trig_psi_min = -1;
                trig_psi_max = 1;
            }
            else
            {
                // calculate bounds
                if (use_cosine)
                {
                    trig_psi_min = std::min(std::cos(psi - e_psi), std::cos(psi + e_psi));
                    trig_psi_max = std::max(std::cos(psi - e_psi), std::cos(psi + e_psi));
                }
                else
                {
                    trig_psi_min = std::min(std::sin(psi - e_psi), std::sin(psi + e_psi));
                    trig_psi_max = std::max(std::sin(psi - e_psi), std::sin(psi + e_psi));
                }

                // see if +1 or -1 are in the range
                if (use_cosine)
                {
                    if (psi - e_psi < 0 && psi + e_psi > 0)
                    {
                        trig_psi_max = 1;   
                    }
                    if (psi - e_psi < M_PI && psi + e_psi > M_PI)
                    {
                        trig_psi_min = -1;
                    }
                    if (psi - e_psi < -M_PI && psi + e_psi > -M_PI)
                    {
                        trig_psi_max = -1;
                    }
                }
                else
                {
                    if (psi - e_psi < M_PI/2 && psi + e_psi > M_PI/2)
                    {
                        trig_psi_max = 1;   
                    }
                    if (psi - e_psi < -M_PI/2 && psi + e_psi > -M_PI/2)
                    {
                        trig_psi_min = -1;
                    }
                }
            }

            // return interval
            return ZonoOpt::Interval(trig_psi_min, trig_psi_max);
        }
};



#endif // SVSE_MHE_NODE_HPP__   