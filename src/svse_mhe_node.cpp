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
    this->declare_parameter<int>("n_wheel_fbk_cycles_per_iteration", this->n_wheel_fbk_cycles_per_iteration);
    this->declare_parameter<int>("horizon", this->horizon);
    this->declare_parameter<int>("n_sides_circle", this->n_sides_circle);
    this->declare_parameter<int>("n_iter_bounding_box", this->n_iter_bounding_box);
    this->declare_parameter<std::vector<double>>("Pinv_mN_diag", {1.0, 1.0, 1.0, 1.0});  
    this->declare_parameter<std::string>("imu_topic", this->imu_topic);
    this->declare_parameter<double>("imu_fbk_freq", this->imu_fbk_freq);
    this->declare_parameter<std::string>("wheel_fbk_topic", this->wheel_fbk_topic);
    this->declare_parameter<double>("wheel_fbk_freq", this->wheel_fbk_freq);
    this->declare_parameter<double>("wheel_fbk_filter_time_const", this->wheel_fbk_filter_time_const);
    this->declare_parameter<std::string>("wheel_names.fl", this->fl_wheel_name);
    this->declare_parameter<std::string>("wheel_names.fr", this->fr_wheel_name);
    this->declare_parameter<std::string>("wheel_names.rl", this->rl_wheel_name);
    this->declare_parameter<std::string>("wheel_names.rr", this->rr_wheel_name);
    this->declare_parameter<std::string>("wheel_velocity_name", this->wheel_velocity_name);
    this->declare_parameter<double>("wheel_velocity_max_error", this->wheel_velocity_max_error);
    this->declare_parameter<std::string>("pose_topic", this->pose_topic);
    this->declare_parameter<std::string>("svse_topic", this->svse_topic);
    this->declare_parameter<std::string>("mhe_topic", this->mhe_topic);
    this->declare_parameter<std::string>("msmt_logging_topic", this->msmt_logging_topic);
    this->declare_parameter<double>("state_init.psi", this->state_init.psi);
    this->declare_parameter<double>("state_init.e_psi_max", this->state_init.e_psi_max);
    this->declare_parameter<double>("state_limits.x.min", 0.0);
    this->declare_parameter<double>("state_limits.x.max", 0.0);
    this->declare_parameter<double>("state_limits.y.min", 0.0);
    this->declare_parameter<double>("state_limits.y.max", 0.0);
    this->declare_parameter<double>("state_limits.v.min", 0.0);
    this->declare_parameter<double>("state_limits.v.max", 0.0);
    this->declare_parameter<double>("state_limits.omega.min", 0.0); // rad/s
    this->declare_parameter<double>("state_limits.omega.max", 0.0); // rad/s
    this->declare_parameter<double>("wheel_diam", this->wheel_diam);
    this->declare_parameter<double>("dist_between_wheels", this->dist_between_wheels);

    // get parameters
    this->get_parameter("n_wheel_fbk_cycles_per_iteration", this->n_wheel_fbk_cycles_per_iteration);
    this->get_parameter("horizon", this->horizon);
    this->get_parameter("n_sides_circle", this->n_sides_circle);
    this->get_parameter("n_iter_bounding_box", this->n_iter_bounding_box);
    this->get_parameter("imu_topic", this->imu_topic);
    this->get_parameter("imu_fbk_freq", this->imu_fbk_freq);
    this->get_parameter("wheel_fbk_topic", this->wheel_fbk_topic);
    this->get_parameter("wheel_fbk_freq", this->wheel_fbk_freq);
    this->get_parameter("wheel_fbk_filter_time_const", this->wheel_fbk_filter_time_const);
    this->get_parameter("wheel_names.fl", this->fl_wheel_name);
    this->get_parameter("wheel_names.fr", this->fr_wheel_name);
    this->get_parameter("wheel_names.rl", this->rl_wheel_name);
    this->get_parameter("wheel_names.rr", this->rr_wheel_name);
    this->get_parameter("wheel_velocity_name", this->wheel_velocity_name);
    this->get_parameter("wheel_velocity_max_error", this->wheel_velocity_max_error);
    this->get_parameter("pose_topic", this->pose_topic);
    this->get_parameter("svse_topic", this->svse_topic);
    this->get_parameter("mhe_topic", this->mhe_topic);
    this->get_parameter("msmt_logging_topic", this->msmt_logging_topic);
    this->get_parameter("state_init.psi", this->state_init.psi);
    this->get_parameter("state_init.e_psi_max", this->state_init.e_psi_max);
    this->get_parameter("wheel_diam", this->wheel_diam);
    this->get_parameter("dist_between_wheels", this->dist_between_wheels);

    std::vector<double> Pinv_mN_diag;
    this->get_parameter("Pinv_mN_diag", Pinv_mN_diag);

    double x_min, x_max, y_min, y_max, v_min, v_max, omega_min, omega_max;
    this->get_parameter("state_limits.x.min", x_min);
    this->get_parameter("state_limits.x.max", x_max);
    this->get_parameter("state_limits.y.min", y_min);
    this->get_parameter("state_limits.y.max", y_max);
    this->get_parameter("state_limits.v.min", v_min);
    this->get_parameter("state_limits.v.max", v_max);
    this->get_parameter("state_limits.omega.min", omega_min);
    this->get_parameter("state_limits.omega.max", omega_max);

    this->loop_time = this->n_wheel_fbk_cycles_per_iteration / this->wheel_fbk_freq; // loop time in seconds
    this->omega_max_abs = std::max(std::abs(omega_min), std::abs(omega_max));

    // logging
    RCLCPP_INFO(this->get_logger(), "Number of wheel fbk cycles per iteration: %d", this->n_wheel_fbk_cycles_per_iteration);
    RCLCPP_INFO(this->get_logger(), "Loop time: %f seconds", this->loop_time);
    RCLCPP_INFO(this->get_logger(), "MHE horizon: %d", this->horizon);
    RCLCPP_INFO(this->get_logger(), "Number of sides for circle approximation: %d", this->n_sides_circle);
    RCLCPP_INFO(this->get_logger(), "Number of iterations for bounding box approximation: %d", this->n_iter_bounding_box);
    RCLCPP_INFO(this->get_logger(), "IMU topic: %s", this->imu_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "IMU feedback frequency: %f Hz", this->imu_fbk_freq);
    RCLCPP_INFO(this->get_logger(), "Wheel feedback topic: %s", this->wheel_fbk_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel feedback frequency: %f Hz", this->wheel_fbk_freq);
    RCLCPP_INFO(this->get_logger(), "Wheel feedback filter time constant: %f seconds", this->wheel_fbk_filter_time_const);
    RCLCPP_INFO(this->get_logger(), "Wheel names: %s, %s, %s, %s", 
                this->fl_wheel_name.c_str(), this->fr_wheel_name.c_str(),
                this->rl_wheel_name.c_str(), this->rr_wheel_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel velocity name: %s", this->wheel_velocity_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel velocity max error: %f", this->wheel_velocity_max_error);
    RCLCPP_INFO(this->get_logger(), "Pose topic: %s", this->pose_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "SVSE topic: %s", this->svse_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "MHE topic: %s", this->mhe_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel velocity logging topic: %s", this->msmt_logging_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Heading init: %f", this->state_init.psi);
    RCLCPP_INFO(this->get_logger(), "Heading init max error: %f", this->state_init.e_psi_max);
    RCLCPP_INFO(this->get_logger(), "Wheel diameter: %f m", this->wheel_diam);
    RCLCPP_INFO(this->get_logger(), "Distance between wheels: %f m", this->dist_between_wheels);
    RCLCPP_INFO(this->get_logger(), "Max vehicle angular velocity: %f rad/s", this->omega_max_abs);

    // create subscribers
    this->imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
        this->imu_topic, 10, std::bind(&SVSE_MHE_Node::imu_callback, this, std::placeholders::_1));
    this->wheel_fbk_sub = this->create_subscription<control_msgs::msg::DynamicJointState>(
        this->wheel_fbk_topic, 10, std::bind(&SVSE_MHE_Node::wheel_fbk_callback, this, std::placeholders::_1));
    this->pose_sub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        this->pose_topic, 10, std::bind(&SVSE_MHE_Node::pose_callback, this, std::placeholders::_1));

    // create publishers
    this->svse_pub = this->create_publisher<zono_msgs::msg::ConzonoStamped>(this->svse_topic, 10);
    this->mhe_pub = this->create_publisher<zono_msgs::msg::PointStamped>(this->mhe_topic, 10);
    this->msmt_pub = this->create_publisher<zono_msgs::msg::PointStamped>(this->msmt_logging_topic, 10);

    // initialize buffers
    this->acc_buffer.init(this->horizon+1); // buffer size for acceleration measurements
    this->vel_buffer.init(this->horizon+1); // buffer size for velocity measurements
    this->pos_buffer.init(this->horizon+1); // buffer size for position measurements

    // build dynamics matrices
    std::vector<Eigen::Triplet<double>> triplets;
    
    this->A.resize(nx, nx);
    triplets.emplace_back(0, 0, 1);
    triplets.emplace_back(0, 2, this->loop_time);
    triplets.emplace_back(1, 1, 1);
    triplets.emplace_back(1, 3, this->loop_time);
    triplets.emplace_back(2, 2, 1);
    triplets.emplace_back(3, 3, 1);
    this->A.setFromTriplets(triplets.begin(), triplets.end());
    triplets.clear();

    this->B.resize(nx, nu);
    triplets.emplace_back(0, 0, 0.5 * std::pow(this->loop_time, 2));
    triplets.emplace_back(1, 1, 0.5 * std::pow(this->loop_time, 2));
    triplets.emplace_back(2, 0, this->loop_time);
    triplets.emplace_back(3, 1, this->loop_time);
    this->B.setFromTriplets(triplets.begin(), triplets.end());
    triplets.clear();

    Eigen::MatrixXd BTB_dense = Eigen::MatrixXd(B.transpose()*B);
    Eigen::MatrixXd BTB_inv = BTB_dense.inverse();
    this->BTBinv = BTB_inv.sparseView();

    // build cost function matrices
    this->Pinv_mN.resize(nx, nx);
    for (int i = 0; i < nx; ++i)
    {
        triplets.emplace_back(i, i, Pinv_mN_diag[i]);
    }
    this->Pinv_mN.setFromTriplets(triplets.begin(), triplets.end());
    triplets.clear();

    // logging
    RCLCPP_INFO_STREAM(this->get_logger(), "Dynamics matrix A:\n" << this->A.toDense());
    RCLCPP_INFO_STREAM(this->get_logger(), "Dynamics matrix B:\n" << this->B.toDense());
    RCLCPP_INFO_STREAM(this->get_logger(), "Prior covariance matrix Pinv_mN:\n" << this->Pinv_mN.toDense());

    // build feasible set S
    const double v_tot_max = std::max(std::abs(v_min), std::abs(v_max));
    std::vector<double> x_min_vec = {x_min, y_min, -v_tot_max, -v_tot_max};
    std::vector<double> x_max_vec = {x_max, y_max, v_tot_max, v_tot_max};
    Eigen::VectorXd x_min_eigen(nx);
    Eigen::VectorXd x_max_eigen(nx);
    for (size_t i = 0; i < nx; ++i)
    {
        x_min_eigen(i) = x_min_vec[i];
        x_max_eigen(i) = x_max_vec[i];
    }
    this->S = ZonoOpt::interval_2_zono(x_min_eigen, x_max_eigen);

    // log
    RCLCPP_INFO_STREAM(this->get_logger(), "Feasible set S: \n" << *this->S);

    // logging
    RCLCPP_INFO(this->get_logger(), "svse_mhe node created.");
}

// timer callback
void SVSE_MHE_Node::core()
{
    // start timer
    auto start_time = std::chrono::high_resolution_clock::now();

    // make header
    std_msgs::msg::Header header;
    header.stamp = this->now();
    header.frame_id = "world";

    // wait for messages
    if (!this->latest_imu_msg || !this->latest_wheel_fbk_msg || !this->latest_pose_msg)
    {
        RCLCPP_WARN(this->get_logger(), "Waiting for IMU, wheel feedback, and position data.");
        return;
    }
    else if (this->first)
    {
        auto Z_circle = ZonoOpt::make_regular_zono_2D(1, this->n_sides_circle, true);

        // init Z_mN
        Eigen::Vector<double, 2> init_pos;
        init_pos << this->latest_pose_msg->pose.pose.position.x, this->latest_pose_msg->pose.pose.position.y;
        Eigen::SparseMatrix<double> R_xy(2, 2);
        R_xy.insert(0, 0) = 2*std::sqrt(this->latest_pose_msg->pose.covariance[0]); // x covariance
        R_xy.insert(1, 1) = 2*std::sqrt(this->latest_pose_msg->pose.covariance[7]); // y covariance
        R_xy.makeCompressed();
        auto Z_xy = ZonoOpt::affine_map(*Z_circle, R_xy, init_pos);

        Eigen::Vector<double, 2> init_vel;
        init_vel << this->vel_buffer.get_data().back().m_x, this->vel_buffer.get_data().back().m_y;
        Eigen::SparseMatrix<double> R_xy_dot(2, 2);
        R_xy_dot.insert(0, 0) = 2*this->vel_buffer.get_data().back().sigma_x;
        R_xy_dot.insert(1, 1) = 2*this->vel_buffer.get_data().back().sigma_y;
        auto Z_xy_dot = ZonoOpt::affine_map(*Z_circle, R_xy_dot, init_vel);

        this->Z_mN = ZonoOpt::cartesian_product(*Z_xy, *Z_xy_dot);

        // logging
        RCLCPP_INFO_STREAM(this->get_logger(), "First messages received, Z_mN = \n" << *this->Z_mN);

        // init
        this->count = 0;
        this->first = false;
    }

    // increment count
    this->count++;

    // process measurements
    this->process_measurements();

    // compute bounding box if necessary
    if (this->count % this->n_iter_bounding_box == 0)
    {
        // compute bounding box
        RCLCPP_INFO(this->get_logger(), "Computing bounding box approximation...");
        
        try
        {
            this->Z_mN = this->Z_mN->bounding_box();
        }
        catch (std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Error computing bounding box: %s", e.what());
            return;
        }

        RCLCPP_INFO_STREAM(this->get_logger(), "Bounding box approximation computed, Z_mN = \n" << *this->Z_mN);
    }

    // SVSE / MHE core algorithm
    this->svse_mhe(start_time);

    // warnings / errors
    if (this->infeasible)
    {
        RCLCPP_ERROR(this->get_logger(), "MHE is infeasible / SVSE is empty set");
        return;
    }

    if (!this->converged)
    {
        RCLCPP_WARN(this->get_logger(), "MHE did not converge");
    }
    else
    {
        RCLCPP_DEBUG(this->get_logger(), "MHE converged");
    }

    // publish SVSE and MHE
    this->publish_svse(header);
    this->publish_mhe(header);    
}

// subscriber callbacks
void SVSE_MHE_Node::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    if (!this->latest_imu_msg)
    {
        // init heading
        this->delta_heading = quat_2_heading(msg->orientation) - this->state_init.psi;
    }

    this->latest_imu_msg = msg;
    RCLCPP_DEBUG(this->get_logger(), "Received IMU data.");
}

void SVSE_MHE_Node::wheel_fbk_callback(const control_msgs::msg::DynamicJointState::SharedPtr msg)
{
    // get indices of wheel feedback
    std::array<std::string, nx> wheel_names = {this->fl_wheel_name, this->fr_wheel_name, this->rl_wheel_name, this->rr_wheel_name};
    std::array<size_t, nx> wheel_indices;
    for (size_t i = 0; i < wheel_names.size(); ++i)
    {
        bool found = false;
        for (size_t j=0; j<msg->joint_names.size(); ++j)
        {
            if (msg->joint_names[j] == wheel_names[i])
            {
                wheel_indices[i] = j;
                found = true;
                break;
            }
        }
        if (!found)
        {
            RCLCPP_ERROR(this->get_logger(), "Wheel name %s not found in dynamic joint states.", wheel_names[i].c_str());
            return;
        }
    }

    // get instataneous wheel velocities
    std::array<double, nx> wheel_velocities;
    for (size_t i=0; i<nx; ++i)
    {
        size_t k; // init
        bool found = false;
        for (size_t j=0; j<msg->interface_values[wheel_indices[i]].interface_names.size(); ++j)
        {
            if (msg->interface_values[wheel_indices[i]].interface_names[j] == this->wheel_velocity_name)
            {
                k = j;
                found = true;
                break;
            }
        }
        if (!found)
        {
            RCLCPP_ERROR(this->get_logger(), "Wheel velocity name %s not found in dynamic joint states.", this->wheel_velocity_name.c_str());
            return;
        }

        wheel_velocities[i] = msg->interface_values[wheel_indices[i]].values[k];
    }

    // wheel velocities in m/s
    const double vr = ((wheel_velocities[0] + wheel_velocities[2]) / 2.0)*(this->wheel_diam / 2.0); // right wheels
    const double vl = ((wheel_velocities[1] + wheel_velocities[3]) / 2.0)*(this->wheel_diam / 2.0); // left wheels

    // total linear velocity
    const double vx_b_k = (vr + vl) / 2.0; // average of right and left wheels

    // rotational velocity
    const double w_k = (vr - vl) / this->dist_between_wheels; 
    
    // filter wheel velocities
    const double tau_f = this->wheel_fbk_filter_time_const;
    const double dt = 1/this->wheel_fbk_freq;
    const double vx_b_f_k = (1/(2*tau_f + dt))*((2*tau_f-dt)*this->vx_b_f_km1 + dt*(vx_b_k + this->vx_b_km1));

    // differentiate wheel velocities
    this->ax_b_f_k = (vx_b_f_k - this->vx_b_f_km1) / dt; // filtered body frame acceleration in x direction
    this->ay_b_f_k = w_k * vx_b_f_k; // filtered body frame acceleration in y direction

    // increment
    this->vx_b_km1 = vx_b_k;
    this->vx_b_f_km1 = vx_b_f_k;

    // store message
    this->latest_wheel_fbk_msg = msg;

    RCLCPP_DEBUG_STREAM(this->get_logger(), "Wheel feedback received: "
        << "vx_b_k = " << vx_b_k << ", "
        << "w_k = " << w_k << ", "
        << "ax_b_f_k = " << this->ax_b_f_k << ", "
        << "ay_b_f_k = " << this->ay_b_f_k);

    // clock off wheel feedback
    this->wheel_fbk_count++;
    if (this->wheel_fbk_count >= this->n_wheel_fbk_cycles_per_iteration)
    {
        // reset count
        this->wheel_fbk_count = 0;

        // call core function
        this->core();
    }
}

void SVSE_MHE_Node::pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    this->latest_pose_msg = msg;
    RCLCPP_DEBUG(this->get_logger(), "Received Pose data.");
}

// publishing
void SVSE_MHE_Node::publish_svse(const std_msgs::msg::Header& header) const
{
    zono_msgs::msg::ConzonoStamped svse_msg;
    svse_msg.header = header;
    
    sparse_matrix_2_msg<double>(this->Z_0->get_G(), svse_msg.conzono.g);
    vector_2_msg<double>(this->Z_0->get_c(), svse_msg.conzono.c);
    sparse_matrix_2_msg<double>(this->Z_0->get_A(), svse_msg.conzono.a);
    vector_2_msg<double>(this->Z_0->get_b(), svse_msg.conzono.b);
    svse_msg.conzono.zero_one_form = this->Z_0->is_0_1_form();

    this->svse_pub->publish(svse_msg);
    RCLCPP_DEBUG(this->get_logger(), "Published SVSE.");
}

void SVSE_MHE_Node::publish_mhe(const std_msgs::msg::Header& header) const
{
    zono_msgs::msg::PointStamped mhe_msg;
    mhe_msg.header = header;

    vector_2_msg<double>(this->xhat, mhe_msg.point.c);

    // publish
    this->mhe_pub->publish(mhe_msg);
    RCLCPP_DEBUG(this->get_logger(), "Published MHE.");
}

void SVSE_MHE_Node::publish_msmt(double vx, double vy, double ax, double ay) const
{
    zono_msgs::msg::PointStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "world";
    msg.point.c = {vx, vy, ax, ay};

    this->msmt_pub->publish(msg);
    RCLCPP_DEBUG(this->get_logger(), "Published measurement: vx = %f, vy = %f, ax = %f, ay = %f",
                 vx, vy, ax, ay);
}

// core functions
void SVSE_MHE_Node::process_measurements()
{
    // get heading
    double psi = quat_2_heading(this->latest_imu_msg->orientation) - this->delta_heading; // heading in radians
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

    const double s_psi = std::sin(psi);
    const double c_psi = std::cos(psi);
    Eigen::SparseMatrix<double> R_psi(2, 2);
    R_psi.insert(0, 0) = c_psi;
    R_psi.insert(0, 1) = -s_psi;
    R_psi.insert(1, 0) = s_psi;
    R_psi.insert(1, 1) = c_psi;
    R_psi.makeCompressed();

    // max errors in cos(psi) and sin(psi)
    const double psi_max_error = this->state_init.e_psi_max + 2*std::sqrt(this->latest_imu_msg->orientation_covariance[8]) + (this->omega_max_abs / this->imu_fbk_freq);
    const ZonoOpt::detail::Interval cos_psi_interval = sine_interval(psi, psi_max_error, true);
    const ZonoOpt::detail::Interval sin_psi_interval = sine_interval(psi, psi_max_error, false);
    const ZonoOpt::detail::Interval e_cos_psi_interval (
        -(cos_psi_interval.get_y_max() - cos_psi_interval.get_y_min())/2, (cos_psi_interval.get_y_max() - cos_psi_interval.get_y_min())/2
    );
    const ZonoOpt::detail::Interval e_sin_psi_interval (
        -(sin_psi_interval.get_y_max() - sin_psi_interval.get_y_min())/2, (sin_psi_interval.get_y_max() - sin_psi_interval.get_y_min())/2
    );


    /* VELOCITY */

    // max errors in velocity
    const ZonoOpt::detail::Interval e_vx_interval (
        -this->wheel_velocity_max_error, this->wheel_velocity_max_error
    );
    const ZonoOpt::detail::Interval e_vy_interval (-zono_eps, zono_eps);

    // max velocity errors in global frame
    const ZonoOpt::detail::Interval e_xdot_interval = e_cos_psi_interval * e_vx_interval - e_sin_psi_interval * e_vy_interval;
    const ZonoOpt::detail::Interval e_ydot_interval = e_sin_psi_interval * e_vx_interval + e_cos_psi_interval * e_vy_interval;
    Eigen::Vector2d e_v_min, e_v_max;
    e_v_min << e_xdot_interval.get_y_min(), e_ydot_interval.get_y_min();
    e_v_max << e_xdot_interval.get_y_max(), e_ydot_interval.get_y_max();
    const auto E_v = ZonoOpt::interval_2_zono(e_v_min, e_v_max);

    // get global frame velocity as Point object
    const Eigen::Vector2d v_b_k;
    v_b_k << this->vx_b_f_km1, 0; // body frame velocity
    const ZonoOpt::Point P_v_b (v_b_k);
    const auto P_v_w = ZonoOpt::affine_map(P_v_b, R_psi);
    const ZonoOpt::Point P_v_w_pt = *dynamic_cast<const ZonoOpt::Point*>(P_v_w.get());

    // body frame velocity feasible set
    const Eigen::Vector2d v_b_min, v_b_max;
    v_b_min << v_b_k(0) + e_vx_interval.get_y_min(), v_b_k(1) + e_vy_interval.get_y_min();
    v_b_max << v_b_k(0) + e_vx_interval.get_y_max(), v_b_k(1) + e_vy_interval.get_y_max();
    const auto Z_v_b = ZonoOpt::interval_2_zono(v_b_min, v_b_max);

    // get set of possible velocities given measurement
    const auto Z_v_w = ZonoOpt::minkowski_sum(*ZonoOpt::affine_map(Z_v_b, R_psi), *E_v);

    // inverse covariance matrix
    Eigen::SparseMatrix<double> R_v_b (2, 2);
    R_v_b.insert(0, 0) = std::pow((e_vx_interval.y_max()-e_vx_interval.y_min())/4, 2);
    R_v_b.insert(1, 1) = 1e-2 * std::pow((e_vy_interval.y_max()-e_vy_interval.y_min())/4, 2); // small, nonzero value for y component to avoid numerical issues
    R_v_b.makeCompressed();

    Eigen::SparseMatrix<double> Rinv_v_w = (R_psi * R_v_b * R_psi.transpose()).toDense().inverse().sparseView();

    // push to buffer
    this->vel_buffer.push({P_v_w_pt, Z_v_w, Rinv_v_w});


    /* ACCELERATION */

    // max errors in acceleration
    const ZonoOpt::detail::Interval e_ax_interval (
        -this->wheel_velocity_max_error / this->loop_time, this->wheel_velocity_max_error / this->loop_time
    );
    const ZonoOpt::detail::Interval e_ay_interval (
        -this->wheel_velocity_max_error / this->dist_between_wheels, this->wheel_velocity_max_error / this->dist_between_wheels
    );

    // max acceleration errors in global frame
    const ZonoOpt::detail::Interval e_xddot_interval = cos_psi_interval * e_ax_interval - sin_psi_interval * e_ay_interval;
    const ZonoOpt::detail::Interval e_yddot_interval = sin_psi_interval * e_ax_interval + cos_psi_interval * e_ay_interval;
    Eigen::Vector2d e_a_min, e_a_max;
    e_a_min << e_xddot_interval.get_y_min(), e_yddot_interval.get_y_min();
    e_a_max << e_xddot_interval.get_y_max(), e_yddot_interval.get_y_max();
    const auto E_a = ZonoOpt::interval_2_zono(e_a_min, e_a_max);

    // get global frame acceleration as Point object
    const Eigen::Vector2d a_b_k;
    a_b_k << this->ax_b_f_km1, this->ay_b_f_km1; // body frame acceleration
    const ZonoOpt::Point P_a_b (a_b_k);
    const auto P_a_w = ZonoOpt::affine_map(P_a_b, R_psi);
    const ZonoOpt::Point P_a_w_pt = *dynamic_cast<const ZonoOpt::Point*>(P_a_w.get());

    // body frame acceleration feasible set
    const Eigen::Vector2d a_b_min, a_b_max;
    a_b_min << a_b_k(0) + e_ax_interval.get_y_min(), a_b_k(1) + e_ay_interval.get_y_min();
    a_b_max << a_b_k(0) + e_ax_interval.get_y_max(), a_b_k(1) + e_ay_interval.get_y_max();
    const auto Z_a_b = ZonoOpt::interval_2_zono(a_b_min, a_b_max);

    // get set of possible accelerations given measurement
    const auto Z_a_w = ZonoOpt::minkowski_sum(*ZonoOpt::affine_map(Z_a_b, R_psi), *E_a);

    // inverse covariance matrix
    Eigen::SparseMatrix<double> R_a_b (2, 2);
    R_a_b.insert(0, 0) = std::pow((e_ax_interval.y_max()-e_ax_interval.y_min())/4, 2);
    R_a_b.insert(1, 1) = 1e-2 * std::pow((e_ay_interval.y_max()-e_ay_interval.y_min())/4, 2); // small value for y component to avoid singularity
    R_a_b.makeCompressed();

    Eigen::SparseMatrix<double> Rinv_a_w = (R_psi * R_a_b * R_psi.transpose()).toDense().inverse().sparseView();

    // push to buffer
    this->acc_buffer.push({P_a_w_pt, Z_a_w, Rinv_a_w});

    
    /* POSITION */

    // position as point
    Eigen::Vector2d pos_w_k;
    pos_w_k << this->latest_pose_msg->pose.pose.position.x, this->latest_pose_msg->pose.pose.position.y;
    const ZonoOpt::Point P_pos_w (pos_w_k);

    // position feasible set
    const auto Z_circle = ZonoOpt::make_regular_zono_2D(1, this->n_sides_circle, true);
    Eigen::SparseMatrix<double> R_pos_2sigma (2, 2);
    R_pos_2sigma.insert(0, 0) = 2*std::sqrt(this->latest_pose_msg->pose.covariance[0]); // x covariance
    R_pos_2sigma.insert(1, 1) = 2*std::sqrt(this->latest_pose_msg->pose.covariance[7]); // y covariance
    R_pos_2sigma.makeCompressed();
    const auto Z_pos_w = ZonoOpt::minkowski_sum(P_pos_w, *ZonoOpt::affine_map(*Z_circle, R_pos_2sigma));

    // PICK UP HERE


    // push measurements and covariances to buffers
    this->pos_buffer.push({
        this->latest_pose_msg->pose.pose.position.x,
        this->latest_pose_msg->pose.pose.position.y,
        std::sqrt(this->latest_pose_msg->pose.covariance[0]),
        std::sqrt(this->latest_pose_msg->pose.covariance[7])
    });

    // publish measurements for logging purposes
    this->publish_msmt(xdot, ydot, xddot, yddot);

    // logging
    RCLCPP_DEBUG(this->get_logger(), "Processed measurements: xddot = %f, yddot = %f, xdot = %f, ydot = %f",
         xddot, yddot, xdot, ydot);
    RCLCPP_DEBUG(this->get_logger(), "Covariances: sigma_xddot = %f, sigma_yddot = %f, sigma_xdot = %f, sigma_ydot = %f",
                sigma_xddot, sigma_yddot, sigma_xdot, sigma_ydot);
    RCLCPP_DEBUG(this->get_logger(), "Heading: psi = %f [deg], sigma_psi = %f [deg]", psi*180/M_PI, std::sqrt(sigma_psi2)*180/M_PI);
}

void SVSE_MHE_Node::svse_mhe(const std::chrono::time_point<std::chrono::high_resolution_clock>& start_time)
{
    // build SVSE / MHE, implementation follows from mhe_example.py in ZonoOpt

    // number of time steps
    const int N = this->acc_buffer.get_size() - 1; // number of measurements minus one for the initial state

    // init indexing
    std::vector<std::vector<int>> idx_x, idx_w;
    int idx = 0;

    // init conzono
    ZonoOpt::ZonoPtr Z (this->Z_mN->clone()); // clone the initial conzono

    // indexing
    idx_x.emplace_back(std::vector<int>(nx));
    std::iota(idx_x.back().begin(), idx_x.back().end(), idx);
    idx += nx;

    // init cost
    std::vector<Eigen::Triplet<double>> P_triplets;
    std::vector<double> q_vec;
    for (int i=0; i<nx; ++i)
        q_vec.push_back(0);

    // approx circle
    auto Z_circle = ZonoOpt::make_regular_zono_2D(1, this->n_sides_circle, true);
    
    // reused matrices
    Eigen::SparseMatrix<double> R_sc (2, 2);
    Eigen::SparseMatrix<double> Qinv (nx, nx);
    Eigen::SparseMatrix<double> Rinv (nx, nx);
    R_sc.setIdentity();
    Qinv.setIdentity();
    Rinv.setIdentity();

    Eigen::SparseMatrix<double> mI (nx, nx);
    mI.setIdentity();
    mI = -1*mI;

    std::vector<Eigen::Triplet<double>> triplets;

    // loop through time steps to build up conzono and cost
    for (int k=-N; k<0; ++k)
    {
        // get acceleration
        const auto acc = this->acc_buffer.get_data().at(k + N);

        // control input
        Eigen::VectorXd u_vec(2);
        u_vec(0) = acc.m_x;
        u_vec(1) = acc.m_y;
        const ZonoOpt::Point u(u_vec);
        const Eigen::SparseMatrix<double> mB = -this->B;
        auto mBu = ZonoOpt::affine_map(u, mB);

        // process noise bounds and covariance
        R_sc.coeffRef(0, 0) = 2*acc.sigma_x;
        R_sc.coeffRef(1, 1) = 2*acc.sigma_y;
        const auto Wu = ZonoOpt::affine_map(*Z_circle, R_sc);
        const auto W = ZonoOpt::affine_map(*Wu, this->B);

        Eigen::SparseMatrix<double> sq_Qu_inv (2, 2);
        sq_Qu_inv.coeffRef(0, 0) = 1/acc.sigma_x;
        sq_Qu_inv.coeffRef(1, 1) = 1/acc.sigma_y;
        Qinv = sq_Qu_inv.transpose()*this->BTBinv*sq_Qu_inv;

        // get measurements
        const auto vel = this->vel_buffer.get_data().at(k + N + 1);
        const auto pos = this->pos_buffer.get_data().at(k + N + 1);
        Eigen::VectorXd y_vec (nx);
        y_vec(0) = pos.m_x;
        y_vec(1) = pos.m_y;
        y_vec(2) = vel.m_x;
        y_vec(3) = vel.m_y;
        ZonoOpt::Point y(y_vec);

        // measurement noise bounds and covariance
        R_sc.coeffRef(0, 0) = 2*vel.sigma_x;
        R_sc.coeffRef(1, 1) = 2*vel.sigma_y;
        auto V_vel = ZonoOpt::affine_map(*Z_circle, R_sc);

        R_sc.coeffRef(0, 0) = 2*pos.sigma_x;
        R_sc.coeffRef(1, 1) = 2*pos.sigma_y;
        auto V_pos = ZonoOpt::affine_map(*Z_circle, R_sc);

        const auto V = ZonoOpt::cartesian_product(*V_pos, *V_vel);

        Rinv.coeffRef(0, 0) = 1/std::pow(pos.sigma_x, 2);
        Rinv.coeffRef(1, 1) = 1/std::pow(pos.sigma_y, 2);
        Rinv.coeffRef(2, 2) = 1/std::pow(vel.sigma_x, 2);
        Rinv.coeffRef(3, 3) = 1/std::pow(vel.sigma_y, 2);

        // feasible set of states from S and measurement
        const auto mV = ZonoOpt::affine_map(*V, mI);
        const auto y_mV = ZonoOpt::minkowski_sum(y, *mV);
        const auto Sy = ZonoOpt::intersection(*this->S, *y_mV);

        // propagate state and enforce constraints
        Z = ZonoOpt::cartesian_product(*ZonoOpt::cartesian_product(*Z, *W), *Sy);
        const int n_Z = Z->get_n();

        Eigen::SparseMatrix<double> AImI (nx, n_Z); // init
        triplets.clear();
        get_triplets_offset<double>(this->A, triplets, 0, n_Z-3*nx);
        for (int i=0; i<nx; ++i)
        {
            triplets.emplace_back(i, n_Z-2*nx+i, 1);
        }
        for (int i=0; i<nx; ++i)
        {
            triplets.emplace_back(i, n_Z-nx+i, -1);
        }
        AImI.setFromTriplets(triplets.begin(), triplets.end()); 

        Z = ZonoOpt::intersection(*Z, *mBu, AImI);

        // cost
        get_triplets_offset<double>(Qinv, P_triplets, idx, idx);
        get_triplets_offset<double>(Rinv, P_triplets, idx+nx, idx+nx);
        for (int i=0; i<nx; ++i)
        {
            q_vec.push_back(0);
        }     
        Eigen::VectorXd mRinv_y = -Rinv * y_vec;
        for (int i=0; i<nx; ++i)
        {
            q_vec.push_back(mRinv_y(i));
        }

        // indexing
        idx_w.emplace_back(std::vector<int>(nx));
        std::iota(idx_w.back().begin(), idx_w.back().end(), idx);
        idx_x.emplace_back(std::vector<int>(nx));
        std::iota(idx_x.back().begin(), idx_x.back().end(), idx + nx);
        idx += 2*nx;

        // update Z_mN
        if (k == -N)
        {
            this->Z_mN = ZonoOpt::project_onto_dims(*Z, idx_x[1]);
        }
    }

    // set of all possible states at time k=0
    this->Z_0 = ZonoOpt::project_onto_dims(*Z, idx_x.back());

    // cost function matrix / vector
    Eigen::SparseMatrix<double> P (idx, idx);
    P.setFromTriplets(P_triplets.begin(), P_triplets.end());
    Eigen::VectorXd q (idx);
    for (int i=0; i<idx; ++i)
    {
        q(i) = q_vec[i];
    }

    // solve
    ZonoOpt::OptSolution sol;
    ZonoOpt::OptSettings settings; // default for now except for max time
    settings.t_max = this->loop_time - std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start_time).count()*1e-6;
    if (settings.t_max < 0)
    {
        RCLCPP_ERROR(this->get_logger(), "No time to run MHE, returning.");
        this->infeasible = true;
        this->converged = false;
        return;
    }

    auto xopt = Z->optimize_over(P, q, 0, settings, &sol);
    this->infeasible = sol.infeasible;
    if (!this->infeasible)
    {
        for (int i=0; i<nx; ++i)
        {
            this->xhat(i) = xopt(idx_x.back()[i]);
        }
    }
    this->converged = sol.converged;
}



