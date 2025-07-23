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
    this->declare_parameter<int>("horizon", this->horizon);
    this->declare_parameter<int>("n_sides_circle", this->n_sides_circle);
    this->declare_parameter<int>("n_iter_bounding_box", this->n_iter_bounding_box);
    this->declare_parameter<int>("imu_bias_cycles", this->imu_bias_cycles);
    this->declare_parameter<bool>("use_empirical_noise", this->use_empirical_noise);
    this->declare_parameter<std::vector<double>>("Pinv_mN_diag", {1.0, 1.0, 1.0, 1.0});  
    this->declare_parameter<std::string>("imu_topic", this->imu_topic);
    this->declare_parameter<std::string>("wheel_fbk_topic", this->wheel_fbk_topic);
    this->declare_parameter<double>("wheel_fbk_freq", this->wheel_fbk_freq);
    this->declare_parameter<double>("wheel_fbk_filter_time_const", this->wheel_fbk_filter_time_const);
    this->declare_parameter<std::string>("wheel_names.fl", this->fl_wheel_name);
    this->declare_parameter<std::string>("wheel_names.fr", this->fr_wheel_name);
    this->declare_parameter<std::string>("wheel_names.rl", this->rl_wheel_name);
    this->declare_parameter<std::string>("wheel_names.rr", this->rr_wheel_name);
    this->declare_parameter<std::string>("wheel_velocity_name", this->wheel_velocity_name);
    this->declare_parameter<std::string>("pose_topic", this->pose_topic);
    this->declare_parameter<std::string>("svse_topic", this->svse_topic);
    this->declare_parameter<std::string>("mhe_topic", this->mhe_topic);
    this->declare_parameter<double>("state_init.psi", this->state_init.psi);
    this->declare_parameter<double>("state_init.e_psi_max", this->state_init.e_psi_max);
    this->declare_parameter<double>("state_limits.x.min", 0.0);
    this->declare_parameter<double>("state_limits.x.max", 0.0);
    this->declare_parameter<double>("state_limits.y.min", 0.0);
    this->declare_parameter<double>("state_limits.y.max", 0.0);
    this->declare_parameter<double>("state_limits.v.min", 0.0);
    this->declare_parameter<double>("state_limits.v.max", 0.0);
    this->declare_parameter<double>("wheel_diam", this->wheel_diam);
    this->declare_parameter<double>("dist_between_wheels", this->dist_between_wheels);

    // get parameters
    this->get_parameter("loop_time", this->loop_time);
    this->get_parameter("horizon", this->horizon);
    this->get_parameter("n_sides_circle", this->n_sides_circle);
    this->get_parameter("n_iter_bounding_box", this->n_iter_bounding_box);
    this->get_parameter("use_empirical_noise", this->use_empirical_noise);
    this->get_parameter("imu_bias_cycles", this->imu_bias_cycles);
    this->get_parameter("imu_topic", this->imu_topic);
    this->get_parameter("wheel_fbk_topic", this->wheel_fbk_topic);
    this->get_parameter("wheel_fbk_freq", this->wheel_fbk_freq);
    this->get_parameter("wheel_fbk_filter_time_const", this->wheel_fbk_filter_time_const);
    this->get_parameter("wheel_names.fl", this->fl_wheel_name);
    this->get_parameter("wheel_names.fr", this->fr_wheel_name);
    this->get_parameter("wheel_names.rl", this->rl_wheel_name);
    this->get_parameter("wheel_names.rr", this->rr_wheel_name);
    this->get_parameter("wheel_velocity_name", this->wheel_velocity_name);
    this->get_parameter("pose_topic", this->pose_topic);
    this->get_parameter("svse_topic", this->svse_topic);
    this->get_parameter("mhe_topic", this->mhe_topic);
    this->get_parameter("state_init.psi", this->state_init.psi);
    this->get_parameter("state_init.e_psi_max", this->state_init.e_psi_max);
    this->get_parameter("wheel_diam", this->wheel_diam);
    this->get_parameter("dist_between_wheels", this->dist_between_wheels);

    std::vector<double> Pinv_mN_diag;
    this->get_parameter("Pinv_mN_diag", Pinv_mN_diag);

    double x_min, x_max, y_min, y_max, v_min, v_max;
    this->get_parameter("state_limits.x.min", x_min);
    this->get_parameter("state_limits.x.max", x_max);
    this->get_parameter("state_limits.y.min", y_min);
    this->get_parameter("state_limits.y.max", y_max);
    this->get_parameter("state_limits.v.min", v_min);
    this->get_parameter("state_limits.v.max", v_max);

    // logging
    RCLCPP_INFO(this->get_logger(), "Loop time: %f seconds", this->loop_time);
    RCLCPP_INFO(this->get_logger(), "MHE horizon: %d", this->horizon);
    RCLCPP_INFO(this->get_logger(), "Number of sides for circle approximation: %d", this->n_sides_circle);
    RCLCPP_INFO(this->get_logger(), "Number of iterations for bounding box approximation: %d", this->n_iter_bounding_box);
    RCLCPP_INFO(this->get_logger(), "Use empirical noise: %s", this->use_empirical_noise ? "true" : "false");
    RCLCPP_INFO(this->get_logger(), "IMU bias cycles: %d", this->imu_bias_cycles);
    RCLCPP_INFO(this->get_logger(), "IMU topic: %s", this->imu_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel feedback topic: %s", this->wheel_fbk_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel feedback frequency: %f Hz", this->wheel_fbk_freq);
    RCLCPP_INFO(this->get_logger(), "Wheel feedback filter time constant: %f seconds", this->wheel_fbk_filter_time_const);
    RCLCPP_INFO(this->get_logger(), "Wheel names: %s, %s, %s, %s", 
                this->fl_wheel_name.c_str(), this->fr_wheel_name.c_str(),
                this->rl_wheel_name.c_str(), this->rr_wheel_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel velocity name: %s", this->wheel_velocity_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Pose topic: %s", this->pose_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "SVSE topic: %s", this->svse_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "MHE topic: %s", this->mhe_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Heading init: %f", this->state_init.psi);
    RCLCPP_INFO(this->get_logger(), "Heading init max error: %f", this->state_init.e_psi_max);
    RCLCPP_INFO(this->get_logger(), "Wheel diameter: %f m", this->wheel_diam);
    RCLCPP_INFO(this->get_logger(), "Distance between wheels: %f m", this->dist_between_wheels);
    
    // create subscribers
    this->imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
        this->imu_topic, 10, std::bind(&SVSE_MHE_Node::imu_callback, this, std::placeholders::_1));
    this->wheel_fbk_sub = this->create_subscription<control_msgs::msg::DynamicJointStates>(
        this->wheel_fbk_topic, 10, std::bind(&SVSE_MHE_Node::wheel_fbk_callback, this, std::placeholders::_1));
    this->pose_sub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        this->pose_topic, 10, std::bind(&SVSE_MHE_Node::pose_callback, this, std::placeholders::_1));

    // create publishers
    this->svse_pub = this->create_publisher<zono_msgs::msg::ConzonoStamped>(this->svse_topic, 10);
    this->mhe_pub = this->create_publisher<zono_msgs::msg::PointStamped>(this->mhe_topic, 10);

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

    // start timer
    this->timer = this->create_wall_timer(static_cast<std::chrono::duration<double>>(this->loop_time), std::bind(&SVSE_MHE_Node::timer_callback, this));

    // logging
    RCLCPP_INFO(this->get_logger(), "svse_mhe node created.");
}

// timer callback
void SVSE_MHE_Node::timer_callback()
{
    // start timer
    auto start_time = std::chrono::high_resolution_clock::now();

    // wait for messages
    if (!this->latest_imu_msg || !this->latest_odometry_msg || !this->latest_pose_msg)
    {
        RCLCPP_WARN(this->get_logger(), "Waiting for IMU, odometry, and position data.");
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
        init_vel << this->latest_odometry_msg->twist.twist.linear.x, this->latest_odometry_msg->twist.twist.linear.y;
        Eigen::SparseMatrix<double> R_xy_dot(2, 2);
        R_xy_dot.insert(0, 0) = 2*std::sqrt(this->latest_odometry_msg->twist.covariance[0]); // vx covariance
        R_xy_dot.insert(1, 1) = 2*std::sqrt(this->latest_odometry_msg->twist.covariance[7]); // vy covariance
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
    this->publish_svse();
    this->publish_mhe();    
}

// subscriber callbacks
void SVSE_MHE_Node::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    if (!this->imu_bias_corrected && this->imu_bias_count < this->imu_bias_cycles)
    {
        // accumulate IMU bias
        this->ax_bias += msg->linear_acceleration.x;
        this->ay_bias += msg->linear_acceleration.y;
        this->imu_bias_count++;
        RCLCPP_DEBUG(this->get_logger(), "Accumulating IMU bias, count: %d", this->imu_bias_count);

        // accumulate IMU measurements
        if (this->use_empirical_noise)
        {
            this->ax_meas.push_back(msg->linear_acceleration.x);
            this->ay_meas.push_back(msg->linear_acceleration.y);
        }

        return;
    }
    else if (!this->imu_bias_corrected)
    {
        // compute IMU bias
        this->delta_heading = 2 * std::asin(msg->orientation.z) - this->state_init.psi;
        this->ax_bias /= this->imu_bias_cycles;
        this->ay_bias /= this->imu_bias_cycles;

        // compute empirical noise if enabled
        if (this->use_empirical_noise)
        {
            this->sigma_ax = std::sqrt(std::accumulate(this->ax_meas.begin(), this->ax_meas.end(), 0.0, 
                [this](double sum, double val) { return sum + std::pow(val - this->ax_bias, 2); }) / this->ax_meas.size());
            this->sigma_ay = std::sqrt(std::accumulate(this->ay_meas.begin(), this->ay_meas.end(), 0.0, 
                [this](double sum, double val) { return sum + std::pow(val - this->ay_bias, 2); }) / this->ay_meas.size());
            RCLCPP_INFO(this->get_logger(), "IMU noise standard deviations: ax = %f, ay = %f", this->sigma_ax, this->sigma_ay);
        }

        this->imu_bias_corrected = true;
        RCLCPP_DEBUG(this->get_logger(), "First IMU message received, delta_heading = %f", this->delta_heading);
    }

    this->latest_imu_msg = msg;
    RCLCPP_DEBUG(this->get_logger(), "Received IMU data.");
}

void SVSE_MHE_Node::wheel_fbk_callback(const control_msgs::msg::DynamicJointStates::SharedPtr msg)
{
    // store message
    this->latest_wheel_fbk_msg = msg;

    // get indices of wheel feedback
    std::array<std::string, nx> wheel_names = {this->fl_wheel_name, this->fr_wheel_name, this->rl_wheel_name, this->rr_wheel_name};
    std::array<size_t, nx> wheel_indices;
    for (size_t i = 0; i < this->wheel_names.size(); ++i)
    {
        bool found = false;
        for (size_t j=0; j<msg->joint_names.size(); ++j)
        {
            if (msg->joint_names[j] == this->wheel_names[i])
            {
                wheel_indices[i] = j;
                found = true;
                break;
            }
        }
        if (!found)
        {
            RCLCPP_ERROR(this->get_logger(), "Wheel name %s not found in dynamic joint states.", this->wheel_names[i].c_str());
            return;
        }
    }

    // get instataneous wheel velocities
    std::array<double, nx> wheel_velocities;
    for (size_t i=0; i<nx; ++i)
    {
        size_t k = -1; // init
        for (size_t j=0; j<msg->interface_values[i].interface_names.size(); ++j)
        {
            if (msg->interface_values[i].interface_names[j] == this->wheel_velocity_name)
            {
                k = j;
                break;
            }
        }
        if (k == -1)
        {
            RCLCPP_ERROR(this->get_logger(), "Wheel velocity name %s not found in dynamic joint states.", this->wheel_velocity_name.c_str());
            return;
        }

        wheel_velocities[i] = msg->interface_values[i].values[k];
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

    RCLCPP_DEBUG_STREAM(this->get_logger(), "Wheel feedback received: "
        << "vx_b_k = " << vx_b_k << ", "
        << "w_k = " << w_k << ", "
        << "ax_b_f_k = " << this->ax_b_f_k << ", "
        << "ay_b_f_k = " << this->ay_b_f_k);
}

void SVSE_MHE_Node::pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    this->latest_pose_msg = msg;
    RCLCPP_DEBUG(this->get_logger(), "Received Pose data.");
}

// publishing
void SVSE_MHE_Node::publish_svse() const
{
    zono_msgs::msg::ConzonoStamped svse_msg;
    svse_msg.header.stamp = this->now();
    svse_msg.header.frame_id = "world";
    
    sparse_matrix_2_msg<double>(this->Z_0->get_G(), svse_msg.conzono.g);
    vector_2_msg<double>(this->Z_0->get_c(), svse_msg.conzono.c);
    sparse_matrix_2_msg<double>(this->Z_0->get_A(), svse_msg.conzono.a);
    vector_2_msg<double>(this->Z_0->get_b(), svse_msg.conzono.b);
    svse_msg.conzono.zero_one_form = this->Z_0->is_0_1_form();

    this->svse_pub->publish(svse_msg);
    RCLCPP_DEBUG(this->get_logger(), "Published SVSE.");
}

void SVSE_MHE_Node::publish_mhe() const
{
    zono_msgs::msg::PointStamped mhe_msg;
    mhe_msg.header.stamp = this->now();
    mhe_msg.header.frame_id = "world";

    vector_2_msg<double>(this->xhat, mhe_msg.point.c);

    // publish
    this->mhe_pub->publish(mhe_msg);
    RCLCPP_DEBUG(this->get_logger(), "Published MHE.");
}

// core functions
void SVSE_MHE_Node::process_measurements()
{
    // get heading
    double psi = std::atan2(2*(this->latest_imu_msg->orientation.w*this->latest_imu_msg->orientation.z + 
        this->latest_imu_msg->orientation.x*this->latest_imu_msg->orientation.y), 
        1 - 2*(std::pow(this->latest_imu_msg->orientation.z, 2) + std::pow(this->latest_imu_msg->orientation.y, 2)))
        - this->delta_heading;
    if (psi > M_PI)
    {
        psi -= 2 * M_PI;
    }
    else if (psi < -M_PI)
    {
        psi += 2 * M_PI;
    }

    double s_psi = std::sin(psi);
    double c_psi = std::cos(psi);

    // get linear acceleration
    double ax_b = this->latest_imu_msg->linear_acceleration.x - this->ax_bias; // body frame
    double ay_b = this->latest_imu_msg->linear_acceleration.y - this->ay_bias; // body frame
    double xddot = ax_b * c_psi - ay_b * s_psi  ; // transform to x/y frame
    double yddot = ax_b * s_psi + ay_b * c_psi;

    // get linear velocity
    double vx = this->latest_odometry_msg->twist.twist.linear.x;
    double vy = this->latest_odometry_msg->twist.twist.linear.y;    
    double xdot = vx * c_psi - vy * s_psi;
    double ydot = vx * s_psi + vy * c_psi;

    // get linear acceleration and velocity covariances (assumed independent)
    const double fudge_factor = 100; // DEBUGGING

    double sigma_ax2 = fudge_factor*this->use_empirical_noise ? std::pow(this->sigma_ax, 2) : this->latest_imu_msg->linear_acceleration_covariance[0];
    double sigma_ay2 = fudge_factor*this->use_empirical_noise ? std::pow(this->sigma_ay, 2) : this->latest_imu_msg->linear_acceleration_covariance[4];
    double sigma_vx2 = fudge_factor*this->latest_odometry_msg->twist.covariance[0];
    double sigma_vy2 = fudge_factor*this->latest_odometry_msg->twist.covariance[7];

    // heading covariance
    double sigma_psi2 = fudge_factor*this->latest_imu_msg->orientation_covariance[8] + std::pow(this->state_init.e_psi_max, 2);

    // transform into x/y frame
    double sigma_xddot = std::sqrt(
        std::pow(c_psi, 2) * sigma_ax2 +
        std::pow(s_psi, 2) * sigma_ay2 +
        (std::pow(ax_b*s_psi, 2) + std::pow(ay_b*c_psi, 2)) * sigma_psi2
    );

    double sigma_yddot = std::sqrt(
        std::pow(s_psi, 2) * sigma_ax2 +
        std::pow(c_psi, 2) * sigma_ay2 +
        (std::pow(ax_b*c_psi, 2) + std::pow(ay_b*s_psi, 2)) * sigma_psi2
    );

    double sigma_xdot = std::sqrt(
        std::pow(c_psi, 2) * sigma_vx2 +
        std::pow(s_psi, 2) * sigma_vy2 +
        (std::pow(vx*s_psi, 2) + std::pow(vy*c_psi, 2)) * sigma_psi2
    );

    double sigma_ydot = std::sqrt(
        std::pow(s_psi, 2) * sigma_vx2 +
        std::pow(c_psi, 2) * sigma_vy2 +
        (std::pow(vx*c_psi, 2) + std::pow(vy*s_psi, 2)) * sigma_psi2
    );

    // push measurements and covariances to buffers
    this->acc_buffer.push({xddot, yddot, sigma_xddot, sigma_yddot});
    this->vel_buffer.push({xdot, ydot, sigma_xdot, sigma_ydot});
    this->pos_buffer.push({
        this->latest_pose_msg->pose.pose.position.x,
        this->latest_pose_msg->pose.pose.position.y,
        std::sqrt(this->latest_pose_msg->pose.covariance[0]),
        std::sqrt(this->latest_pose_msg->pose.covariance[7])
    });

    // logging
    RCLCPP_INFO(this->get_logger(), "Processed measurements: xddot = %f, yddot = %f, xdot = %f, ydot = %f",
         xddot, yddot, xdot, ydot);
    RCLCPP_INFO(this->get_logger(), "Covariances: sigma_xddot = %f, sigma_yddot = %f, sigma_xdot = %f, sigma_ydot = %f",
                sigma_xddot, sigma_yddot, sigma_xdot, sigma_ydot);
    RCLCPP_INFO(this->get_logger(), "Heading: psi = %f [deg], sigma_psi = %f [deg]", psi*180/M_PI, std::sqrt(sigma_psi2)*180/M_PI);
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



