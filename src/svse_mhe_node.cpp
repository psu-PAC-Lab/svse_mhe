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
    this->declare_parameter<int>("n_imu_fbk_cycles_per_iteration", this->n_imu_fbk_cycles_per_iteration);
    this->declare_parameter<int>("horizon", this->horizon);
    this->declare_parameter<int>("n_sides_circle", this->n_sides_circle);
    this->declare_parameter<int>("n_iter_bounding_box", this->n_iter_bounding_box);
    this->declare_parameter<std::vector<double>>("Pinv_mN_diag", {1.0, 1.0, 1.0, 1.0});  
    this->declare_parameter<std::string>("imu_topic", this->imu_topic);
    this->declare_parameter<double>("imu_fbk_freq", this->imu_fbk_freq);
    this->declare_parameter<double>("imu_orientation_max_error", this->imu_orientation_max_error);
    this->declare_parameter<int>("n_imu_cal_cycles", this->n_imu_cal_cycles);
    this->declare_parameter<std::string>("wheel_fbk_topic", this->wheel_fbk_topic);
    this->declare_parameter<std::string>("wheel_names.fl", this->fl_wheel_name);
    this->declare_parameter<std::string>("wheel_names.fr", this->fr_wheel_name);
    this->declare_parameter<std::string>("wheel_names.rl", this->rl_wheel_name);
    this->declare_parameter<std::string>("wheel_names.rr", this->rr_wheel_name);
    this->declare_parameter<std::string>("wheel_velocity_name", this->wheel_velocity_name);
    this->declare_parameter<double>("wheel_velocity_max_error", this->wheel_velocity_max_error);
    this->declare_parameter<double>("eps_wheel_velocity", this->eps_wheel_velocity);
    this->declare_parameter<double>("acceleration_max_uncertainty", this->acceleration_max_uncertainty);
    this->declare_parameter<std::string>("pose_topic", this->pose_topic);
    this->declare_parameter<std::string>("svse_topic", this->svse_topic);
    this->declare_parameter<std::string>("mhe_topic", this->mhe_topic);
    this->declare_parameter<std::string>("msmt_logging_topic", this->msmt_logging_topic);
    this->declare_parameter<std::string>("solver_info_topic", this->solver_info_topic);
    this->declare_parameter<std::string>("reach_time_topic", this->reach_time_topic);
    this->declare_parameter<std::string>("bounding_box_time_topic", this->bounding_box_time_topic);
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
    this->declare_parameter<double>("solver_settings.rho", this->solver_settings.rho);
    this->declare_parameter<double>("solver_settings.eps_dual", this->solver_settings.eps_dual);
    this->declare_parameter<double>("solver_settings.eps_prim", this->solver_settings.eps_prim);
    this->declare_parameter<bool>("solver_settings.inf_norm_conv", this->solver_settings.inf_norm_conv);

    // get parameters
    this->get_parameter("n_imu_fbk_cycles_per_iteration", this->n_imu_fbk_cycles_per_iteration);
    this->get_parameter("horizon", this->horizon);
    this->get_parameter("n_sides_circle", this->n_sides_circle);
    this->get_parameter("n_iter_bounding_box", this->n_iter_bounding_box);
    this->get_parameter("imu_topic", this->imu_topic);
    this->get_parameter("imu_fbk_freq", this->imu_fbk_freq);
    this->get_parameter("imu_orientation_max_error", this->imu_orientation_max_error);
    this->get_parameter("n_imu_cal_cycles", this->n_imu_cal_cycles);
    this->get_parameter("wheel_fbk_topic", this->wheel_fbk_topic);
    this->get_parameter("wheel_names.fl", this->fl_wheel_name);
    this->get_parameter("wheel_names.fr", this->fr_wheel_name);
    this->get_parameter("wheel_names.rl", this->rl_wheel_name);
    this->get_parameter("wheel_names.rr", this->rr_wheel_name);
    this->get_parameter("wheel_velocity_name", this->wheel_velocity_name);
    this->get_parameter("wheel_velocity_max_error", this->wheel_velocity_max_error);
    this->get_parameter("eps_wheel_velocity", this->eps_wheel_velocity);
    this->get_parameter("acceleration_max_uncertainty", this->acceleration_max_uncertainty);
    this->get_parameter("pose_topic", this->pose_topic);
    this->get_parameter("svse_topic", this->svse_topic);
    this->get_parameter("mhe_topic", this->mhe_topic);
    this->get_parameter("msmt_logging_topic", this->msmt_logging_topic);
    this->get_parameter("solver_info_topic", this->solver_info_topic);
    this->get_parameter("reach_time_topic", this->reach_time_topic);
    this->get_parameter("bounding_box_time_topic", this->bounding_box_time_topic);
    this->get_parameter("state_init.psi", this->state_init.psi);
    this->get_parameter("state_init.e_psi_max", this->state_init.e_psi_max);
    this->get_parameter("wheel_diam", this->wheel_diam);

    std::vector<double> Pinv_mN_diag;
    this->get_parameter("Pinv_mN_diag", Pinv_mN_diag);

    double x_min, x_max, y_min, y_max, v_min, v_max;
    this->get_parameter("state_limits.x.min", x_min);
    this->get_parameter("state_limits.x.max", x_max);
    this->get_parameter("state_limits.y.min", y_min);
    this->get_parameter("state_limits.y.max", y_max);
    this->get_parameter("state_limits.v.min", v_min);
    this->get_parameter("state_limits.v.max", v_max);
    this->get_parameter("solver_settings.rho", this->solver_settings.rho);
    this->get_parameter("solver_settings.eps_dual", this->solver_settings.eps_dual);
    this->get_parameter("solver_settings.eps_prim", this->solver_settings.eps_prim);
    this->get_parameter("solver_settings.inf_norm_conv", this->solver_settings.inf_norm_conv);

    this->loop_time = this->n_imu_fbk_cycles_per_iteration / this->imu_fbk_freq; // loop time in seconds

    // logging
    RCLCPP_INFO(this->get_logger(), "Number of IMU fbk cycles per iteration: %d", this->n_imu_fbk_cycles_per_iteration);
    RCLCPP_INFO(this->get_logger(), "Loop time: %f seconds", this->loop_time);
    RCLCPP_INFO(this->get_logger(), "MHE horizon: %d", this->horizon);
    RCLCPP_INFO(this->get_logger(), "Number of sides for circle approximation: %d", this->n_sides_circle);
    RCLCPP_INFO(this->get_logger(), "Number of iterations for bounding box approximation: %d", this->n_iter_bounding_box);
    RCLCPP_INFO(this->get_logger(), "IMU topic: %s", this->imu_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "IMU feedback frequency: %f Hz", this->imu_fbk_freq);
    RCLCPP_INFO(this->get_logger(), "IMU orientation max error: %f radians", this->imu_orientation_max_error);
    RCLCPP_INFO(this->get_logger(), "Number of IMU calibration cycles: %d", this->n_imu_cal_cycles);
    RCLCPP_INFO(this->get_logger(), "Wheel feedback topic: %s", this->wheel_fbk_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel names: %s, %s, %s, %s", 
                this->fl_wheel_name.c_str(), this->fr_wheel_name.c_str(),
                this->rl_wheel_name.c_str(), this->rr_wheel_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel velocity name: %s", this->wheel_velocity_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Wheel velocity max error: %f", this->wheel_velocity_max_error);
    RCLCPP_INFO(this->get_logger(), "eps_wheel_velocity: %f", this->eps_wheel_velocity);
    RCLCPP_INFO(this->get_logger(), "Acceleration model uncertainty: %f", this->acceleration_max_uncertainty);
    RCLCPP_INFO(this->get_logger(), "Pose topic: %s", this->pose_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "SVSE topic: %s", this->svse_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "MHE topic: %s", this->mhe_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Measurement logging topic: %s", this->msmt_logging_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Solver info topic: %s", this->solver_info_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Reach time topic: %s", this->reach_time_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Bounding box time topic: %s", this->bounding_box_time_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Heading init: %f", this->state_init.psi);
    RCLCPP_INFO(this->get_logger(), "Heading init max error: %f", this->state_init.e_psi_max);
    RCLCPP_INFO(this->get_logger(), "Wheel diameter: %f m", this->wheel_diam);
    RCLCPP_INFO(this->get_logger(), "Solver settings: rho: %f, eps_dual: %f, eps_prim: %f, inf_norm_conv: %s", 
        this->solver_settings.rho, this->solver_settings.eps_dual, this->solver_settings.eps_prim, this->solver_settings.inf_norm_conv ? "true" : "false");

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
    this->solver_info_pub = this->create_publisher<zono_msgs::msg::OptSolution>(this->solver_info_topic, 10);
    this->reach_time_pub = this->create_publisher<std_msgs::msg::Float64>(this->reach_time_topic, 10);
    this->bounding_box_time_pub = this->create_publisher<std_msgs::msg::Float64>(this->bounding_box_time_topic, 10);

    // initialize buffers
    this->Bu_buffer.init(this->horizon+1); // buffer size for inputs B*u
    this->y_buffer.init(this->horizon+1); // buffer size for measurements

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
    this->S = ZonoOpt::interval_2_zono(ZonoOpt::Box(x_min_eigen, x_max_eigen));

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

    // process measurements
    this->process_measurements();
    this->publish_msmt(header);

    if (this->first)
    {
        // init Z_mN
        this->Z_mN = ZonoOpt::minkowski_sum(this->y_buffer.get_data().back().m_pt, *this->y_buffer.get_data().back().m_uncertainty_set);

        // logging
        RCLCPP_INFO_STREAM(this->get_logger(), "First messages received, Z_mN = \n" << *this->Z_mN);

        // init
        this->count = 1; // don't compute bounding box on first iteration
        this->first = false;
    }
    else
    {
        ++this->count;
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
        RCLCPP_WARN(this->get_logger(), "MHE did not converge, iterations: %d", this->admm_iter);
    }
    else
    {
        RCLCPP_DEBUG(this->get_logger(), "MHE converged");
    }

    // publish SVSE and MHE
    this->publish_svse(header);
    this->publish_mhe(header);    

    // compute bounding box if necessary
    if (this->count % this->n_iter_bounding_box == 0)
    {
        // compute bounding box
        RCLCPP_INFO(this->get_logger(), "Computing bounding box approximation...");

        auto start = std::chrono::high_resolution_clock::now(); // bounding box time
        
        try
        {
            this->Z_mN = ZonoOpt::interval_2_zono(this->Z_mN->bounding_box());
        }
        catch (std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Error computing bounding box: %s", e.what());
            return;
        }

        auto end =  std::chrono::high_resolution_clock::now(); // bounding box time

        // publish bounding box time
        const double bb_time = 1e-6 * static_cast<double>(
                std::chrono::duration_cast<std::chrono::microseconds>(end - start).count());
        auto bb_time_msg = std_msgs::msg::Float64();
        bb_time_msg.data = bb_time;
        this->bounding_box_time_pub->publish(bb_time_msg);
        

        RCLCPP_INFO_STREAM(this->get_logger(), "Bounding box approximation computed, Z_mN = \n" << *this->Z_mN);
    }
}

// subscriber callbacks
void SVSE_MHE_Node::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    if (!this->latest_imu_msg)
    {
        // init heading
        this->delta_heading = quat_2_heading(msg->orientation) - this->state_init.psi;

        // init count
        this->imu_fbk_count = 0;

        RCLCPP_INFO(this->get_logger(), "IMU calibration started");
    }

    // store message pointer
    this->latest_imu_msg = msg;
    RCLCPP_DEBUG(this->get_logger(), "Received IMU data.");

    // calibrate IMU if not yet completed
    if (!this->imu_calibrated)
    {
        this->delta_ax_b += msg->linear_acceleration.x; // x acceleration in m/s^2
        this->delta_ay_b += msg->linear_acceleration.y; // y acceleration in m/s^2

        this->imu_fbk_count++;

        if (this->imu_fbk_count >= this->n_imu_cal_cycles)
        {
            // finalize calibration
            this->delta_ax_b /= this->n_imu_cal_cycles; // average x acceleration
            this->delta_ay_b /= this->n_imu_cal_cycles; // average y acceleration

            RCLCPP_INFO(this->get_logger(), "IMU calibration completed: delta_ax_b = %f, delta_ay_b = %f", 
                        this->delta_ax_b, this->delta_ay_b);

            // set calibrated flag
            this->imu_calibrated = true;

            // reset count
            this->imu_fbk_count = 0;
        }
        return;
    }

    // get instantaneous accelerations
    this->ax_b = msg->linear_acceleration.x - this->delta_ax_b; // x acceleration in m/s^2
    this->ay_b = msg->linear_acceleration.y - this->delta_ay_b; // y acceleration in m/s^2

    // clock off IMU feedback
    this->imu_fbk_count++;
    if (this->imu_fbk_count >= this->n_imu_fbk_cycles_per_iteration)
    {
        // reset count
        this->imu_fbk_count = 0;

        // call core function
        this->core();
    }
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
    this->vx_b = (vr + vl) / 2.0; // average of right and left wheels

    // store message
    this->latest_wheel_fbk_msg = msg;

    RCLCPP_DEBUG_STREAM(this->get_logger(), "Wheel feedback received: vx_b = " << this->vx_b);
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

void SVSE_MHE_Node::publish_msmt(const std_msgs::msg::Header& header) const
{
    zono_msgs::msg::PointStamped msg;
    msg.header = header;

    Eigen::VectorXd y_p = this->y_buffer.get_data().back().m_pt.get_c();
    Eigen::VectorXd Bu_p = this->Bu_buffer.get_data().back().m_pt.get_c();
    msg.point.c = {y_p(0), y_p(1), y_p(2), y_p(3), Bu_p(0), Bu_p(1), Bu_p(2), Bu_p(3)};

    this->msmt_pub->publish(msg);
    RCLCPP_DEBUG(this->get_logger(), "Published measurement: x = %f, y = %f, xdot = %f, ydot = %f, Bu[0] = %f, Bu[1] = %f, Bu[2] = %f, Bu[3] = %f",
                y_p(0), y_p(1), y_p(2), y_p(3), Bu_p(0), Bu_p(1), Bu_p(2), Bu_p(3));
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
    const double psi_max_error = this->state_init.e_psi_max + this->imu_orientation_max_error;
    const ZonoOpt::Interval cos_psi_interval = sine_interval(psi, psi_max_error, true);
    const ZonoOpt::Interval sin_psi_interval = sine_interval(psi, psi_max_error, false);
    const ZonoOpt::Interval e_cos_psi_interval = cos_psi_interval - ZonoOpt::Interval(c_psi, c_psi);
    const ZonoOpt::Interval e_sin_psi_interval = sin_psi_interval - ZonoOpt::Interval(s_psi, s_psi);


    /* POSITION */

    // position as point
    Eigen::Vector2d pos_w_k;
    pos_w_k << this->latest_pose_msg->pose.pose.position.x, this->latest_pose_msg->pose.pose.position.y;
    const ZonoOpt::Point P_pos_w (pos_w_k);

    // position uncertainty set
    const auto Z_circle = ZonoOpt::make_regular_zono_2D(1, this->n_sides_circle, true);
    Eigen::SparseMatrix<double> R_pos_2sigma (2, 2);
    R_pos_2sigma.insert(0, 0) = 2*std::sqrt(this->latest_pose_msg->pose.covariance[0]); // x covariance
    R_pos_2sigma.insert(1, 1) = 2*std::sqrt(this->latest_pose_msg->pose.covariance[7]); // y covariance
    R_pos_2sigma.makeCompressed();
    const auto V_pos_w = ZonoOpt::affine_map(*Z_circle, R_pos_2sigma);

    // position inverse covariance
    Eigen::SparseMatrix<double> Rinv_pos_w (2, 2);
    Rinv_pos_w.insert(0, 0) = 1 / this->latest_pose_msg->pose.covariance[0];
    Rinv_pos_w.insert(1, 1) = 1 / this->latest_pose_msg->pose.covariance[7];
    Rinv_pos_w.makeCompressed();


    /* VELOCITY */

    // max errors in velocity
    const ZonoOpt::Interval evx_interval (
        -this->wheel_velocity_max_error, this->wheel_velocity_max_error
    );
    const ZonoOpt::Interval evy_interval (
        -this->eps_wheel_velocity, this->eps_wheel_velocity
    );

    // max velocity errors in global frame
    const ZonoOpt::Interval e_xdot_interval = e_cos_psi_interval * evx_interval - e_sin_psi_interval * evy_interval;
    const ZonoOpt::Interval e_ydot_interval = e_sin_psi_interval * evx_interval + e_cos_psi_interval * evy_interval;
    Eigen::Vector2d e_v_min, e_v_max;
    e_v_min << e_xdot_interval.get_y_min(), e_ydot_interval.get_y_min();
    e_v_max << e_xdot_interval.get_y_max(), e_ydot_interval.get_y_max();
    const auto E_v = ZonoOpt::interval_2_zono(ZonoOpt::Box(e_v_min, e_v_max));

    // get global frame velocity as Point object
    Eigen::Vector2d v_b_k;
    v_b_k << this->vx_b, 0; // body frame velocity
    const ZonoOpt::Point P_v_b (v_b_k);
    const auto P_v_w = ZonoOpt::affine_map(P_v_b, R_psi);
    const ZonoOpt::Point P_v_w_pt = *dynamic_cast<const ZonoOpt::Point*>(P_v_w.get());

    // body frame velocity uncertainty set
    Eigen::Vector2d e_v_b_min, e_v_b_max;
    e_v_b_min << evx_interval.get_y_min(), evy_interval.get_y_min();
    e_v_b_max << evx_interval.get_y_max(), evy_interval.get_y_max();
    const auto V_v_b = ZonoOpt::interval_2_zono(ZonoOpt::Box(e_v_b_min, e_v_b_max));

    // world frame velocity uncertainty set
    const auto V_v_w = ZonoOpt::minkowski_sum(*ZonoOpt::affine_map(*V_v_b, R_psi), *E_v);

    // inverse covariance matrix
    Eigen::SparseMatrix<double> R_v_b (2, 2);
    R_v_b.insert(0, 0) = std::pow((evx_interval.y_max()-evx_interval.y_min())/4, 2);
    R_v_b.insert(1, 1) = std::pow((evy_interval.y_max()-evy_interval.y_min())/4, 2);

    R_v_b.makeCompressed();

    Eigen::SparseMatrix<double> Rinv_v_w = (R_psi.transpose() * R_v_b * R_psi).toDense().inverse().sparseView();

    // push to buffer
    ZonoOpt::Point P_y = *dynamic_cast<const ZonoOpt::Point*>(ZonoOpt::cartesian_product(P_pos_w, *P_v_w).get());
    const ZonoOpt::ZonoPtr V_w = ZonoOpt::cartesian_product(*V_pos_w, *V_v_w);
    this->y_buffer.push(MeasurementZono(P_y, V_w, diag<double>({&Rinv_pos_w, &Rinv_v_w})));


    /* ACCELERATION */

    // max errors in acceleration
    const ZonoOpt::Interval e_ax_interval (
        -this->acceleration_max_uncertainty, this->acceleration_max_uncertainty
    );
    const ZonoOpt::Interval e_ay_interval (
        -this->acceleration_max_uncertainty, this->acceleration_max_uncertainty
    );

    // max acceleration errors in global frame
    const ZonoOpt::Interval e_xddot_interval = e_cos_psi_interval * e_ax_interval - e_sin_psi_interval * e_ay_interval;
    const ZonoOpt::Interval e_yddot_interval = e_sin_psi_interval * e_ax_interval + e_cos_psi_interval * e_ay_interval;
    Eigen::Vector2d e_a_min, e_a_max;
    e_a_min << e_xddot_interval.get_y_min(), e_yddot_interval.get_y_min();
    e_a_max << e_xddot_interval.get_y_max(), e_yddot_interval.get_y_max();
    const auto E_a = ZonoOpt::interval_2_zono(ZonoOpt::Box(e_a_min, e_a_max));

    // get global frame acceleration as Point object
    Eigen::Vector2d a_b_k;
    a_b_k << this->ax_b, this->ay_b; // body frame acceleration
    const ZonoOpt::Point P_a_b (a_b_k);
    const auto P_a_w = ZonoOpt::affine_map(P_a_b, R_psi);

    // get Bu
    ZonoOpt::Point Bu_pt = *dynamic_cast<const ZonoOpt::Point*>(ZonoOpt::affine_map(*P_a_w, this->B).get());

    // body frame acceleration uncertainty set
    Eigen::Vector2d e_a_b_min, e_a_b_max;
    e_a_b_min << e_ax_interval.get_y_min(), e_ay_interval.get_y_min();
    e_a_b_max << e_ax_interval.get_y_max(), e_ay_interval.get_y_max();
    const auto W_b = ZonoOpt::interval_2_zono(ZonoOpt::Box(e_a_b_min, e_a_b_max));

    // world frame acceleration uncertainty set
    const auto W_w = ZonoOpt::minkowski_sum(*ZonoOpt::affine_map(*W_b, R_psi), *E_a);

    // get Bu uncertainty set
    const auto W_Bu = ZonoOpt::affine_map(*W_w, this->B);

    // inverse covariance matrix
    Eigen::SparseMatrix<double> sigma_a_b (2, 2);
    sigma_a_b.insert(0, 0) = (e_ax_interval.y_max()-e_ax_interval.y_min())/4;
    sigma_a_b.insert(1, 1) = (e_ay_interval.y_max()-e_ay_interval.y_min())/4;
    sigma_a_b.makeCompressed();

    Eigen::SparseMatrix<double> Qinv = (sigma_a_b.transpose()*R_psi.transpose()*this->B.transpose()*this->B*R_psi*sigma_a_b).toDense().inverse().sparseView();

    // push to buffer
    this->Bu_buffer.push(MeasurementZono(Bu_pt, W_Bu, Qinv));
}

void SVSE_MHE_Node::svse_mhe(const std::chrono::time_point<std::chrono::high_resolution_clock>& start_time)
{
    // start timer
    const auto start = std::chrono::high_resolution_clock::now();

    // build SVSE / MHE, implementation follows from mhe_example.py in ZonoOpt

    // number of time steps
    const int N = this->Bu_buffer.get_size() - 1; // number of measurements minus one for the initial state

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
    
    // reused objects
    Eigen::SparseMatrix<double> mI (nx, nx);
    mI.setIdentity();
    mI = -1*mI;

    // loop through time steps to build up conzono and cost
    for (int k=-N; k<0; ++k)
    {
        // get Bu data
        const MeasurementZono* Bu_data = &this->Bu_buffer.get_data().at(k + N);

        // control input
        const ZonoOpt::Point Bu = Bu_data->m_pt;
        const auto mBu = ZonoOpt::affine_map(Bu, mI);

        // process noise covariance
        Eigen::SparseMatrix<double> Qinv = Bu_data->inv_cov;

        // get measurement data
        const MeasurementZono* y_data = &this->y_buffer.get_data().at(k + N);

        // get measurements
        const ZonoOpt::Point y = y_data->m_pt;

        // measurement noise covariance
        const Eigen::SparseMatrix<double> Rinv = y_data->inv_cov;

        // feasible set of states from S and measurement
        const auto mV = ZonoOpt::affine_map(*y_data->m_uncertainty_set, mI);
        const auto y_mV = ZonoOpt::minkowski_sum(y, *mV);
        const auto Sy = ZonoOpt::intersection(*this->S, *y_mV);

        // propagate state and enforce constraints
        Z = ZonoOpt::cartesian_product(*ZonoOpt::cartesian_product(*Z, *Bu_data->m_uncertainty_set), *Sy);
        const int n_Z = Z->get_n();

        Eigen::SparseMatrix<double> AImI (nx, n_Z); // init
        std::vector<Eigen::Triplet<double>> triplets;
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
        Eigen::VectorXd mRinv_y = -Rinv * y.get_c();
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

    // stop timer
    const auto end = std::chrono::high_resolution_clock::now();

    // solve
    ZonoOpt::OptSolution sol;
    ZonoOpt::OptSettings settings = this->solver_settings;
    settings.t_max = this->loop_time - std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start_time).count()*1e-6;
    if (settings.t_max < 0)
    {
        RCLCPP_ERROR(this->get_logger(), "No time to run MHE, returning.");
        this->infeasible = true;
        this->converged = false;
        this->admm_iter = 0;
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
    this->admm_iter = sol.iter;

    // publish reach time
    const double reach_time = 1e-6 * static_cast<double>(
            std::chrono::duration_cast<std::chrono::microseconds>(end - start).count());
    auto reach_time_msg = std_msgs::msg::Float64();
    reach_time_msg.data = reach_time;
    this->reach_time_pub->publish(reach_time_msg);

    // publish solver info
    publish_solver_info(sol);
}

void SVSE_MHE_Node::publish_solver_info(const ZonoOpt::OptSolution& sol) const
{
    zono_msgs::msg::OptSolution sol_msg;

    vector_2_msg(sol.z, sol_msg.z);
    sol_msg.j = sol.J;
    sol_msg.run_time = sol.run_time;
    sol_msg.startup_time = sol.startup_time;
    sol_msg.iter = static_cast<int32_t>(sol.iter);
    sol_msg.converged = sol.converged;
    sol_msg.infeasible = sol.infeasible;
    vector_2_msg(sol.x, sol_msg.x);
    vector_2_msg(sol.u, sol_msg.u);
    sol_msg.primal_residual = sol.primal_residual;
    sol_msg.dual_residual = sol.dual_residual;
    
    this->solver_info_pub->publish(sol_msg);
}