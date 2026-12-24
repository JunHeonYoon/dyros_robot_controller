// Copyright 2026 Electronics and Telecommunications Research Institute (ETRI)
//
// Developed by Yoon Junheon at the Dynamic Robotic Systems Laboratory (DYROS),
// Seoul National University, under a research agreement with ETRI.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "fr3_pcv_controller.hpp"

#ifndef ROBOTS_DIRECTORY
#  error "ROBOTS_DIRECTORY is not defined. Define in CMake: -DROBOTS_DIRECTORY=\"${CMAKE_SOURCE_DIR}/../robots\""
#endif

FR3PCVController::FR3PCVController(const double dt)
: dt_(dt)
{
    // Paths to URDF/SRDF (model files). The URDF references its meshes with paths
    // relative to its own folder (e.g. "assets/fr3/link0.dae"), so that folder is
    // handed over as the package search path.
    const std::string packages = std::string(ROBOTS_DIRECTORY) + "/fr3_pcv";
    const std::string urdf = packages + "/fr3_pcv.urdf";
    const std::string srdf = packages + "/fr3_pcv.srdf";

    // Define kinematic parameters (Caster drive) and constraints
    // All geometry is expressed in the base frame:
    //  - base2wheel_positions: 2D position of each wheel center w.r.t. base origin
    //  - wheel_offset        : offset from the steering axis to the wheel
    //  - max_*               : saturation limits used by the controller
    drc::Mobile::KinematicParam mobile_param;
    mobile_param.type = drc::Mobile::DriveType::Caster;
    mobile_param.wheel_radius = 0.055;
    mobile_param.wheel_offset = 0.020;
    mobile_param.base2wheel_positions = {Eigen::Vector2d( 0.215,  0.125),  // FL
                                         Eigen::Vector2d( 0.215, -0.125),  // FR
                                         Eigen::Vector2d(-0.215,  0.125),  // RL
                                         Eigen::Vector2d(-0.215, -0.125)}; // RR
    mobile_param.max_lin_speed = 1.0;
    mobile_param.max_ang_speed = 2.0;
    mobile_param.max_lin_acc = 3.0;
    mobile_param.max_ang_acc = 6.0;

    drc::MobileManipulator::JointIndex joint_idx;
    joint_idx.virtual_start = 0;
    joint_idx.mani_start = 3;
    joint_idx.mobi_start = 10;
    drc::MobileManipulator::ActuatorIndex actuator_idx;
    actuator_idx.mani_start = 0;
    actuator_idx.mobi_start = 7;

    // Instantiate dyros robot model/controller
    robot_data_ = std::make_shared<drc::MobileManipulator::RobotData>(dt_, mobile_param, joint_idx, actuator_idx, urdf, srdf, packages);
    robot_data_->setEffortLimitWithoutGravity(true); // the FR3 adds the gravity torque itself
    robot_controller_ = std::make_shared<drc::MobileManipulator::RobotController>(robot_data_);

    // Degree of freedom
    virtual_dof_ = 3;
    mani_dof_    = robot_data_->getManipulatorDof();
    mobile_dof_  = robot_data_->getMobileDof();
    actuator_dof_ = robot_data_->getActuatorDof();

    // --- Joint-space states (measured / desired / snapshots) ---
    // Mobile Base (computed base twist [vx, vy, wz] in base frame
    base_vel_.setZero();
    base_vel_desired_.setZero();
    base_vel_init_.setZero();

    // Virtual joint state (integrated planar base pose and twist: [x, y, yaw])
    q_virtual_.setZero(virtual_dof_);
    q_virtual_desired_.setZero(virtual_dof_);
    q_virtual_init_.setZero(virtual_dof_);
    qdot_virtual_.setZero(virtual_dof_);
    qdot_virtual_desired_.setZero(virtual_dof_);
    qdot_virtual_init_.setZero(virtual_dof_);

    // Manipulator joint state
    q_mani_.setZero(mani_dof_);
    q_mani_desired_.setZero(mani_dof_);
    q_mani_init_.setZero(mani_dof_);
    qdot_mani_.setZero(mani_dof_);
    qdot_mani_desired_.setZero(mani_dof_);
    qdot_mani_init_.setZero(mani_dof_);
    tau_mani_desired_.setZero(mani_dof_);  // Manipulator torque command [Nm]

    // Mobile wheel joint state
    q_mobile_.setZero(mobile_dof_);
    q_mobile_desired_.setZero(mobile_dof_);
    q_mobile_init_.setZero(mobile_dof_);
    qdot_mobile_.setZero(mobile_dof_);
    qdot_mobile_desired_.setZero(mobile_dof_); // Wheel velocity command (mapped directly to output)
    qdot_mobile_init_.setZero(mobile_dof_);

    // --- Task-space states (EE pose/twist and snapshots) ---
    link_ee_task_[ee_link_name_] = drc::TaskSpaceData::Zero();

    // --- Gain
    mani_joint_kp_.setZero(mani_dof_);
    mani_joint_kv_.setZero(mani_dof_);
    qpik_vel_damping_.setZero(mani_dof_ + 3);   // [manipulator; v_x, v_y, omega]
    qpik_acc_damping_.setZero(mani_dof_ + 3);
    qpid_vel_damping_.setZero(mani_dof_ + 3);
    qpid_acc_damping_.setZero(mani_dof_ + 3);
    mani_joint_kp_         << 600.0, 600.0, 600.0, 600.0, 250.0, 150.0,  50.0;
    mani_joint_kv_         <<  30.0,  30.0,  30.0,  30.0,  10.0,  10.0,   5.0;
    task_ik_kp_            <<  10.0,  10.0,  10.0,  30.0,  30.0,  30.0;
    task_id_kp_            << 600.0, 600.0, 600.0,1000.0,1000.0,1000.0;
    task_id_kv_            <<  20.0,  20.0,  20.0,  30.0,  30.0,  30.0;
    qpik_tracking_         <<  10.0,  10.0,  10.0,  40.0,  40.0,  40.0;
    qpik_vel_damping_.head(mani_dof_)
                            <<  0.01,  0.01,  0.01,  0.01,  0.01,  0.01,  0.01;
    qpik_vel_damping_.tail(3).setConstant(0.1);
    qpik_acc_damping_.head(mani_dof_)
                        << 0.00001, 0.00001, 0.00001, 0.00001, 0.00001, 0.00001, 0.00001;
    qpik_acc_damping_.tail(3).setConstant(0.1);
    qpid_tracking_         <<  10.0,  10.0,  10.0,   1.0,   1.0,   1.0;
    qpid_vel_damping_.head(mani_dof_)
                        <<   0.1,   0.1,   0.1,   0.1,   0.1,   0.1,   0.1;
    qpid_vel_damping_.tail(3).setConstant(0.1);
    qpid_acc_damping_.head(mani_dof_)
                        <<   5.0,   5.0,   5.0,   5.0,   5.0,   5.0,   5.0;
    qpid_acc_damping_.tail(3).setConstant(0.1);

    robot_controller_->setManipulatorJointGain(mani_joint_kp_, mani_joint_kv_);
    robot_controller_->setIKGain(task_ik_kp_);
    robot_controller_->setIDGain(task_id_kp_, task_id_kv_);
    robot_controller_->setQPIKGain(qpik_tracking_, qpik_vel_damping_, qpik_acc_damping_);
    robot_controller_->setQPIDGain(qpid_tracking_, qpid_vel_damping_, qpid_acc_damping_);

    // Backup CBF: N, rho, the task links and the coefficients of its margins, which calibrateBackupCBFParam printed for
    // this robot with N, rho and the task links
    drc::MobileManipulator::BackupCBFParam backup_cbf_param;
    backup_cbf_param.N              = 28;
    backup_cbf_param.rho            = 0.858627;
    backup_cbf_param.task_links     = {"fr3_hand_tcp"};
    //                                 c_disc,          c_reuse_1,      c_reuse_2,     L_w
    backup_cbf_param.joint_position = {0.0,             0.007333068452, 0.05499801339, 0.5258737332};
    backup_cbf_param.joint_velocity = {0.0,             0.0,            0.0,           1.0};
    backup_cbf_param.manipulability = {0.0002173021635, 0.03588928502,  0.2691696376,  0.05166088435};
    backup_cbf_param.self_collision = {0.005351783697,  0.1243396921,   0.9325476904,  0.3367054955};
    backup_cbf_param.base_position  = {0.0002937446404, 0.04781309707,  0.358598228,   0.3418815779};
    backup_cbf_param.base_velocity  = {0.0,             0.0,            0.0,           1.0};
    robot_controller_->setBackupCBFParam(backup_cbf_param);
    robot_controller_->setBackupCBFGain(qpid_tracking_, qpid_vel_damping_, qpid_acc_damping_);


    // Print FR3 URDF info
    std::cout << "info: \n" << robot_data_->getVerbose() << std::endl;


    // Global keyboard listener (non-blocking)
    startKeyListener_();
}

FR3PCVController::~FR3PCVController()
{
    stopKeyListener_();
}

void FR3PCVController::updateModel(const double current_time,
                                const std::unordered_map<std::string, Eigen::VectorXd>& qpos_dict,
                                const std::unordered_map<std::string, Eigen::VectorXd>& qvel_dict)
{
    // Time update (shared convention)
    sim_time_ = current_time;

    // Read joint states (joint naming must match the simulator)
    for (size_t i = 0; i < mani_dof_; ++i)
    {
        const std::string key = "fr3_joint" + std::to_string(i+1);
        q_mani_(i)  = qpos_dict.at(key)[0];
        qdot_mani_(i) = qvel_dict.at(key)[0];
    }
    q_mobile_(0) = qpos_dict.at("front_left_steer")[0];   // FL steer
    q_mobile_(1) = qpos_dict.at("front_left_rotate")[0];  // FL rotate
    q_mobile_(2) = qpos_dict.at("front_right_steer")[0];  // FR steer
    q_mobile_(3) = qpos_dict.at("front_right_rotate")[0]; // FR rotate
    q_mobile_(4) = qpos_dict.at("rear_left_steer")[0];    // RL steer
    q_mobile_(5) = qpos_dict.at("rear_left_rotate")[0];   // RL rotate
    q_mobile_(6) = qpos_dict.at("rear_right_steer")[0];   // RR steer
    q_mobile_(7) = qpos_dict.at("rear_right_rotate")[0];  // RR rotate
    qdot_mobile_(0) = qvel_dict.at("front_left_steer")[0];
    qdot_mobile_(1) = qvel_dict.at("front_left_rotate")[0];
    qdot_mobile_(2) = qvel_dict.at("front_right_steer")[0];
    qdot_mobile_(3) = qvel_dict.at("front_right_rotate")[0];
    qdot_mobile_(4) = qvel_dict.at("rear_left_steer")[0];
    qdot_mobile_(5) = qvel_dict.at("rear_left_rotate")[0];
    qdot_mobile_(6) = qvel_dict.at("rear_right_steer")[0];
    qdot_mobile_(7) = qvel_dict.at("rear_right_rotate")[0];

    // Compute base twist [vx, vy, wz] from mobile kinematics, then integrate planar base pose q_virtual=[x,y,yaw]
    base_vel_ = robot_data_->computeBaseVel(q_mobile_, qdot_mobile_);
    static double theta = 0;
    theta += base_vel_(2) * dt_;
    theta = atan2(sin(theta), cos(theta));

    Eigen::Matrix3d R_w_m;
    R_w_m << cos(theta), -sin(theta), 0,
             sin(theta),  cos(theta), 0,
             0,           0,          1;

    // Rotate base-frame twist into world frame for integrating x/y
    qdot_virtual_ = R_w_m * base_vel_;
    q_virtual_ += qdot_virtual_ * dt_;
    q_virtual_[2] = atan2(sin(q_virtual_[2]), cos(q_virtual_[2]));

    // Push to dyros robot model and cache EE pose/twist
    robot_data_->updateState(q_virtual_, q_mobile_, q_mani_, qdot_virtual_, qdot_mobile_, qdot_mani_);
    link_ee_task_[ee_link_name_].x    = robot_data_->getPose(ee_link_name_);
    link_ee_task_[ee_link_name_].xdot = robot_data_->getVelocity(ee_link_name_);
    link_ee_task_[ee_link_name_].current_time = sim_time_;
}

std::unordered_map<std::string, double> FR3PCVController::compute()
{
    // One-time init per mode entry (snapshot current measured states)
    if (is_mode_changed_)
    {
        is_mode_changed_ = false;
        control_start_time_ = sim_time_;

        // Snapshot current measured states as new references
        q_virtual_init_ = q_virtual_;
        q_mobile_init_  = q_mobile_;
        q_mani_init_    = q_mani_;
        qdot_virtual_init_ = qdot_virtual_;
        qdot_mobile_init_  = qdot_mobile_;
        qdot_mani_init_    = qdot_mani_;
        link_ee_task_[ee_link_name_].setInit();

        // Reset desired trajectories to snapshots
        q_virtual_desired_ = q_virtual_;
        q_mobile_desired_  = q_mobile_;
        q_mani_desired_    = q_mani_;
        qdot_virtual_desired_.setZero();
        qdot_mobile_desired_.setZero();
        qdot_mani_desired_.setZero();
        link_ee_task_[ee_link_name_].setDesired();
        link_ee_task_[ee_link_name_].xdot_desired.setZero();
    }

    // --- Mode: Home (joint-space cubic to a predefined posture) ---
    if (control_mode_ == "Home")
    {
        Eigen::Vector7d q_home;
        q_home << 0.0, 0.0, 0.0, -M_PI/2., 0.0, M_PI/2., M_PI / 4.;

        tau_mani_desired_ = robot_controller_->moveManipulatorJointTorqueCubic(q_home,
                                                                               Eigen::VectorXd::Zero(mani_dof_),
                                                                               q_mani_init_,
                                                                               qdot_mani_init_,
                                                                               sim_time_,
                                                                               control_start_time_,
                                                                               3.0,
                                                                               false);
        qdot_mobile_desired_.setZero();
    }
    // --- Mode: QPIK (task-space, QP-based IK with cubic profiling) ---
    else if (control_mode_ == "QPIK")
    {
        link_ee_task_[ee_link_name_].x_desired = link_ee_task_[ee_link_name_].x_init;
        link_ee_task_[ee_link_name_].x_desired.translation() += Eigen::Vector3d(0.0, 0.1, 0.1); // +10 cm in Y and Z

        Eigen::VectorXd qdot_mobile_desired(mobile_dof_), qdot_mani_desired(mani_dof_);
        qdot_mobile_desired.setZero(); qdot_mani_desired.setZero();
        robot_controller_->QPIKCubic(link_ee_task_,
                                     3.0,
                                     qdot_mobile_desired,
                                     qdot_mani_desired);

        qdot_mobile_desired_ = qdot_mobile_desired;
        qdot_mani_desired_ = qdot_mani_desired;

        // Simple Euler integration for generating a joint-position target from qdot_desired (one-step lookahead)
        q_mani_desired_   = q_mani_ + qdot_mani_desired_ * dt_;

        // Map (q_target, qdot_target) -> manipulator torque command (joint PD + gravity compensation inside)
        tau_mani_desired_ = robot_controller_->moveManipulatorJointTorqueStep(q_mani_desired_, qdot_mani_desired_, false);
    }
    // --- Mode: Gravity Compensation W QPID (no tracking) ---
    else if (control_mode_ == "Gravity Compensation W QPID")
    {
        link_ee_task_[ee_link_name_].xddot_desired.setZero();
        Eigen::VectorXd qddot_mobile_desired(mobile_dof_), tau_mani_desired(mani_dof_);
        qddot_mobile_desired.setZero(); tau_mani_desired.setZero();
        robot_controller_->QPID(link_ee_task_, qddot_mobile_desired, tau_mani_desired);
        // Integrate mobile acceleration output to wheel velocity command
        qdot_mobile_desired_ = qdot_mobile_ + qddot_mobile_desired * dt_;
        tau_mani_desired_ = tau_mani_desired;
    }
    // --- Mode: Backup CBF (task-space, inverse dynamics QP filtered by the backup CBF, with cubic profiling) ---
    else if (control_mode_ == "Backup CBF")
    {
        link_ee_task_[ee_link_name_].x_desired = link_ee_task_[ee_link_name_].x_init;
        link_ee_task_[ee_link_name_].x_desired.translation() += Eigen::Vector3d(0.0, 0.1, 0.1); // +10 cm in Y and Z

        Eigen::VectorXd qddot_mobile_desired(mobile_dof_), tau_mani_desired(mani_dof_);
        qddot_mobile_desired.setZero(); tau_mani_desired.setZero();
        robot_controller_->BackupCBFCubic(link_ee_task_,
                                          3.0,
                                          drc::MobileManipulator::BackupCBFType::MULTI_RATE,
                                          qddot_mobile_desired,
                                          tau_mani_desired);
        // Integrate mobile acceleration output to wheel velocity command, from the base velocity of the previous command
        // (the wheel velocity that gives the same base velocity at the current wheel positions; it differs from the previous command only for a caster, whose wheels steer)
        if (sim_time_ == control_start_time_) qdot_mobile_desired_ = qdot_mobile_;
        base_vel_desired_ = robot_data_->computeBaseVel(q_mobile_, qdot_mobile_desired_);
        qdot_mobile_desired_ = robot_controller_->computeMobileWheelVel(base_vel_desired_) + qddot_mobile_desired * dt_;
        tau_mani_desired_ = tau_mani_desired;
    }

    // Format output for simulator actuators (the simulated FR3 compensates gravity by itself, as the real robot)
    const Eigen::VectorXd gravity = robot_data_->mani.getGravity();
    std::unordered_map<std::string, double> ctrl_dict;
    ctrl_dict.reserve(actuator_dof_);
    for (size_t i = 0; i < mani_dof_; ++i)
    {
        ctrl_dict.emplace("fr3_joint" + std::to_string(i+1), tau_mani_desired_(i) - gravity(i));
    }
    ctrl_dict["front_left_steer"]   = qdot_mobile_desired_(0);
    ctrl_dict["front_left_rotate"]  = qdot_mobile_desired_(1);
    ctrl_dict["front_right_steer"]  = qdot_mobile_desired_(2);
    ctrl_dict["front_right_rotate"] = qdot_mobile_desired_(3);
    ctrl_dict["rear_left_steer"]    = qdot_mobile_desired_(4);
    ctrl_dict["rear_left_rotate"]   = qdot_mobile_desired_(5);
    ctrl_dict["rear_right_steer"]   = qdot_mobile_desired_(6);
    ctrl_dict["rear_right_rotate"]  = qdot_mobile_desired_(7);
    return ctrl_dict;
}

void FR3PCVController::setMode(const std::string& control_mode)
{
    // Switch control mode and trigger per-mode re-initialization
    is_mode_changed_ = true;
    control_mode_ = control_mode;
    std::cout << "Control Mode Changed: " << control_mode_ << std::endl;
}

void FR3PCVController::startKeyListener_()
{
    tty_ok_ = ::isatty(STDIN_FILENO);
    if (!tty_ok_)
    {
        std::cout << "[FR3PCVController] stdin is not a TTY; keyboard control disabled.\n";
        return;
    }
    setRawMode_();
    stop_key_ = false;
    key_thread_ = std::thread(&FR3PCVController::keyLoop_, this);

    std::cout << "[FR3PCVController] Keyboard: [1]=Home, [2]=QPIK, [3]=Gravity Compensation W QPID, [4]=Backup CBF\n";
}

void FR3PCVController::stopKeyListener_()
{
    if (!tty_ok_) return;
    stop_key_ = true;
    if (key_thread_.joinable()) key_thread_.join();
    restoreTerm_();
}

void FR3PCVController::setRawMode_()
{
    if (!tty_ok_) return;
    struct termios raw;
    if (tcgetattr(STDIN_FILENO, &orig_term_) == -1)
    {
        perror("tcgetattr");
        tty_ok_ = false;
        return;
    }
    raw = orig_term_;
    raw.c_lflag &= ~(ICANON | ECHO);
    raw.c_cc[VMIN]  = 0;
    raw.c_cc[VTIME] = 1;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == -1)
    {
        perror("tcsetattr");
        tty_ok_ = false;
    }
}

void FR3PCVController::restoreTerm_()
{
    if (!tty_ok_) return;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &orig_term_) == -1)
    {
        perror("tcsetattr restore");
    }
}

void FR3PCVController::keyLoop_()
{
    while (!stop_key_)
    {
        char c = 0;
        ssize_t n = ::read(STDIN_FILENO, &c, 1);
        if (n == 1)
        {
            if (c == '1')
            {
                setMode("Home");
            }
            else if (c == '2')
            {
                setMode("QPIK");
            }
            else if (c == '3')
            {
                setMode("Gravity Compensation W QPID");
            }
            else if (c == '4')
            {
                setMode("Backup CBF");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
}
