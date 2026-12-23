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

#include "dyros_robot_controller/mobile_manipulator/HQP_ID.h"
#include "dyros_robot_controller/mobile/robot_controller.h"
#include <cmath>
#include <iostream>

namespace drc
{
namespace MobileManipulator
{

// =============================================================================
//  HQP_ID_base
// =============================================================================

HQP_ID_base::HQP_ID_base(std::shared_ptr<MobileManipulator::RobotData> robot_data,
                           const double dt,
                           const int neqc,
                           const int nshared_ineq,
                           const int eta_dof,
                           QP::SolverType solver)
: QP::QPBase(solver), robot_data_(robot_data), dt_(dt), nshared_ineq_(nshared_ineq)
{
    if (dt_ <= 1e-9)
        std::cerr << "[HQP_ID_base] WARNING: constructed with dt=" << dt_ << std::endl;

    eta_dof_      = eta_dof;
    mani_dof_     = robot_data_->getManipulatorDof();
    mobi_dof_     = robot_data_->getMobileDof();

    // ---- decision variable sizes ----
    si_index_.eta_dot_size              = eta_dof_;
    si_index_.torque_size               = mani_dof_;

    const int nx = si_index_.eta_dot_size +
                   si_index_.torque_size;  // eta_dof + mani_dof

    // ---- constraint sizes ----
    si_index_.con_dyn_size    = mani_dof_;
    si_index_.con_hp_size     = neqc;
    si_index_.con_shared_size = nshared_ineq_;

    const int nbound     = nx;
    const int nineqc     = si_index_.con_shared_size;
    const int total_neqc = si_index_.con_dyn_size + si_index_.con_hp_size;

    QPBase::setQPsize(nx, nbound, nineqc, total_neqc);

    // ---- decision variable starts (sequential layout) ----
    si_index_.eta_dot_start             = 0;
    si_index_.torque_start              = si_index_.eta_dot_start             + si_index_.eta_dot_size;

    // ---- equality constraint starts ----
    si_index_.con_dyn_start = 0;
    si_index_.con_hp_start  = si_index_.con_dyn_start + si_index_.con_dyn_size;

    // ---- inequality constraint starts ----
    si_index_.con_shared_start = 0;

    // ---- default weights ----
    w_tracking_.setOnes();
    w_vel_damping_.setOnes(eta_dof_);
    w_acc_damping_.setOnes(eta_dof_);
}

void HQP_ID_base::setDesiredTaskAcc(const std::map<std::string, Vector6d>& link_xddot_desired)
{
    link_xddot_desired_ = link_xddot_desired;
}

void HQP_ID_base::setHigherPriorityConstraints(const MatrixXd& J_eq, const VectorXd& etadot_ref)
{
    J_eq_ = J_eq;
    v_eq_ = J_eq * etadot_ref;  // Jdot * eta cancels in equality constraint
}

void HQP_ID_base::setSharedIneqConstraints(const SharedIneqDataID& shared)
{
    shared_ineq_ = shared;
}

void HQP_ID_base::setTrackingWeight(const Vector6d& w)
{
    w_tracking_           = w;
    use_uniform_tracking_ = true;
}

void HQP_ID_base::setTrackingWeight(const std::map<std::string, Vector6d>& link_w)
{
    link_w_tracking_      = link_w;
    use_uniform_tracking_ = false;
}

bool HQP_ID_base::getOptJoint(Eigen::Ref<VectorXd> opt_etadot,
                               Eigen::Ref<VectorXd> opt_torque,
                               QP::TimeDuration& time_status)
{
    if (opt_etadot.size() != eta_dof_ || opt_torque.size() != mani_dof_)
    {
        std::cerr << "[HQP_ID_base] size mismatch: opt_etadot=" << opt_etadot.size()
                  << " opt_torque=" << opt_torque.size()
                  << " eta_dof_=" << eta_dof_ << " mani_dof_=" << mani_dof_ << std::endl;
        time_status.setZero();
        return false;
    }

    if (si_index_.con_hp_size > 0 && (J_eq_.rows() != si_index_.con_hp_size || v_eq_.size() != si_index_.con_hp_size))
    {
        std::cerr << "[HQP_ID_base] higher-priority constraint data missing or wrong size. "
                  << "con_hp_size=" << si_index_.con_hp_size
                  << " J_eq_.rows()=" << J_eq_.rows()
                  << " v_eq_.size()=" << v_eq_.size() << std::endl;
        opt_etadot.setZero();
        opt_torque.setZero();
        time_status.setZero();
        return false;
    }

    MatrixXd sol;
    if (!solveQP(sol, time_status))
    {
        opt_etadot.setZero();
        opt_torque.setZero();
        time_status.setZero();
        return false;
    }

    const VectorXd etadot_sol = sol.block(si_index_.eta_dot_start, 0, si_index_.eta_dot_size, 1);
    const VectorXd torque_sol = sol.block(si_index_.torque_start,  0, si_index_.torque_size,  1);

    if (!etadot_sol.allFinite() || !torque_sol.allFinite())
    {
        std::cerr << "[HQP_ID_base] solution is non-finite." << std::endl;
        opt_etadot.setZero();
        opt_torque.setZero();
        time_status.setZero();
        return false;
    }

    opt_etadot = etadot_sol;
    opt_torque = torque_sol;
    return true;
}

void HQP_ID_base::setCost()
{
    P_ds_.setZero(nx_, nx_);
    q_ds_.setZero(nx_);

    const VectorXd& eta = shared_ineq_.eta;

    // Task-space acceleration tracking: Σ_i || J_i_tilda*eta_dot + J̇_i_tilda*eta - ẍ_des_i ||²_Wi
    for (const auto& [link_name, xddot_desired] : link_xddot_desired_)
    {
        const MatrixXd J_i_tilda         = robot_data_->getJacobianActuated(link_name) * shared_ineq_.S_eta;
        const VectorXd J_i_tilda_dot_eta = robot_data_->getJacobianActuatedTimeVariation(link_name) * (shared_ineq_.S_eta * eta) + robot_data_->getJacobian(link_name) * shared_ineq_.S_dot_eta;

        Vector6d w;
        if (use_uniform_tracking_)
        {
            w = w_tracking_;
        }
        else
        {
            const auto it = link_w_tracking_.find(link_name);
            w = (it != link_w_tracking_.end()) ? it->second : Vector6d::Ones();
        }

        P_ds_.block(si_index_.eta_dot_start, si_index_.eta_dot_start, si_index_.eta_dot_size, si_index_.eta_dot_size) +=
            2.0 * J_i_tilda.transpose() * w.asDiagonal() * J_i_tilda;
        q_ds_.segment(si_index_.eta_dot_start, si_index_.eta_dot_size) +=
            -2.0 * J_i_tilda.transpose() * w.asDiagonal() * (xddot_desired - J_i_tilda_dot_eta);
    }

    // Actuator acceleration damping: ||eta_dot||²_Wacc
    P_ds_.block(si_index_.eta_dot_start, si_index_.eta_dot_start, si_index_.eta_dot_size, si_index_.eta_dot_size) +=
        2.0 * w_acc_damping_.asDiagonal();

    // Actuator velocity damping: ||dt*eta_dot + eta||²_Wvel
    P_ds_.block(si_index_.eta_dot_start, si_index_.eta_dot_start, si_index_.eta_dot_size, si_index_.eta_dot_size) +=
        2.0 * dt_ * dt_ * w_vel_damping_.asDiagonal();
    q_ds_.segment(si_index_.eta_dot_start, si_index_.eta_dot_size) +=
        2.0 * dt_ * w_vel_damping_.asDiagonal() * eta;
}

void HQP_ID_base::setBoundConstraint()
{
    l_bound_ds_.setConstant(nbc_, -QP::DRC_QP_INFTY);
    u_bound_ds_.setConstant(nbc_,  QP::DRC_QP_INFTY);

    // manipulator acceleration limits
    const auto qddot_lim = robot_data_->mani.getJointAccelerationLimit();
    l_bound_ds_.segment(si_index_.eta_dot_start, mani_dof_) = qddot_lim.first.cwiseMax(-QP::DRC_QP_INFTY);
    u_bound_ds_.segment(si_index_.eta_dot_start, mani_dof_) = qddot_lim.second.cwiseMin(QP::DRC_QP_INFTY);

    // manipulator torque limits
    const auto torque_lim = robot_data_->mani.getJointEffortLimit();
    l_bound_ds_.segment(si_index_.torque_start, mani_dof_) = torque_lim.first;
    u_bound_ds_.segment(si_index_.torque_start, mani_dof_) = torque_lim.second;
}

void HQP_ID_base::setIneqConstraint()
{
    A_ineq_ds_.setZero(nineqc_, nx_);
    l_ineq_ds_.setConstant(nineqc_, -QP::DRC_QP_INFTY);
    u_ineq_ds_.setConstant(nineqc_,  QP::DRC_QP_INFTY);

    if (nshared_ineq_ > 0 && shared_ineq_.A.rows() == nshared_ineq_)
    {
        const int rs = si_index_.con_shared_start;

        // eta_dot columns
        A_ineq_ds_.block(rs, si_index_.eta_dot_start, nshared_ineq_, si_index_.eta_dot_size) = shared_ineq_.A;
        l_ineq_ds_.segment(rs, nshared_ineq_) = shared_ineq_.l;
        u_ineq_ds_.segment(rs, nshared_ineq_) = shared_ineq_.u;
    }
}

void HQP_ID_base::setEqConstraint()
{
    A_eq_ds_.setZero(neqc_, nx_);
    b_eq_ds_.setZero(neqc_);

    // Dynamics: M_tilda * eta_dot - torque = -g_tilda
    A_eq_ds_.block(si_index_.con_dyn_start, si_index_.eta_dot_start, si_index_.con_dyn_size, si_index_.eta_dot_size) = shared_ineq_.M_tilda;
    A_eq_ds_.block(si_index_.con_dyn_start, si_index_.torque_start,  si_index_.con_dyn_size, si_index_.torque_size)  = -MatrixXd::Identity(si_index_.con_dyn_size, si_index_.torque_size);
    b_eq_ds_.segment(si_index_.con_dyn_start, si_index_.con_dyn_size) = -shared_ineq_.g_tilda;

    // Higher-priority task accelerations: J_eq * eta_dot = v_eq
    if (si_index_.con_hp_size > 0 && J_eq_.rows() == si_index_.con_hp_size)
    {
        A_eq_ds_.block(si_index_.con_hp_start, si_index_.eta_dot_start, si_index_.con_hp_size, si_index_.eta_dot_size) = J_eq_;
        b_eq_ds_.segment(si_index_.con_hp_start, si_index_.con_hp_size) = v_eq_;
    }
}

// =============================================================================
//  HQPID
// =============================================================================

HQPID::HQPID(std::shared_ptr<MobileManipulator::RobotData> robot_data, const double dt,
                       QP::SolverType solver)
: robot_data_(robot_data), dt_(dt), qp_solver_(solver)
{
    actuator_dof_ = robot_data_->getActuatorDof();
    mani_dof_     = robot_data_->getManipulatorDof();
    mobi_dof_     = robot_data_->getMobileDof();

    // eta = (qdot_mani, base velocity) without the base velocity which the drive does not have
    const MatrixXd J_mobile = robot_data_->computeFKJacobian(robot_data_->getMobileJointPosition());
    for (int i = 0; i < mani_dof_ + 3; ++i)
    {
        if (i < mani_dof_ || !J_mobile.row(i - mani_dof_).isZero()) eta_idx_.push_back(i);
    }
    eta_dof_ = eta_idx_.size();

    si_index_.con_q_mani_min_size    = mani_dof_;
    si_index_.con_q_mani_max_size    = mani_dof_;
    si_index_.con_qdot_mani_min_size = mani_dof_;
    si_index_.con_qdot_mani_max_size = mani_dof_;
    si_index_.con_sel_col_size       = 1;
    si_index_.con_sing_size          = 1;
    si_index_.con_base_vel_min_size  = eta_dof_ - mani_dof_;
    si_index_.con_base_vel_max_size  = eta_dof_ - mani_dof_;
    si_index_.con_base_acc_min_size  = eta_dof_ - mani_dof_;
    si_index_.con_base_acc_max_size  = eta_dof_ - mani_dof_;

    si_index_.con_q_mani_min_start    = 0;
    si_index_.con_q_mani_max_start    = si_index_.con_q_mani_min_start    + si_index_.con_q_mani_min_size;
    si_index_.con_qdot_mani_min_start = si_index_.con_q_mani_max_start    + si_index_.con_q_mani_max_size;
    si_index_.con_qdot_mani_max_start = si_index_.con_qdot_mani_min_start + si_index_.con_qdot_mani_min_size;
    si_index_.con_sel_col_start       = si_index_.con_qdot_mani_max_start + si_index_.con_qdot_mani_max_size;
    si_index_.con_sing_start          = si_index_.con_sel_col_start       + si_index_.con_sel_col_size;
    si_index_.con_base_vel_min_start  = si_index_.con_sing_start          + si_index_.con_sing_size;
    si_index_.con_base_vel_max_start  = si_index_.con_base_vel_min_start  + si_index_.con_base_vel_min_size;
    si_index_.con_base_acc_min_start  = si_index_.con_base_vel_max_start  + si_index_.con_base_vel_max_size;
    si_index_.con_base_acc_max_start  = si_index_.con_base_acc_min_start  + si_index_.con_base_acc_min_size;

    nshared_ineq_ = si_index_.con_q_mani_min_size +
                    si_index_.con_q_mani_max_size +
                    si_index_.con_qdot_mani_min_size +
                    si_index_.con_qdot_mani_max_size +
                    si_index_.con_sel_col_size +
                    si_index_.con_sing_size +
                    si_index_.con_base_vel_min_size +
                    si_index_.con_base_vel_max_size +
                    si_index_.con_base_acc_min_size +
                    si_index_.con_base_acc_max_size;

    w_vel_damping_.setOnes(mani_dof_ + 3);
    w_acc_damping_.setOnes(mani_dof_ + 3);
    uniform_w_tracking_.setOnes();
}

void HQPID::setDesiredTaskAcc(const std::vector<std::map<std::string, Vector6d>>& tasks)
{
    tasks_ = tasks;

    std::vector<int> current_structure;
    current_structure.reserve(tasks.size());
    for (const auto& level : tasks) current_structure.push_back(static_cast<int>(level.size()));

    if (current_structure != task_structure_)
    {
        // one singularity row per task link
        int num_links = 0;
        for (const int size : current_structure) num_links += size;
        const int num_added = num_links - si_index_.con_sing_size;
        si_index_.con_sing_size += num_added;
        si_index_.con_base_vel_min_start += num_added;
        si_index_.con_base_vel_max_start += num_added;
        si_index_.con_base_acc_min_start += num_added;
        si_index_.con_base_acc_max_start += num_added;
        nshared_ineq_ += num_added;
        initializeLevels(tasks);
        task_structure_ = current_structure;
    }
}

void HQPID::initializeLevels(const std::vector<std::map<std::string, Vector6d>>& tasks)
{
    qp_levels_.clear();
    int accumulated_eq_rows = 0;
    for (const auto& level : tasks)
    {
        qp_levels_.push_back(std::make_unique<HQP_ID_base>(robot_data_, dt_, accumulated_eq_rows, nshared_ineq_, eta_dof_, qp_solver_));
        accumulated_eq_rows += static_cast<int>(6 * level.size());
    }
}

SharedIneqDataID HQPID::computeSharedConstraints()
{
    const auto joint_idx    = robot_data_->getJointIndex();
    const auto actuator_idx = robot_data_->getActuatorIndex();

    // one self-collision row per pair of vertices of the collision pairs
    dist_data_ = robot_data_->mani.getAllPairDistances(true, true, false);
    const int num_added = static_cast<int>(dist_data_.results.size()) - si_index_.con_sel_col_size;
    if (num_added > 0)
    {
        si_index_.con_sel_col_size += num_added;
        si_index_.con_sing_start += num_added;
        si_index_.con_base_vel_min_start += num_added;
        si_index_.con_base_vel_max_start += num_added;
        si_index_.con_base_acc_min_start += num_added;
        si_index_.con_base_acc_max_start += num_added;
        nshared_ineq_ += num_added;
        initializeLevels(tasks_);
    }

    SharedIneqDataID data;
    data.A.setZero(nshared_ineq_, eta_dof_);
    data.l.setConstant(nshared_ineq_, -QP::DRC_QP_INFTY);
    data.u.setConstant(nshared_ineq_,  QP::DRC_QP_INFTY);

    // ---- model at the current state ----
    VectorXd eta(mani_dof_ + 3);
    eta << robot_data_->getManiJointVelocity(), robot_data_->getMobileBaseVel();
    data.eta = eta(eta_idx_);

    MatrixXd S_eta = MatrixXd::Zero(actuator_dof_, mani_dof_ + 3);
    S_eta.block(actuator_idx.mani_start, 0, mani_dof_, mani_dof_).setIdentity();
    S_eta.block(actuator_idx.mobi_start, mani_dof_, mobi_dof_, 3) = Mobile::RobotController(robot_data_).computeIKJacobian();
    data.S_eta = S_eta(Eigen::all, eta_idx_);

    const VectorXd qdot_virtual = robot_data_->getVirtualJointVelocity();
    data.S_dot_eta.setZero(robot_data_->getDof());
    data.S_dot_eta.segment(joint_idx.virtual_start, 2) << -qdot_virtual(2)*qdot_virtual(1), qdot_virtual(2)*qdot_virtual(0);

    data.M_tilda = robot_data_->getMassMatrixActuated().middleRows(actuator_idx.mani_start, mani_dof_) * data.S_eta;
    data.g_tilda = (robot_data_->getNonlinearEffects() + robot_data_->getMassMatrix() * data.S_dot_eta).segment(joint_idx.mani_start, mani_dof_);

    const double alpha = QP::HOCBF_ALPHA;

    const VectorXd q_mani    = robot_data_->getManiJointPosition();
    const VectorXd qdot_mani = robot_data_->getManiJointVelocity();

    // ---- manipulator joint position limits (2nd-order CBF) ----
    const auto q_lim = robot_data_->mani.getJointPositionLimit();
    const VectorXd q_mani_min = q_lim.first.array() + QP::MIN_JOINT_LIMIT_DISTANCE;
    const VectorXd q_mani_max = q_lim.second.array() - QP::MIN_JOINT_LIMIT_DISTANCE;

    // qddot_mani >= -(2a)*qdot_mani - a²*(q_mani - q_mani_min)
    data.A.block(si_index_.con_q_mani_min_start, 0, mani_dof_, mani_dof_) =  MatrixXd::Identity(mani_dof_, mani_dof_);
    data.l.segment(si_index_.con_q_mani_min_start, mani_dof_) = -(alpha + alpha) * qdot_mani - alpha * alpha * (q_mani - q_mani_min);

    // -qddot_mani >= +(2a)*qdot_mani - a²*(q_mani_max - q_mani)
    data.A.block(si_index_.con_q_mani_max_start, 0, mani_dof_, mani_dof_) = -MatrixXd::Identity(mani_dof_, mani_dof_);
    data.l.segment(si_index_.con_q_mani_max_start, mani_dof_) = +(alpha + alpha) * qdot_mani - alpha * alpha * (q_mani_max - q_mani);

    // ---- manipulator joint velocity limits (1st-order CBF) ----
    const auto [qdot_mani_min, qdot_mani_max] = robot_data_->mani.getJointVelocityLimit();

    // qddot_mani >= -a*(qdot_mani - qdot_mani_min)
    data.A.block(si_index_.con_qdot_mani_min_start, 0, mani_dof_, mani_dof_) =  MatrixXd::Identity(mani_dof_, mani_dof_);
    data.l.segment(si_index_.con_qdot_mani_min_start, mani_dof_) = -alpha * (qdot_mani - qdot_mani_min);

    // -qddot_mani >= -a*(qdot_mani_max - qdot_mani)
    data.A.block(si_index_.con_qdot_mani_max_start, 0, mani_dof_, mani_dof_) = -MatrixXd::Identity(mani_dof_, mani_dof_);
    data.l.segment(si_index_.con_qdot_mani_max_start, mani_dof_) = -alpha * (qdot_mani_max - qdot_mani);

    // ---- self-collision avoidance CBF (2nd-order) ----
    for (size_t i = 0; i < dist_data_.results.size(); ++i)
    {
        const auto& dist_data = dist_data_.results[i];
        if (!std::isfinite(dist_data.distance) || !dist_data.grad.allFinite() || !dist_data.grad_dot.allFinite() || dist_data.grad.squaredNorm() <= 1e-12) continue;  // row stays trivial

        // ∇d·qddot_mani >= -∇̇d·qdot_mani - 2a*∇d·qdot_mani - a²*(d - eps)
        data.A.block(si_index_.con_sel_col_start + i, 0, 1, mani_dof_) = dist_data.grad.transpose();
        data.l(si_index_.con_sel_col_start + i) =
            -dist_data.grad_dot.dot(qdot_mani)
            - (alpha + alpha) * dist_data.grad.dot(qdot_mani)
            - alpha * alpha * (dist_data.distance - QP::MIN_DISTANCE);
    }

    // ---- singularity avoidance CBF (2nd-order) of every task link ----
    int row = si_index_.con_sing_start;
    for (const auto& level : tasks_)
    {
        for (const auto& [link_name, xddot_desired] : level)
        {
            const auto mani_data = robot_data_->getManipulability(true, true, link_name);
            if (!mani_data.grad.isZero())
            {
                data.A.block(row, 0, 1, mani_dof_) = mani_data.grad.transpose();
                data.l(row) = -mani_data.grad_dot.dot(qdot_mani) - (alpha + alpha) * mani_data.grad.dot(qdot_mani) - alpha * alpha * (mani_data.manipulability - QP::MIN_MANIPULABILITY);
            }
            ++row;
        }
    }

    // ---- mobile base velocity limit (1st-order CBF) ----
    const auto&    param    = robot_data_->getKineParam();
    const int      base_dof = eta_dof_ - mani_dof_;
    const MatrixXd I_base   = MatrixXd::Identity(base_dof, base_dof);
    const VectorXd base_vel = data.eta.tail(base_dof);

    VectorXd eta_max = VectorXd::Zero(mani_dof_ + 3), eta_dot_max = VectorXd::Zero(mani_dof_ + 3);
    eta_max.tail(3)     << param.max_lin_speed, param.max_lin_speed, param.max_ang_speed;
    eta_dot_max.tail(3) << param.max_lin_acc,   param.max_lin_acc,   param.max_ang_acc;
    const VectorXd vel_limit = eta_max(eta_idx_).tail(base_dof);
    const VectorXd vel_min = -vel_limit;
    const VectorXd vel_max =  vel_limit;

    // base acceleration >= -a*(v_base - v_min)
    data.A.block(si_index_.con_base_vel_min_start, mani_dof_, base_dof, base_dof) =  I_base;
    data.l.segment(si_index_.con_base_vel_min_start, base_dof) = -alpha * (base_vel - vel_min);

    // -base acceleration >= -a*(v_max - v_base)
    data.A.block(si_index_.con_base_vel_max_start, mani_dof_, base_dof, base_dof) = -I_base;
    data.l.segment(si_index_.con_base_vel_max_start, base_dof) = -alpha * (vel_max - base_vel);

    // ---- mobile base acceleration limit ----
    const VectorXd acc_limit = eta_dot_max(eta_idx_).tail(base_dof);

    // base acceleration >= -acc_limit
    data.A.block(si_index_.con_base_acc_min_start, mani_dof_, base_dof, base_dof) =  I_base;
    data.l.segment(si_index_.con_base_acc_min_start, base_dof) = -acc_limit;

    // -base acceleration >= -acc_limit
    data.A.block(si_index_.con_base_acc_max_start, mani_dof_, base_dof, base_dof) = -I_base;
    data.l.segment(si_index_.con_base_acc_max_start, base_dof) = -acc_limit;

    return data;
}

bool HQPID::getOptJoint(Eigen::Ref<VectorXd> opt_etadot, Eigen::Ref<VectorXd> opt_torque, QP::TimeDuration& time_status)
{
    SuhanBenchmark total_timer;

    if (opt_etadot.size() != actuator_dof_ || opt_torque.size() != actuator_dof_)
    {
        std::cerr << "[HQPID] size mismatch: opt_etadot=" << opt_etadot.size()
                  << " opt_torque=" << opt_torque.size()
                  << " actuator_dof_=" << actuator_dof_ << std::endl;
        time_status.setZero();
        return false;
    }

    const auto& tasks = tasks_;
    if (tasks.empty())
    {
        opt_etadot.setZero();
        opt_torque.setZero();
        time_status.setZero();
        return true;
    }

    // Compute all shared constraints once for this cycle
    SuhanBenchmark shared_timer;
    const SharedIneqDataID shared = computeSharedConstraints();
    const double shared_time = shared_timer.elapsed();

    // Hierarchical solve
    time_status.setZero();
    time_status.set_ineq       += shared_time;
    time_status.set_constraint += shared_time;
    time_status.set_qp         += shared_time;
    VectorXd etadot_result = VectorXd::Zero(eta_dof_);
    VectorXd torque_result = VectorXd::Zero(mani_dof_);
    bool all_ok = true;

    MatrixXd J_eq_stacked(0, eta_dof_);

    for (int k = 0; k < static_cast<int>(tasks.size()); k++)
    {
        const std::map<std::string, Vector6d>& level = tasks[k];

        qp_levels_[k]->setDesiredTaskAcc(level);

        if (k > 0) qp_levels_[k]->setHigherPriorityConstraints(J_eq_stacked, etadot_result);

        qp_levels_[k]->setSharedIneqConstraints(shared);
        qp_levels_[k]->setJointVelWeight(w_vel_damping_(eta_idx_));
        qp_levels_[k]->setJointAccWeight(w_acc_damping_(eta_idx_));

        if (use_uniform_tracking_) qp_levels_[k]->setTrackingWeight(uniform_w_tracking_);
        else                       qp_levels_[k]->setTrackingWeight(link_w_tracking_);

        VectorXd etadot_k(eta_dof_), torque_k(mani_dof_);
        QP::TimeDuration level_time;
        const bool ok = qp_levels_[k]->getOptJoint(etadot_k, torque_k, level_time);

        time_status.set_cost       += level_time.set_cost;
        time_status.set_bound      += level_time.set_bound;
        time_status.set_ineq       += level_time.set_ineq;
        time_status.set_eq         += level_time.set_eq;
        time_status.set_constraint += level_time.set_constraint;
        time_status.set_qp         += level_time.set_qp;
        time_status.set_solver     += level_time.set_solver;
        time_status.solve_qp       += level_time.solve_qp;

        if (!ok)
        {
            all_ok = false;
            break;
        }

        etadot_result = etadot_k;
        torque_result = torque_k;

        // Append this level's actuated Jacobian rows to the stacked equality constraint matrix
        const int new_rows = static_cast<int>(6 * level.size());
        const int old_rows = static_cast<int>(J_eq_stacked.rows());
        MatrixXd J_eq_new(old_rows + new_rows, eta_dof_);
        if (old_rows > 0) J_eq_new.topRows(old_rows) = J_eq_stacked;
        int row = 0;
        for (const auto& [link, _] : level)
        {
            J_eq_new.block(old_rows + row, 0, 6, eta_dof_) = robot_data_->getJacobianActuated(link) * shared.S_eta;
            row += 6;
        }
        J_eq_stacked = std::move(J_eq_new);
    }

    // joint acceleration and torque from eta_dot and the manipulator torque
    const auto actuator_idx = robot_data_->getActuatorIndex();
    const auto& param = robot_data_->getKineParam();

    opt_etadot = shared.S_eta * etadot_result;
    if (param.type == Mobile::DriveType::Caster) // S_eta_dot * eta: J_mobile^{-1} depends on the steering angles
    {
        const VectorXd qdot_mobile = (shared.S_eta * shared.eta).segment(actuator_idx.mobi_start, mobi_dof_);
        for (int i = 0; i < mobi_dof_; i += 2)
        {
            opt_etadot(actuator_idx.mobi_start + i)     -= param.wheel_radius / param.wheel_offset * qdot_mobile(i) * qdot_mobile(i + 1);
            opt_etadot(actuator_idx.mobi_start + i + 1) += param.wheel_offset / param.wheel_radius * qdot_mobile(i) * (qdot_mobile(i) + shared.eta(eta_dof_ - 1));
        }
    }
    opt_torque.setZero();
    opt_torque.segment(actuator_idx.mani_start, mani_dof_) = torque_result;
    time_status.total = total_timer.elapsed();
    return all_ok;
}

} // namespace MobileManipulator
} // namespace drc
