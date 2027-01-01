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

#include "dyros_robot_controller/manipulator/QP_ID.h"
#include <algorithm>
#include <cmath>

namespace drc
{
    namespace Manipulator
    {
        QPID::QPID(std::shared_ptr<Manipulator::RobotData> robot_data, const double dt,
                     QP::SolverType solver)
        : QP::QPBase(solver), robot_data_(robot_data), dt_(dt)
        {
            joint_dof_ = robot_data_->getDof();
       
            si_index_.torque_size         = joint_dof_;
            si_index_.con_q_min_size      = joint_dof_;
            si_index_.con_q_max_size      = joint_dof_;
            si_index_.con_qdot_min_size   = joint_dof_;
            si_index_.con_qdot_max_size   = joint_dof_;
            si_index_.con_qddot_size      = joint_dof_;
            si_index_.con_sing_size       = 1;
            si_index_.con_sel_col_size    = 1;

            const int nx = si_index_.torque_size;
            const int nbound = nx;
            const int nineq = si_index_.con_q_min_size +
                              si_index_.con_q_max_size +
                              si_index_.con_qdot_min_size +
                              si_index_.con_qdot_max_size +
                              si_index_.con_qddot_size +
                              si_index_.con_sing_size +
                              si_index_.con_sel_col_size ;
            const int neq = 0;
    
            QPBase::setQPsize(nx, nbound, nineq, neq);
    
            si_index_.torque_start         = 0;
            si_index_.con_q_min_start      = 0;
            si_index_.con_q_max_start      = si_index_.con_q_min_start    + si_index_.con_q_min_size;
            si_index_.con_qdot_min_start   = si_index_.con_q_max_start    + si_index_.con_q_max_size;
            si_index_.con_qdot_max_start   = si_index_.con_qdot_min_start + si_index_.con_qdot_min_size;
            si_index_.con_qddot_start      = si_index_.con_qdot_max_start + si_index_.con_qdot_max_size;
            si_index_.con_sing_start       = si_index_.con_qddot_start    + si_index_.con_qddot_size;
            si_index_.con_sel_col_start    = si_index_.con_sing_start     + si_index_.con_sing_size;
    
            w_vel_damping_.setOnes(joint_dof_);
            w_acc_damping_.setOnes(joint_dof_);
        }

        void QPID::setTrackingWeight(const Vector6d w_tracking)
        {
            std::map<std::string, Vector6d> link_w_tracking;
            for(const auto& link_name : robot_data_->getLinkFrameVector())
            {
                link_w_tracking[link_name] = w_tracking;
            }
            link_w_tracking_ = link_w_tracking;
        }

        void QPID::setWeight(const std::map<std::string, Vector6d> link_w_tracking,
                             const Eigen::Ref<const VectorXd>& w_vel_damping,
                             const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            link_w_tracking_ = link_w_tracking;
            w_vel_damping_ = w_vel_damping;
            w_acc_damping_ = w_acc_damping;
        }

        void QPID::setWeight(const Vector6d w_tracking,
                             const Eigen::Ref<const VectorXd>& w_vel_damping,
                             const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            setTrackingWeight(w_tracking);
            w_vel_damping_ = w_vel_damping;
            w_acc_damping_ = w_acc_damping;
        }

        void QPID::setDesiredTaskAcc(const std::map<std::string, Vector6d> &link_xddot_desired)
        {
            link_xddot_desired_ = link_xddot_desired;
        }
    
        bool QPID::getOptJoint(Eigen::Ref<Eigen::VectorXd> opt_qddot, Eigen::Ref<Eigen::VectorXd> opt_torque, QP::TimeDuration &time_status)
        {
            SuhanBenchmark total_timer;
            if(opt_qddot.size() != joint_dof_ || opt_torque.size() != joint_dof_)
            {
                std::cerr << "Size of opt_qddot(" << opt_qddot.size() << ") or opt_torque(" << opt_torque.size() << ") are not same as joint_dof_(" << joint_dof_ << ")" << std::endl;
                time_status.setZero();
                return false;
            }
            updateModel();
            updateSelfCollision();
            MatrixXd sol;
            if(!solveQP(sol, time_status))
            {
                opt_qddot.setZero();
                opt_torque.setZero();
                time_status.setZero();
                return false;
            }
            else
            {
                opt_torque = sol.block(si_index_.torque_start,0,si_index_.torque_size,1);
                opt_qddot = f_ + g_ * opt_torque;
                torque_prev_ = opt_torque;
                time_status.total = total_timer.elapsed();
                return true;
            }
        }
    
        void QPID::updateModel()
        {
            const Eigen::LLT<MatrixXd> M(robot_data_->getMassMatrix());
            g_ = M.solve(MatrixXd::Identity(joint_dof_, joint_dof_));
            f_ = -M.solve(robot_data_->getNonlinearEffects());
        }

        void QPID::updateSelfCollision()
        {
            // one singularity row per task link and one self collision row per pair of vertices of the collision pairs
            dist_data_ = robot_data_->getAllPairDistances(true, true, false);
            if(static_cast<int>(link_xddot_desired_.size()) != si_index_.con_sing_size || static_cast<int>(dist_data_.results.size()) > si_index_.con_sel_col_size)
            {
                si_index_.con_sing_size = link_xddot_desired_.size();
                si_index_.con_sel_col_start = si_index_.con_sing_start + si_index_.con_sing_size;
                si_index_.con_sel_col_size = std::max(si_index_.con_sel_col_size, static_cast<int>(dist_data_.results.size()));
                QPBase::setQPsize(nx_, nbc_, si_index_.con_sel_col_start + si_index_.con_sel_col_size, neqc_);
            }
        }

        void QPID::setCost()
        {
            P_ds_.setZero(nx_, nx_);
            q_ds_.setZero(nx_);
            
            const VectorXd qdot = robot_data_->getJointVelocity();

            // cost of qddot = f + g*tau: 1/2 * qddot^T * H * qddot + h^T * qddot
            MatrixXd H = MatrixXd::Zero(joint_dof_, joint_dof_);
            VectorXd h = VectorXd::Zero(joint_dof_);

            // for task space acceleration tracking
            for(const auto& [link_name, xddot_desired] : link_xddot_desired_)
            {
                const MatrixXd J_i = robot_data_->getJacobian(link_name);
                const MatrixXd J_i_dot = robot_data_->getJacobianTimeVariation(link_name);
                Vector6d w_tracking; w_tracking.setConstant(1.0);

                auto iter = link_w_tracking_.find(link_name);
                if(iter != link_w_tracking_.end()) w_tracking = iter->second;

                H += 2.0 * J_i.transpose() * w_tracking.asDiagonal() * J_i;
                h += -2.0 * J_i.transpose() * w_tracking.asDiagonal() * (xddot_desired - J_i_dot * qdot);
            }

            // for joint velocity/acceleration damping
            H += 2.0 * w_acc_damping_.asDiagonal().toDenseMatrix() + 
                 2.0 * dt_ * dt_ * w_vel_damping_.asDiagonal().toDenseMatrix();
            h += 2.0 * dt_ * w_vel_damping_.asDiagonal() * qdot;

            P_ds_.block(si_index_.torque_start, si_index_.torque_start, si_index_.torque_size, si_index_.torque_size) = g_.transpose() * H * g_;
            q_ds_.segment(si_index_.torque_start, si_index_.torque_size) = g_.transpose() * (H * f_ + h);

            // for input change
            if(torque_prev_.size() == joint_dof_)
            {
                P_ds_.block(si_index_.torque_start, si_index_.torque_start, si_index_.torque_size, si_index_.torque_size) += 2.0 * QP::INPUT_CHANGE_WEIGHT * MatrixXd::Identity(si_index_.torque_size, si_index_.torque_size);
                q_ds_.segment(si_index_.torque_start, si_index_.torque_size) += -2.0 * QP::INPUT_CHANGE_WEIGHT * torque_prev_;
            }
        }
    
        void QPID::setBoundConstraint()    
        {
            l_bound_ds_.setConstant(nbc_,-QP::DRC_QP_INFTY);
            u_bound_ds_.setConstant(nbc_,QP::DRC_QP_INFTY);

            // for torque limit
            const auto torque_limit = robot_data_->getJointEffortLimit(QP::JOINT_LIMIT_MARGIN);
            l_bound_ds_.segment(si_index_.torque_start, si_index_.torque_size) = torque_limit.first;
            u_bound_ds_.segment(si_index_.torque_start, si_index_.torque_size) = torque_limit.second;
        }
    
        void QPID::setIneqConstraint()    
        {
            // constraints on qddot = f + g*tau: lb <= A*qddot <= ub
            MatrixXd A = MatrixXd::Zero(nineqc_, joint_dof_);
            VectorXd lb = VectorXd::Constant(nineqc_, -QP::DRC_QP_INFTY);
            VectorXd ub = VectorXd::Constant(nineqc_, QP::DRC_QP_INFTY);
    
            const double alpha = QP::HOCBF_ALPHA;
    
            // Manipulator Joint Angle Limit (CBF)
            const auto q_lim = robot_data_->getJointPositionLimit(QP::JOINT_LIMIT_MARGIN);
            const VectorXd q_min = q_lim.first.array() + QP::MIN_JOINT_LIMIT_DISTANCE;
            const VectorXd q_max = q_lim.second.array() - QP::MIN_JOINT_LIMIT_DISTANCE;
    
            const VectorXd q = robot_data_->getJointPosition();
            const VectorXd qdot = robot_data_->getJointVelocity();
                
            A.block(si_index_.con_q_min_start, 0, si_index_.con_q_min_size, joint_dof_) = MatrixXd::Identity(si_index_.con_q_min_size,joint_dof_);
            lb.segment(si_index_.con_q_min_start, si_index_.con_q_min_size) = -(alpha+alpha)*qdot - alpha*alpha*(q - q_min);
            
            A.block(si_index_.con_q_max_start, 0, si_index_.con_q_max_size, joint_dof_) = -MatrixXd::Identity(si_index_.con_q_max_size,joint_dof_);
            lb.segment(si_index_.con_q_max_start, si_index_.con_q_max_size) = +(alpha+alpha)*qdot - alpha*alpha*(q_max - q);
    
            // Manipulator Joint Velocity Limit (CBF)
            const auto [qdot_min, qdot_max] = robot_data_->getJointVelocityLimit(QP::JOINT_LIMIT_MARGIN);
    
            A.block(si_index_.con_qdot_min_start, 0, si_index_.con_qdot_min_size, joint_dof_) = MatrixXd::Identity(si_index_.con_qdot_min_size, joint_dof_);
            lb.segment(si_index_.con_qdot_min_start, si_index_.con_qdot_min_size) = - alpha*(qdot - qdot_min);
            
            A.block(si_index_.con_qdot_max_start, 0, si_index_.con_qdot_max_size, joint_dof_) = -MatrixXd::Identity(si_index_.con_qdot_max_size, joint_dof_);
            lb.segment(si_index_.con_qdot_max_start, si_index_.con_qdot_max_size) = - alpha*(qdot_max - qdot);
    
            // Manipulator Joint Acceleration Limit
            const auto qddot_limit = robot_data_->getJointAccelerationLimit();
            A.block(si_index_.con_qddot_start, 0, si_index_.con_qddot_size, joint_dof_) = MatrixXd::Identity(si_index_.con_qddot_size, joint_dof_);
            lb.segment(si_index_.con_qddot_start, si_index_.con_qddot_size) = qddot_limit.first;
            ub.segment(si_index_.con_qddot_start, si_index_.con_qddot_size) = qddot_limit.second;

            // singularity and self collision avoidance (CBF)
            auto setCBF = [&](const int row, const double h, const VectorXd& grad, const VectorXd& grad_dot)
            {
                A.block(row, 0, 1, joint_dof_) = grad.transpose();
                lb(row) = -grad_dot.dot(qdot) - (alpha + alpha)*grad.dot(qdot) - alpha*alpha*h;
            };

            int row = si_index_.con_sing_start;
            for(const auto& [link_name, xddot_desired] : link_xddot_desired_)
            {
                const auto mani_data = robot_data_->getManipulability(true, true, link_name);
                if(!mani_data.grad.isZero()) setCBF(row, mani_data.manipulability - QP::MIN_MANIPULABILITY, mani_data.grad, mani_data.grad_dot);
                ++row;
            }

            for(size_t i=0; i<dist_data_.results.size(); ++i)
            {
                const auto& dist_data = dist_data_.results[i];
                // Skip the CBF row when the distance Jacobian becomes undefined.
                if(!std::isfinite(dist_data.distance) || !dist_data.grad.allFinite() || !dist_data.grad_dot.allFinite() || dist_data.grad.squaredNorm() <= 1e-12) continue;
                setCBF(si_index_.con_sel_col_start + i, dist_data.distance - QP::MIN_DISTANCE, dist_data.grad, dist_data.grad_dot);
            }

            A_ineq_ds_.setZero(nineqc_, nx_);
            A_ineq_ds_.block(0, si_index_.torque_start, nineqc_, si_index_.torque_size) = A * g_;
            l_ineq_ds_ = (lb - A * f_).cwiseMax(-QP::DRC_QP_INFTY);
            u_ineq_ds_ = (ub - A * f_).cwiseMin(QP::DRC_QP_INFTY);
        }
    } // namespace Manipulator
} // namespace drc
