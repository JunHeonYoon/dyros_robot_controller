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

#include "dyros_robot_controller/mobile_manipulator/QP_ID.h"
#include "dyros_robot_controller/mobile/robot_controller.h"
#include <cmath>
#include <stdexcept>

namespace drc
{
    namespace MobileManipulator
    {
        QPID::QPID(std::shared_ptr<MobileManipulator::RobotData> robot_data, const double dt,
                     QP::SolverType solver)
        : QP::QPBase(solver), robot_data_(robot_data), dt_(dt)
        {
            actuator_dof_ = robot_data_->getActuatorDof();
            mani_dof_ = robot_data_->getManipulatorDof();
            mobi_dof_ = robot_data_->getMobileDof();
    
            // v = (qdot_mani, base velocity) without the base velocity which the drive does not have
            const MatrixXd J_mobile = robot_data_->computeFKJacobian(robot_data_->getMobileJointPosition());
            for(int i=0; i<mani_dof_+3; ++i)
            {
                if(i < mani_dof_ || !J_mobile.row(i-mani_dof_).isZero()) v_idx_.push_back(i);
            }
            v_dof_ = v_idx_.size();

            const auto& param = robot_data_->getKineParam();
            VectorXd v_max(mani_dof_+3), v_dot_max(mani_dof_+3);
            v_max << robot_data_->mani.getJointVelocityLimit(QP::JOINT_LIMIT_MARGIN).second, param.max_lin_speed, param.max_lin_speed, param.max_ang_speed;
            v_dot_max << robot_data_->mani.getJointAccelerationLimit().second, param.max_lin_acc, param.max_lin_acc, param.max_ang_acc;
            v_max_ = v_max(v_idx_);
            v_dot_max_ = v_dot_max(v_idx_);

            si_index_.u_size                   = v_dof_;
            si_index_.mani_size                = mani_dof_;
            si_index_.base_size                = v_dof_ - mani_dof_;
            si_index_.con_q_mani_min_size      = mani_dof_;
            si_index_.con_q_mani_max_size      = mani_dof_;
            si_index_.con_qdot_mani_min_size   = mani_dof_;
            si_index_.con_qdot_mani_max_size   = mani_dof_;
            si_index_.con_sel_col_size         = robot_data_->mani.computeAllPairDistances(robot_data_->getManiJointPosition(), robot_data_->getManiJointVelocity(), false, false, false).results.size();
            si_index_.con_base_pos_min_size    = 2;
            si_index_.con_base_pos_max_size    = 2;
            si_index_.con_base_vel_min_size    = v_dof_ - mani_dof_;
            si_index_.con_base_vel_max_size    = v_dof_ - mani_dof_;
            si_index_.con_qddot_mani_size      = mani_dof_;
            setQPIndex(1);

            w_vel_damping_.setOnes(mani_dof_+3);
            w_acc_damping_.setOnes(mani_dof_+3);
        }

        void QPID::setQPIndex(const int num_links)
        {
            si_index_.con_sing_size = num_links;

            const int nx = si_index_.u_size;
            const int nbound = nx;
            const int nineq = si_index_.con_q_mani_min_size +
                              si_index_.con_q_mani_max_size +
                              si_index_.con_qdot_mani_min_size +
                              si_index_.con_qdot_mani_max_size +
                              si_index_.con_sing_size +
                              si_index_.con_sel_col_size +
                              si_index_.con_base_pos_min_size +
                              si_index_.con_base_pos_max_size +
                              si_index_.con_base_vel_min_size +
                              si_index_.con_base_vel_max_size +
                              si_index_.con_qddot_mani_size;
            const int neq = 0;
    
            QPBase::setQPsize(nx, nbound, nineq, neq);
    
            si_index_.u_start                   = 0;
            si_index_.mani_start                = 0;
            si_index_.base_start                = si_index_.mani_start              + si_index_.mani_size;
            si_index_.con_q_mani_min_start      = 0;
            si_index_.con_q_mani_max_start      = si_index_.con_q_mani_min_start    + si_index_.con_q_mani_min_size;
            si_index_.con_qdot_mani_min_start   = si_index_.con_q_mani_max_start    + si_index_.con_q_mani_max_size;
            si_index_.con_qdot_mani_max_start   = si_index_.con_qdot_mani_min_start + si_index_.con_qdot_mani_min_size;
            si_index_.con_sing_start            = si_index_.con_qdot_mani_max_start + si_index_.con_qdot_mani_max_size;
            si_index_.con_sel_col_start         = si_index_.con_sing_start          + si_index_.con_sing_size;
            si_index_.con_base_pos_min_start    = si_index_.con_sel_col_start       + si_index_.con_sel_col_size;
            si_index_.con_base_pos_max_start    = si_index_.con_base_pos_min_start  + si_index_.con_base_pos_min_size;
            si_index_.con_base_vel_min_start    = si_index_.con_base_pos_max_start  + si_index_.con_base_pos_max_size;
            si_index_.con_base_vel_max_start    = si_index_.con_base_vel_min_start  + si_index_.con_base_vel_min_size;
            si_index_.con_qddot_mani_start      = si_index_.con_base_vel_max_start  + si_index_.con_base_vel_max_size;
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

        void QPID::setWeight(const Vector6d w_tracking,
                             const Eigen::Ref<const VectorXd>& w_vel_damping,
                             const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            if(w_vel_damping.size() != mani_dof_+3 || w_acc_damping.size() != mani_dof_+3)
                throw std::invalid_argument("QPID: w_vel_damping and w_acc_damping must have mani_dof + 3 entries, [manipulator; v_x, v_y, w]");
            setTrackingWeight(w_tracking);
            w_vel_damping_ = w_vel_damping;
            w_acc_damping_ = w_acc_damping;
        }

        void QPID::setWeight(const std::map<std::string, Vector6d> link_w_tracking,
                             const Eigen::Ref<const VectorXd>& w_vel_damping,
                             const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            if(w_vel_damping.size() != mani_dof_+3 || w_acc_damping.size() != mani_dof_+3)
                throw std::invalid_argument("QPID: w_vel_damping and w_acc_damping must have mani_dof + 3 entries, [manipulator; v_x, v_y, w]");
            link_w_tracking_ = link_w_tracking;
            w_vel_damping_ = w_vel_damping;
            w_acc_damping_ = w_acc_damping;
        }

        void QPID::setDesiredTaskAcc(const std::map<std::string, Vector6d> &link_xddot_desired)
        {
            link_xddot_desired_ = link_xddot_desired;
            if(static_cast<int>(link_xddot_desired_.size()) != si_index_.con_sing_size) setQPIndex(link_xddot_desired_.size());
        }
    
        bool QPID::getOptJoint(Eigen::Ref<Eigen::VectorXd> opt_qddot, Eigen::Ref<Eigen::VectorXd> opt_torque, QP::TimeDuration &time_status)
        {
            SuhanBenchmark total_timer;
            if(opt_qddot.size() != actuator_dof_ || opt_torque.size() != actuator_dof_)
            {
                std::cerr << "Size of opt_qddot(" << opt_qddot.size() << ") or opt_torque(" << opt_torque.size() << ") are not same as actuator_dof_(" << actuator_dof_ << ")" << std::endl;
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
                setOutput(sol.block(si_index_.u_start,0,si_index_.u_size,1), opt_qddot, opt_torque);
                time_status.total = total_timer.elapsed();
                return true;
            }
        }


        void QPID::getJoint(const Eigen::Ref<const VectorXd>& v_dot, Eigen::Ref<Eigen::VectorXd> opt_qddot, Eigen::Ref<Eigen::VectorXd> opt_torque)
        {
            updateModel();
            VectorXd u = v_dot; // the base acceleration is the input of the mobile base
            u.segment(si_index_.mani_start, si_index_.mani_size) = M_tilda_ * v_dot + g_tilda_;
            setOutput(u, opt_qddot, opt_torque);
        }

        VectorXd QPID::getV() const
        {
            VectorXd v(mani_dof_+3);
            v << robot_data_->getManiJointVelocity(), robot_data_->getMobileBaseVel();
            return v(v_idx_);
        }

        void QPID::updateModel()
        {
            const auto joint_idx = robot_data_->getJointIndex();
            const auto actuator_idx = robot_data_->getActuatorIndex();
            v_ = getV();

            MatrixXd S_v = MatrixXd::Zero(actuator_dof_, mani_dof_+3);
            S_v.block(actuator_idx.mani_start, 0, mani_dof_, mani_dof_).setIdentity();
            S_v.block(actuator_idx.mobi_start, mani_dof_, mobi_dof_, 3) = Mobile::RobotController(robot_data_).computeIKJacobian();
            S_v_ = S_v(Eigen::all, v_idx_);

            const VectorXd qdot_virtual = robot_data_->getVirtualJointVelocity();
            S_dot_v_.setZero(robot_data_->getDof());
            S_dot_v_.segment(joint_idx.virtual_start, 2) << -qdot_virtual(2)*qdot_virtual(1), qdot_virtual(2)*qdot_virtual(0);

            M_tilda_ = robot_data_->getMassMatrixActuated().middleRows(actuator_idx.mani_start, mani_dof_) * S_v_;
            g_tilda_ = (robot_data_->getNonlinearEffects() + robot_data_->getMassMatrix() * S_dot_v_).segment(joint_idx.mani_start, mani_dof_);

            // v_dot = f + g*u: qddot_mani = M_mani^-1 * (tau - M_base * base acceleration - g_tilda), base acceleration = its input
            const Eigen::LLT<MatrixXd> M_mani(M_tilda_.middleCols(si_index_.mani_start, si_index_.mani_size));
            f_.setZero(v_dof_);
            f_.segment(si_index_.mani_start, si_index_.mani_size) = -M_mani.solve(g_tilda_);
            g_.setIdentity(v_dof_, v_dof_);
            g_.block(si_index_.mani_start, si_index_.mani_start, si_index_.mani_size, si_index_.mani_size) = M_mani.solve(MatrixXd::Identity(si_index_.mani_size, si_index_.mani_size));
            g_.block(si_index_.mani_start, si_index_.base_start, si_index_.mani_size, si_index_.base_size) = -M_mani.solve(M_tilda_.middleCols(si_index_.base_start, si_index_.base_size));
        }

        void QPID::updateSelfCollision()
        {
            dist_data_ = robot_data_->mani.computeAllPairDistances(robot_data_->getManiJointPosition(), robot_data_->getManiJointVelocity(), true, true, false);
            const int size = dist_data_.results.size();
            if(size > si_index_.con_sel_col_size)
            {
                si_index_.con_sel_col_size = size;
                setQPIndex(si_index_.con_sing_size);
            }
        }

        void QPID::setOutput(const Eigen::Ref<const VectorXd>& u, Eigen::Ref<Eigen::VectorXd> opt_qddot, Eigen::Ref<Eigen::VectorXd> opt_torque)
        {
            const auto actuator_idx = robot_data_->getActuatorIndex();
            const auto& param = robot_data_->getKineParam();

            const VectorXd v_dot = f_ + g_ * u;
            opt_qddot = S_v_ * v_dot;
            if(param.type == Mobile::DriveType::Caster) // S_v_dot * v: J_mobile^{-1} depends on the steering angles
            {
                const VectorXd qdot_mobile = (S_v_ * v_).segment(actuator_idx.mobi_start, mobi_dof_);
                for(int i=0; i<mobi_dof_; i+=2)
                {
                    opt_qddot(actuator_idx.mobi_start+i)   -= param.wheel_radius / param.wheel_offset * qdot_mobile(i) * qdot_mobile(i+1);
                    opt_qddot(actuator_idx.mobi_start+i+1) += param.wheel_offset / param.wheel_radius * qdot_mobile(i) * (qdot_mobile(i) + v_(v_dof_-1));
                }
            }
            opt_torque.setZero();
            opt_torque.segment(actuator_idx.mani_start, mani_dof_) = u.segment(si_index_.mani_start, si_index_.mani_size);

            v_dot_prev_ = v_dot;
            u_prev_ = u;
        }
    
        void QPID::setCost()
        {
            P_ds_.setZero(nx_, nx_);
            q_ds_.setZero(nx_);

            // cost of v_dot = f + g*u: 1/2 * v_dot^T * H * v_dot + h^T * v_dot
            MatrixXd H = MatrixXd::Zero(v_dof_, v_dof_);
            VectorXd h = VectorXd::Zero(v_dof_);
            
            // for task space acceleration tracking
            for(const auto& [link_name, xddot_desired] : link_xddot_desired_)
            {
                const MatrixXd J_i_tilda = robot_data_->getJacobianActuated(link_name) * S_v_;
                const VectorXd J_i_tilda_dot_v = robot_data_->getJacobianActuatedTimeVariation(link_name) * (S_v_ * v_) + robot_data_->getJacobian(link_name) * S_dot_v_;
                Vector6d w_tracking; w_tracking.setConstant(1.0);

                auto iter = link_w_tracking_.find(link_name);
                if(iter != link_w_tracking_.end()) w_tracking = iter->second;

                H += 2.0 * J_i_tilda.transpose() * w_tracking.asDiagonal() * J_i_tilda;
                h += -2.0 * J_i_tilda.transpose() * w_tracking.asDiagonal() * (xddot_desired - J_i_tilda_dot_v);
            }
            
            // for velocity/acceleration damping
            const VectorXd w_vel_damping = w_vel_damping_(v_idx_);
            const VectorXd w_acc_damping = w_acc_damping_(v_idx_);
            H += 2.0 * w_acc_damping.asDiagonal().toDenseMatrix()
               + 2.0 * dt_ * dt_ * w_vel_damping.asDiagonal().toDenseMatrix();
            h += 2.0 * dt_ * w_vel_damping.asDiagonal().toDenseMatrix() * v_;

            P_ds_.block(si_index_.u_start, si_index_.u_start, si_index_.u_size, si_index_.u_size) = g_.transpose() * H * g_;
            q_ds_.segment(si_index_.u_start, si_index_.u_size) = g_.transpose() * (H * f_ + h);

            // for input change
            if(u_prev_.size() == v_dof_)
            {
                P_ds_.block(si_index_.u_start, si_index_.u_start, si_index_.u_size, si_index_.u_size) += 2.0 * QP::INPUT_CHANGE_WEIGHT * MatrixXd::Identity(si_index_.u_size, si_index_.u_size);
                q_ds_.segment(si_index_.u_start, si_index_.u_size) += -2.0 * QP::INPUT_CHANGE_WEIGHT * u_prev_;
            }
        }
    
        void QPID::setBoundConstraint()    
        {
            l_bound_ds_.setConstant(nbc_,-QP::DRC_QP_INFTY);
            u_bound_ds_.setConstant(nbc_,QP::DRC_QP_INFTY);

            // for torque limit
            const auto torque_lim = robot_data_->mani.getJointEffortLimit(QP::JOINT_LIMIT_MARGIN);
            l_bound_ds_.segment(si_index_.u_start + si_index_.mani_start, si_index_.mani_size) = torque_lim.first;
            u_bound_ds_.segment(si_index_.u_start + si_index_.mani_start, si_index_.mani_size) = torque_lim.second;

            // for base acceleration limit
            const VectorXd base_acc_max = v_dot_max_.segment(si_index_.base_start, si_index_.base_size);
            l_bound_ds_.segment(si_index_.u_start + si_index_.base_start, si_index_.base_size) = (-base_acc_max).cwiseMax(-QP::DRC_QP_INFTY);
            u_bound_ds_.segment(si_index_.u_start + si_index_.base_start, si_index_.base_size) = base_acc_max.cwiseMin(QP::DRC_QP_INFTY);
        }
    
        void QPID::setIneqConstraint()    
        {
            // constraints on v_dot = f + g*u: lb <= A*v_dot <= ub
            MatrixXd A = MatrixXd::Zero(nineqc_, v_dof_);
            VectorXd lb = VectorXd::Constant(nineqc_, -QP::DRC_QP_INFTY);
            VectorXd ub = VectorXd::Constant(nineqc_, QP::DRC_QP_INFTY);

            const double alpha = QP::HOCBF_ALPHA;
    
            // Manipulator Joint Angle Limit
            const auto q_lim = robot_data_->mani.getJointPositionLimit(QP::JOINT_LIMIT_MARGIN);
            const VectorXd q_mani_min = q_lim.first.array() + QP::MIN_JOINT_LIMIT_DISTANCE;
            const VectorXd q_mani_max = q_lim.second.array() - QP::MIN_JOINT_LIMIT_DISTANCE;
    
            const VectorXd q_mani = robot_data_->getManiJointPosition();
            const VectorXd qdot_mani = robot_data_->getManiJointVelocity();
            
            A.block(si_index_.con_q_mani_min_start,
                    si_index_.mani_start,
                    si_index_.con_q_mani_min_size,
                    si_index_.mani_size) = MatrixXd::Identity(si_index_.con_q_mani_min_size, si_index_.mani_size);
            lb.segment(si_index_.con_q_mani_min_start,
                       si_index_.con_q_mani_min_size) = -(alpha+alpha)*qdot_mani - alpha*alpha*(q_mani - q_mani_min);
    
            A.block(si_index_.con_q_mani_max_start,
                    si_index_.mani_start,
                    si_index_.con_q_mani_max_size,
                    si_index_.mani_size) = -MatrixXd::Identity(si_index_.con_q_mani_max_size, si_index_.mani_size);
            lb.segment(si_index_.con_q_mani_max_start,
                       si_index_.con_q_mani_max_size) = +(alpha+alpha)*qdot_mani - alpha*alpha*(q_mani_max - q_mani);
    
            // Manipulator Joint Velocity Limit
            const VectorXd qdot_mani_max = v_max_.segment(si_index_.mani_start, si_index_.mani_size);
    
            A.block(si_index_.con_qdot_mani_min_start,
                    si_index_.mani_start,
                    si_index_.con_qdot_mani_min_size,
                    si_index_.mani_size) = MatrixXd::Identity(si_index_.con_qdot_mani_min_size, si_index_.mani_size);
            lb.segment(si_index_.con_qdot_mani_min_start,
                       si_index_.con_qdot_mani_min_size) = -alpha*(qdot_mani + qdot_mani_max);
    
            A.block(si_index_.con_qdot_mani_max_start,
                    si_index_.mani_start,
                    si_index_.con_qdot_mani_max_size,
                    si_index_.mani_size) = -MatrixXd::Identity(si_index_.con_qdot_mani_max_size, si_index_.mani_size);
            lb.segment(si_index_.con_qdot_mani_max_start, si_index_.con_qdot_mani_max_size) = -alpha*(qdot_mani_max - qdot_mani);
    
            // singularity and self collision avoidance
            auto setCBF = [&](const int row, const double h, const VectorXd& grad, const VectorXd& grad_dot)
            {
                A.block(row, si_index_.mani_start, 1, si_index_.mani_size) = grad.transpose();
                lb(row) = -grad_dot.dot(qdot_mani) - (alpha + alpha)*grad.dot(qdot_mani) - alpha*alpha*h;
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
            
            // Mobile base position limit
            const VectorXd q_virtual = robot_data_->getVirtualJointPosition();
            const Vector2d base_pos = q_virtual.head(2);
            const Matrix2d R = Eigen::Rotation2Dd(q_virtual(2)).toRotationMatrix();
            const Vector2d base_pos_dot = robot_data_->getVirtualJointVelocity().head(2);
            const Vector2d R_dot_vel = S_dot_v_.segment(robot_data_->getJointIndex().virtual_start, 2);
            const auto base_pos_lim = robot_data_->getJointPositionLimit(); // limits of the virtual joints of the URDF
            const Vector2d base_pos_min = base_pos_lim.first.segment(robot_data_->getJointIndex().virtual_start, 2);
            const Vector2d base_pos_max = base_pos_lim.second.segment(robot_data_->getJointIndex().virtual_start, 2);

            A.block(si_index_.con_base_pos_min_start, si_index_.base_start, si_index_.con_base_pos_min_size, si_index_.base_size-1) = R.leftCols(si_index_.base_size-1);
            lb.segment(si_index_.con_base_pos_min_start,
                       si_index_.con_base_pos_min_size) = (-R_dot_vel - (alpha+alpha)*base_pos_dot).array() - alpha*alpha*(base_pos - base_pos_min).array();

            A.block(si_index_.con_base_pos_max_start, si_index_.base_start, si_index_.con_base_pos_max_size, si_index_.base_size-1) = -R.leftCols(si_index_.base_size-1);
            lb.segment(si_index_.con_base_pos_max_start,
                       si_index_.con_base_pos_max_size) = (R_dot_vel + (alpha+alpha)*base_pos_dot).array() - alpha*alpha*(base_pos_max - base_pos).array();

            // Mobile base velocity limit
            const VectorXd base_vel = v_.segment(si_index_.base_start, si_index_.base_size);
            const VectorXd base_vel_max = v_max_.segment(si_index_.base_start, si_index_.base_size);

            A.block(si_index_.con_base_vel_min_start,
                    si_index_.base_start,
                    si_index_.con_base_vel_min_size,
                    si_index_.base_size) = MatrixXd::Identity(si_index_.con_base_vel_min_size, si_index_.base_size);
            lb.segment(si_index_.con_base_vel_min_start,
                       si_index_.con_base_vel_min_size) = -alpha*(base_vel + base_vel_max);

            A.block(si_index_.con_base_vel_max_start,
                    si_index_.base_start,
                    si_index_.con_base_vel_max_size,
                    si_index_.base_size) = -MatrixXd::Identity(si_index_.con_base_vel_max_size, si_index_.base_size);
            lb.segment(si_index_.con_base_vel_max_start,
                       si_index_.con_base_vel_max_size) = -alpha*(base_vel_max - base_vel);

            // Manipulator joint acceleration limit
            const VectorXd qddot_mani_max = v_dot_max_.segment(si_index_.mani_start, si_index_.mani_size);

            A.block(si_index_.con_qddot_mani_start,
                    si_index_.mani_start,
                    si_index_.con_qddot_mani_size,
                    si_index_.mani_size) = MatrixXd::Identity(si_index_.con_qddot_mani_size, si_index_.mani_size);
            lb.segment(si_index_.con_qddot_mani_start,
                       si_index_.con_qddot_mani_size) = -qddot_mani_max;
            ub.segment(si_index_.con_qddot_mani_start,
                       si_index_.con_qddot_mani_size) = qddot_mani_max;

            A_ineq_ds_.setZero(nineqc_, nx_);
            A_ineq_ds_.block(0, si_index_.u_start, nineqc_, si_index_.u_size) = A * g_;
            l_ineq_ds_ = (lb - A * f_).cwiseMax(-QP::DRC_QP_INFTY);
            u_ineq_ds_ = (ub - A * f_).cwiseMin(QP::DRC_QP_INFTY);
        }
    } // namespace MobileManipulator
} // namespace drc
