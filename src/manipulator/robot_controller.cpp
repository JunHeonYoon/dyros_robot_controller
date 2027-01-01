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

#include "dyros_robot_controller/manipulator/robot_controller.h"
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace
{
    std::string formatQPTimeInfo(const std::string& qp_name, const drc::QP::TimeDuration& time_duration)
    {
        std::ostringstream oss;
        oss << "============ " << qp_name << " Time Information ==============\n";
        oss << "Duration for total [ms]: " << time_duration.total * 1000 << "\n";
        oss << "\tDuration for set up QP problem [ms]: " << time_duration.set_qp * 1000 << "\n";
        oss << "\t\tDuration for set up cost [ms]      : " << time_duration.set_cost * 1000 << "\n";
        oss << "\t\tDuration for set up constraint [ms]: " << time_duration.set_constraint * 1000 << "\n";
        oss << "\t\t\tDuration for set up bound [ms]: " << time_duration.set_bound * 1000 << "\n";
        oss << "\t\t\tDuration for set up ineq [ms] : " << time_duration.set_ineq * 1000 << "\n";
        oss << "\t\t\tDuration for set up eq [ms]   : " << time_duration.set_eq * 1000 << "\n";
        oss << "\tDuration for set up QP solver [ms] : " << time_duration.set_solver * 1000 << "\n";
        oss << "\tDuration for solve QP [ms]         : " << time_duration.solve_qp * 1000 << "\n";
        oss << "=================================================";
        return oss.str();
    }

    void printQPTimeInfoIfEnabled(const bool time_verbose, const std::string& verbose)
    {
        if(time_verbose && !verbose.empty())
        {
            std::cout << verbose << std::endl;
        }
    }
}

namespace drc
{
    namespace Manipulator
    {
        RobotController::RobotController(std::shared_ptr<Manipulator::RobotData> robot_data)
        : robot_data_(robot_data), dt_(robot_data->getDt())
        {
            dof_ = robot_data_->getDof();
            Kp_joint_ = VectorXd::Constant(dof_, 400);
            Kv_joint_ = VectorXd::Constant(dof_, 40);

            link_IK_Kp_task_.clear();
            link_ID_Kp_task_.clear();
            link_ID_Kv_task_.clear();
    
            QP_mani_IK_ = std::make_unique<Manipulator::QPIK>(robot_data_, dt_, qp_solver_);
            QP_mani_ID_ = std::make_unique<Manipulator::QPID>(robot_data_, dt_, qp_solver_);

            HQP_mani_IK_ = std::make_unique<Manipulator::HQPIK>(robot_data_, dt_, qp_solver_);
            HQP_mani_ID_ = std::make_unique<Manipulator::HQPID>(robot_data_, dt_, qp_solver_);

            // record what was actually selected, which differs from the request when
            // the preferred backend was not compiled into this build
            qp_solver_ = QP_mani_IK_->solverType();
        }

        void RobotController::setQPSolver(QP::SolverType solver)
        {
            if (QP_mani_IK_)  QP_mani_IK_->setSolverType(solver);
            if (QP_mani_ID_)  QP_mani_ID_->setSolverType(solver);
            if (HQP_mani_IK_) HQP_mani_IK_->setSolverType(solver);
            if (HQP_mani_ID_) HQP_mani_ID_->setSolverType(solver);

            qp_solver_ = QP_mani_IK_ ? QP_mani_IK_->solverType() : solver;
        }

        void RobotController::setJointGain(const Eigen::Ref<const VectorXd>& Kp, const Eigen::Ref<const VectorXd>& Kv)
        {
            assert(Kp.size() == dof_ && Kv.size() == dof_);
            Kp_joint_ = Kp;
            Kv_joint_ = Kv;
        }

        void RobotController::setJointKpGain(const Eigen::Ref<const VectorXd>& Kp)
        {
            assert(Kp.size() == dof_);
            Kp_joint_ = Kp;
        }

        void RobotController::setJointKvGain(const Eigen::Ref<const VectorXd>& Kv)
        {
            assert(Kv.size() == dof_);
            Kv_joint_ = Kv;
        }

        void RobotController::setIKGain(const std::map<std::string, Vector6d>& link_Kp)
        {
            for(const auto& [link_name, Kp] :link_Kp)
            {
                if(!robot_data_->hasLinkFrame(link_name))
                {
                    std::cerr << "\033[1;31m" << "Warn: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                }
                else
                {
                    link_IK_Kp_task_[link_name] = Kp;
                }
            }
        }

        void RobotController::setIKGain(const Vector6d& Kp)
        {
            std::map<std::string, Vector6d> link_IK_Kp_task;
            for(const auto& link_name : robot_data_->getLinkFrameVector())
            {
                link_IK_Kp_task[link_name] = Kp;
            }
            setIKGain(link_IK_Kp_task);
        }

        void RobotController::setIDGain(const std::map<std::string, Vector6d>& link_Kp, const std::map<std::string, Vector6d>& link_Kv)
        {
            setIDKpGain(link_Kp);
            setIDKvGain(link_Kv);
        }

        void RobotController::setIDGain(const Vector6d& Kp, const Vector6d& Kv)
        {
            setIDKpGain(Kp);
            setIDKvGain(Kv);
        }

        void RobotController::setIDKpGain(const std::map<std::string, Vector6d>& link_Kp)
        {
            for(const auto& [link_name, Kp] :link_Kp)
            {
                if(!robot_data_->hasLinkFrame(link_name))
                {
                    std::cerr << "\033[1;31m" << "Warn: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                }
                else
                {
                    link_ID_Kp_task_[link_name] = Kp;
                }
            }
        }

        void RobotController::setIDKpGain(const Vector6d& Kp)
        {
            std::map<std::string, Vector6d> link_ID_Kp_task;
            for(const auto& link_name : robot_data_->getLinkFrameVector())
            {
                link_ID_Kp_task[link_name] = Kp;
            }
            setIDKpGain(link_ID_Kp_task);
        }

        void RobotController::setIDKvGain(const std::map<std::string, Vector6d>& link_Kv)
        {
            for(const auto& [link_name, Kv] :link_Kv)
            {
                if(!robot_data_->hasLinkFrame(link_name))
                {
                    std::cerr << "\033[1;31m" << "Warn: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                }
                else
                {
                    link_ID_Kv_task_[link_name] = Kv;
                }
            }
        }

        void RobotController::setIDKvGain(const Vector6d& Kv)
        {
            std::map<std::string, Vector6d> link_ID_Kv_task;
            for(const auto& link_name : robot_data_->getLinkFrameVector())
            {
                link_ID_Kv_task[link_name] = Kv;
            }
            setIDKvGain(link_ID_Kv_task);
        }

        void RobotController::setQPIKTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking)
        {
            QP_mani_IK_->setTrackingWeight(link_w_tracking);
        }

        void RobotController::setQPIKTrackingGain(const Vector6d& w_tracking)
        {
            QP_mani_IK_->setTrackingWeight(w_tracking);
        }

        void RobotController::setQPIKJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping)
        {
            assert(w_vel_damping.size() == dof_);
            QP_mani_IK_->setJointVelWeight(w_vel_damping);
        }

        void RobotController::setQPIKJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_acc_damping.size() == dof_);
            QP_mani_IK_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setQPIKGain(const Vector6d& w_tracking,
                                          const Eigen::Ref<const VectorXd>& w_vel_damping,
                                          const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == dof_);
            assert(w_acc_damping.size() == dof_);
            QP_mani_IK_->setWeight(w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setQPIKGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                          const Eigen::Ref<const VectorXd>& w_vel_damping,
                                          const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == dof_);
            assert(w_acc_damping.size() == dof_);
            QP_mani_IK_->setWeight(link_w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setQPIDTrackingGain(const Vector6d& w_tracking)
        {
            QP_mani_ID_->setTrackingWeight(w_tracking);
        }

        void RobotController::setQPIDTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking)
        {
            QP_mani_ID_->setTrackingWeight(link_w_tracking);
        }

        void RobotController::setQPIDJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping)
        {
            QP_mani_ID_->setJointVelWeight(w_vel_damping);
        }

        void RobotController::setQPIDJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            QP_mani_ID_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setQPIDGain(const Vector6d& w_tracking, const Eigen::Ref<const VectorXd>& w_vel_damping, const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            QP_mani_ID_->setTrackingWeight(w_tracking);
            QP_mani_ID_->setJointVelWeight(w_vel_damping);
            QP_mani_ID_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setQPIDGain(const std::map<std::string, Vector6d>& link_w_tracking, const Eigen::Ref<const VectorXd>& w_vel_damping, const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            QP_mani_ID_->setTrackingWeight(link_w_tracking);
            QP_mani_ID_->setJointVelWeight(w_vel_damping);
            QP_mani_ID_->setJointAccWeight(w_acc_damping);
        }

        VectorXd RobotController::moveJointPositionCubic(const Eigen::Ref<const VectorXd>& q_target,
                                                         const Eigen::Ref<const VectorXd>& qdot_target,
                                                         const Eigen::Ref<const VectorXd>& q_init,
                                                         const Eigen::Ref<const VectorXd>& qdot_init,
                                                         const double& current_time,
                                                         const double& init_time,
                                                         const double& duration)
        {
            const VectorXd q_desired = DyrosMath::cubicVector(current_time,
                                                              init_time,
                                                              init_time + duration,
                                                              q_init,
                                                              q_target,
                                                              qdot_init,
                                                              qdot_target);
    
            return q_desired;
        }

        VectorXd RobotController::moveJointVelocityCubic(const Eigen::Ref<const VectorXd>& q_target,
                                                         const Eigen::Ref<const VectorXd>& qdot_target,
                                                         const Eigen::Ref<const VectorXd>& q_init,
                                                         const Eigen::Ref<const VectorXd>& qdot_init,
                                                         const double& current_time,
                                                         const double& init_time,
                                                         const double& duration)
        {
            const VectorXd qdot_desired =  DyrosMath::cubicDotVector(current_time,
                                                                     init_time,
                                                                     init_time + duration,
                                                                     q_init,
                                                                     q_target,
                                                                     qdot_init,
                                                                     qdot_target);
    
            return qdot_desired;
        }

        VectorXd RobotController::moveJointTorqueStep(const Eigen::Ref<const VectorXd>& qddot_target, const bool use_mass)
        {
            if(use_mass) return robot_data_->getMassMatrix() * qddot_target + robot_data_->getGravity();
            else         return qddot_target + robot_data_->getGravity();
        }

        VectorXd RobotController::moveJointTorqueStep(const Eigen::Ref<const VectorXd>& q_target,
                                                      const Eigen::Ref<const VectorXd>& qdot_target,
                                                      const bool use_mass)
        {
            const VectorXd qddot_desired = Kp_joint_.asDiagonal() * (q_target - robot_data_->getJointPosition()) + Kv_joint_.asDiagonal() * (qdot_target - robot_data_->getJointVelocity());
            return moveJointTorqueStep(qddot_desired, use_mass);
        }
    
        VectorXd RobotController::moveJointTorqueCubic(const Eigen::Ref<const VectorXd>& q_target,
                                                       const Eigen::Ref<const VectorXd>& qdot_target,
                                                       const Eigen::Ref<const VectorXd>& q_init,
                                                       const Eigen::Ref<const VectorXd>& qdot_init,
                                                       const double& current_time,
                                                       const double& init_time,
                                                       const double& duration,
                                                       const bool use_mass)
        {
            const VectorXd q_desired = DyrosMath::cubicVector(current_time,
                                                              init_time,
                                                              init_time + duration,
                                                              q_init,
                                                              q_target,
                                                              qdot_init,
                                                              qdot_target);
    
            const VectorXd qdot_desired = DyrosMath::cubicDotVector(current_time,
                                                                    init_time,
                                                                    init_time + duration,
                                                                    q_init,
                                                                    q_target,
                                                                    qdot_init,
                                                                    qdot_target);
    
            return moveJointTorqueStep(q_desired, qdot_desired, use_mass);
        }
    
        bool RobotController::CLIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   const Eigen::Ref<const VectorXd>& null_qdot)
        {
            MatrixXd J_total;
            J_total.setZero(6*link_xdot_target.size(), dof_);

            VectorXd x_dot_target_total;
            x_dot_target_total.setZero(6*link_xdot_target.size());

            int i=0;
            for (auto &[link_name, xdot_target] : link_xdot_target)
            {
                J_total.block(6*i, 0, 6, dof_) = robot_data_->getJacobian(link_name);
                x_dot_target_total.segment(6*i, 6) = xdot_target;
                i++;
            }

            const MatrixXd J_total_pinv = DyrosMath::PinvCOD(J_total);
            const MatrixXd null_proj = MatrixXd::Identity(dof_, dof_) - J_total_pinv * J_total;

            opt_qdot.noalias() = J_total_pinv * x_dot_target_total + null_proj * null_qdot;
            return true;
        }

        bool RobotController::CLIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   const Eigen::Ref<const VectorXd>& null_qdot)
        {
            std::map<std::string, Vector6d> link_xdot_target;
            for (auto &[link_name, task_data] : link_task_data)
            {
                link_xdot_target[link_name] = task_data.xdot_desired;
            }
            return CLIK(link_xdot_target, opt_qdot, null_qdot);
        }

        bool RobotController::CLIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot)
        {
            VectorXd null_qdot = VectorXd::Zero(dof_);
            return CLIK(link_task_data, opt_qdot, null_qdot);
        }

        bool RobotController::CLIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                       const Eigen::Ref<const VectorXd>& null_qdot)
        {
            std::map<std::string, TaskSpaceData> link_task_data_result;
            for (auto &[link_name, task_data] : link_task_data)
            {
                Vector6d x_error, xdot_error;
                DyrosMath::getTaskSpaceError(task_data.x_desired, task_data.xdot_desired, robot_data_->getPose(link_name), robot_data_->getVelocity(link_name), x_error, xdot_error);

                Vector6d Kp_task; Kp_task.setOnes();
                auto iter = link_IK_Kp_task_.find(link_name);
                if(iter != link_IK_Kp_task_.end()) Kp_task = iter->second;

                link_task_data_result[link_name].xdot_desired = Kp_task.asDiagonal() * x_error + task_data.xdot_desired;
            }

            return CLIK(link_task_data_result, opt_qdot, null_qdot);
        }

        bool RobotController::CLIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot)
        {
            VectorXd null_qdot = VectorXd::Zero(dof_);
            return CLIKStep(link_task_data, opt_qdot, null_qdot);
        }

        bool RobotController::CLIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                        const Eigen::Ref<const VectorXd>& null_qdot)
        {
            return CLIKStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), opt_qdot, null_qdot);
        }

        bool RobotController::CLIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot)
        {
            VectorXd null_qdot = VectorXd::Zero(dof_);
            return CLIKCubic(link_task_data, duration, opt_qdot, null_qdot);
        }

        bool RobotController::OSF(const std::map<std::string, Vector6d>& link_xddot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque,
                                  const Eigen::Ref<const VectorXd>& null_torque)
        {
            MatrixXd J_total;
            J_total.setZero(6*link_xddot_target.size(), dof_);

            VectorXd x_ddot_target_total;
            x_ddot_target_total.setZero(6*link_xddot_target.size());

            int i=0;
            for (auto &[link_name, xddot_target] : link_xddot_target)
            {
                J_total.block(6*i, 0, 6, dof_) = robot_data_->getJacobian(link_name);
                x_ddot_target_total.segment(6*i, 6) = xddot_target;
                i++;
            }

            const MatrixXd J_total_T = J_total.transpose();
            const MatrixXd M_inv = robot_data_->getMassMatrixInv();

            const MatrixXd M_task_total = DyrosMath::PinvCOD(J_total * M_inv * J_total_T);
            const MatrixXd J_total_T_pinv = M_task_total * J_total * M_inv;
            const MatrixXd null_proj = MatrixXd::Identity(dof_, dof_) - (J_total_T * J_total_T_pinv);

            const VectorXd force_desired = M_task_total * x_ddot_target_total;

            opt_torque.noalias() = J_total_T * force_desired + null_proj * null_torque + robot_data_->getGravity();
            return true;
        }

        bool RobotController::OSF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque,
                                  const Eigen::Ref<const VectorXd>& null_torque)
        {
            std::map<std::string, Vector6d> link_xddot_target;
            for (auto &[link_name, task_data] : link_task_data)
            {
                link_xddot_target[link_name] = task_data.xddot_desired;
            }

            return OSF(link_xddot_target, opt_torque, null_torque);
        }

        bool RobotController::OSF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque)
        {
            VectorXd null_torque = VectorXd::Zero(dof_);
            return OSF(link_task_data, opt_torque, null_torque);
        }

        bool RobotController::OSFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque,
                                      const Eigen::Ref<const VectorXd>& null_torque)
        {
            std::map<std::string, TaskSpaceData> link_task_data_result;
            for (auto &[link_name, task_data] : link_task_data)
            {
                Vector6d x_error, xdot_error;
                DyrosMath::getTaskSpaceError(task_data.x_desired, task_data.xdot_desired, robot_data_->getPose(link_name), robot_data_->getVelocity(link_name), x_error, xdot_error);

                Vector6d Kp_task; Kp_task.setOnes();
                Vector6d Kv_task; Kv_task.setOnes();
                auto iter_kp = link_ID_Kp_task_.find(link_name);
                if(iter_kp != link_ID_Kp_task_.end()) Kp_task = iter_kp->second;
                auto iter_kv = link_ID_Kv_task_.find(link_name);
                if(iter_kv != link_ID_Kv_task_.end()) Kv_task = iter_kv->second;

                link_task_data_result[link_name].xddot_desired = Kp_task.asDiagonal() * x_error + Kv_task.asDiagonal() * xdot_error + task_data.xddot_desired;
            }
            return OSF(link_task_data_result, opt_torque, null_torque);
        }

        bool RobotController::OSFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque)
        {
            VectorXd null_torque = VectorXd::Zero(dof_);
            return OSFStep(link_task_data, opt_torque, null_torque);
        }

        bool RobotController::OSFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque,
                                       const Eigen::Ref<const VectorXd>& null_torque)
        {
            return OSFStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), opt_torque, null_torque);
        }

        bool RobotController::OSFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque)
        {
            VectorXd null_torque = VectorXd::Zero(dof_);
            return OSFCubic(link_task_data, duration, opt_torque, null_torque);
        }

        // ── Core implementation (all overloads delegate here) ──────────────────
        bool RobotController::QPIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   std::string& time_verbose)
        {
            time_verbose.clear();
            if(opt_qdot.size() != dof_)
            {
                std::cerr << "Size of opt_qdot(" << opt_qdot.size() << ") is not same as dof_(" << dof_ << ")" << std::endl;
                return false;
            }
            opt_qdot.setZero();

            QP_mani_IK_->setDesiredTaskVel(link_xdot_target);
            QP::TimeDuration time_duration;
            const bool qp_success = QP_mani_IK_->getOptJointVel(opt_qdot, time_duration);
            if(!qp_success)
            {
                opt_qdot.setZero();
            }

            time_verbose = formatQPTimeInfo("QPIK", time_duration);
            return qp_success;
        }

        bool RobotController::QPIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIK(link_xdot_target, opt_qdot, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── QPIK (TaskSpaceData) ────────────────────────────────────────────────
        bool RobotController::QPIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   std::string& time_verbose)
        {
            std::map<std::string, Vector6d> link_xdot_target;
            for (auto &[link_name, task_data] : link_task_data)
                link_xdot_target[link_name] = task_data.xdot_desired;
            return QPIK(link_xdot_target, opt_qdot, time_verbose);
        }

        bool RobotController::QPIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIK(link_task_data, opt_qdot, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── QPIKStep ────────────────────────────────────────────────────────────
        bool RobotController::QPIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                       std::string& time_verbose)
        {
            std::map<std::string, TaskSpaceData> link_task_data_result;
            for (auto &[link_name, task_data] : link_task_data)
            {
                Vector6d x_error, xdot_error;
                DyrosMath::getTaskSpaceError(task_data.x_desired, task_data.xdot_desired, robot_data_->getPose(link_name), robot_data_->getVelocity(link_name), x_error, xdot_error);

                Vector6d Kp_task; Kp_task.setOnes();
                auto iter = link_IK_Kp_task_.find(link_name);
                if(iter != link_IK_Kp_task_.end()) Kp_task = iter->second;

                link_task_data_result[link_name].xdot_desired = Kp_task.asDiagonal() * x_error + task_data.xdot_desired;
            }
            return QPIK(link_task_data_result, opt_qdot, time_verbose);
        }

        bool RobotController::QPIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                       const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIKStep(link_task_data, opt_qdot, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── QPIKCubic ───────────────────────────────────────────────────────────
        bool RobotController::QPIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                        std::string& time_verbose)
        {
            return QPIKStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), opt_qdot, time_verbose);
        }

        bool RobotController::QPIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIKCubic(link_task_data, duration, opt_qdot, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::QPID(const std::map<std::string, Vector6d>& link_xddot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque,
                                   std::string& time_verbose)
        {
            time_verbose.clear();
            if(opt_torque.size() != dof_)
            {
                std::cerr << "Size of opt_torque(" << opt_torque.size() << ") is not same as dof_(" << dof_ << ")" << std::endl;
                return false;
            }
            prepareControlState();
            QP_mani_ID_->setDesiredTaskAcc(link_xddot_target);
            VectorXd opt_qddot = VectorXd::Zero(dof_);
            opt_torque.setZero();
            QP::TimeDuration time_duration;
            const bool qp_success = QP_mani_ID_->getOptJoint(opt_qddot, opt_torque, time_duration);
            if(!qp_success)
            {
                opt_torque = robot_data_->getGravity();
            }
            time_verbose = formatQPTimeInfo("QPID", time_duration);
            return qp_success;
        }

        bool RobotController::QPID(const std::map<std::string, Vector6d>& link_xddot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque,
                                   const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPID(link_xddot_target, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::QPID(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque,
                                   std::string& time_verbose)
        {
            std::map<std::string, Vector6d> link_xddot_target;
            for (auto &[link_name, task_data] : link_task_data)
            {
                link_xddot_target[link_name] = task_data.xddot_desired;
            }
            return QPID(link_xddot_target, opt_torque, time_verbose);
        }

        bool RobotController::QPID(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque,
                                   const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPID(link_task_data, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::QPIDStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque,
                                       std::string& time_verbose)
        {
            prepareControlState();   // the task error at the state QPID acts on
            std::map<std::string, TaskSpaceData> link_task_data_result;
            for (auto &[link_name, task_data] : link_task_data)
            {
                Vector6d x_error, xdot_error;
                DyrosMath::getTaskSpaceError(task_data.x_desired, task_data.xdot_desired, robot_data_->getPose(link_name), robot_data_->getVelocity(link_name), x_error, xdot_error);

                Vector6d Kp_task; Kp_task.setOnes();
                Vector6d Kv_task; Kv_task.setOnes();
                auto iter_kp = link_ID_Kp_task_.find(link_name);
                if(iter_kp != link_ID_Kp_task_.end()) Kp_task = iter_kp->second;
                auto iter_kv = link_ID_Kv_task_.find(link_name);
                if(iter_kv != link_ID_Kv_task_.end()) Kv_task = iter_kv->second;

                link_task_data_result[link_name].xddot_desired = Kp_task.asDiagonal() * x_error + Kv_task.asDiagonal() * xdot_error + task_data.xddot_desired;
            }
            return QPID(link_task_data_result, opt_torque, time_verbose);
        }

        bool RobotController::QPIDStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque,
                                       const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIDStep(link_task_data, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::QPIDCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque,
                                        std::string& time_verbose)
        {
            return QPIDStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), opt_torque, time_verbose);
        }

        bool RobotController::QPIDCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIDCubic(link_task_data, duration, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        void RobotController::resetQPID()
        {
            QP_mani_ID_->reset();
        }

        // ── HQPIK/HQPID gain setters ────────────────────────────────────────────
        void RobotController::setHQPIKTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking)
        {
            HQP_mani_IK_->setTrackingWeight(link_w_tracking);
        }

        void RobotController::setHQPIKTrackingGain(const Vector6d& w_tracking)
        {
            HQP_mani_IK_->setTrackingWeight(w_tracking);
        }

        void RobotController::setHQPIKJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping)
        {
            assert(w_vel_damping.size() == dof_);
            HQP_mani_IK_->setJointVelWeight(w_vel_damping);
        }

        void RobotController::setHQPIKJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_acc_damping.size() == dof_);
            HQP_mani_IK_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setHQPIKGain(const Vector6d& w_tracking,
                                            const Eigen::Ref<const VectorXd>& w_vel_damping,
                                            const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == dof_);
            assert(w_acc_damping.size() == dof_);
            HQP_mani_IK_->setWeight(w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setHQPIKGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                            const Eigen::Ref<const VectorXd>& w_vel_damping,
                                            const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == dof_);
            assert(w_acc_damping.size() == dof_);
            HQP_mani_IK_->setWeight(link_w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setHQPIDTrackingGain(const Vector6d& w_tracking)
        {
            HQP_mani_ID_->setTrackingWeight(w_tracking);
        }

        void RobotController::setHQPIDTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking)
        {
            HQP_mani_ID_->setTrackingWeight(link_w_tracking);
        }

        void RobotController::setHQPIDJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping)
        {
            HQP_mani_ID_->setJointVelWeight(w_vel_damping);
        }

        void RobotController::setHQPIDJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            HQP_mani_ID_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setHQPIDGain(const Vector6d& w_tracking, const Eigen::Ref<const VectorXd>& w_vel_damping, const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            HQP_mani_ID_->setTrackingWeight(w_tracking);
            HQP_mani_ID_->setJointVelWeight(w_vel_damping);
            HQP_mani_ID_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setHQPIDGain(const std::map<std::string, Vector6d>& link_w_tracking, const Eigen::Ref<const VectorXd>& w_vel_damping, const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            HQP_mani_ID_->setTrackingWeight(link_w_tracking);
            HQP_mani_ID_->setJointVelWeight(w_vel_damping);
            HQP_mani_ID_->setJointAccWeight(w_acc_damping);
        }

        // ── HQPIK core ──────────────────────────────────────────────────────────
        bool RobotController::HQPIK(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                    std::string& time_verbose)
        {
            time_verbose.clear();
            if(opt_qdot.size() != dof_)
            {
                std::cerr << "Size of opt_qdot(" << opt_qdot.size() << ") is not same as dof_(" << dof_ << ")" << std::endl;
                return false;
            }
            opt_qdot.setZero();

            HQP_mani_IK_->setDesiredTaskVel(task_hierarchy);
            QP::TimeDuration time_duration;
            const bool qp_success = HQP_mani_IK_->getOptJointVel(opt_qdot, time_duration);
            if(!qp_success)
            {
                opt_qdot.setZero();
            }

            time_verbose = formatQPTimeInfo("HQPIK", time_duration);
            return qp_success;
        }

        bool RobotController::HQPIK(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                    const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIK(task_hierarchy, opt_qdot, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIK (TaskSpaceData) ────────────────────────────────────────────────
        bool RobotController::HQPIK(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                    std::string& time_verbose)
        {
            std::vector<std::map<std::string, Vector6d>> hierarchy_xdot;
            for (const auto& level : task_hierarchy)
            {
                std::map<std::string, Vector6d> level_xdot;
                for (const auto& [link_name, task_data] : level)
                    level_xdot[link_name] = task_data.xdot_desired;
                hierarchy_xdot.push_back(std::move(level_xdot));
            }
            return HQPIK(hierarchy_xdot, opt_qdot, time_verbose);
        }

        bool RobotController::HQPIK(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                    const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIK(task_hierarchy, opt_qdot, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIKStep ────────────────────────────────────────────────────────────
        bool RobotController::HQPIKStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                        std::string& time_verbose)
        {
            std::vector<std::map<std::string, TaskSpaceData>> hierarchy_result;
            for (const auto& level : task_hierarchy)
            {
                std::map<std::string, TaskSpaceData> level_result;
                for (const auto& [link_name, task_data] : level)
                {
                    Vector6d x_error, xdot_error;
                    DyrosMath::getTaskSpaceError(task_data.x_desired, task_data.xdot_desired, robot_data_->getPose(link_name), robot_data_->getVelocity(link_name), x_error, xdot_error);

                    Vector6d Kp_task; Kp_task.setOnes();
                    auto iter = link_IK_Kp_task_.find(link_name);
                    if(iter != link_IK_Kp_task_.end()) Kp_task = iter->second;

                    level_result[link_name].xdot_desired = Kp_task.asDiagonal() * x_error + task_data.xdot_desired;
                }
                hierarchy_result.push_back(std::move(level_result));
            }
            return HQPIK(hierarchy_result, opt_qdot, time_verbose);
        }

        bool RobotController::HQPIKStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIKStep(task_hierarchy, opt_qdot, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIKCubic ───────────────────────────────────────────────────────────
        bool RobotController::HQPIKCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                         const double& duration,
                                         Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                         std::string& time_verbose)
        {
            std::vector<std::map<std::string, TaskSpaceData>> hierarchy_result;
            for (const auto& level : task_hierarchy) hierarchy_result.push_back(DyrosMath::getTaskSpaceCubic(level, duration));
            return HQPIKStep(hierarchy_result, opt_qdot, time_verbose);
        }

        bool RobotController::HQPIKCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                         const double& duration,
                                         Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                         const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIKCubic(task_hierarchy, duration, opt_qdot, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPID core ──────────────────────────────────────────────────────────
        bool RobotController::HQPID(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_torque,
                                    std::string& time_verbose)
        {
            time_verbose.clear();
            if(opt_torque.size() != dof_)
            {
                std::cerr << "Size of opt_torque(" << opt_torque.size() << ") is not same as dof_(" << dof_ << ")" << std::endl;
                return false;
            }
            HQP_mani_ID_->setDesiredTaskAcc(task_hierarchy);
            VectorXd opt_qddot = VectorXd::Zero(dof_);
            opt_torque.setZero();
            QP::TimeDuration time_duration;
            const bool qp_success = HQP_mani_ID_->getOptJoint(opt_qddot, opt_torque, time_duration);
            if(!qp_success)
            {
                opt_torque = robot_data_->getGravity();
            }
            time_verbose = formatQPTimeInfo("HQPID", time_duration);
            return qp_success;
        }

        bool RobotController::HQPID(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_torque,
                                    const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPID(task_hierarchy, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPID (TaskSpaceData) ────────────────────────────────────────────────
        bool RobotController::HQPID(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_torque,
                                    std::string& time_verbose)
        {
            std::vector<std::map<std::string, Vector6d>> hierarchy_xddot;
            for (const auto& level : task_hierarchy)
            {
                std::map<std::string, Vector6d> level_xddot;
                for (const auto& [link_name, task_data] : level)
                    level_xddot[link_name] = task_data.xddot_desired;
                hierarchy_xddot.push_back(std::move(level_xddot));
            }
            return HQPID(hierarchy_xddot, opt_torque, time_verbose);
        }

        bool RobotController::HQPID(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_torque,
                                    const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPID(task_hierarchy, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIDStep ────────────────────────────────────────────────────────────
        bool RobotController::HQPIDStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque,
                                        std::string& time_verbose)
        {
            std::vector<std::map<std::string, TaskSpaceData>> hierarchy_result;
            for (const auto& level : task_hierarchy)
            {
                std::map<std::string, TaskSpaceData> level_result;
                for (const auto& [link_name, task_data] : level)
                {
                    Vector6d x_error, xdot_error;
                    DyrosMath::getTaskSpaceError(task_data.x_desired, task_data.xdot_desired, robot_data_->getPose(link_name), robot_data_->getVelocity(link_name), x_error, xdot_error);

                    Vector6d Kp_task; Kp_task.setOnes();
                    Vector6d Kv_task; Kv_task.setOnes();
                    auto iter_kp = link_ID_Kp_task_.find(link_name);
                    if(iter_kp != link_ID_Kp_task_.end()) Kp_task = iter_kp->second;
                    auto iter_kv = link_ID_Kv_task_.find(link_name);
                    if(iter_kv != link_ID_Kv_task_.end()) Kv_task = iter_kv->second;

                    level_result[link_name].xddot_desired = Kp_task.asDiagonal() * x_error + Kv_task.asDiagonal() * xdot_error + task_data.xddot_desired;
                }
                hierarchy_result.push_back(std::move(level_result));
            }
            return HQPID(hierarchy_result, opt_torque, time_verbose);
        }

        bool RobotController::HQPIDStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIDStep(task_hierarchy, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIDCubic ───────────────────────────────────────────────────────────
        bool RobotController::HQPIDCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                         const double& duration,
                                         Eigen::Ref<Eigen::VectorXd> opt_torque,
                                         std::string& time_verbose)
        {
            std::vector<std::map<std::string, TaskSpaceData>> hierarchy_result;
            for (const auto& level : task_hierarchy) hierarchy_result.push_back(DyrosMath::getTaskSpaceCubic(level, duration));
            return HQPIDStep(hierarchy_result, opt_torque, time_verbose);
        }

        bool RobotController::HQPIDCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                         const double& duration,
                                         Eigen::Ref<Eigen::VectorXd> opt_torque,
                                         const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIDCubic(task_hierarchy, duration, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ================================ Backup CBF ================================
        void RobotController::setBackupCBFParam(const BackupCBFParam& param)
        {
            auto backup_cbf = std::make_unique<Manipulator::BackupCBF>(robot_data_, dt_);
            backup_cbf->setParam(param);
            if(backup_cbf_w_vel_damping_.size() > 0) backup_cbf->setWeight(backup_cbf_w_tracking_, backup_cbf_w_vel_damping_, backup_cbf_w_acc_damping_);
            backup_cbf->setThread(backup_cbf_cpu_, backup_cbf_realtime_);
            backup_cbf_ = std::move(backup_cbf); // the previous one stays if the parameters cannot be set
        }

        BackupCBFParam RobotController::calibrateBackupCBFParam(const BackupCBFParam& param)
        {
            return Manipulator::BackupCBF(robot_data_, dt_).calibrate(param);
        }

        void RobotController::setBackupCBFGain(const Vector6d& w_tracking,
                                               const Eigen::Ref<const VectorXd>& w_vel_damping,
                                               const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            std::map<std::string, Vector6d> link_w_tracking;
            for(const auto& link_name : robot_data_->getLinkFrameVector()) link_w_tracking[link_name] = w_tracking;
            setBackupCBFGain(link_w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setBackupCBFGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                               const Eigen::Ref<const VectorXd>& w_vel_damping,
                                               const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            backup_cbf_w_tracking_ = link_w_tracking;
            backup_cbf_w_vel_damping_ = w_vel_damping;
            backup_cbf_w_acc_damping_ = w_acc_damping;
            if(backup_cbf_) backup_cbf_->setWeight(link_w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setBackupCBFThread(const int cpu, const bool realtime)
        {
            backup_cbf_cpu_ = cpu;
            backup_cbf_realtime_ = realtime;
            if(backup_cbf_) backup_cbf_->setThread(cpu, realtime);
        }

        bool RobotController::BackupCBF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const BackupCBFType type,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque,
                                        std::string& time_verbose)
        {
            time_verbose.clear();
            if(opt_torque.size() != dof_)
            {
                std::cerr << "Size of opt_torque(" << opt_torque.size() << ") is not same as dof_(" << dof_ << ")" << std::endl;
                return false;
            }
            if(!backup_cbf_) throw std::logic_error("RobotController: the backup CBF is not set up; call setBackupCBFParam first");
            prepareControlState();

            std::map<std::string, Vector6d> link_xddot_target;
            for (auto &[link_name, task_data] : link_task_data) link_xddot_target[link_name] = task_data.xddot_desired;

            VectorXd opt_qddot = VectorXd::Zero(dof_);
            backup_cbf_->setDesiredTaskAcc(link_xddot_target);
            const bool qp_success = backup_cbf_->getOptJoint(type, link_task_data.empty() ? 0.0 : link_task_data.begin()->second.current_time, opt_qddot, opt_torque);

            const BackupCBFInfo info = backup_cbf_->getInfo();
            std::ostringstream oss;
            oss << "============ BackupCBF Time Information ==============\n";
            oss << "Duration for the control update [ms]: " << info.C_c * 1000 << "\n";
            oss << "Duration for the last rollout [ms]  : " << info.C_r * 1000 << "\n";
            oss << "=================================================";
            time_verbose = oss.str();
            return qp_success;
        }

        bool RobotController::BackupCBF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const BackupCBFType type,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = BackupCBF(link_task_data, type, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::BackupCBFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const BackupCBFType type,
                                            Eigen::Ref<Eigen::VectorXd> opt_torque,
                                            std::string& time_verbose)
        {
            prepareControlState();   // the task error at the state the update acts on
            std::map<std::string, TaskSpaceData> link_task_data_result;
            for (auto &[link_name, task_data] : link_task_data)
            {
                Vector6d x_error, xdot_error;
                DyrosMath::getTaskSpaceError(task_data.x_desired, task_data.xdot_desired, robot_data_->getPose(link_name), robot_data_->getVelocity(link_name), x_error, xdot_error);

                Vector6d Kp_task; Kp_task.setOnes();
                Vector6d Kv_task; Kv_task.setOnes();
                auto iter_kp = link_ID_Kp_task_.find(link_name);
                if(iter_kp != link_ID_Kp_task_.end()) Kp_task = iter_kp->second;
                auto iter_kv = link_ID_Kv_task_.find(link_name);
                if(iter_kv != link_ID_Kv_task_.end()) Kv_task = iter_kv->second;

                link_task_data_result[link_name].xddot_desired = Kp_task.asDiagonal() * x_error + Kv_task.asDiagonal() * xdot_error + task_data.xddot_desired;
                link_task_data_result[link_name].current_time = task_data.current_time;
            }
            return BackupCBF(link_task_data_result, type, opt_torque, time_verbose);
        }

        bool RobotController::BackupCBFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const BackupCBFType type,
                                            Eigen::Ref<Eigen::VectorXd> opt_torque,
                                            const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = BackupCBFStep(link_task_data, type, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::BackupCBFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                             const double& duration,
                                             const BackupCBFType type,
                                             Eigen::Ref<Eigen::VectorXd> opt_torque,
                                             std::string& time_verbose)
        {
            return BackupCBFStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), type, opt_torque, time_verbose);
        }

        bool RobotController::BackupCBFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                             const double& duration,
                                             const BackupCBFType type,
                                             Eigen::Ref<Eigen::VectorXd> opt_torque,
                                             const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = BackupCBFCubic(link_task_data, duration, type, opt_torque, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        BackupCBFInfo RobotController::getBackupCBFInfo() const
        {
            if(!backup_cbf_) throw std::logic_error("RobotController: the backup CBF is not set up; call setBackupCBFParam first");
            return backup_cbf_->getInfo();
        }

        void RobotController::resetBackupCBFInfo()
        {
            if(backup_cbf_) backup_cbf_->resetInfo();
        }

        void RobotController::resetBackupCBF()
        {
            if(backup_cbf_) backup_cbf_->reset();
        }

        void RobotController::prepareControlState()
        {
            // updateState wrote the measured state unless the state is still the one written here. After a step of the
            // compensator the state is replaced by its nominal state, which QPID and the backup CBF act on.
            if(!nric_ || (robot_data_->getJointPosition() == control_q_ && robot_data_->getJointVelocity() == control_qdot_)) return;
            measured_q_ = robot_data_->getJointPosition();
            measured_qdot_ = robot_data_->getJointVelocity();
            measured_torque_limit_ = robot_data_->getJointEffortLimit();
            if(nric_stepped_) robot_data_->updateState(nric_->nominalPosition(), nric_->nominalVelocity());
            nric_stepped_ = false;
            control_q_ = robot_data_->getJointPosition();
            control_qdot_ = robot_data_->getJointVelocity();
        }

        void RobotController::setNRICParam(const NRICParam& param)
        {
            nric_ = std::make_unique<Manipulator::NRIC>(robot_data_, dt_, param);
            nric_stepped_ = false;
            control_q_ = control_qdot_ = VectorXd::Constant(dof_, std::nan("")); // none yet
        }

        void RobotController::resetNRIC()
        {
            if(!nric_) throw std::logic_error("RobotController::resetNRIC: call setNRICParam first");
            prepareControlState();
            nric_->reset(measured_q_, measured_qdot_);
            // this cycle acts on the measured state, which the reset made the nominal state
            robot_data_->updateState(measured_q_, measured_qdot_);
            nric_stepped_ = false;
            control_q_ = measured_q_;
            control_qdot_ = measured_qdot_;
        }

        void RobotController::NRIC(const Eigen::Ref<const VectorXd>& tau_n, Eigen::Ref<Eigen::VectorXd> tau_out)
        {
            if(!nric_) throw std::logic_error("RobotController::NRIC: call setNRICParam first");
            if(tau_n.size() != dof_ || tau_out.size() != dof_)
                throw std::invalid_argument("RobotController::NRIC: sizes differ from dof");
            prepareControlState();
            // the nominal model's dynamics over the next step, at the state of this cycle
            nric_->setNominalDynamics(robot_data_->getMassMatrix(), robot_data_->getNonlinearEffects(), robot_data_->getJointEffortLimit());
            tau_out = nric_->step(tau_n, measured_q_, measured_qdot_, measured_torque_limit_);
            nric_stepped_ = true;
        }

        const VectorXd& RobotController::getNRICNominalPosition() const
        {
            if(!nric_) throw std::logic_error("RobotController: call setNRICParam first");
            return nric_->nominalPosition();
        }

        const VectorXd& RobotController::getNRICNominalVelocity() const
        {
            if(!nric_) throw std::logic_error("RobotController: call setNRICParam first");
            return nric_->nominalVelocity();
        }

    } // namespace Manipulator
} // namespace drc
