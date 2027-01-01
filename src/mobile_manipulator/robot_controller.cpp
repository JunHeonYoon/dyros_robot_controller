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

#include "dyros_robot_controller/mobile_manipulator/robot_controller.h"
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
    namespace MobileManipulator
    {
        RobotController::RobotController(std::shared_ptr<MobileManipulator::RobotData> robot_data)
        : Mobile::RobotController(std::static_pointer_cast<Mobile::RobotData>(robot_data))
        , mani_ctrl_(std::make_shared<Manipulator::RobotController>(
              std::shared_ptr<Manipulator::RobotData>(robot_data, &robot_data->mani)))
        , moma(*this)
        , mani(*mani_ctrl_)
        , mobi(static_cast<Mobile::RobotController&>(*this))
        , dt_(robot_data->getDt())
        , robot_data_(std::move(robot_data))
        {
            dof_ = robot_data_->getDof();
            mani_dof_ = robot_data_->getManipulatorDof();
            mobi_dof_ = robot_data_->getMobileDof();
            actuator_dof_ = mani_dof_ + mobi_dof_;
            Kp_mani_joint_ = VectorXd::Constant(mani_dof_, 400);
            Kv_mani_joint_ = VectorXd::Constant(mani_dof_, 40);

            link_IK_Kp_task_.clear();
            link_ID_Kp_task_.clear();
            link_ID_Kv_task_.clear();

            QP_moma_IK_ = std::make_unique<MobileManipulator::QPIK>(robot_data_, dt_, qp_solver_);
            QP_moma_ID_ = std::make_unique<MobileManipulator::QPID>(robot_data_, dt_, qp_solver_);
            HQP_moma_IK_ = std::make_unique<MobileManipulator::HQPIK>(robot_data_, dt_, qp_solver_);
            HQP_moma_ID_ = std::make_unique<MobileManipulator::HQPID>(robot_data_, dt_, qp_solver_);

            // record what was actually selected, which differs from the request when
            // the preferred backend was not compiled into this build
            qp_solver_ = QP_moma_IK_->solverType();
        }

        void RobotController::setQPSolver(QP::SolverType solver)
        {
            if (QP_moma_IK_)  QP_moma_IK_->setSolverType(solver);
            if (QP_moma_ID_)  QP_moma_ID_->setSolverType(solver);
            if (HQP_moma_IK_) HQP_moma_IK_->setSolverType(solver);
            if (HQP_moma_ID_) HQP_moma_ID_->setSolverType(solver);

            // keep the arm-only controller exposed as `mani` on the same backend
            if (mani_ctrl_) mani_ctrl_->setQPSolver(solver);

            qp_solver_ = QP_moma_IK_ ? QP_moma_IK_->solverType() : solver;
        }

        void RobotController::setManipulatorJointGain(const Eigen::Ref<const VectorXd>& Kp, const Eigen::Ref<const VectorXd>& Kv)
        {
            assert(Kp.size() == mani_dof_ && Kv.size() == mani_dof_);
            Kp_mani_joint_ = Kp;
            Kv_mani_joint_ = Kv;
        }

        void RobotController::setManipulatorJointKpGain(const Eigen::Ref<const VectorXd>& Kp)
        {
            assert(Kp.size() == mani_dof_);
            Kp_mani_joint_ = Kp;
        }

        void RobotController::setManipulatorJointKvGain(const Eigen::Ref<const VectorXd>& Kv)
        {
            assert(Kv.size() == mani_dof_);
            Kv_mani_joint_ = Kv;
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

        void RobotController::setIDGain(const std::map<std::string, Vector6d>& link_Kp,
                                        const std::map<std::string, Vector6d>& link_Kv)
        {
            setIDKpGain(link_Kp);
            setIDKvGain(link_Kv);
        }

        void RobotController::setIDGain(const Vector6d& Kp,
                                        const Vector6d& Kv)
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
            QP_moma_IK_->setTrackingWeight(link_w_tracking);
        }

        void RobotController::setQPIKTrackingGain(const Vector6d& w_tracking)
        {
            QP_moma_IK_->setTrackingWeight(w_tracking);
        }

        void RobotController::setQPIKJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            QP_moma_IK_->setJointVelWeight(w_vel_damping);
        }

        void RobotController::setQPIKJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_acc_damping.size() == mani_dof_ + 3);
            QP_moma_IK_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setQPIKGain(const Vector6d& w_tracking,
                                         const Eigen::Ref<const VectorXd>& w_vel_damping,
                                         const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            assert(w_acc_damping.size() == mani_dof_ + 3);
            QP_moma_IK_->setWeight(w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setQPIKGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                         const Eigen::Ref<const VectorXd>& w_vel_damping,
                                         const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            assert(w_acc_damping.size() == mani_dof_ + 3);
            QP_moma_IK_->setWeight(link_w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setQPIDTrackingGain(const Vector6d& w_tracking)
        {
            QP_moma_ID_->setTrackingWeight(w_tracking);
        }

        void RobotController::setQPIDTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking)
        {
            QP_moma_ID_->setTrackingWeight(link_w_tracking);
        }

        void RobotController::setQPIDJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            QP_moma_ID_->setJointVelWeight(w_vel_damping);
        }

        void RobotController::setQPIDJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_acc_damping.size() == mani_dof_ + 3);
            QP_moma_ID_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setQPIDGain(const Vector6d& w_tracking,
                                          const Eigen::Ref<const VectorXd>& w_vel_damping,
                                          const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            assert(w_acc_damping.size() == mani_dof_ + 3);
            QP_moma_ID_->setWeight(w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setQPIDGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                          const Eigen::Ref<const VectorXd>& w_vel_damping,
                                          const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            assert(w_acc_damping.size() == mani_dof_ + 3);
            QP_moma_ID_->setWeight(link_w_tracking, w_vel_damping, w_acc_damping);
        }

        VectorXd RobotController::computeMobileWheelVel(const Vector3d& base_vel)
        {
            return Mobile::RobotController::computeWheelVel(base_vel);
        }

        MatrixXd RobotController::computeMobileIKJacobian()
        {
            return Mobile::RobotController::computeIKJacobian();
        }

        VectorXd RobotController::MobileVelocityCommand(const Vector3d& desired_base_vel)
        {
            return Mobile::RobotController::VelocityCommand(desired_base_vel);
        }

        VectorXd RobotController::moveManipulatorJointPositionCubic(const Eigen::Ref<const VectorXd>& q_mani_target,
                                                                    const Eigen::Ref<const VectorXd>& qdot_mani_target,
                                                                    const Eigen::Ref<const VectorXd>& q_mani_init,
                                                                    const Eigen::Ref<const VectorXd>& qdot_mani_init,
                                                                    const double& current_time,
                                                                    const double& init_time,
                                                                    const double& duration)
        {
            assert(q_mani_target.size() == mani_dof_ &&
                   qdot_mani_target.size() == mani_dof_ &&
                   q_mani_init.size() == mani_dof_ &&
                   qdot_mani_init.size() == mani_dof_);

            const VectorXd q_mani_desired =  DyrosMath::cubicVector(current_time,
                                                                    init_time,
                                                                    init_time + duration,
                                                                    q_mani_init,
                                                                    q_mani_target,
                                                                    qdot_mani_init,
                                                                    qdot_mani_target);
            return q_mani_desired;
        }

        VectorXd RobotController::moveManipulatorJointVelocityCubic(const Eigen::Ref<const VectorXd>& q_mani_target,
                                                                    const Eigen::Ref<const VectorXd>& qdot_mani_target,
                                                                    const Eigen::Ref<const VectorXd>& q_mani_init,
                                                                    const Eigen::Ref<const VectorXd>& qdot_mani_init,
                                                                    const double& current_time,
                                                                    const double& init_time,
                                                                    const double& duration)
        {
            assert(q_mani_target.size() == mani_dof_ &&
                   qdot_mani_target.size() == mani_dof_ &&
                   q_mani_init.size() == mani_dof_ &&
                   qdot_mani_init.size() == mani_dof_);

            const VectorXd qdot_mani_desired =  DyrosMath::cubicDotVector(current_time,
                                                                          init_time,
                                                                          init_time + duration,
                                                                          q_mani_init,
                                                                          q_mani_target,
                                                                          qdot_mani_init,
                                                                          qdot_mani_target);
            return qdot_mani_desired;
        }

        VectorXd RobotController::moveManipulatorJointTorqueStep(const Eigen::Ref<const VectorXd>& qddot_mani_target, const bool use_mass)
        {
            assert(qddot_mani_target.size() == mani_dof_);
            const MatrixXd M_mani = robot_data_->getMassMatrix().block(robot_data_->getJointIndex().mani_start,robot_data_->getJointIndex().mani_start,mani_dof_,mani_dof_);
            const MatrixXd g_mani = robot_data_->getGravity().segment(robot_data_->getJointIndex().mani_start,mani_dof_);
            if(use_mass) return M_mani * qddot_mani_target + g_mani;
            else         return qddot_mani_target + g_mani;
        }

        VectorXd RobotController::moveManipulatorJointTorqueStep(const Eigen::Ref<const VectorXd>& q_mani_target,
                                                                 const Eigen::Ref<const VectorXd>& qdot_mani_target,
                                                                 const bool use_mass)
        {
            const VectorXd q_mani = robot_data_->getJointPosition().segment(robot_data_->getJointIndex().mani_start,mani_dof_);
            const VectorXd qdot_mani = robot_data_->getJointVelocity().segment(robot_data_->getJointIndex().mani_start,mani_dof_);
            const VectorXd qddot_mani_desired = Kp_mani_joint_.asDiagonal() * (q_mani_target - q_mani) + Kv_mani_joint_.asDiagonal() * (qdot_mani_target - qdot_mani);
            return moveManipulatorJointTorqueStep(qddot_mani_desired, use_mass);
        }

        VectorXd RobotController::moveManipulatorJointTorqueCubic(const Eigen::Ref<const VectorXd>& q_mani_target,
                                                                  const Eigen::Ref<const VectorXd>& qdot_mani_target,
                                                                  const Eigen::Ref<const VectorXd>& q_mani_init,
                                                                  const Eigen::Ref<const VectorXd>& qdot_mani_init,
                                                                  const double& current_time,
                                                                  const double& init_time,
                                                                  const double& duration,
                                                                  const bool use_mass)
        {
            const VectorXd q_mani_desired =  DyrosMath::cubicVector(current_time,
                                                                    init_time,
                                                                    init_time + duration,
                                                                    q_mani_init,
                                                                    q_mani_target,
                                                                    qdot_mani_init,
                                                                    qdot_mani_target);

            const VectorXd qdot_mani_desired =  DyrosMath::cubicDotVector(current_time,
                                                                          init_time,
                                                                          init_time + duration,
                                                                          q_mani_init,
                                                                          q_mani_target,
                                                                          qdot_mani_init,
                                                                          qdot_mani_target);

            return moveManipulatorJointTorqueStep(q_mani_desired, qdot_mani_desired, use_mass);
        }

        bool RobotController::CLIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   const Eigen::Ref<const VectorXd>& null_qdot)
        {
            if(opt_qdot_mobile.size() != mobi_dof_ || opt_qdot_manipulator.size() != mani_dof_)
            {
                std::cerr << "Size of opt_qdot_mobile(" << opt_qdot_mobile.size() << ") or opt_qdot_manipulator(" << opt_qdot_manipulator.size()
                          << ") are not same as mobi_dof_(" << mobi_dof_ << ") and mani_dof_(" << mani_dof_ << ")" << std::endl;
                return false;
            }

            const ActuatorIndex actuator_idx = robot_data_->getActuatorIndex();

            VectorXd null_qdot_actuated = VectorXd::Zero(actuator_dof_);
            if(null_qdot.size() == actuator_dof_)  null_qdot_actuated = null_qdot;
            else if(null_qdot.size() == mobi_dof_) null_qdot_actuated.segment(actuator_idx.mobi_start, mobi_dof_) = null_qdot;
            else if(null_qdot.size() == mani_dof_) null_qdot_actuated.segment(actuator_idx.mani_start, mani_dof_) = null_qdot;
            else
            {
                std::cerr << "Size of null_qdot(" << null_qdot.size() << ") is not same as mobi_dof_(" << mobi_dof_
                          << "), mani_dof_(" << mani_dof_ << "), or actuator_dof_(" << actuator_dof_
                          << ")." << std::endl;
                return false;
            }

            MatrixXd J_total;
            J_total.setZero(6 * link_xdot_target.size(), actuator_dof_);

            VectorXd x_dot_target_total;
            x_dot_target_total.setZero(6 * link_xdot_target.size());

            int i = 0;
            for (const auto& [link_name, xdot_target] : link_xdot_target)
            {
                J_total.block(6 * i, 0, 6, actuator_dof_) = robot_data_->getJacobianActuated(link_name);
                x_dot_target_total.segment(6 * i, 6) = xdot_target;
                ++i;
            }

            const MatrixXd J_total_pinv = DyrosMath::PinvSVD(J_total);
            const MatrixXd null_proj = MatrixXd::Identity(actuator_dof_, actuator_dof_) - J_total_pinv * J_total;

            VectorXd qdot_task(actuator_dof_);
            qdot_task.noalias() = J_total_pinv * x_dot_target_total;

            VectorXd qdot_null(actuator_dof_);
            qdot_null.noalias() = null_proj * null_qdot_actuated;

            const VectorXd qdot_total = qdot_task + qdot_null;

            opt_qdot_mobile = qdot_total.segment(actuator_idx.mobi_start, mobi_dof_);
            opt_qdot_manipulator = qdot_total.segment(actuator_idx.mani_start, mani_dof_);
            return true;
        }

        bool RobotController::CLIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   const Eigen::Ref<const VectorXd>& null_qdot)
        {
            std::map<std::string, Vector6d> link_xdot_target;
            for (const auto& [link_name, task_data] : link_task_data)
            {
                link_xdot_target[link_name] = task_data.xdot_desired;
            }

            return CLIK(link_xdot_target, opt_qdot_mobile, opt_qdot_manipulator, null_qdot);
        }

        bool RobotController::CLIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator)
        {
            const VectorXd null_qdot = VectorXd::Zero(actuator_dof_);
            return CLIK(link_task_data, opt_qdot_mobile, opt_qdot_manipulator, null_qdot);
        }

        bool RobotController::CLIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                       const Eigen::Ref<const VectorXd>& null_qdot)
        {
            std::map<std::string, TaskSpaceData> link_task_data_result;
            for (const auto& [link_name, task_data] : link_task_data)
            {
                Vector6d x_error, xdot_error;
                DyrosMath::getTaskSpaceError(task_data.x_desired, task_data.xdot_desired, robot_data_->getPose(link_name), robot_data_->getVelocity(link_name), x_error, xdot_error);

                Vector6d Kp_task; Kp_task.setOnes();
                auto iter = link_IK_Kp_task_.find(link_name);
                if(iter != link_IK_Kp_task_.end()) Kp_task = iter->second;

                link_task_data_result[link_name].xdot_desired = Kp_task.asDiagonal() * x_error + task_data.xdot_desired;
            }

            return CLIK(link_task_data_result, opt_qdot_mobile, opt_qdot_manipulator, null_qdot);
        }

        bool RobotController::CLIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator)
        {
            const VectorXd null_qdot = VectorXd::Zero(actuator_dof_);
            return CLIKStep(link_task_data, opt_qdot_mobile, opt_qdot_manipulator, null_qdot);
        }

        bool RobotController::CLIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                        const Eigen::Ref<const VectorXd>& null_qdot)
        {
            return CLIKStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), opt_qdot_mobile, opt_qdot_manipulator, null_qdot);
        }

        bool RobotController::CLIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator)
        {
            const VectorXd null_qdot = VectorXd::Zero(actuator_dof_);
            return CLIKCubic(link_task_data, duration, opt_qdot_mobile, opt_qdot_manipulator, null_qdot);
        }

        bool RobotController::OSF(const std::map<std::string, Vector6d>& link_xddot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                  const Eigen::Ref<const VectorXd>& null_torque)
        {
            if(opt_qddot_mobile.size() != mobi_dof_ || opt_torque_manipulator.size() != mani_dof_)
            {
                std::cerr << "Size of opt_qddot_mobile(" << opt_qddot_mobile.size() << ") or opt_torque_manipulator(" << opt_torque_manipulator.size()
                          << ") are not same as mobi_dof_(" << mobi_dof_ << ") and mani_dof_(" << mani_dof_ << ")" << std::endl;
                return false;
            }

            const auto actuator_idx = robot_data_->getActuatorIndex();

            VectorXd null_torque_actuated = VectorXd::Zero(actuator_dof_);
            if(null_torque.size() == actuator_dof_)  null_torque_actuated = null_torque;
            else if(null_torque.size() == mobi_dof_) null_torque_actuated.segment(actuator_idx.mobi_start, mobi_dof_) = null_torque;
            else if(null_torque.size() == mani_dof_) null_torque_actuated.segment(actuator_idx.mani_start, mani_dof_) = null_torque;
            else
            {
                std::cerr << "Size of null_torque(" << null_torque.size() << ") is not same as mobi_dof_(" << mobi_dof_
                          << "), mani_dof_(" << mani_dof_ << "), or actuator_dof_(" << actuator_dof_
                          << ")." << std::endl;
                return false;
            }


            if(link_xddot_target.empty())
            {
                opt_qddot_mobile.setZero();
                opt_torque_manipulator.setZero();
                return false;
            }

            MatrixXd J_total;
            J_total.setZero(6 * link_xddot_target.size(), actuator_dof_);

            VectorXd x_ddot_target_total;
            x_ddot_target_total.setZero(6 * link_xddot_target.size());

            int i = 0;
            for (const auto& [link_name, xddot_target] : link_xddot_target)
            {
                J_total.block(6 * i, 0, 6, actuator_dof_) = robot_data_->getJacobianActuated(link_name);
                x_ddot_target_total.segment(6 * i, 6) = xddot_target;
                ++i;
            }

            const MatrixXd J_total_T = J_total.transpose();
            const MatrixXd M_inv = robot_data_->getMassMatrixActuatedInv();

            const MatrixXd M_task_total = DyrosMath::PinvCOD(J_total * M_inv * J_total_T);
            const MatrixXd J_total_T_pinv = M_task_total * J_total * M_inv;
            const MatrixXd null_proj = MatrixXd::Identity(actuator_dof_, actuator_dof_) - (J_total_T * J_total_T_pinv);

            const VectorXd force_desired = M_task_total * x_ddot_target_total;
            const VectorXd torque_actuated = J_total_T * force_desired + null_proj * null_torque_actuated + robot_data_->getGravityActuated();

            const VectorXd qddot_actuated = M_inv * (torque_actuated - robot_data_->getNonlinearEffectsActuated());

            opt_qddot_mobile = qddot_actuated.segment(actuator_idx.mobi_start, mobi_dof_);
            opt_torque_manipulator = torque_actuated.segment(actuator_idx.mani_start, mani_dof_);
            return true;
        }

        bool RobotController::OSF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                  const Eigen::Ref<const VectorXd>& null_torque)
        {
            std::map<std::string, Vector6d> link_xddot_target;
            for (const auto& [link_name, task_data] : link_task_data)
            {
                link_xddot_target[link_name] = task_data.xddot_desired;
            }

            return OSF(link_xddot_target, opt_qddot_mobile, opt_torque_manipulator, null_torque);
        }

        bool RobotController::OSF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator)
        {
            const VectorXd null_torque = VectorXd::Zero(actuator_dof_);
            return OSF(link_task_data, opt_qddot_mobile, opt_torque_manipulator, null_torque);
        }

        bool RobotController::OSFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                      const Eigen::Ref<const VectorXd>& null_torque)
        {
            std::map<std::string, TaskSpaceData> link_task_data_result;
            for (const auto& [link_name, task_data] : link_task_data)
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
            return OSF(link_task_data_result, opt_qddot_mobile, opt_torque_manipulator, null_torque);
        }

        bool RobotController::OSFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator)
        {
            const VectorXd null_torque = VectorXd::Zero(actuator_dof_);
            return OSFStep(link_task_data, opt_qddot_mobile, opt_torque_manipulator, null_torque);
        }

        bool RobotController::OSFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                       const Eigen::Ref<const VectorXd>& null_torque)
        {
            return OSFStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), opt_qddot_mobile, opt_torque_manipulator, null_torque);
        }

        bool RobotController::OSFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator)
        {
            const VectorXd null_torque = VectorXd::Zero(actuator_dof_);
            return OSFCubic(link_task_data, duration, opt_qddot_mobile, opt_torque_manipulator, null_torque);
        }


        // ── Core implementation (all overloads delegate here) ──────────────────
        bool RobotController::QPIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   std::string& time_verbose)
        {
            time_verbose.clear();

            if(opt_qdot_mobile.size() != mobi_dof_ || opt_qdot_manipulator.size() != mani_dof_)
            {
                std::cerr << "Size of opt_qdot_mobile(" << opt_qdot_mobile.size() << ") or opt_qdot_manipulator(" << opt_qdot_manipulator.size()
                          << ") are not same as mobi_dof_(" << mobi_dof_ << ") and mani_dof_(" << mani_dof_ << ")" << std::endl;
                return false;
            }

            const auto actuator_idx = robot_data_->getActuatorIndex();

            opt_qdot_mobile.setZero();
            opt_qdot_manipulator.setZero();

            QP_moma_IK_->setDesiredTaskVel(link_xdot_target);
            VectorXd opt_qdot = VectorXd::Zero(actuator_dof_);
            QP::TimeDuration time_duration;
            const bool qp_success = QP_moma_IK_->getOptJointVel(opt_qdot, time_duration);
            if(!qp_success)
            {
                opt_qdot.setZero();
            }

            opt_qdot_mobile = opt_qdot.segment(actuator_idx.mobi_start, mobi_dof_);
            opt_qdot_manipulator = opt_qdot.segment(actuator_idx.mani_start, mani_dof_);
            time_verbose = formatQPTimeInfo("QPIK", time_duration);
            return qp_success;
        }

        bool RobotController::QPIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIK(link_xdot_target, opt_qdot_mobile, opt_qdot_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── QPIK (TaskSpaceData) ────────────────────────────────────────────────
        bool RobotController::QPIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   std::string& time_verbose)
        {
            std::map<std::string, Vector6d> link_xdot_target;
            for (auto &[link_name, task_data] : link_task_data)
                link_xdot_target[link_name] = task_data.xdot_desired;

            return QPIK(link_xdot_target, opt_qdot_mobile, opt_qdot_manipulator, time_verbose);
        }

        bool RobotController::QPIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIK(link_task_data, opt_qdot_mobile, opt_qdot_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── QPIKStep ────────────────────────────────────────────────────────────
        bool RobotController::QPIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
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
            return QPIK(link_task_data_result, opt_qdot_mobile, opt_qdot_manipulator, time_verbose);
        }

        bool RobotController::QPIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                       const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIKStep(link_task_data, opt_qdot_mobile, opt_qdot_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── QPIKCubic ───────────────────────────────────────────────────────────
        bool RobotController::QPIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                        std::string& time_verbose)
        {
            return QPIKStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), opt_qdot_mobile, opt_qdot_manipulator, time_verbose);
        }

        bool RobotController::QPIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIKCubic(link_task_data, duration, opt_qdot_mobile, opt_qdot_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::QPID(const std::map<std::string, Vector6d>& link_xddot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                   std::string& time_verbose)
        {
            time_verbose.clear();
            if(opt_qddot_mobile.size() != mobi_dof_ || opt_torque_manipulator.size() != mani_dof_)
            {
                std::cerr << "Size of opt_qddot_mobile(" << opt_qddot_mobile.size() << ") or opt_torque_manipulator(" << opt_torque_manipulator.size()
                          << ") are not same as mobi_dof_(" << mobi_dof_ << ") and mani_dof_(" << mani_dof_ << ")" << std::endl;
                return false;
            }

            const auto actuator_idx = robot_data_->getActuatorIndex();

            opt_qddot_mobile.setZero();
            opt_torque_manipulator.setZero();

            prepareControlState();
            QP_moma_ID_->setDesiredTaskAcc(link_xddot_target);
            VectorXd opt_qddot = VectorXd::Zero(actuator_dof_);
            VectorXd opt_torque = VectorXd::Zero(actuator_dof_);
            QP::TimeDuration time_duration;
            const bool qp_success = QP_moma_ID_->getOptJoint(opt_qddot, opt_torque, time_duration);
            if(!qp_success)
            {
                opt_torque = robot_data_->getGravityActuated();
                opt_qddot.setZero();
            }

            opt_qddot_mobile = opt_qddot.segment(actuator_idx.mobi_start, mobi_dof_);
            opt_torque_manipulator = opt_torque.segment(actuator_idx.mani_start, mani_dof_);
            time_verbose = formatQPTimeInfo("QPID", time_duration);
            return qp_success;
        }

        bool RobotController::QPID(const std::map<std::string, Vector6d>& link_xddot_target,
                                   Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                   const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPID(link_xddot_target, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::QPID(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                   std::string& time_verbose)
        {
            std::map<std::string, Vector6d> link_xddot_target;
            for (auto &[link_name, task_data] : link_task_data)
            {
                link_xddot_target[link_name] = task_data.xddot_desired;
            }

            return QPID(link_xddot_target, opt_qddot_mobile, opt_torque_manipulator, time_verbose);
        }

        bool RobotController::QPID(const std::map<std::string, TaskSpaceData>& link_task_data,
                                   Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                   const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPID(link_task_data, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::QPIDStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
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
            return QPID(link_task_data_result, opt_qddot_mobile, opt_torque_manipulator, time_verbose);
        }

        bool RobotController::QPIDStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                       const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIDStep(link_task_data, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::QPIDCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                        std::string& time_verbose)
        {
            return QPIDStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), opt_qddot_mobile, opt_torque_manipulator, time_verbose);
        }

        bool RobotController::QPIDCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = QPIDCubic(link_task_data, duration, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        void RobotController::resetQPID()
        {
            QP_moma_ID_->reset();
        }

        void RobotController::setHQPIKTrackingGain(const Vector6d& w_tracking)
        {
            HQP_moma_IK_->setTrackingWeight(w_tracking);
        }

        void RobotController::setHQPIKTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking)
        {
            HQP_moma_IK_->setTrackingWeight(link_w_tracking);
        }

        void RobotController::setHQPIKJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            HQP_moma_IK_->setJointVelWeight(w_vel_damping);
        }

        void RobotController::setHQPIKJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_acc_damping.size() == mani_dof_ + 3);
            HQP_moma_IK_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setHQPIKGain(const Vector6d& w_tracking,
                                            const Eigen::Ref<const VectorXd>& w_vel_damping,
                                            const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            assert(w_acc_damping.size() == mani_dof_ + 3);
            HQP_moma_IK_->setWeight(w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setHQPIKGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                            const Eigen::Ref<const VectorXd>& w_vel_damping,
                                            const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            assert(w_acc_damping.size() == mani_dof_ + 3);
            HQP_moma_IK_->setWeight(link_w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setHQPIDTrackingGain(const Vector6d& w_tracking)
        {
            HQP_moma_ID_->setTrackingWeight(w_tracking);
        }

        void RobotController::setHQPIDTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking)
        {
            HQP_moma_ID_->setTrackingWeight(link_w_tracking);
        }

        void RobotController::setHQPIDJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            HQP_moma_ID_->setJointVelWeight(w_vel_damping);
        }

        void RobotController::setHQPIDJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_acc_damping.size() == mani_dof_ + 3);
            HQP_moma_ID_->setJointAccWeight(w_acc_damping);
        }

        void RobotController::setHQPIDGain(const Vector6d& w_tracking,
                                            const Eigen::Ref<const VectorXd>& w_vel_damping,
                                            const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            assert(w_acc_damping.size() == mani_dof_ + 3);
            HQP_moma_ID_->setWeight(w_tracking, w_vel_damping, w_acc_damping);
        }

        void RobotController::setHQPIDGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                            const Eigen::Ref<const VectorXd>& w_vel_damping,
                                            const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            assert(w_vel_damping.size() == mani_dof_ + 3);
            assert(w_acc_damping.size() == mani_dof_ + 3);
            HQP_moma_ID_->setWeight(link_w_tracking, w_vel_damping, w_acc_damping);
        }

        // ── Core implementation (all HQPIK overloads delegate here) ───────────
        bool RobotController::HQPIK(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                    std::string& time_verbose)
        {
            time_verbose.clear();

            if(opt_qdot_mobile.size() != mobi_dof_ || opt_qdot_manipulator.size() != mani_dof_)
            {
                std::cerr << "Size of opt_qdot_mobile(" << opt_qdot_mobile.size() << ") or opt_qdot_manipulator(" << opt_qdot_manipulator.size()
                          << ") are not same as mobi_dof_(" << mobi_dof_ << ") and mani_dof_(" << mani_dof_ << ")" << std::endl;
                return false;
            }

            const auto actuator_idx = robot_data_->getActuatorIndex();

            opt_qdot_mobile.setZero();
            opt_qdot_manipulator.setZero();

            HQP_moma_IK_->setDesiredTaskVel(task_hierarchy);
            VectorXd opt_qdot = VectorXd::Zero(actuator_dof_);
            QP::TimeDuration time_duration;
            const bool qp_success = HQP_moma_IK_->getOptJointVel(opt_qdot, time_duration);
            if(!qp_success)
            {
                opt_qdot.setZero();
            }

            opt_qdot_mobile = opt_qdot.segment(actuator_idx.mobi_start, mobi_dof_);
            opt_qdot_manipulator = opt_qdot.segment(actuator_idx.mani_start, mani_dof_);
            time_verbose = formatQPTimeInfo("HQPIK", time_duration);
            return qp_success;
        }

        bool RobotController::HQPIK(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                    const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIK(task_hierarchy, opt_qdot_mobile, opt_qdot_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIK (TaskSpaceData) ───────────────────────────────────────────────
        bool RobotController::HQPIK(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                    std::string& time_verbose)
        {
            std::vector<std::map<std::string, Vector6d>> vel_hierarchy;
            vel_hierarchy.reserve(task_hierarchy.size());
            for (const auto& level : task_hierarchy)
            {
                std::map<std::string, Vector6d> vel_level;
                for (const auto& [link_name, task_data] : level)
                    vel_level[link_name] = task_data.xdot_desired;
                vel_hierarchy.push_back(std::move(vel_level));
            }
            return HQPIK(vel_hierarchy, opt_qdot_mobile, opt_qdot_manipulator, time_verbose);
        }

        bool RobotController::HQPIK(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                    Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                    const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIK(task_hierarchy, opt_qdot_mobile, opt_qdot_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIKStep ───────────────────────────────────────────────────────────
        bool RobotController::HQPIKStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                        std::string& time_verbose)
        {
            std::vector<std::map<std::string, TaskSpaceData>> result_hierarchy;
            result_hierarchy.reserve(task_hierarchy.size());
            for (const auto& level : task_hierarchy)
            {
                std::map<std::string, TaskSpaceData> result_level;
                for (const auto& [link_name, task_data] : level)
                {
                    Vector6d x_error, xdot_error;
                    DyrosMath::getTaskSpaceError(task_data.x_desired, task_data.xdot_desired, robot_data_->getPose(link_name), robot_data_->getVelocity(link_name), x_error, xdot_error);

                    Vector6d Kp_task; Kp_task.setOnes();
                    auto iter = link_IK_Kp_task_.find(link_name);
                    if(iter != link_IK_Kp_task_.end()) Kp_task = iter->second;

                    result_level[link_name].xdot_desired = Kp_task.asDiagonal() * x_error + task_data.xdot_desired;
                }
                result_hierarchy.push_back(std::move(result_level));
            }
            return HQPIK(result_hierarchy, opt_qdot_mobile, opt_qdot_manipulator, time_verbose);
        }

        bool RobotController::HQPIKStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIKStep(task_hierarchy, opt_qdot_mobile, opt_qdot_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIKCubic ──────────────────────────────────────────────────────────
        bool RobotController::HQPIKCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                          const double& duration,
                                          Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                          Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                          std::string& time_verbose)
        {
            std::vector<std::map<std::string, TaskSpaceData>> result_hierarchy;
            result_hierarchy.reserve(task_hierarchy.size());
            for (const auto& level : task_hierarchy) result_hierarchy.push_back(DyrosMath::getTaskSpaceCubic(level, duration));
            return HQPIKStep(result_hierarchy, opt_qdot_mobile, opt_qdot_manipulator, time_verbose);
        }

        bool RobotController::HQPIKCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                          const double& duration,
                                          Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                          Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                          const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIKCubic(task_hierarchy, duration, opt_qdot_mobile, opt_qdot_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── Core implementation (all HQPID overloads delegate here) ───────────
        bool RobotController::HQPID(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                    Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                    std::string& time_verbose)
        {
            time_verbose.clear();

            if(opt_qddot_mobile.size() != mobi_dof_ || opt_torque_manipulator.size() != mani_dof_)
            {
                std::cerr << "Size of opt_qddot_mobile(" << opt_qddot_mobile.size() << ") or opt_torque_manipulator(" << opt_torque_manipulator.size()
                          << ") are not same as mobi_dof_(" << mobi_dof_ << ") and mani_dof_(" << mani_dof_ << ")" << std::endl;
                return false;
            }

            const auto actuator_idx = robot_data_->getActuatorIndex();

            opt_qddot_mobile.setZero();
            opt_torque_manipulator.setZero();

            HQP_moma_ID_->setDesiredTaskAcc(task_hierarchy);
            VectorXd opt_qddot = VectorXd::Zero(actuator_dof_);
            VectorXd opt_torque = VectorXd::Zero(actuator_dof_);
            QP::TimeDuration time_duration;
            const bool qp_success = HQP_moma_ID_->getOptJoint(opt_qddot, opt_torque, time_duration);
            if(!qp_success)
            {
                opt_torque = robot_data_->getGravityActuated();
                opt_qddot.setZero();
            }

            opt_qddot_mobile = opt_qddot.segment(actuator_idx.mobi_start, mobi_dof_);
            opt_torque_manipulator = opt_torque.segment(actuator_idx.mani_start, mani_dof_);
            time_verbose = formatQPTimeInfo("HQPID", time_duration);
            return qp_success;
        }

        bool RobotController::HQPID(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                    Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                    const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPID(task_hierarchy, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPID (TaskSpaceData) ───────────────────────────────────────────────
        bool RobotController::HQPID(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                    Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                    std::string& time_verbose)
        {
            std::vector<std::map<std::string, Vector6d>> acc_hierarchy;
            acc_hierarchy.reserve(task_hierarchy.size());
            for (const auto& level : task_hierarchy)
            {
                std::map<std::string, Vector6d> acc_level;
                for (const auto& [link_name, task_data] : level)
                    acc_level[link_name] = task_data.xddot_desired;
                acc_hierarchy.push_back(std::move(acc_level));
            }
            return HQPID(acc_hierarchy, opt_qddot_mobile, opt_torque_manipulator, time_verbose);
        }

        bool RobotController::HQPID(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                    Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                    Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                    const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPID(task_hierarchy, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIDStep ───────────────────────────────────────────────────────────
        bool RobotController::HQPIDStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                        std::string& time_verbose)
        {
            std::vector<std::map<std::string, TaskSpaceData>> result_hierarchy;
            result_hierarchy.reserve(task_hierarchy.size());
            for (const auto& level : task_hierarchy)
            {
                std::map<std::string, TaskSpaceData> result_level;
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

                    result_level[link_name].xddot_desired = Kp_task.asDiagonal() * x_error + Kv_task.asDiagonal() * xdot_error + task_data.xddot_desired;
                }
                result_hierarchy.push_back(std::move(result_level));
            }
            return HQPID(result_hierarchy, opt_qddot_mobile, opt_torque_manipulator, time_verbose);
        }

        bool RobotController::HQPIDStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIDStep(task_hierarchy, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ── HQPIDCubic ──────────────────────────────────────────────────────────
        bool RobotController::HQPIDCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                          const double& duration,
                                          Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                          Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                          std::string& time_verbose)
        {
            std::vector<std::map<std::string, TaskSpaceData>> result_hierarchy;
            result_hierarchy.reserve(task_hierarchy.size());
            for (const auto& level : task_hierarchy) result_hierarchy.push_back(DyrosMath::getTaskSpaceCubic(level, duration));
            return HQPIDStep(result_hierarchy, opt_qddot_mobile, opt_torque_manipulator, time_verbose);
        }

        bool RobotController::HQPIDCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                          const double& duration,
                                          Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                          Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                          const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = HQPIDCubic(task_hierarchy, duration, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        // ================================ Backup CBF ================================
        void RobotController::setBackupCBFParam(const BackupCBFParam& param)
        {
            auto backup_cbf = std::make_unique<MobileManipulator::BackupCBF>(robot_data_, dt_);
            backup_cbf->setParam(param);
            if(backup_cbf_w_vel_damping_.size() > 0) backup_cbf->setWeight(backup_cbf_w_tracking_, backup_cbf_w_vel_damping_, backup_cbf_w_acc_damping_);
            backup_cbf->setThread(backup_cbf_cpu_, backup_cbf_realtime_);
            backup_cbf_ = std::move(backup_cbf); // the previous one stays if the parameters cannot be set
        }

        BackupCBFParam RobotController::calibrateBackupCBFParam(const BackupCBFParam& param)
        {
            return MobileManipulator::BackupCBF(robot_data_, dt_).calibrate(param);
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
                                        Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                        std::string& time_verbose)
        {
            time_verbose.clear();
            if(opt_qddot_mobile.size() != mobi_dof_ || opt_torque_manipulator.size() != mani_dof_)
            {
                std::cerr << "Size of opt_qddot_mobile(" << opt_qddot_mobile.size() << ") or opt_torque_manipulator(" << opt_torque_manipulator.size()
                          << ") are not same as mobi_dof_(" << mobi_dof_ << ") and mani_dof_(" << mani_dof_ << ")" << std::endl;
                return false;
            }
            if(!backup_cbf_) throw std::logic_error("RobotController: the backup CBF is not set up; call setBackupCBFParam first");

            const auto actuator_idx = robot_data_->getActuatorIndex();
            std::map<std::string, Vector6d> link_xddot_target;
            for (auto &[link_name, task_data] : link_task_data) link_xddot_target[link_name] = task_data.xddot_desired;

            prepareControlState();
            VectorXd opt_qddot = VectorXd::Zero(actuator_dof_);
            VectorXd opt_torque = VectorXd::Zero(actuator_dof_);
            backup_cbf_->setDesiredTaskAcc(link_xddot_target);
            const bool qp_success = backup_cbf_->getOptJoint(type, link_task_data.empty() ? 0.0 : link_task_data.begin()->second.current_time, opt_qddot, opt_torque);

            opt_qddot_mobile = opt_qddot.segment(actuator_idx.mobi_start, mobi_dof_);
            opt_torque_manipulator = opt_torque.segment(actuator_idx.mani_start, mani_dof_);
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
                                        Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                        const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = BackupCBF(link_task_data, type, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::BackupCBFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const BackupCBFType type,
                                            Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                            Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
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
            return BackupCBF(link_task_data_result, type, opt_qddot_mobile, opt_torque_manipulator, time_verbose);
        }

        bool RobotController::BackupCBFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const BackupCBFType type,
                                            Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                            Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                            const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = BackupCBFStep(link_task_data, type, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        bool RobotController::BackupCBFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                             const double& duration,
                                             const BackupCBFType type,
                                             Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                             Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                             std::string& time_verbose)
        {
            return BackupCBFStep(DyrosMath::getTaskSpaceCubic(link_task_data, duration), type, opt_qddot_mobile, opt_torque_manipulator, time_verbose);
        }

        bool RobotController::BackupCBFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                             const double& duration,
                                             const BackupCBFType type,
                                             Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                             Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                             const bool time_verbose)
        {
            std::string time_verbose_str;
            const bool qp_success = BackupCBFCubic(link_task_data, duration, type, opt_qddot_mobile, opt_torque_manipulator, time_verbose_str);
            printQPTimeInfoIfEnabled(time_verbose, time_verbose_str);
            return qp_success;
        }

        void RobotController::backupPolicy(Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                           Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator)
        {
            prepareControlState();
            const auto actuator_idx = robot_data_->getActuatorIndex();
            const VectorXd v_dot_lim = QP_moma_ID_->getVDotLimit();
            VectorXd opt_qddot = VectorXd::Zero(actuator_dof_);
            VectorXd opt_torque = VectorXd::Zero(actuator_dof_);
            QP_moma_ID_->getJoint((-Manipulator::BackupCBF::k_b * QP_moma_ID_->getV()).cwiseMax(-v_dot_lim).cwiseMin(v_dot_lim), opt_qddot, opt_torque);
            if(!opt_qddot.allFinite() || !opt_torque.allFinite())
                throw std::runtime_error("RobotController::backupPolicy: non-finite input; refusing to actuate");
            opt_qddot_mobile = opt_qddot.segment(actuator_idx.mobi_start, mobi_dof_);
            opt_torque_manipulator = opt_torque.segment(actuator_idx.mani_start, mani_dof_);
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

        // ================================ NRIC ================================
        void RobotController::prepareControlState()
        {
            // updateState wrote the measured state unless the arm's state is still the one written here. After a step of the
            // compensator the arm's state is replaced by its nominal state, which QPID and the backup CBF act on.
            if(!nric_ || (robot_data_->getManiJointPosition() == control_q_mani_ && robot_data_->getManiJointVelocity() == control_qdot_mani_)) return;
            measured_q_mani_ = robot_data_->mani.getJointPosition();
            measured_qdot_mani_ = robot_data_->mani.getJointVelocity();
            measured_torque_limit_mani_ = robot_data_->mani.getJointEffortLimit();
            if(nric_stepped_) updateManipulatorState(nric_->nominalPosition(), nric_->nominalVelocity());
            nric_stepped_ = false;
            control_q_mani_ = robot_data_->getManiJointPosition();
            control_qdot_mani_ = robot_data_->getManiJointVelocity();
        }

        void RobotController::updateManipulatorState(const Eigen::Ref<const VectorXd>& q_mani, const Eigen::Ref<const VectorXd>& qdot_mani)
        {
            const Affine2d base_pose = robot_data_->getBasePose(); // updateState advances the odometry
            robot_data_->updateState(robot_data_->getVirtualJointPosition(), robot_data_->getMobileJointPosition(), q_mani,
                                     robot_data_->getVirtualJointVelocity(), robot_data_->getMobileJointVelocity(), qdot_mani);
            robot_data_->initBasePose(base_pose.translation()(0), base_pose.translation()(1), atan2(base_pose.linear()(1,0), base_pose.linear()(0,0)));
        }

        void RobotController::setNRICParam(const NRICParam& param)
        {
            nric_ = std::make_unique<Manipulator::NRIC>(std::shared_ptr<Manipulator::RobotData>(robot_data_, &robot_data_->mani), dt_, param);
            nric_stepped_ = false;
            control_q_mani_ = control_qdot_mani_ = VectorXd::Constant(mani_dof_, std::nan("")); // none yet
        }

        void RobotController::resetNRIC()
        {
            if(!nric_) throw std::logic_error("RobotController::resetNRIC: call setNRICParam first");
            prepareControlState();
            nric_->reset(measured_q_mani_, measured_qdot_mani_);
            // this cycle acts on the measured state, which the reset made the nominal state
            updateManipulatorState(measured_q_mani_, measured_qdot_mani_);
            nric_stepped_ = false;
            control_q_mani_ = measured_q_mani_;
            control_qdot_mani_ = measured_qdot_mani_;
        }

        void RobotController::NRIC(const Eigen::Ref<const VectorXd>& tau_n, const Eigen::Ref<const VectorXd>& qddot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> tau_out)
        {
            if(!nric_) throw std::logic_error("RobotController::NRIC: call setNRICParam first");
            if(tau_n.size() != mani_dof_ || tau_out.size() != mani_dof_ || qddot_mobile.size() != mobi_dof_)
                throw std::invalid_argument("RobotController::NRIC: sizes differ from mani_dof and mobi_dof");
            prepareControlState();
            // the nominal model's dynamics over the next step: the arm block of the whole body at the state of this
            // cycle, whose bias carries the base's coupling at the commanded wheel acceleration, qddot = S * qddot_actuated +
            // S_dot * qdot_actuated with S_dot by a forward difference
            const auto actuator_idx = robot_data_->getActuatorIndex();
            const MatrixXd M = robot_data_->getMassMatrixActuated();
            const MatrixXd S_next = robot_data_->computeSelectionMatrix(robot_data_->getVirtualJointPosition() + 1e-6 * robot_data_->getVirtualJointVelocity(),
                                                                        robot_data_->getMobileJointPosition() + 1e-6 * robot_data_->getMobileJointVelocity());
            const VectorXd S_dot_qdot = (S_next - robot_data_->getSelectionMatrix()) / 1e-6 * robot_data_->getJointVelocityActuated();
            nric_->setNominalDynamics(M.block(actuator_idx.mani_start, actuator_idx.mani_start, mani_dof_, mani_dof_),
                                      robot_data_->mani.getNonlinearEffects()
                                      + (robot_data_->getMassMatrix() * S_dot_qdot).segment(robot_data_->getJointIndex().mani_start, mani_dof_)
                                      + M.block(actuator_idx.mani_start, actuator_idx.mobi_start, mani_dof_, mobi_dof_) * qddot_mobile,
                                      robot_data_->mani.getJointEffortLimit());
            tau_out = nric_->step(tau_n, measured_q_mani_, measured_qdot_mani_, measured_torque_limit_mani_);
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

    } // namespace MobileManipulator
} // namespace drc
