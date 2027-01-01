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

#include "dyros_robot_controller/manipulator/backup_cbf.h"
#include "dyros_robot_controller/qp/QP_base.h"
#include "suhan_benchmark.h"

#include <Eigen/SparseCore>
#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>

namespace drc
{
    namespace Manipulator
    {
        namespace
        {
            // robot data of the same robot with its own state
            std::shared_ptr<RobotData> createSameRobotData(const RobotData& robot_data)
            {
                const std::string urdf_source = robot_data.getURDFPath();
                const bool use_xml = urdf_source.find("<robot") != std::string::npos;
                return std::make_shared<RobotData>(robot_data.getDt(), urdf_source, robot_data.getSRDFPath(), robot_data.getPackagePath(), use_xml);
            }

            // names of the types of constraints, in the order of BackupCBF::ConType
            const char* const con_type_names[] = {"joint_position", "joint_velocity", "manipulability", "self_collision", "base_position", "base_velocity"};

            // number as a text which is read as a floating-point number
            std::string toText(const double value)
            {
                std::ostringstream text;
                text << std::setprecision(10) << value;
                return text.str().find_first_of(".en") == std::string::npos ? text.str() + ".0" : text.str();
            }

            std::string toText(const BackupCBFCoeff& coeff)
            {
                return "{c_disc: " + toText(coeff.c_disc) + ", c_reuse_1: " + toText(coeff.c_reuse_1) + ", c_reuse_2: " + toText(coeff.c_reuse_2)
                       + ", L_w: " + toText(coeff.L_w) + "}";
            }
        } // namespace

        // ================================ QP ================================
        void QPBackupCBF::setCondition(const Eigen::Ref<const MatrixXd>& A, const Eigen::Ref<const VectorXd>& b,
                                       const Eigen::Ref<const VectorXd>& c, const Eigen::Ref<const VectorXd>& qddot_b)
        {
            A_ = A;
            b_ = b;
            c_ = c;
            qddot_b_ = qddot_b;

            // the number of rows changes in steps of 8, as every change of the size allocates the memory of the solver
            s_start_ = si_index_.torque_start + si_index_.torque_size;
            s_size_ = joint_dof_;
            const int nx = s_start_ + s_size_;
            const int nineq = (static_cast<int>(b_.size()) + 7) / 8 * 8 + 3 * s_size_;
            if (nx != nx_ || nineq != nineqc_) setQPsize(nx, nx, nineq, 0);
        }

        VectorXd QPBackupCBF::getInput(const Eigen::Ref<const VectorXd>& qddot)
        {
            return robot_data_->getMassMatrix() * qddot + robot_data_->getNonlinearEffects();
        }

        void QPBackupCBF::setOutput(const Eigen::Ref<const VectorXd>& tau, Eigen::Ref<Eigen::VectorXd> opt_qddot, Eigen::Ref<Eigen::VectorXd> opt_torque)
        {
            updateModel();
            opt_qddot = f_ + g_ * tau;
            opt_torque = tau;
            torque_prev_ = tau;
        }

        void QPBackupCBF::setCost()
        {
            QPID::setCost();
            P_ds_.block(s_start_, s_start_, s_size_, s_size_) = 1e-4 * MatrixXd::Identity(s_size_, s_size_);
        }

        void QPBackupCBF::setBoundConstraint()
        {
            QPID::setBoundConstraint();
            l_bound_ds_.segment(s_start_, s_size_).setZero();
        }

        void QPBackupCBF::setIneqConstraint()
        {
            A_ineq_ds_.setZero(nineqc_, nx_);
            l_ineq_ds_.setConstant(nineqc_,-QP::DRC_QP_INFTY);
            u_ineq_ds_.setConstant(nineqc_,QP::DRC_QP_INFTY);

            // -s <= qddot - qddot_b <= s with qddot = f + g*tau
            const MatrixXd I = MatrixXd::Identity(s_size_, s_size_);
            A_ineq_ds_.block(0, si_index_.torque_start, s_size_, si_index_.torque_size) = g_;
            A_ineq_ds_.block(0, s_start_, s_size_, s_size_) = I;
            l_ineq_ds_.segment(0, s_size_) = qddot_b_ - f_;
            A_ineq_ds_.block(s_size_, si_index_.torque_start, s_size_, si_index_.torque_size) = -g_;
            A_ineq_ds_.block(s_size_, s_start_, s_size_, s_size_) = I;
            l_ineq_ds_.segment(s_size_, s_size_) = f_ - qddot_b_;

            // qddot_min <= qddot <= qddot_max
            const auto qddot_limit = robot_data_->getJointAccelerationLimit();
            A_ineq_ds_.block(2 * s_size_, si_index_.torque_start, s_size_, si_index_.torque_size) = g_;
            l_ineq_ds_.segment(2 * s_size_, s_size_) = (qddot_limit.first - f_).cwiseMax(-QP::DRC_QP_INFTY);
            u_ineq_ds_.segment(2 * s_size_, s_size_) = (qddot_limit.second - f_).cwiseMin(QP::DRC_QP_INFTY);

            // A*qddot - c*(s_1 + ... + s_n) >= b
            A_ineq_ds_.block(3 * s_size_, si_index_.torque_start, b_.size(), si_index_.torque_size) = A_ * g_;
            A_ineq_ds_.block(3 * s_size_, s_start_, b_.size(), s_size_) = -c_ * RowVectorXd::Ones(s_size_);
            l_ineq_ds_.segment(3 * s_size_, b_.size()) = b_ - A_ * f_;
        }

        // ================================ Backup CBF ================================
        BackupCBF::BackupCBF(std::shared_ptr<Manipulator::RobotData> robot_data, const double dt)
        : BackupCBF(robot_data, createSameRobotData(*robot_data), dt)
        {
            QP_mani_ = std::make_unique<QPBackupCBF>(robot_data_, dt_, QP::SolverType::DAQP);
        }

        BackupCBF::BackupCBF(std::shared_ptr<Manipulator::RobotData> robot_data, std::shared_ptr<Manipulator::RobotData> thread_robot_data, const double dt)
        : robot_data_(robot_data), thread_robot_data_(thread_robot_data), dt_(dt)
        {
            if (thread_robot_data_->getDof() != robot_data_->getDof())
                throw std::invalid_argument("BackupCBF: robot_data is not the robot of its URDF; the arms of a mobile manipulator need MobileManipulator::BackupCBF");
            // the effort limit setting and the acceleration limits, armature, damping and friction set by name are not in the URDF
            // that thread_robot_data is made from
            thread_robot_data_->setEffortLimitWithoutGravity(robot_data_->getEffortLimitWithoutGravity());
            const auto qddot_lim = robot_data_->getJointAccelerationLimit();
            std::vector<std::tuple<std::string, double, double>> joint_limits;
            for (const std::string& name : robot_data_->getJointNames())
            {
                const int index = robot_data_->getJointVIndex(name);
                if (index >= 0) joint_limits.emplace_back(name, qddot_lim.first(index), qddot_lim.second(index));
            }
            thread_robot_data_->setJointAccelerationLimit(joint_limits);
            thread_robot_data_->setJointArmature(robot_data_->getJointArmature());
            thread_robot_data_->setJointDamping(robot_data_->getJointDamping());
            thread_robot_data_->setJointFriction(robot_data_->getJointFriction());

            // x = (p, v) with p = q_mani and v = qdot_mani
            const auto q_lim = robot_data_->getJointPositionLimit(QP::JOINT_LIMIT_MARGIN);
            const auto qdot_lim = robot_data_->getJointVelocityLimit(QP::JOINT_LIMIT_MARGIN);
            x_index_.mani_size = static_cast<int>(q_lim.first.size());
            setStateIndex(0, 0);
            x_lb_.resize(x_index_.x_size);
            x_ub_.resize(x_index_.x_size);
            x_lb_.segment(x_index_.p_start + x_index_.mani_start, x_index_.mani_size) = q_lim.first.array() + QP::MIN_JOINT_LIMIT_DISTANCE;
            x_ub_.segment(x_index_.p_start + x_index_.mani_start, x_index_.mani_size) = q_lim.second.array() - QP::MIN_JOINT_LIMIT_DISTANCE;
            x_lb_.segment(x_index_.v_start + x_index_.mani_start, x_index_.mani_size) = qdot_lim.first;
            x_ub_.segment(x_index_.v_start + x_index_.mani_start, x_index_.mani_size) = qdot_lim.second;
            v_dot_lim_ = robot_data_->getJointAccelerationLimit().second;
        }

        void BackupCBF::setStateIndex(const int p_base_size, const int v_base_size)
        {
            x_index_.p_base_size  = p_base_size;
            x_index_.v_base_size  = v_base_size;
            x_index_.p_size       = x_index_.mani_size + x_index_.p_base_size;
            x_index_.v_size       = x_index_.mani_size + x_index_.v_base_size;
            x_index_.x_size       = x_index_.p_size + x_index_.v_size;

            x_index_.p_start      = 0;
            x_index_.v_start      = x_index_.p_start + x_index_.p_size;
            x_index_.mani_start   = 0;
            x_index_.p_base_start = x_index_.mani_start + x_index_.mani_size;
            x_index_.v_base_start = x_index_.mani_start + x_index_.mani_size;
        }

        // ================================ Parameters ================================
        void BackupCBF::setParam(const BackupCBFParam& param)
        {
            setParam(param, {param.joint_position, param.joint_velocity, param.manipulability, param.self_collision});
        }

        void BackupCBF::setParam(const BackupCBFParam& param, const std::vector<BackupCBFCoeff>& coeff)
        {
            if (param.N < 3)
                throw std::invalid_argument("BackupCBF: N is " + std::to_string(param.N) + ", but the number of backup time instances must be 3 or more");
            if (!(param.rho > 0.0) || !std::isfinite(param.rho))
                throw std::invalid_argument("BackupCBF: rho is " + toText(param.rho) + ", but the radius of the reuse region must be positive and finite");
            for (const std::string& link : param.task_links)
                if (!robot_data_->hasLinkFrame(link)) throw std::invalid_argument("BackupCBF: task link " + link + " is not a link of the robot");
            if (!x_ub_.segment(x_index_.v_start, x_index_.v_size).allFinite() || !v_dot_lim_.allFinite() || v_dot_lim_.minCoeff() <= 0.0)
                throw std::invalid_argument("BackupCBF: finite velocity limits and finite positive acceleration limits are required");

            // a type of constraints is applied if its coefficients are valid
            const std::string valid = "they must be finite, c_disc, c_reuse_1 and c_reuse_2 not negative and L_w positive";
            std::vector<bool> applied(NUM_CON_TYPE, false);
            std::string not_valid;
            for (size_t type = 0; type < coeff.size(); ++type)
            {
                if (type == MANIPULABILITY && param.task_links.empty())
                {
                    std::cerr << "[BackupCBF] Warning: task_links is empty: the manipulability constraint is not applied." << std::endl;
                    continue;
                }
                const BackupCBFCoeff& c = coeff[type];
                applied[type] = std::isfinite(c.c_disc) && std::isfinite(c.c_reuse_1) && std::isfinite(c.c_reuse_2) && std::isfinite(c.L_w)
                                && c.c_disc >= 0.0 && c.c_reuse_1 >= 0.0 && c.c_reuse_2 >= 0.0 && c.L_w > 0.0;
                if (applied[type]) continue;
                not_valid += std::string(not_valid.empty() ? "" : ", ") + con_type_names[type] + " " + toText(c);
                std::cerr << "[BackupCBF] Warning: the coefficients of " << con_type_names[type] << " are " << toText(c) << ", but " << valid
                          << ": the " << con_type_names[type] << " constraint is not applied. Calibrate them with calibrateBackupCBFParam." << std::endl;
            }
            if (std::find(applied.begin(), applied.end(), true) == applied.end())
                throw std::invalid_argument("BackupCBF: no type of constraints has valid coefficients (" + not_valid + "), but " + valid
                                            + ". Calibrate them with calibrateBackupCBFParam.");

            stopThread();
            param_ = param;
            if (!applied[MANIPULABILITY]) param_.task_links.clear();
            self_collision_ = applied[SELF_COLLISION];
            c_disc_ = c_reuse_1_ = c_reuse_2_ = L_w_ = VectorXd::Zero(NUM_CON_TYPE);
            for (size_t type = 0; type < coeff.size(); ++type)
            {
                if (!applied[type]) continue;
                c_disc_(type)    = coeff[type].c_disc;
                c_reuse_1_(type) = coeff[type].c_reuse_1;
                c_reuse_2_(type) = coeff[type].c_reuse_2;
                L_w_(type)       = coeff[type].L_w;
            }

            // T = 1.1 * T_min: at T_min the backup flow from every velocity within the limits is in the backup set, ||v|| <= 1e-3
            auto in_backup_set = [&](const double t)
            {
                VectorXd v(x_index_.v_size);
                for (int i = 0; i < x_index_.v_size; ++i) v(i) = computeVelocityFlow(i, x_ub_(x_index_.v_start + i), t)(1);
                return v.norm() <= 1e-3;
            };
            double T_lb = 0.0, T_min = 1.0;
            while (!in_backup_set(T_min)) T_min *= 2.0;
            for (int k = 0; k < 60; ++k) (in_backup_set(0.5 * (T_lb + T_min)) ? T_min : T_lb) = 0.5 * (T_lb + T_min);
            T_ = 1.1 * T_min;

            // type of the constraint i before the self collision; the limits of a type which is not applied are infinite
            const int n_x = x_index_.x_size, n_links = static_cast<int>(param_.task_links.size());
            con_type_.setConstant(2 * n_x + n_links, MANIPULABILITY);
            con_lb_ = x_lb_;
            con_ub_ = x_ub_;
            for (int i = 0; i < 2 * n_x; ++i)
            {
                const int k = i % n_x;   // index in x
                const bool velocity = k >= x_index_.v_start;
                const int k_part = k - (velocity ? x_index_.v_start : x_index_.p_start);   // index in p or in v
                const int base_start = velocity ? x_index_.v_base_start : x_index_.p_base_start;
                const int base_size = velocity ? x_index_.v_base_size : x_index_.p_base_size;
                const bool base = k_part >= base_start && k_part < base_start + base_size;
                con_type_(i) = velocity ? (base ? BASE_VELOCITY : JOINT_VELOCITY) : (base ? BASE_POSITION : JOINT_POSITION);
                if (applied[con_type_(i)]) continue;
                con_lb_(k) = -std::numeric_limits<double>::infinity();
                con_ub_(k) = std::numeric_limits<double>::infinity();
            }
            x_.setZero(n_x);
            v_ddot_max_ = computeMaxAccelerationRate();
            setType(BackupCBFType::MULTI_RATE);
        }

        double BackupCBF::computeMaxAccelerationRate() const
        {
            // the change of the manipulator acceleration over one time step under the held torque, for the acceleration of the
            // backup policy and for an acceleration at its limits
            const int p_mani = x_index_.p_start + x_index_.mani_start, v_mani = x_index_.v_start + x_index_.mani_start, mani_size = x_index_.mani_size;
            std::mt19937 generator(1209001);
            std::uniform_real_distribution<double> uniform(0.0, 1.0);
            double v_ddot_max = 0.0;
            for (int sample = 0; sample < 24000; ++sample)
            {
                VectorXd x(x_index_.x_size);
                for (int i = 0; i < x.size(); ++i)
                {
                    const double lb = std::isfinite(x_lb_(i)) ? x_lb_(i) : -M_PI, ub = std::isfinite(x_ub_(i)) ? x_ub_(i) : M_PI;
                    x(i) = lb + uniform(generator) * (ub - lb);
                }
                const VectorXd q = x.segment(p_mani, mani_size), qdot = x.segment(v_mani, mani_size);
                VectorXd qddot = backupAcceleration(x.segment(x_index_.v_start, x_index_.v_size)).segment(x_index_.mani_start, mani_size);
                if (sample % 2 == 1)
                    for (int i = 0; i < mani_size; ++i) qddot(i) = (uniform(generator) < 0.5 ? -1.0 : 1.0) * v_dot_lim_(x_index_.mani_start + i);
                const VectorXd torque = thread_robot_data_->computeMassMatrix(q) * qddot + thread_robot_data_->computeNonlinearEffects(q, qdot);
                const VectorXd qdot_next = qdot + dt_ * qddot, q_next = q + dt_ * qdot_next;
                const VectorXd qddot_next = thread_robot_data_->computeMassMatrix(q_next).ldlt().solve(torque - thread_robot_data_->computeNonlinearEffects(q_next, qdot_next));
                v_ddot_max = std::max(v_ddot_max, (qddot_next - qddot).norm() / dt_);
            }
            return v_ddot_max;
        }

        void BackupCBF::setType(const BackupCBFType type)
        {
            stopThread();
            type_ = type;
            // MULTI_RATE : Delta_s_max = s_bar_R / (N - 1), s_bar_R the distance bound over the velocity limits
            // SINGLE_RATE: Delta_s_max = L_Phi * T / (N - 1), L_Phi the largest ||f_b|| over the velocity limits (Ko & Chung, Theorem 3)
            const VectorXd s_bar_R = computeDistanceBound(x_ub_.segment(x_index_.v_start, x_index_.v_size));
            const int S = static_cast<int>(s_bar_R.size()) - 1;
            Delta_s_max_ = (type_ == BackupCBFType::MULTI_RATE ? s_bar_R(S) : S * s_bar_R(1)) / (param_.N - 1);
            eps_disc_ = c_disc_ * Delta_s_max_;
            reset();
        }

        // ================================ Thread ================================
        void BackupCBF::setThread(const int cpu, const bool realtime)
        {
            stopThread();   // the next getOptJoint starts it with the new setting
            cpu_ = cpu;
            realtime_ = realtime;
        }

        void BackupCBF::stopThread()
        {
            if (!thread_.joinable()) return;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stop_ = true;
            }
            cv_.notify_all();
            thread_.join();
            busy_ = stop_ = false;
        }

        void BackupCBF::runThread()
        {
#ifdef __linux__
            pthread_setname_np(pthread_self(), "rollout");
            if (cpu_ >= 0)
            {
                cpu_set_t cpu_set;
                CPU_ZERO(&cpu_set);
                CPU_SET(cpu_, &cpu_set);
                if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set), &cpu_set) != 0)
                    std::cerr << "[BackupCBF] cannot pin the thread to CPU " << cpu_ << std::endl;
            }
            sched_param priority;
            priority.sched_priority = realtime_ ? 60 : 0;
            if (pthread_setschedparam(pthread_self(), realtime_ ? SCHED_FIFO : SCHED_OTHER, &priority) != 0)
                std::cerr << "[BackupCBF] cannot set the scheduling of the thread" << std::endl;
#endif

            VectorXd opt_qddot = VectorXd::Zero(opt_qddot_.size()), opt_torque = VectorXd::Zero(opt_torque_.size());
            while (true)
            {
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    cv_.wait(lock, [this] { return busy_ || stop_; });
                    if (stop_) return;
                }
                SuhanBenchmark timer;
                bool qp_success = false;
                if (type_ == BackupCBFType::MULTI_RATE)
                    computeRolloutData(*thread_robot_data_, candidate_.x_r, computeBackupTimeSet(candidate_.x_r), candidate_);
                else
                    qp_success = controlUpdate(t_, opt_qddot, opt_torque);

                std::lock_guard<std::mutex> lock(mutex_);
                if (type_ == BackupCBFType::MULTI_RATE)
                {
                    ++info_.rollouts;
                    info_.C_r = timer.elapsed();
                }
                else
                {
                    opt_qddot_  = opt_qddot;
                    opt_torque_ = opt_torque;
                    qp_success_ = qp_success;
                }
                busy_ = false;
                cv_.notify_all();
            }
        }

        // ================================ Control update ================================
        bool BackupCBF::getOptJoint(const BackupCBFType type, const double t, Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque)
        {
            if (param_.N == 0) throw std::logic_error("BackupCBF: setParam must be called first");
            if (type != type_ || !thread_.joinable())
            {
                setType(type);
                opt_qddot_.setZero(opt_qddot.size());
                opt_torque_.setZero(opt_torque.size());
                thread_ = std::thread(&BackupCBF::runThread, this);
            }

            if (type_ == BackupCBFType::MULTI_RATE)
            {
                updateState();
                // without rollout data the input of the backup policy is applied; the rollout loop computes the first data as any other
                return controlUpdate(t, opt_qddot, opt_torque);
            }

            std::lock_guard<std::mutex> lock(mutex_);
            if (!busy_)      // the last control update is completed: start the next one
            {
                updateState();
                T_c_ = info_.updates > 0 ? std::max(t - t_, dt_) : dt_;
                if (info_.updates == 0) applyBackupPolicy(opt_qddot_, opt_torque_);
                t_ = t;
                busy_ = true;
                cv_.notify_all();
            }
            opt_qddot  = opt_qddot_;
            opt_torque = opt_torque_;
            return qp_success_;
        }

        bool BackupCBF::controlUpdate(const double t, Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque)
        {
            SuhanBenchmark timer;
            bool usable = false, rollout_idle = false;
            if (type_ == BackupCBFType::MULTI_RATE)
            {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    rollout_idle = !busy_;
                }
                // adoption check: every tightened constraint of the candidate data is nonnegative
                usable = rollout_idle && candidate_.N > 0 && computeConditions(candidate_, t) && h_min_ >= 0.0;
                if (usable) std::swap(active_, candidate_);
                // the active data are kept while they can be used; after an infeasible QP they have to pass the check as well
                else usable = active_.N > 0 && computeConditions(active_, t) && (qp_feasible_ || h_min_ >= 0.0);
                if (!usable) active_.N = 0;
            }
            else
            {
                computeRolloutData(*thread_robot_data_, x_, computeBackupTimeSet(x_), active_);
                active_.t_r = t;
                usable = computeConditions(active_, t);
            }

            VectorXd v_dot = backupAcceleration(x_.segment(x_index_.v_start, x_index_.v_size));
            qp_feasible_ = usable && solveQP(v_dot, opt_qddot, opt_torque);
            if (!qp_feasible_) applyBackupPolicy(opt_qddot, opt_torque);

            std::lock_guard<std::mutex> lock(mutex_);
            if (rollout_idle)   // next rollout from the state predicted at the next control update
            {
                candidate_.N = 0;
                candidate_.t_r = t + T_c_;
                candidate_.x_r = predictState(x_, v_dot);
                busy_ = true;
                cv_.notify_all();
            }
            ++info_.updates;
            info_.backup_updates += !qp_feasible_;
            info_.C_c = timer.elapsed();
            info_.T_c = T_c_;
            info_.qp_success = qp_feasible_;
            info_.t = t;
            info_.x = x_;
            info_.v_dot = v_dot;
            info_.torque = opt_torque;
            info_.t_r = active_.t_r;
            info_.x_r = active_.x_r;
            info_.N = active_.N;
            info_.delta_x = delta_x_.norm();
            return qp_feasible_;
        }

        bool BackupCBF::computeConditions(const RolloutData& D, const double t)
        {
            const double age = t - D.t_r;
            const VectorXd v_dot_b = backupAcceleration(x_.segment(x_index_.v_start, x_index_.v_size));
            // A condition is omitted if h exceeds 1.1 * L_w * w_bar * T_c, the largest change of h over the control period: w_bar bounds
            // ||w||_2 by the largest ||v_dot - v_dot_b|| which the QP admits plus the change of the acceleration under the held input
            const double w_bar = 2.0 * v_dot_lim_.norm() + v_ddot_max_ * T_c_;
            VectorXd Phi, x_b, h;
            MatrixXd Q, Q_inv, dh_dx;
            num_con_ = 0;
            h_min_ = std::numeric_limits<double>::infinity();

            int j_bar = -1;                             // tau_{j_bar}: the last backup time instance which is not after t
            if (type_ == BackupCBFType::MULTI_RATE)
            {
                // use condition: t < tau_N and Phi(t_r; t, x) in R(x_r)
                if (age < -1e-9 || age >= D.tau(D.N - 1)) return false;
                computeBackupFlow(x_, -age, Phi, Q);
                if ((Phi - D.x_r).norm() > param_.rho || (Phi - x_lb_).segment(x_index_.v_start, x_index_.v_size).minCoeff() < 0.0
                    || (x_ub_ - Phi).segment(x_index_.v_start, x_index_.v_size).minCoeff() < 0.0) return false;
                while (j_bar + 1 < D.N && D.tau(j_bar + 1) - age <= 1e-9) ++j_bar;
            }

            // x_b = Phi(t; t_r, x_r), delta_x = x - x_b and Q(t; t_r, x_r)^{-1} = Q(t_r; t, x_b)
            computeBackupFlow(D.x_r, age, x_b, Q);
            computeBackupFlow(x_b, -age, Phi, Q_inv);
            delta_x_ = x_ - x_b;
            const VectorXd Q_inv_delta_x = Q_inv * delta_x_;

            for (int j = std::max(j_bar, 0); j < D.N; ++j)
            {
                MatrixXd dh_dv;
                VectorXd margin = eps_disc_;
                if (j == j_bar)     // evaluated at the current state
                {
                    computeBackupFlow(x_, D.tau(j) - age, Phi, Q);
                    computeConstraint(*robot_data_, Phi, true, h, dh_dx);
                    dh_dv = dh_dx * Q.middleCols(x_index_.v_start, x_index_.v_size);
                }
                else                // predicted from the rollout data: h_hat - eps_disc - c_reuse_2 * ||delta_x||^2
                {
                    h = D.h[j] + D.G[j] * Q_inv_delta_x;
                    dh_dv = D.G[j].middleCols(x_index_.v_start, x_index_.v_size);
                    margin += delta_x_.squaredNorm() * c_reuse_2_;
                }
                for (int i = 0; i < h.size(); ++i) h(i) -= margin(getConType(i));
                if (j > j_bar && j_bar >= 0)
                {
                    // the velocities of the backup flow are evaluated at the current state
                    for (int i = 0; i < x_index_.v_size; ++i)
                    {
                        const int k = x_index_.v_start + i;   // index in x
                        const Vector4d flow = computeVelocityFlow(i, x_(k), D.tau(j) - age);
                        const int lb = k, ub = x_index_.x_size + k;
                        h(lb) = flow(1) - con_lb_(k);
                        h(ub) = con_ub_(k) - flow(1);
                        dh_dv(lb, i) = flow(3);
                        dh_dv(ub, i) = -flow(3);
                    }
                }
                h_min_ = std::min(h_min_, h.minCoeff());

                // G * w + kappa * h - kappa * c_reuse_1 * ||delta_x|| * ||w||_1 >= 0 as A * v_dot - c * ||w||_1 >= b
                if (num_con_ + h.size() > A_.rows())
                {
                    A_.conservativeResize(num_con_ + h.size(), x_index_.v_size);
                    b_.conservativeResize(num_con_ + h.size());
                    c_.conservativeResize(num_con_ + h.size());
                }
                for (int i = 0; i < h.size(); ++i)
                {
                    // L_w is calibrated at the backup time instances after t; at tau_{j_bar} <= t the norm of the row can be larger
                    const int type = getConType(i);
                    const double L_w = j == j_bar ? std::max(L_w_(type), dh_dv.row(i).norm()) : L_w_(type);
                    if (h(i) > 1.1 * L_w * w_bar * T_c_) continue;
                    const bool at_current_state = j == j_bar || (j_bar >= 0 && (type == JOINT_VELOCITY || type == BASE_VELOCITY));
                    if (at_current_state) A_.row(num_con_) = dh_dv.row(i);
                    else A_.row(num_con_) = D.G[j].row(i) * Q_inv.middleCols(x_index_.v_start, x_index_.v_size);
                    c_(num_con_) = at_current_state ? 0.0 : kappa * c_reuse_1_(type) * delta_x_.norm();
                    b_(num_con_) = A_.row(num_con_).dot(v_dot_b) - kappa * h(i);
                    ++num_con_;
                }
            }
            return A_.topRows(num_con_).allFinite() && b_.head(num_con_).allFinite();
        }

        BackupCBFInfo BackupCBF::getInfo() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return info_;
        }

        void BackupCBF::resetInfo()
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this] { return !busy_; });
            info_ = BackupCBFInfo();
            qp_success_ = false;
        }

        void BackupCBF::reset()
        {
            // the thread stays; its running computation is completed first
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return !busy_; });
                T_c_ = dt_;
                active_.N = candidate_.N = 0;
                qp_feasible_ = true;
                qp_success_ = false;
                info_ = BackupCBFInfo();
            }
            if (QP_mani_) QP_mani_->reset();
        }

        // ================================ Rollout ================================
        void BackupCBF::computeRolloutData(Manipulator::RobotData& robot_data, const VectorXd& x_r, const VectorXd& tau, RolloutData& D) const
        {
            VectorXd Phi;
            MatrixXd Q, dh_dx;
            D.h.resize(param_.N);
            D.G.resize(param_.N);
            for (int j = 0; j < tau.size(); ++j)
            {
                computeBackupFlow(x_r, tau(j), Phi, Q);
                computeConstraint(robot_data, Phi, true, D.h[j], dh_dx);
                D.G[j] = dh_dx * Eigen::SparseMatrix<double>(Q.sparseView());
            }
            D.x_r = x_r;
            D.tau = tau;
            D.N = static_cast<int>(tau.size());
        }

        VectorXd BackupCBF::computeBackupTimeSet(const VectorXd& x_r) const
        {
            if (type_ == BackupCBFType::SINGLE_RATE) return VectorXd::LinSpaced(param_.N, 0.0, T_);

            // s_R over the velocities in R(x_r), and N = max{3, ceil(s_R(T) / Delta_s_max) + 1} instances at equal distances
            const VectorXd s_R = computeDistanceBound((x_r.segment(x_index_.v_start, x_index_.v_size).cwiseAbs().array() + param_.rho).matrix().cwiseMin(x_ub_.segment(x_index_.v_start, x_index_.v_size)));
            const int S = static_cast<int>(s_R.size()) - 1;
            const int N = std::clamp(static_cast<int>(std::ceil(s_R(S) / Delta_s_max_)) + 1, 3, param_.N);
            VectorXd tau(N);
            for (int j = 0, k = 0; j < N; ++j)
            {
                const double s = s_R(S) * j / (N - 1);
                while (k < S - 1 && s_R(k + 1) < s) ++k;
                tau(j) = T_ / S * (k + (s - s_R(k)) / (s_R(k + 1) - s_R(k)));
            }
            return tau;
        }

        VectorXd BackupCBF::computeDistanceBound(const VectorXd& sigma) const
        {
            // s_R(tau) = int ||f_b||, ||f_b||^2 = ||v||^2 + ||v_dot_b||^2, which is largest for the largest initial speeds
            const int S = 128;
            VectorXd s_R = VectorXd::Zero(S + 1);
            for (int k = 0; k < S; ++k)
            {
                VectorXd v(x_index_.v_size);
                for (int i = 0; i < x_index_.v_size; ++i) v(i) = computeVelocityFlow(i, sigma(i), T_ * k / S)(1);
                s_R(k + 1) = s_R(k) + std::sqrt(v.squaredNorm() + backupAcceleration(v).squaredNorm()) * T_ / S;
            }
            return s_R;
        }

        void BackupCBF::computeConstraint(Manipulator::RobotData& robot_data, const VectorXd& x, const bool with_grad, VectorXd& h, MatrixXd& dh_dx) const
        {
            const int n_x = x_index_.x_size, p_mani = x_index_.p_start + x_index_.mani_start, v_mani = x_index_.v_start + x_index_.mani_start;
            const VectorXd q = x.segment(p_mani, x_index_.mani_size), qdot = x.segment(v_mani, x_index_.mani_size);
            std::vector<PairDistResult> pairs;
            if (self_collision_) pairs = robot_data.computeAllPairDistances(q, qdot, with_grad, false, !with_grad).results;
            h.resize(con_type_.size() + pairs.size());
            dh_dx.setZero(h.size(), n_x);

            // limits of the joint position, base position and velocity
            h.head(n_x) = x - con_lb_;
            h.segment(n_x, n_x) = con_ub_ - x;
            dh_dx.topRows(n_x).setIdentity();
            dh_dx.middleRows(n_x, n_x) = -MatrixXd::Identity(n_x, n_x);
            int i = 2 * n_x;
            // singularity avoidance
            for (const std::string& link_name : param_.task_links)
            {
                const ManipulabilityResult mani = robot_data.computeManipulability(q, qdot, with_grad, false, link_name);
                h(i) = mani.manipulability - QP::MIN_MANIPULABILITY;
                dh_dx.row(i++).segment(p_mani, x_index_.mani_size) = mani.grad;
            }
            // self collision avoidance
            for (const PairDistResult& pair : pairs)
            {
                h(i) = pair.distance - QP::MIN_DISTANCE;
                if (with_grad) dh_dx.row(i).segment(p_mani, x_index_.mani_size) = pair.grad;
                ++i;
            }
        }

        // ================================ Backup flow ================================
        double BackupCBF::computeSaturationTime(const int i, const double v_i) const
        {
            const double speed = std::abs(v_i), v_c = v_dot_lim_(i) / k_b;   // the deceleration k_b * speed is at its limit for speed >= v_c
            return speed >= v_c ? (speed - v_c) / v_dot_lim_(i) : -std::log(v_c / speed) / k_b;
        }

        Vector4d BackupCBF::computeVelocityFlow(const int i, const double v_i, const double t) const
        {
            const double a = v_dot_lim_(i), v_c = a / k_b, speed = std::abs(v_i), sign = v_i < 0.0 ? -1.0 : 1.0;
            const double t_s = computeSaturationTime(i, v_i);
            if (speed >= v_c && t <= t_s)   // at the limit
                return Vector4d(sign * (speed * t - 0.5 * a * t * t), sign * (speed - a * t), t, 1.0);
            if (speed < v_c && t >= t_s)    // below the limit
            {
                const double e = std::exp(-k_b * t);
                return Vector4d(v_i * (1.0 - e) / k_b, v_i * e, (1.0 - e) / k_b, e);
            }
            if (speed >= v_c)               // at the limit until t_s, below it afterwards
            {
                const double e = std::exp(-k_b * (t - t_s));
                return Vector4d(sign * (speed * t_s - 0.5 * a * t_s * t_s + v_c * (1.0 - e) / k_b), sign * v_c * e, speed / a - e / k_b, e);
            }
            // backward in time: below the limit until t_s, at the limit before it
            const double v_t = v_c - a * (t - t_s);
            return Vector4d(sign * ((speed - v_c) / k_b + 0.5 * (v_c + v_t) * (t - t_s)), sign * v_t, (1.0 - v_t / speed) / k_b, v_c / speed);
        }

        void BackupCBF::computeBackupFlow(const VectorXd& x, const double t, VectorXd& Phi, MatrixXd& Q) const
        {
            Phi = x;
            Q.setIdentity(x.size(), x.size());
            for (int i = 0; i < x_index_.v_size; ++i)
            {
                const int v_i = x_index_.v_start + i;   // index in x
                const Vector4d flow = computeVelocityFlow(i, x(v_i), t);
                Phi(v_i) = flow(1);
                Q(v_i, v_i) = flow(3);
                // the position of a manipulator joint is the integral of its velocity
                if (i < x_index_.mani_start || i >= x_index_.mani_start + x_index_.mani_size) continue;
                const int p_i = x_index_.p_start + i;
                Phi(p_i) += flow(0);
                Q(p_i, v_i) = flow(2);
            }
        }

        VectorXd BackupCBF::predictState(const VectorXd& x, const VectorXd& v_dot) const
        {
            VectorXd x_next = x;
            x_next.segment(x_index_.v_start, x_index_.v_size) += dt_ * v_dot;
            x_next.segment(x_index_.p_start + x_index_.mani_start, x_index_.mani_size) += dt_ * x_next.segment(x_index_.v_start + x_index_.mani_start, x_index_.mani_size);
            return x_next;
        }

        void BackupCBF::updateState()
        {
            // SINGLE_RATE computes the control update in its thread, at the state copied to the robot data of the thread
            if (type_ == BackupCBFType::SINGLE_RATE) thread_robot_data_->updateState(robot_data_->getJointPosition(), robot_data_->getJointVelocity());
            QP_mani_->setRobotData(type_ == BackupCBFType::SINGLE_RATE ? thread_robot_data_ : robot_data_);
            QP_mani_->setDesiredTaskAcc(link_xddot_desired_);

            x_.segment(x_index_.p_start + x_index_.mani_start, x_index_.mani_size) = robot_data_->getJointPosition();
            x_.segment(x_index_.v_start + x_index_.mani_start, x_index_.mani_size) = robot_data_->getJointVelocity();
        }

        std::shared_ptr<Manipulator::RobotData> BackupCBF::createRobotData() const
        {
            return createSameRobotData(*robot_data_);
        }

        bool BackupCBF::solveQP(VectorXd& v_dot, Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque)
        {
            const auto A = A_.topRows(num_con_);
            const auto b = b_.head(num_con_);
            const auto c = c_.head(num_con_);
            const VectorXd v_dot_b = backupAcceleration(x_.segment(x_index_.v_start, x_index_.v_size));
            QP::TimeDuration time_status;
            QP_mani_->setCondition(A, b, c, v_dot_b);
            if (!QP_mani_->getOptJoint(opt_qddot, opt_torque, time_status)) return false;
            // the solution is applied only if it satisfies every condition
            if (num_con_ > 0 && (A * opt_qddot - c * (opt_qddot - v_dot_b).lpNorm<1>() - b).minCoeff() < -1e-6) return false;
            v_dot = opt_qddot;
            return true;
        }

        void BackupCBF::applyBackupPolicy(Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque)
        {
            QP_mani_->setOutput(backupPolicy(x_), opt_qddot, opt_torque);
        }

        VectorXd BackupCBF::backupPolicy(const VectorXd& x)
        {
            return QP_mani_->getInput(backupAcceleration(x.segment(x_index_.v_start, x_index_.v_size)));
        }

        // ================================ Calibration ================================
        BackupCBFParam BackupCBF::calibrate(const BackupCBFParam& param)
        {
            const std::vector<BackupCBFCoeff> coeff = calibrate(param, SELF_COLLISION + 1);
            BackupCBFParam result = param;
            result.joint_position = coeff[JOINT_POSITION];
            result.joint_velocity = coeff[JOINT_VELOCITY];
            result.manipulability = coeff[MANIPULABILITY];
            result.self_collision = coeff[SELF_COLLISION];
            return result;
        }

        std::vector<BackupCBFCoeff> BackupCBF::calibrate(const BackupCBFParam& param, const int num_con_type)
        {
            // every type of constraints is applied, with no margins
            setParam(param, std::vector<BackupCBFCoeff>(num_con_type, BackupCBFCoeff{0.0, 0.0, 0.0, 1.0}));
            std::cout << "[BackupCBF] calibrating the coefficients (minutes) ..." << std::endl;
            const int n_x = x_index_.x_size, n_seeds = 16;
            const int p_mani = x_index_.p_start + x_index_.mani_start, v_mani = x_index_.v_start + x_index_.mani_start, mani_size = x_index_.mani_size;
            std::vector<VectorXd> c_disc(n_seeds, VectorXd::Zero(NUM_CON_TYPE)), L_G(n_seeds, VectorXd::Zero(NUM_CON_TYPE)), L_w(n_seeds, VectorXd::Zero(NUM_CON_TYPE));

            auto measure = [&](const int seed, const std::shared_ptr<Manipulator::RobotData> robot_data)
            {
                std::mt19937 generator(1209001 + seed);
                std::uniform_real_distribution<double> uniform(0.0, 1.0);
                for (int sample = 0; sample < 1500; ++sample)
                {
                    VectorXd x_r(n_x), Phi, h;
                    MatrixXd Q, dh_dx;
                    for (int i = 0; i < n_x; ++i)
                    {
                        const double lb = std::isfinite(x_lb_(i)) ? x_lb_(i) : -M_PI, ub = std::isfinite(x_ub_(i)) ? x_ub_(i) : M_PI;
                        x_r(i) = lb + uniform(generator) * (ub - lb);
                    }
                    const VectorXd tau = computeBackupTimeSet(x_r);
                    const int N = static_cast<int>(tau.size());

                    // c_disc: the largest decrease of h between two backup time instances after a random time, per distance
                    const VectorXd s_R = computeDistanceBound((x_r.segment(x_index_.v_start, x_index_.v_size).cwiseAbs().array() + param_.rho).matrix().cwiseMin(x_ub_.segment(x_index_.v_start, x_index_.v_size)));
                    auto constraint = [&](const double t)
                    {
                        computeBackupFlow(x_r, t, Phi, Q);
                        computeConstraint(*robot_data, Phi, false, h, dh_dx);
                        return h;
                    };
                    double t_prev = T_ * uniform(generator);
                    VectorXd h_prev = constraint(t_prev);
                    for (int j = 0; j < N; ++j)
                    {
                        if (tau(j) <= t_prev) continue;
                        const VectorXd h_next = constraint(tau(j)), h_end = h_prev.cwiseMin(h_next);
                        VectorXd h_between = h_end;
                        for (int k = 1; k < 8; ++k) h_between = h_between.cwiseMin(constraint(t_prev + (tau(j) - t_prev) * k / 8.0));
                        for (int i = 0; i < h_end.size(); ++i)
                            if (std::isfinite(h_end(i)) && h_end(i) >= 0.0)
                                c_disc[seed](getConType(i)) = std::max(c_disc[seed](getConType(i)), (h_end(i) - h_between(i)) / (s_R(s_R.size() - 1) / (N - 1)));
                        t_prev = tau(j);
                        h_prev = h_next;
                    }

                    // L_w and L_G: the largest ||G|| over the velocities and ||dG/dx|| of the nonnegative constraints at the backup time
                    // instances after a random time
                    const double age = (T_ - dt_) * uniform(generator), step = 1e-3;
                    for (int j = 0; j < N; ++j)
                    {
                        if (tau(j) - age < 1e-4) continue;
                        const int n_con = static_cast<int>(con_type_.size());   // constraints before the self collision
                        std::vector<MatrixXd> dG_dx(n_con, MatrixXd(n_x, n_x));       // by central differences
                        VectorXd dQ_dv(mani_size);                                    // d^2(Phi)/d(v)^2 of the joint positions
                        for (int k = 0; k < n_x; ++k)
                        {
                            MatrixXd G[2];
                            for (int side = 0; side < 2; ++side)
                            {
                                computeBackupFlow(x_r + (2 * side - 1) * step * VectorXd::Unit(n_x, k), tau(j) - age, Phi, Q);
                                computeConstraint(*robot_data, Phi, true, h, dh_dx);
                                G[side] = dh_dx.topRows(n_con) * Q;
                            }
                            for (int i = 0; i < n_con; ++i) dG_dx[i].col(k) = (G[1].row(i) - G[0].row(i)).transpose() / (2.0 * step);
                            if (k >= v_mani && k < v_mani + mani_size) dQ_dv(k - v_mani) = dG_dx[p_mani + k - v_mani](k, k);
                        }
                        computeBackupFlow(x_r, tau(j) - age, Phi, Q);
                        computeConstraint(*robot_data, Phi, true, h, dh_dx);
                        const MatrixXd G_v = dh_dx * Q.middleCols(x_index_.v_start, x_index_.v_size);
                        // self collision, at a constant normal vector: d(dh/dq)/dq is grad_dot at the unit velocities
                        const MatrixXd dq_dx = Q.middleRows(p_mani, mani_size);
                        std::vector<std::vector<PairDistResult>> pairs(mani_size);
                        for (int k = 0; k < mani_size; ++k)
                            pairs[k] = robot_data->computeAllPairDistances(Phi.segment(p_mani, mani_size), VectorXd::Unit(mani_size, k), true, true, false).results;
                        for (int i = 0; i < h.size(); ++i)
                        {
                            if (!std::isfinite(h(i)) || h(i) < 0.0) continue;
                            const int type = getConType(i);
                            L_w[seed](type) = std::max(L_w[seed](type), G_v.row(i).norm());
                            if (type == JOINT_VELOCITY || type == BASE_VELOCITY) continue;
                            MatrixXd dG;
                            if (i < n_con) dG = dG_dx[i];
                            else
                            {
                                MatrixXd d2h_dq2(mani_size, mani_size);
                                for (int k = 0; k < mani_size; ++k) d2h_dq2.col(k) = pairs[k][i - n_con].grad_dot;
                                dG = dq_dx.transpose() * d2h_dq2 * dq_dx;
                                dG.diagonal().segment(v_mani, mani_size) += dh_dx.row(i).segment(p_mani, mani_size).transpose().cwiseProduct(dQ_dv);
                            }
                            double& L = L_G[seed](type);
                            if (dG.norm() <= L) continue;   // ||dG||_2 <= ||dG||_F
                            const Eigen::SelfAdjointEigenSolver<MatrixXd> solver(dG * dG.transpose(), Eigen::EigenvaluesOnly);
                            L = std::max(L, std::sqrt(solver.eigenvalues().maxCoeff()));
                        }
                    }
                }
            };
            std::vector<std::thread> threads;
            for (int seed = 0; seed < n_seeds; ++seed) threads.emplace_back(measure, seed, createRobotData());
            for (std::thread& thread : threads) thread.join();

            // c_disc, c_reuse_1 and c_reuse_2 are from 1.1 times the largest values. The joint position and the velocity need no
            // discretization margin, and the velocity no reuse margin.
            VectorXd c_disc_max = VectorXd::Zero(NUM_CON_TYPE), L_G_max = VectorXd::Zero(NUM_CON_TYPE), L_w_max = VectorXd::Zero(NUM_CON_TYPE);
            for (int seed = 0; seed < n_seeds; ++seed)
            {
                c_disc_max = c_disc_max.cwiseMax(1.1 * c_disc[seed]);
                L_G_max = L_G_max.cwiseMax(1.1 * L_G[seed]);
                L_w_max = L_w_max.cwiseMax(L_w[seed]);
            }
            c_disc_max(JOINT_POSITION) = c_disc_max(JOINT_VELOCITY) = c_disc_max(BASE_VELOCITY) = 0.0;
            std::vector<BackupCBFCoeff> coeff(num_con_type);
            for (int type = 0; type < num_con_type; ++type)
                coeff[type] = BackupCBFCoeff{c_disc_max(type), L_G_max(type) / kappa, L_G_max(type) / 2.0, L_w_max(type)};

            std::ostringstream text;
            text << "backup_cbf:\n  N: " << param.N << "\n  rho: " << toText(param.rho) << "\n  task_links: [";
            for (size_t i = 0; i < param.task_links.size(); ++i) text << (i > 0 ? ", " : "") << param.task_links[i];
            text << "]\n";
            for (int type = 0; type < num_con_type; ++type)
                text << "  " << con_type_names[type] << ":\n    c_disc: " << toText(coeff[type].c_disc) << "\n    c_reuse_1: " << toText(coeff[type].c_reuse_1)
                     << "\n    c_reuse_2: " << toText(coeff[type].c_reuse_2) << "\n    L_w: " << toText(coeff[type].L_w) << "\n";
            std::cout << "[BackupCBF] calibrated parameters:\n" << text.str() << std::flush;

            param_ = BackupCBFParam();   // the calibrated coefficients are not set
            return coeff;
        }
    } // namespace Manipulator
} // namespace drc
