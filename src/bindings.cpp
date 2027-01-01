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

#define BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
#define BOOST_MPL_LIMIT_LIST_SIZE 40

#include <boost/python.hpp>
#include <boost/python/suite/indexing/vector_indexing_suite.hpp>

#include <eigenpy/eigenpy.hpp>
#include <eigenpy/geometry.hpp>
#include <Eigen/Dense>
#include <numpy/ndarrayobject.h>
#include <numpy/arrayobject.h>

#include "dyros_robot_controller/type_define.h"
#include "dyros_robot_controller/mobile/robot_data.h"
#include "dyros_robot_controller/manipulator/robot_data.h"
#include "dyros_robot_controller/mobile_manipulator/robot_data.h"

#include "dyros_robot_controller/mobile/robot_controller.h"
#include "dyros_robot_controller/manipulator/robot_controller.h"
#include "dyros_robot_controller/mobile_manipulator/robot_controller.h"

namespace bp = boost::python;
using namespace drc;

typedef Mobile::RobotData                  MO_RD;
typedef Manipulator::RobotData             MN_RD;
typedef MobileManipulator::RobotData       MM_RD;
typedef Mobile::RobotController            MO_RC;
typedef Manipulator::RobotController       MN_RC;
typedef MobileManipulator::RobotController MM_RC;

namespace
{
    static Eigen::MatrixXd get_T(const drc::TaskSpaceData& t) 
    {
        Eigen::MatrixXd M(4,4);
        M = t.x.matrix();
        return M;
    }

    static void set_T(drc::TaskSpaceData& t, const Eigen::MatrixXd& M) 
    {
        if(M.rows()!=4 || M.cols()!=4) throw std::runtime_error("x must be (4,4)");
        Eigen::Matrix4d M4 = M;
        t.x = Eigen::Affine3d(M4);
    }

    static Eigen::MatrixXd get_T_init(const drc::TaskSpaceData& t) 
    {
        Eigen::MatrixXd M(4,4);
        M = t.x_init.matrix();
        return M;
    }

    static void set_T_init(drc::TaskSpaceData& t, const Eigen::MatrixXd& M) 
    {
        if(M.rows()!=4 || M.cols()!=4) throw std::runtime_error("x_init must be (4,4)");
        Eigen::Matrix4d M4 = M;
        t.x_init = Eigen::Affine3d(M4);
    }

    static Eigen::MatrixXd get_T_des(const drc::TaskSpaceData& t) 
    {
        Eigen::MatrixXd M(4,4);
        M = t.x_desired.matrix();
        return M;
    }

    static void set_T_des(drc::TaskSpaceData& t, const Eigen::MatrixXd& M) 
    {
        if(M.rows()!=4 || M.cols()!=4) throw std::runtime_error("x_desired must be (4,4)");
        Eigen::Matrix4d M4 = M;
        t.x_desired = Eigen::Affine3d(M4);
    }

    bp::tuple MM_RC_QPIK_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool qp_success = self.QPIK(link_task_data, qdot_mobi, qdot_mani);
        return bp::make_tuple(qp_success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_QPIKStep_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool qp_success = self.QPIKStep(link_task_data, qdot_mobi, qdot_mani);
        return bp::make_tuple(qp_success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_QPIKCubic_tuple(MM_RC& self,
                                    const std::map<std::string, TaskSpaceData>& link_task_data,
                                    const double& duration)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool qp_success = self.QPIKCubic(link_task_data, duration, qdot_mobi, qdot_mani);
        return bp::make_tuple(qp_success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_CLIK_tuple(MM_RC& self,
                               const std::map<std::string, TaskSpaceData>& link_task_data,
                               const Eigen::Ref<const VectorXd>& null_qdot)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool success = self.CLIK(link_task_data, qdot_mobi, qdot_mani, null_qdot);
        return bp::make_tuple(success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_CLIKStep_tuple(MM_RC& self,
                                   const std::map<std::string, TaskSpaceData>& link_task_data,
                                   const Eigen::Ref<const VectorXd>& null_qdot)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool success = self.CLIKStep(link_task_data, qdot_mobi, qdot_mani, null_qdot);
        return bp::make_tuple(success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_CLIKCubic_tuple(MM_RC& self,
                                    const std::map<std::string, TaskSpaceData>& link_task_data,
                                    const double& duration,
                                    const Eigen::Ref<const VectorXd>& null_qdot)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool success = self.CLIKCubic(link_task_data, duration, qdot_mobi, qdot_mani, null_qdot);
        return bp::make_tuple(success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_OSF_tuple(MM_RC& self,
                              const std::map<std::string, TaskSpaceData>& link_task_data,
                              const Eigen::Ref<const VectorXd>& null_torque)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool success = self.OSF(link_task_data, qddot_mobi, torque_mani, null_torque);
        return bp::make_tuple(success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_OSFStep_tuple(MM_RC& self,
                                  const std::map<std::string, TaskSpaceData>& link_task_data,
                                  const Eigen::Ref<const VectorXd>& null_torque)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool success = self.OSFStep(link_task_data, qddot_mobi, torque_mani, null_torque);
        return bp::make_tuple(success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_OSFCubic_tuple(MM_RC& self,
                                   const std::map<std::string, TaskSpaceData>& link_task_data,
                                   const double& duration,
                                   const Eigen::Ref<const VectorXd>& null_torque)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool success = self.OSFCubic(link_task_data, duration, qddot_mobi, torque_mani, null_torque);
        return bp::make_tuple(success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_QPID_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool qp_success = self.QPID(link_task_data, qddot_mobi, torque_mani);
        return bp::make_tuple(qp_success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_QPIDStep_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool qp_success = self.QPIDStep(link_task_data, qddot_mobi, torque_mani);
        return bp::make_tuple(qp_success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_QPIDCubic_tuple(MM_RC& self,
                                    const std::map<std::string, TaskSpaceData>& link_task_data,
                                    const double& duration)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool qp_success = self.QPIDCubic(link_task_data, duration, qddot_mobi, torque_mani);
        return bp::make_tuple(qp_success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_BackupCBF_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data, const Manipulator::BackupCBFType type)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool qp_success = self.BackupCBF(link_task_data, type, qddot_mobi, torque_mani);
        return bp::make_tuple(qp_success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_BackupCBFStep_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data, const Manipulator::BackupCBFType type)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool qp_success = self.BackupCBFStep(link_task_data, type, qddot_mobi, torque_mani);
        return bp::make_tuple(qp_success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_BackupCBFCubic_tuple(MM_RC& self,
                                         const std::map<std::string, TaskSpaceData>& link_task_data,
                                         const double& duration,
                                         const Manipulator::BackupCBFType type)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool qp_success = self.BackupCBFCubic(link_task_data, duration, type, qddot_mobi, torque_mani);
        return bp::make_tuple(qp_success, qddot_mobi, torque_mani);
    }

    bp::tuple MN_RC_CLIK_tuple(MN_RC& self,
                               const std::map<std::string, TaskSpaceData>& link_task_data,
                               const Eigen::Ref<const VectorXd>& null_qdot)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool success = self.CLIK(link_task_data, qdot, null_qdot);
        return bp::make_tuple(success, qdot);
    }

    bp::tuple MN_RC_CLIK_no_null_tuple(MN_RC& self,
                                       const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool success = self.CLIK(link_task_data, qdot);
        return bp::make_tuple(success, qdot);
    }

    bp::tuple MN_RC_CLIKStep_tuple(MN_RC& self,
                                   const std::map<std::string, TaskSpaceData>& link_task_data,
                                   const Eigen::Ref<const VectorXd>& null_qdot)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool success = self.CLIKStep(link_task_data, qdot, null_qdot);
        return bp::make_tuple(success, qdot);
    }

    bp::tuple MN_RC_CLIKStep_no_null_tuple(MN_RC& self,
                                           const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool success = self.CLIKStep(link_task_data, qdot);
        return bp::make_tuple(success, qdot);
    }

    bp::tuple MN_RC_CLIKCubic_tuple(MN_RC& self,
                                    const std::map<std::string, TaskSpaceData>& link_task_data,
                                    const double& duration,
                                    const Eigen::Ref<const VectorXd>& null_qdot)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool success = self.CLIKCubic(link_task_data, duration, qdot, null_qdot);
        return bp::make_tuple(success, qdot);
    }

    bp::tuple MN_RC_CLIKCubic_no_null_tuple(MN_RC& self,
                                            const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const double& duration)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool success = self.CLIKCubic(link_task_data, duration, qdot);
        return bp::make_tuple(success, qdot);
    }

    bp::tuple MN_RC_OSF_tuple(MN_RC& self,
                              const std::map<std::string, TaskSpaceData>& link_task_data,
                              const Eigen::Ref<const VectorXd>& null_torque)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool success = self.OSF(link_task_data, torque, null_torque);
        return bp::make_tuple(success, torque);
    }

    bp::tuple MN_RC_OSF_no_null_tuple(MN_RC& self,
                                      const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool success = self.OSF(link_task_data, torque);
        return bp::make_tuple(success, torque);
    }

    bp::tuple MN_RC_OSFStep_tuple(MN_RC& self,
                                  const std::map<std::string, TaskSpaceData>& link_task_data,
                                  const Eigen::Ref<const VectorXd>& null_torque)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool success = self.OSFStep(link_task_data, torque, null_torque);
        return bp::make_tuple(success, torque);
    }

    bp::tuple MN_RC_OSFStep_no_null_tuple(MN_RC& self,
                                          const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool success = self.OSFStep(link_task_data, torque);
        return bp::make_tuple(success, torque);
    }

    bp::tuple MN_RC_OSFCubic_tuple(MN_RC& self,
                                   const std::map<std::string, TaskSpaceData>& link_task_data,
                                   const double& duration,
                                   const Eigen::Ref<const VectorXd>& null_torque)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool success = self.OSFCubic(link_task_data, duration, torque, null_torque);
        return bp::make_tuple(success, torque);
    }

    bp::tuple MN_RC_OSFCubic_no_null_tuple(MN_RC& self,
                                           const std::map<std::string, TaskSpaceData>& link_task_data,
                                           const double& duration)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool success = self.OSFCubic(link_task_data, duration, torque);
        return bp::make_tuple(success, torque);
    }

    bp::tuple MN_RC_QPIK_tuple(MN_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool qp_success = self.QPIK(link_task_data, qdot);
        return bp::make_tuple(qp_success, qdot);
    }

    bp::tuple MN_RC_QPIKStep_tuple(MN_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool qp_success = self.QPIKStep(link_task_data, qdot);
        return bp::make_tuple(qp_success, qdot);
    }

    bp::tuple MN_RC_QPIKCubic_tuple(MN_RC& self,
                                    const std::map<std::string, TaskSpaceData>& link_task_data,
                                    const double& duration)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool qp_success = self.QPIKCubic(link_task_data, duration, qdot);
        return bp::make_tuple(qp_success, qdot);
    }

    bp::tuple MM_RC_CLIK_no_null_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool success = self.CLIK(link_task_data, qdot_mobi, qdot_mani);
        return bp::make_tuple(success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_CLIKStep_no_null_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool success = self.CLIKStep(link_task_data, qdot_mobi, qdot_mani);
        return bp::make_tuple(success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_CLIKCubic_no_null_tuple(MM_RC& self,
                                            const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const double& duration)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool success = self.CLIKCubic(link_task_data, duration, qdot_mobi, qdot_mani);
        return bp::make_tuple(success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_OSF_no_null_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool success = self.OSF(link_task_data, qddot_mobi, torque_mani);
        return bp::make_tuple(success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_OSFStep_no_null_tuple(MM_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool success = self.OSFStep(link_task_data, qddot_mobi, torque_mani);
        return bp::make_tuple(success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_OSFCubic_no_null_tuple(MM_RC& self,
                                           const std::map<std::string, TaskSpaceData>& link_task_data,
                                           const double& duration)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool success = self.OSFCubic(link_task_data, duration, qddot_mobi, torque_mani);
        return bp::make_tuple(success, qddot_mobi, torque_mani);
    }

    bp::tuple MN_RC_QPID_tuple(MN_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool qp_success = self.QPID(link_task_data, torque);
        return bp::make_tuple(qp_success, torque);
    }

    bp::tuple MN_RC_QPIDStep_tuple(MN_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool qp_success = self.QPIDStep(link_task_data, torque);
        return bp::make_tuple(qp_success, torque);
    }

    bp::tuple MN_RC_QPIDCubic_tuple(MN_RC& self,
                                    const std::map<std::string, TaskSpaceData>& link_task_data,
                                    const double& duration)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool qp_success = self.QPIDCubic(link_task_data, duration, torque);
        return bp::make_tuple(qp_success, torque);
    }

    bp::tuple MN_RC_BackupCBF_tuple(MN_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data, const Manipulator::BackupCBFType type)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool qp_success = self.BackupCBF(link_task_data, type, torque);
        return bp::make_tuple(qp_success, torque);
    }

    bp::tuple MN_RC_BackupCBFStep_tuple(MN_RC& self, const std::map<std::string, TaskSpaceData>& link_task_data, const Manipulator::BackupCBFType type)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool qp_success = self.BackupCBFStep(link_task_data, type, torque);
        return bp::make_tuple(qp_success, torque);
    }

    bp::tuple MN_RC_BackupCBFCubic_tuple(MN_RC& self,
                                         const std::map<std::string, TaskSpaceData>& link_task_data,
                                         const double& duration,
                                         const Manipulator::BackupCBFType type)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool qp_success = self.BackupCBFCubic(link_task_data, duration, type, torque);
        return bp::make_tuple(qp_success, torque);
    }

    bp::tuple MN_RC_HQPIK_tuple(MN_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool qp_success = self.HQPIK(task_hierarchy, qdot);
        return bp::make_tuple(qp_success, qdot);
    }

    bp::tuple MN_RC_HQPIKStep_tuple(MN_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool qp_success = self.HQPIKStep(task_hierarchy, qdot);
        return bp::make_tuple(qp_success, qdot);
    }

    bp::tuple MN_RC_HQPIKCubic_tuple(MN_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy, const double& duration)
    {
        VectorXd qdot(self.getDof());
        qdot.setZero();
        const bool qp_success = self.HQPIKCubic(task_hierarchy, duration, qdot);
        return bp::make_tuple(qp_success, qdot);
    }

    bp::tuple MN_RC_HQPID_tuple(MN_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool qp_success = self.HQPID(task_hierarchy, torque);
        return bp::make_tuple(qp_success, torque);
    }

    bp::tuple MN_RC_HQPIDStep_tuple(MN_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool qp_success = self.HQPIDStep(task_hierarchy, torque);
        return bp::make_tuple(qp_success, torque);
    }

    bp::tuple MN_RC_HQPIDCubic_tuple(MN_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy, const double& duration)
    {
        VectorXd torque(self.getDof());
        torque.setZero();
        const bool qp_success = self.HQPIDCubic(task_hierarchy, duration, torque);
        return bp::make_tuple(qp_success, torque);
    }

    bp::tuple MM_RC_HQPIK_tuple(MM_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool qp_success = self.HQPIK(task_hierarchy, qdot_mobi, qdot_mani);
        return bp::make_tuple(qp_success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_HQPIKStep_tuple(MM_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool qp_success = self.HQPIKStep(task_hierarchy, qdot_mobi, qdot_mani);
        return bp::make_tuple(qp_success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_HQPIKCubic_tuple(MM_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy, const double& duration)
    {
        VectorXd qdot_mobi(self.getMobileDof()), qdot_mani(self.getManipulatorDof());
        qdot_mobi.setZero(); qdot_mani.setZero();
        const bool qp_success = self.HQPIKCubic(task_hierarchy, duration, qdot_mobi, qdot_mani);
        return bp::make_tuple(qp_success, qdot_mobi, qdot_mani);
    }

    bp::tuple MM_RC_HQPID_tuple(MM_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool qp_success = self.HQPID(task_hierarchy, qddot_mobi, torque_mani);
        return bp::make_tuple(qp_success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_HQPIDStep_tuple(MM_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool qp_success = self.HQPIDStep(task_hierarchy, qddot_mobi, torque_mani);
        return bp::make_tuple(qp_success, qddot_mobi, torque_mani);
    }

    bp::tuple MM_RC_HQPIDCubic_tuple(MM_RC& self, const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy, const double& duration)
    {
        VectorXd qddot_mobi(self.getMobileDof()), torque_mani(self.getManipulatorDof());
        qddot_mobi.setZero(); torque_mani.setZero();
        const bool qp_success = self.HQPIDCubic(task_hierarchy, duration, qddot_mobi, torque_mani);
        return bp::make_tuple(qp_success, qddot_mobi, torque_mani);
    }
}

struct PairVectorXdToPython
{
    static PyObject* convert(const std::pair<VectorXd, VectorXd>& p)
    {
        bp::object first_obj(p.first);
        bp::object second_obj(p.second);
        bp::tuple t = bp::make_tuple(first_obj, second_obj);
        return bp::incref(t.ptr());
    }
};

struct Affine3dToPython
{
  static PyObject* convert(const Affine3d& T)
  {
    const Matrix4d& M = T.matrix();
    bp::object mat(M);
    return bp::incref(mat.ptr());
  }
};

struct Affine2dToPython
{
  static PyObject* convert(const Affine2d& T)
  {
    const Matrix3d& M = T.matrix();
    bp::object mat(M);
    return bp::incref(mat.ptr());
  }
};

struct VecDoubleToPython
{
    static PyObject *convert(const std::vector<double> &v)
    {
        bp::list l;
        for (double d : v) l.append(d);
        return bp::incref(l.ptr());
    }
};

struct VecDoubleFromPython
{
    VecDoubleFromPython()
    {
        bp::converter::registry::push_back(&convertible, &construct, bp::type_id<std::vector<double>>());
    }

    static void *convertible(PyObject *obj_ptr)
    {
        return PySequence_Check(obj_ptr) ? obj_ptr : nullptr;
    }

    static void construct(PyObject *obj_ptr, bp::converter::rvalue_from_python_stage1_data *data)
    {
        void *storage = ((bp::converter::rvalue_from_python_storage<std::vector<double>> *)data)->storage.bytes;
        new (storage) std::vector<double>();

        auto *vec = static_cast<std::vector<double> *>(storage);
        const Py_ssize_t len = PySequence_Size(obj_ptr);
        vec->reserve(len);

        for (Py_ssize_t i = 0; i < len; ++i)
        {
            bp::object item(bp::handle<>(PySequence_GetItem(obj_ptr, i)));
            vec->push_back(bp::extract<double>(item));
        }
        data->convertible = storage;
    }
};

struct Vec2dToPython
{
    static PyObject *convert(const std::vector<Vector2d> &v)
    {
        bp::list l;
        for (const auto &e : v) l.append(bp::object(e));
        return bp::incref(l.ptr());
    }
};

struct Vec2dFromPython
{
    Vec2dFromPython()
    {
        bp::converter::registry::push_back(&convertible, &construct, bp::type_id<std::vector<Vector2d>>());
    }

    static void *convertible(PyObject *obj_ptr)
    { 
        return PySequence_Check(obj_ptr) ? obj_ptr : nullptr; 
    }

    static void construct(PyObject *obj_ptr, bp::converter::rvalue_from_python_stage1_data *data)
    {
        void *storage = ((bp::converter::rvalue_from_python_storage<std::vector<Vector2d>> *)data)->storage.bytes;
        new (storage) std::vector<Vector2d>();
        auto *vec = static_cast<std::vector<Vector2d> *>(storage);
        const Py_ssize_t len = PySequence_Size(obj_ptr);
        vec->reserve(len);
        for (Py_ssize_t i = 0; i < len; ++i)
        {
            bp::object item(bp::handle<>(PySequence_GetItem(obj_ptr, i)));
            vec->emplace_back(bp::extract<Vector2d>(item));
        }
        data->convertible = storage;
    }
};

struct Affine3dFromNumpy
{
    Affine3dFromNumpy()
    {
        bp::converter::registry::push_back(&convertible, &construct, bp::type_id<Affine3d>());
    }

    static void* convertible(PyObject* obj_ptr)
    {
        if (!PyArray_Check(obj_ptr))                            return nullptr;
        auto* arr = reinterpret_cast<PyArrayObject*>(obj_ptr);
        if (PyArray_NDIM(arr) != 2)                             return nullptr;
        if (PyArray_DIM(arr,0) != 4 || PyArray_DIM(arr,1) != 4) return nullptr;
        if (PyArray_TYPE(arr) != NPY_DOUBLE)                    return nullptr;
        return obj_ptr;
    }

    static void construct(PyObject* obj_ptr, bp::converter::rvalue_from_python_stage1_data* data)
    {
        void* storage = ((bp::converter::rvalue_from_python_storage<Affine3d>*)data)->storage.bytes;
        double* buf = reinterpret_cast<double*>(PyArray_DATA((PyArrayObject*)obj_ptr));
        Map<Matrix<double,4,4,RowMajor>> M(buf);
        new (storage) Affine3d(M);
        data->convertible = storage;
    }
};

struct MapStrVec6dToPython
{
    static PyObject* convert(const std::map<std::string, Vector6d>& m)
    {
        bp::dict d;
        for (const auto& kv : m)
        {
            // key: std::string, value: Vector6d
            d[kv.first] = kv.second;
        }
        return bp::incref(d.ptr());
    }
};

struct MapStrVec6dFromPython
{
    MapStrVec6dFromPython()
    {
        bp::converter::registry::push_back(&convertible, &construct, bp::type_id<std::map<std::string, Vector6d>>());
    }

    static void* convertible(PyObject* obj_ptr)
    {
        if (!PyDict_Check(obj_ptr)) return nullptr;
        return obj_ptr;
    }

    static void construct(
        PyObject* obj_ptr,
        bp::converter::rvalue_from_python_stage1_data* data)
    {
        void* storage = ((bp::converter::rvalue_from_python_storage<std::map<std::string, Vector6d>>*) data)->storage.bytes;

        new (storage) std::map<std::string, Vector6d>();
        std::map<std::string, Vector6d>* m = (std::map<std::string, Vector6d>*)storage;

        PyObject *key, *value;
        Py_ssize_t pos = 0;

        while (PyDict_Next(obj_ptr, &pos, &key, &value))
        {
            bp::object key_obj(bp::handle<>(bp::borrowed(key)));
            bp::object val_obj(bp::handle<>(bp::borrowed(value)));

            std::string k = bp::extract<std::string>(key_obj);
            Vector6d    v = bp::extract<Vector6d>(val_obj);

            (*m)[k] = v;
        }

        data->convertible = storage;
    }
};

struct TaskMapToPython
{
    static PyObject* convert(const std::map<std::string, TaskSpaceData>& m)
    {
        bp::dict d;
        for (const auto& kv : m)
        {
            // kv.first: std::string, kv.second: TaskSpaceData
            d[kv.first] = kv.second;
        }
        return bp::incref(d.ptr());
    }
};

struct TaskMapFromPython
{
    TaskMapFromPython()
    {
        bp::converter::registry::push_back(&convertible, &construct, bp::type_id<std::map<std::string, TaskSpaceData>>());
    }

    static void* convertible(PyObject* obj_ptr)
    {
        if (!PyDict_Check(obj_ptr)) return nullptr;
        return obj_ptr;
    }

    static void construct(
        PyObject* obj_ptr,
        bp::converter::rvalue_from_python_stage1_data* data)
    {
        void* storage = ((bp::converter::rvalue_from_python_storage<std::map<std::string, TaskSpaceData>>*)data)->storage.bytes;

        new (storage) std::map<std::string, TaskSpaceData>();
        std::map<std::string, TaskSpaceData>* m = (std::map<std::string, TaskSpaceData>*)storage;

        PyObject *key, *value;
        Py_ssize_t pos = 0;

        while (PyDict_Next(obj_ptr, &pos, &key, &value))
        {
            bp::object key_obj(bp::handle<>(bp::borrowed(key)));
            bp::object val_obj(bp::handle<>(bp::borrowed(value)));

            std::string k   = bp::extract<std::string>(key_obj);
            TaskSpaceData v = bp::extract<TaskSpaceData>(val_obj);

            (*m)[k] = v;
        }

        data->convertible = storage;
    }
};

struct VecStrToPython
{
    static PyObject *convert(const std::vector<std::string> &v)
    {
        bp::list l;
        for (const auto &e : v) l.append(bp::object(e));
        return bp::incref(l.ptr());
    }
};

struct VecStrFromPython
{
    VecStrFromPython()
    {
        bp::converter::registry::push_back(&convertible, &construct, bp::type_id<std::vector<std::string>>());
    }

    static void *convertible(PyObject *obj_ptr)
    {
        return PySequence_Check(obj_ptr) ? obj_ptr : nullptr;
    }

    static void construct(PyObject *obj_ptr, bp::converter::rvalue_from_python_stage1_data *data)
    {
        void *storage = ((bp::converter::rvalue_from_python_storage<std::vector<std::string>> *)data)->storage.bytes;
        new (storage) std::vector<std::string>();
        auto *vec = static_cast<std::vector<std::string> *>(storage);
        const Py_ssize_t len = PySequence_Size(obj_ptr);
        vec->reserve(len);
        for (Py_ssize_t i = 0; i < len; ++i)
        {
            bp::object item(bp::handle<>(PySequence_GetItem(obj_ptr, i)));
            vec->emplace_back(bp::extract<std::string>(item));
        }
        data->convertible = storage;
    }
};

// Converts a Python list-of-dicts into std::vector<std::map<std::string, TaskSpaceData>>
// Used for HQP hierarchy arguments.
struct VecTaskMapFromPython
{
    VecTaskMapFromPython()
    {
        bp::converter::registry::push_back(&convertible, &construct, bp::type_id<std::vector<std::map<std::string, TaskSpaceData>>>());
    }

    static void* convertible(PyObject* obj_ptr)
    {
        return PySequence_Check(obj_ptr) ? obj_ptr : nullptr;
    }

    static void construct(PyObject* obj_ptr, bp::converter::rvalue_from_python_stage1_data* data)
    {
        void* storage = ((bp::converter::rvalue_from_python_storage<std::vector<std::map<std::string, TaskSpaceData>>>*)data)->storage.bytes;
        new (storage) std::vector<std::map<std::string, TaskSpaceData>>();
        auto* vec = static_cast<std::vector<std::map<std::string, TaskSpaceData>>*>(storage);
        const Py_ssize_t len = PySequence_Size(obj_ptr);
        vec->reserve(len);
        for (Py_ssize_t i = 0; i < len; ++i)
        {
            bp::object item(bp::handle<>(PySequence_GetItem(obj_ptr, i)));
            vec->push_back(bp::extract<std::map<std::string, TaskSpaceData>>(item));
        }
        data->convertible = storage;
    }
};

namespace
{
    // list of (joint name, value) <-> std::vector<std::pair<std::string, double>>
    std::vector<std::pair<std::string, double>> toJointValues(const bp::list& joint_values)
    {
        std::vector<std::pair<std::string, double>> values;
        for (long i = 0; i < bp::len(joint_values); ++i)
            values.emplace_back(bp::extract<std::string>(joint_values[i][0]), bp::extract<double>(joint_values[i][1]));
        return values;
    }

    bp::list toList(const std::vector<std::pair<std::string, double>>& joint_values)
    {
        bp::list values;
        for (const auto& [name, value] : joint_values) values.append(bp::make_tuple(name, value));
        return values;
    }
}

BOOST_PYTHON_MODULE(dyros_robot_controller_cpp_wrapper)
{
    eigenpy::enableEigenPy();
    eigenpy::enableEigenPySpecific<Matrix<double, Dynamic, Dynamic>>();
    eigenpy::enableEigenPySpecific<Matrix<double, Dynamic, 1>>();
    eigenpy::enableEigenPySpecific<Vector6d>();
    eigenpy::enableEigenPySpecific<Vector3d>();

    bp::to_python_converter<std::pair<VectorXd, VectorXd>, PairVectorXdToPython>();
    bp::to_python_converter<Affine3d, Affine3dToPython>();
    bp::to_python_converter<Affine2d, Affine2dToPython>();
    bp::to_python_converter<std::vector<double>, VecDoubleToPython>();
    bp::to_python_converter<std::vector<Vector2d>, Vec2dToPython>();
    bp::to_python_converter<std::map<std::string, Vector6d>, MapStrVec6dToPython>();
    bp::to_python_converter<std::map<std::string, TaskSpaceData>, TaskMapToPython>();
    bp::to_python_converter<std::vector<std::string>, VecStrToPython>();
    
    static VecDoubleFromPython      _reg_vecdouble_from_python;
    static Vec2dFromPython          _reg_vec2d_from_python;
    static Affine3dFromNumpy        _reg_affine3d_from_numpy;
    static MapStrVec6dFromPython    _reg_mapstrv6d_from_python;
    static TaskMapFromPython        _reg_taskmap_from_python;
    static VecStrFromPython         _reg_vecstr_from_python;
    static VecTaskMapFromPython     _reg_vectaskmap_from_python;

    bp::enum_<Mobile::DriveType>("DriveType")
        .value("Differential", Mobile::DriveType::Differential)
        .value("Mecanum",      Mobile::DriveType::Mecanum)
        .value("Caster",       Mobile::DriveType::Caster)
        .export_values();

    bp::enum_<QP::SolverType>("QPSolverType")
        .value("OSQP",    QP::SolverType::OSQP)
        .value("QPOASES", QP::SolverType::QPOASES)
        .value("DAQP",    QP::SolverType::DAQP)
        .export_values();

    bp::enum_<Manipulator::BackupCBFType>("BackupCBFType")
        .value("MULTI_RATE",  Manipulator::BackupCBFType::MULTI_RATE)
        .value("SINGLE_RATE", Manipulator::BackupCBFType::SINGLE_RATE)
        .export_values();

    // Which backends this build actually contains, so Python can check before
    // asking for one (an unavailable choice falls back with a warning).
    bp::def("qp_solver_available", +[](QP::SolverType t){ return QP::isSolverAvailable(t); },
            (bp::arg("solver")),
            "True if the given QPSolverType was compiled into this build.");

    bp::class_<Mobile::KinematicParam>("KinematicParam")
        .def(bp::init<>())
        .def_readwrite("type",                  &Mobile::KinematicParam::type)
        .def_readwrite("wheel_radius",          &Mobile::KinematicParam::wheel_radius)
        .def_readwrite("max_lin_speed",         &Mobile::KinematicParam::max_lin_speed)
        .def_readwrite("max_ang_speed",         &Mobile::KinematicParam::max_ang_speed)
        .def_readwrite("max_lin_acc",           &Mobile::KinematicParam::max_lin_acc)
        .def_readwrite("max_ang_acc",           &Mobile::KinematicParam::max_ang_acc)
        .def_readwrite("base_width",            &Mobile::KinematicParam::base_width)
        .def_readwrite("roller_angles",         &Mobile::KinematicParam::roller_angles)
        .def_readwrite("base2wheel_positions",  &Mobile::KinematicParam::base2wheel_positions)
        .def_readwrite("base2wheel_angles",     &Mobile::KinematicParam::base2wheel_angles)
        .def_readwrite("wheel_offset",          &Mobile::KinematicParam::wheel_offset);

    bp::class_<Manipulator::MinDistResult>("MinDistResult")
        .def(bp::init<>())
        .def_readwrite("distance", &Manipulator::MinDistResult::distance)
        .def_readwrite("grad",     &Manipulator::MinDistResult::grad)
        .def_readwrite("grad_dot", &Manipulator::MinDistResult::grad_dot)
        .def("setZero",            &Manipulator::MinDistResult::setZero);

    bp::class_<Manipulator::ManipulabilityResult>("ManipulabilityResult")
        .def(bp::init<>())
        .def_readwrite("manipulability", &Manipulator::ManipulabilityResult::manipulability)
        .def_readwrite("grad",           &Manipulator::ManipulabilityResult::grad)
        .def_readwrite("grad_dot",       &Manipulator::ManipulabilityResult::grad_dot)
        .def("setZero",                  &Manipulator::ManipulabilityResult::setZero);

    bp::class_<Manipulator::BackupCBFCoeff>("BackupCBFCoeff")
        .def(bp::init<>())
        .def_readwrite("c_disc",    &Manipulator::BackupCBFCoeff::c_disc)
        .def_readwrite("c_reuse_1", &Manipulator::BackupCBFCoeff::c_reuse_1)
        .def_readwrite("c_reuse_2", &Manipulator::BackupCBFCoeff::c_reuse_2)
        .def_readwrite("L_w",       &Manipulator::BackupCBFCoeff::L_w);

    bp::class_<Manipulator::BackupCBFParam>("BackupCBFParam")
        .def(bp::init<>())
        .def_readwrite("N",              &Manipulator::BackupCBFParam::N)
        .def_readwrite("rho",            &Manipulator::BackupCBFParam::rho)
        .add_property("task_links",      bp::make_getter(&Manipulator::BackupCBFParam::task_links, bp::return_value_policy<bp::return_by_value>()),
                                         bp::make_setter(&Manipulator::BackupCBFParam::task_links))
        .def_readwrite("joint_position", &Manipulator::BackupCBFParam::joint_position)
        .def_readwrite("joint_velocity", &Manipulator::BackupCBFParam::joint_velocity)
        .def_readwrite("manipulability", &Manipulator::BackupCBFParam::manipulability)
        .def_readwrite("self_collision", &Manipulator::BackupCBFParam::self_collision);

    bp::class_<MobileManipulator::BackupCBFParam, bp::bases<Manipulator::BackupCBFParam>>("MobileManipulatorBackupCBFParam")
        .def(bp::init<>())
        .def_readwrite("base_position",  &MobileManipulator::BackupCBFParam::base_position)
        .def_readwrite("base_velocity",  &MobileManipulator::BackupCBFParam::base_velocity);

    bp::class_<Manipulator::BackupCBFInfo>("BackupCBFInfo")
        .def(bp::init<>())
        .def_readwrite("updates",        &Manipulator::BackupCBFInfo::updates)
        .def_readwrite("backup_updates", &Manipulator::BackupCBFInfo::backup_updates)
        .def_readwrite("rollouts",       &Manipulator::BackupCBFInfo::rollouts)
        .def_readwrite("C_c",            &Manipulator::BackupCBFInfo::C_c)
        .def_readwrite("C_r",            &Manipulator::BackupCBFInfo::C_r)
        .def_readwrite("T_c",            &Manipulator::BackupCBFInfo::T_c)
        .def_readwrite("qp_success",     &Manipulator::BackupCBFInfo::qp_success)
        .def_readwrite("t",              &Manipulator::BackupCBFInfo::t)
        .def_readwrite("x",              &Manipulator::BackupCBFInfo::x)
        .def_readwrite("v_dot",          &Manipulator::BackupCBFInfo::v_dot)
        .def_readwrite("torque",         &Manipulator::BackupCBFInfo::torque)
        .def_readwrite("t_r",            &Manipulator::BackupCBFInfo::t_r)
        .def_readwrite("x_r",            &Manipulator::BackupCBFInfo::x_r)
        .def_readwrite("N",              &Manipulator::BackupCBFInfo::N)
        .def_readwrite("delta_x",        &Manipulator::BackupCBFInfo::delta_x);

    bp::class_<MobileManipulator::JointIndex>("JointIndex")
        .def(bp::init<>())
        .def_readwrite("virtual_start", &MobileManipulator::JointIndex::virtual_start)
        .def_readwrite("mani_start",    &MobileManipulator::JointIndex::mani_start)
        .def_readwrite("mobi_start",    &MobileManipulator::JointIndex::mobi_start);

    bp::class_<MobileManipulator::ActuatorIndex>("ActuatorIndex")
        .def(bp::init<>())
        .def_readwrite("mani_start", &MobileManipulator::ActuatorIndex::mani_start)
        .def_readwrite("mobi_start", &MobileManipulator::ActuatorIndex::mobi_start);


    bp::class_<TaskSpaceData>("TaskSpaceData")
        .def(bp::init<>())
        .add_property("x",         &get_T,      &set_T)
        .add_property("x_init",    &get_T_init, &set_T_init)
        .add_property("x_desired", &get_T_des,  &set_T_des)
        .def_readwrite("xdot",          &TaskSpaceData::xdot)
        .def_readwrite("xddot",         &TaskSpaceData::xddot)
        .def_readwrite("xdot_init",     &TaskSpaceData::xdot_init)
        .def_readwrite("xddot_init",    &TaskSpaceData::xddot_init)
        .def_readwrite("xdot_desired",       &TaskSpaceData::xdot_desired)
        .def_readwrite("xddot_desired",      &TaskSpaceData::xddot_desired)
        .def_readwrite("current_time",       &TaskSpaceData::current_time)
        .def_readwrite("control_start_time", &TaskSpaceData::control_start_time)
        .def("setZero",    &TaskSpaceData::setZero)
        .def("setInit",    &TaskSpaceData::setInit)
        .def("setDesired", &TaskSpaceData::setDesired)
        .def("Zero",       &TaskSpaceData::Zero).staticmethod("Zero");

    bp::class_<MO_RD, boost::noncopyable>("MobileRobotData", bp::init<const double, const Mobile::KinematicParam&>())
        .def("getVerbose",        &MO_RD::getVerbose)
        .def("updateState",       &MO_RD::updateState)
        .def("initBasePose",      &MO_RD::initBasePose,
             (bp::arg("x") = 0.0, bp::arg("y") = 0.0, bp::arg("yaw") = 0.0))
        .def("computeBaseVel",    &MO_RD::computeBaseVel)
        .def("computeFKJacobian", &MO_RD::computeFKJacobian)
        .def("computeBasePose",   &MO_RD::computeBasePose)
        .def("getWheelNum",       &MO_RD::getWheelNum, bp::return_value_policy<bp::return_by_value>())
        .def("getKineParam",      &MO_RD::getKineParam,     bp::return_internal_reference<>())
        .def("getDt",             &MO_RD::getDt)
        .def("getWheelPosition",  &MO_RD::getWheelPosition, bp::return_internal_reference<>())
        .def("getWheelVelocity",  &MO_RD::getWheelVelocity, bp::return_internal_reference<>())
        .def("getBaseVel",        &MO_RD::getBaseVel,       bp::return_internal_reference<>())
        .def("getFKJacobian",     &MO_RD::getFKJacobian,    bp::return_internal_reference<>())
        .def("getBasePose",       +[](const MO_RD& self){ return self.getBasePose(); })
        ;

    bp::class_<MN_RD, boost::noncopyable>("ManipulatorRobotData", bp::init<const double, const std::string&, const std::string&, const std::string&, const bool>())
        .def("getVerbose",                   &MN_RD::getVerbose)
        .def("updateState",                  &MN_RD::updateState)
        .def("computeMassMatrix",            &MN_RD::computeMassMatrix)
        .def("computeGravity",               &MN_RD::computeGravity)
        .def("computeCoriolis",              &MN_RD::computeCoriolis)
        .def("computeNonlinearEffects",      &MN_RD::computeNonlinearEffects)
        .def("computePose",                  &MN_RD::computePose)
        .def("computeJacobian",              &MN_RD::computeJacobian)
        .def("computeJacobianTimeVariation", &MN_RD::computeJacobianTimeVariation)
        .def("computeVelocity",              &MN_RD::computeVelocity)
        .def("computeMinDistance",           &MN_RD::computeMinDistance)
        .def("computeManipulability",        &MN_RD::computeManipulability)
        .def("getURDFPath",         +[](const MN_RD& self){ return self.getURDFPath(); })
        .def("getSRDFPath",         +[](const MN_RD& self){ return self.getSRDFPath(); })
        .def("getPackagePath",      +[](const MN_RD& self){ return self.getPackagePath(); })
        .def("getDt",                       &MN_RD::getDt)
        .def("getRootLinkName",     +[](const MN_RD& self){ return self.getRootLinkName(); })
        .def("getLinkFrameVector",  +[](const MN_RD& self){ return self.getLinkFrameVector(); })
        .def("getJointFrameVector", +[](const MN_RD& self){ return self.getJointFrameVector(); })
        .def("hasLinkFrame",                 &MN_RD::hasLinkFrame)
        .def("hasJointFrame",                &MN_RD::hasJointFrame)
        .def("getDof",                       &MN_RD::getDof)
        .def("getJointPosition",             &MN_RD::getJointPosition)
        .def("getJointVelocity",             &MN_RD::getJointVelocity)
        .def("getJointPositionLimit",        &MN_RD::getJointPositionLimit, (bp::arg("margin_ratio") = 0.0))
        .def("getJointVelocityLimit",        &MN_RD::getJointVelocityLimit, (bp::arg("margin_ratio") = 0.0))
        .def("getJointAccelerationLimit",    &MN_RD::getJointAccelerationLimit, (bp::arg("margin_ratio") = 0.0))
        .def("getJointJerkLimit",            &MN_RD::getJointJerkLimit, (bp::arg("margin_ratio") = 0.0))
        .def("getJointEffortLimit",          &MN_RD::getJointEffortLimit, (bp::arg("margin_ratio") = 0.0))
        .def("setEffortLimitWithoutGravity", &MN_RD::setEffortLimitWithoutGravity)
        .def("setJointAccelerationLimit",    +[](MN_RD& self, const bp::list& joint_limits)
                                             {
                                                 std::vector<std::tuple<std::string, double, double>> limits;
                                                 for (long i = 0; i < bp::len(joint_limits); ++i)
                                                     limits.emplace_back(bp::extract<std::string>(joint_limits[i][0]),
                                                                         bp::extract<double>(joint_limits[i][1]),
                                                                         bp::extract<double>(joint_limits[i][2]));
                                                 self.setJointAccelerationLimit(limits);
                                             })
        .def("setJointArmature",             +[](MN_RD& self, const bp::list& joint_armature) { self.setJointArmature(toJointValues(joint_armature)); })
        .def("setJointDamping",              +[](MN_RD& self, const bp::list& joint_damping) { self.setJointDamping(toJointValues(joint_damping)); })
        .def("setJointFriction",             +[](MN_RD& self, const bp::list& joint_friction) { self.setJointFriction(toJointValues(joint_friction)); })
        .def("getJointArmature",             +[](const MN_RD& self) { return toList(self.getJointArmature()); })
        .def("getJointDamping",              +[](const MN_RD& self) { return toList(self.getJointDamping()); })
        .def("getJointFriction",             +[](const MN_RD& self) { return toList(self.getJointFriction()); })
        .def("getMassMatrix",                &MN_RD::getMassMatrix)
        .def("getMassMatrixInv",             &MN_RD::getMassMatrixInv)
        .def("getCoriolis",                  &MN_RD::getCoriolis)
        .def("getGravity",                   &MN_RD::getGravity)
        .def("getNonlinearEffects",          &MN_RD::getNonlinearEffects)
        .def("getPose",                      &MN_RD::getPose)
        .def("getJacobian",                  &MN_RD::getJacobian)
        .def("getJacobianTimeVariation",     &MN_RD::getJacobianTimeVariation)
        .def("getVelocity",                  &MN_RD::getVelocity)
        .def("getMinDistance",               &MN_RD::getMinDistance)
        .def("getManipulability",            &MN_RD::getManipulability)
        .def("getJointNames",               +[](const MN_RD& self){ return self.getJointNames(); })
        .def("getJointQIndex",               &MN_RD::getJointQIndex)
        .def("getJointVIndex",               &MN_RD::getJointVIndex);

    typedef bool (MM_RD::*Upd6)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&);
    typedef MatrixXd (MM_RD::*Mat3)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&);
    typedef VectorXd (MM_RD::*Vec3)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&);
    typedef VectorXd (MM_RD::*Vec6)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&);
    typedef Affine3d (MM_RD::*Aff4)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const std::string&);
    typedef MatrixXd (MM_RD::*Mat4)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const std::string&);
    typedef MatrixXd (MM_RD::*Mat7)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const std::string&);
    typedef VectorXd (MM_RD::*Vec7)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const std::string&);
    typedef Manipulator::MinDistResult (MM_RD::*Min9)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const bool&, const bool&, const bool);
    typedef Manipulator::ManipulabilityResult (MM_RD::*Man5)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const bool&, const bool&, const std::string&);

    bp::class_<MM_RD, bp::bases<MN_RD, MO_RD>, boost::noncopyable>("MobileManipulatorRobotData", bp::init<const double, const Mobile::KinematicParam&, const MobileManipulator::JointIndex&, const MobileManipulator::ActuatorIndex&, const std::string&, const std::string&, const std::string&, const bool>())
        .def("getVerbose",                                     &MM_RD::getVerbose)
        .def("updateState",                  static_cast<Upd6>(&MM_RD::updateState))
        .def("computeMassMatrix",            static_cast<Mat3>(&MM_RD::computeMassMatrix))
        .def("computeGravity",               static_cast<Vec3>(&MM_RD::computeGravity))
        .def("computeCoriolis",              static_cast<Vec6>(&MM_RD::computeCoriolis))
        .def("computeNonlinearEffects",      static_cast<Vec6>(&MM_RD::computeNonlinearEffects))
        .def("computeMassMatrixActuated",                      &MM_RD::computeMassMatrixActuated)
        .def("computeGravityActuated",                         &MM_RD::computeGravityActuated)
        .def("computeCoriolisActuated",                        &MM_RD::computeCoriolisActuated)
        .def("computeNonlinearEffectsActuated",                &MM_RD::computeNonlinearEffectsActuated)
        .def("computePose",                  static_cast<Aff4>(&MM_RD::computePose))
        .def("computeJacobian",              static_cast<Mat4>(&MM_RD::computeJacobian))
        .def("computeJacobianTimeVariation", static_cast<Mat7>(&MM_RD::computeJacobianTimeVariation))
        .def("computeVelocity",              static_cast<Vec7>(&MM_RD::computeVelocity))
        .def("computeMinDistance",                        Min9(&MM_RD::computeMinDistance))
        .def("computeSelectionMatrix",                         &MM_RD::computeSelectionMatrix)
        .def("computeJacobianActuated",                        &MM_RD::computeJacobianActuated)
        .def("computeJacobianTimeVariationActuated",           &MM_RD::computeJacobianTimeVariationActuated)
        .def("computeManipulability",                     Man5(&MM_RD::computeManipulability))
        .def("computeMobileFKJacobian",                        &MM_RD::computeMobileFKJacobian)
        .def("computeMobileBaseVel",                           &MM_RD::computeMobileBaseVel)
        .def("getURDFPath",                           +[](const MM_RD& self){ return self.getURDFPath(); })
        .def("getSRDFPath",                           +[](const MM_RD& self){ return self.getSRDFPath(); })
        .def("getPackagePath",                        +[](const MM_RD& self){ return self.getPackagePath(); })
        .def("getDt",                                         &MM_RD::getDt)
        .def("getRootLinkName",                       +[](const MM_RD& self){ return self.getRootLinkName(); })
        .def("getLinkFrameVector",                    +[](const MM_RD& self){ return self.getLinkFrameVector(); })
        .def("getJointFrameVector",                   +[](const MM_RD& self){ return self.getJointFrameVector(); })
        .def("hasLinkFrame",                                   &MM_RD::hasLinkFrame)
        .def("hasJointFrame",                                  &MM_RD::hasJointFrame)
        .def("getActuatorDof",                                &MM_RD::getActuatorDof)
        .def("getManipulatorDof",                              &MM_RD::getManipulatorDof)
        .def("getMobileDof",                                   &MM_RD::getMobileDof)
        .def("getJointIndex",                                  &MM_RD::getJointIndex)
        .def("getActuatorIndex",                               &MM_RD::getActuatorIndex)
        .def("getMobileJointPosition",                         &MM_RD::getMobileJointPosition)
        .def("getVirtualJointPosition",                        &MM_RD::getVirtualJointPosition)
        .def("getManiJointPosition",                           &MM_RD::getManiJointPosition)
        .def("getJointVelocityActuated",                       &MM_RD::getJointVelocityActuated)
        .def("getMobileJointVelocity",                         &MM_RD::getMobileJointVelocity)
        .def("getVirtualJointVelocity",                        &MM_RD::getVirtualJointVelocity)
        .def("getManiJointVelocity",                           &MM_RD::getManiJointVelocity)
        .def("getJointPositionActuated",                       &MM_RD::getJointPositionActuated)
        .def("getMassMatrixActuated",                          &MM_RD::getMassMatrixActuated)
        .def("getMassMatrixActuatedInv",                       &MM_RD::getMassMatrixActuatedInv)
        .def("getGravityActuated",                             &MM_RD::getGravityActuated)
        .def("getCoriolisActuated",                            &MM_RD::getCoriolisActuated)
        .def("getNonlinearEffectsActuated",                    &MM_RD::getNonlinearEffectsActuated)
        .def("getJacobianActuated",                            &MM_RD::getJacobianActuated)
        .def("getJacobianActuatedTimeVariation",               &MM_RD::getJacobianActuatedTimeVariation)
        .def("getSelectionMatrix",                             &MM_RD::getSelectionMatrix)
        .def("getManipulability",                              &MM_RD::getManipulability)
        .def("getMobileFKJacobian",                            &MM_RD::getMobileFKJacobian)
        .def("getMobileBaseVel",                               &MM_RD::getMobileBaseVel)
        .add_property("mani", bp::make_function(+[](MM_RD& self) -> MN_RD& { return self.mani; }, bp::return_internal_reference<>()))
        .add_property("mobi", bp::make_function(+[](MM_RD& self) -> MO_RD& { return self.mobi; }, bp::return_internal_reference<>()))
        .add_property("moma", bp::make_function(+[](MM_RD& self) -> MM_RD& { return self.moma; }, bp::return_internal_reference<>()))
        ;

    bp::class_<MO_RC, boost::noncopyable >("MobileRobotController", bp::init<std::shared_ptr<MO_RD>>())
        .def("computeWheelVel",   &MO_RC::computeWheelVel)
        .def("computeIKJacobian", &MO_RC::computeIKJacobian)
        .def("VelocityCommand",   &MO_RC::VelocityCommand);

    bp::class_<MN_RC, boost::noncopyable >("ManipulatorRobotController", bp::init<std::shared_ptr<MN_RD>>())
        .def("setQPSolver",                                                                  &MN_RC::setQPSolver)
        .def("getQPSolver",                                                                  &MN_RC::getQPSolver)
        .def("setJointGain",                                                                                                                                          &MN_RC::setJointGain)
        .def("setJointKpGain",                                                                                                                                        &MN_RC::setJointKpGain)
        .def("setJointKvGain",                                                                                                                                        &MN_RC::setJointKvGain)
        .def("setIKGain",                                                   static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&)>(&MN_RC::setIKGain))
        .def("setIKGain",                                                   static_cast<void (MN_RC::*)(const Vector6d&)>(&MN_RC::setIKGain))
        .def("setIDGain",                                                   static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&, const std::map<std::string, Vector6d>&)>(&MN_RC::setIDGain))
        .def("setIDGain",                                                   static_cast<void (MN_RC::*)(const Vector6d&, const Vector6d&)>(&MN_RC::setIDGain))
        .def("setIDKpGain",                                                 static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&)>(&MN_RC::setIDKpGain))
        .def("setIDKpGain",                                                 static_cast<void (MN_RC::*)(const Vector6d&)>(&MN_RC::setIDKpGain))
        .def("setIDKvGain",                                                 static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&)>(&MN_RC::setIDKvGain))
        .def("setIDKvGain",                                                 static_cast<void (MN_RC::*)(const Vector6d&)>(&MN_RC::setIDKvGain))
        .def("setQPIKGain", static_cast<void (MN_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setQPIKGain))
        .def("setQPIKGain", static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setQPIKGain))
        .def("setQPIKTrackingGain",                        static_cast<void (MN_RC::*)(const Vector6d&)>(&MN_RC::setQPIKTrackingGain))
        .def("setQPIKTrackingGain",                        static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&)>(&MN_RC::setQPIKTrackingGain))
        .def("setQPIKJointVelGain",                                            &MN_RC::setQPIKJointVelGain)
        .def("setQPIKJointAccGain",                                            &MN_RC::setQPIKJointAccGain)
        .def("setQPIDGain", static_cast<void (MN_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setQPIDGain))
        .def("setQPIDGain", static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setQPIDGain))
        .def("setQPIDTrackingGain",                        static_cast<void (MN_RC::*)(const Vector6d&)>(&MN_RC::setQPIDTrackingGain))
        .def("setQPIDTrackingGain",                        static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&)>(&MN_RC::setQPIDTrackingGain))
        .def("setQPIDJointVelGain",                                            &MN_RC::setQPIDJointVelGain)
        .def("setQPIDJointAccGain",                                            &MN_RC::setQPIDJointAccGain)
        .def("setHQPIKGain", static_cast<void (MN_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setHQPIKGain))
        .def("setHQPIKGain", static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setHQPIKGain))
        .def("setHQPIKTrackingGain",                       static_cast<void (MN_RC::*)(const Vector6d&)>(&MN_RC::setHQPIKTrackingGain))
        .def("setHQPIKTrackingGain",                       static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&)>(&MN_RC::setHQPIKTrackingGain))
        .def("setHQPIKJointVelGain",                                           &MN_RC::setHQPIKJointVelGain)
        .def("setHQPIKJointAccGain",                                           &MN_RC::setHQPIKJointAccGain)
        .def("setHQPIDGain", static_cast<void (MN_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setHQPIDGain))
        .def("setHQPIDGain", static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setHQPIDGain))
        .def("setHQPIDTrackingGain",                       static_cast<void (MN_RC::*)(const Vector6d&)>(&MN_RC::setHQPIDTrackingGain))
        .def("setHQPIDTrackingGain",                       static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&)>(&MN_RC::setHQPIDTrackingGain))
        .def("setHQPIDJointVelGain",                                           &MN_RC::setHQPIDJointVelGain)
        .def("setHQPIDJointAccGain",                                           &MN_RC::setHQPIDJointAccGain)
        .def("moveJointPositionCubic",                                                                                                                                &MN_RC::moveJointPositionCubic)
        .def("moveJointVelocityCubic",                                                                                                                                &MN_RC::moveJointVelocityCubic)
        .def("moveJointTorqueStep",                                                                     static_cast<VectorXd (MN_RC::*)(const Eigen::Ref<const VectorXd>&, const bool)>(&MN_RC::moveJointTorqueStep))
        .def("moveJointTorqueStep",                                                    static_cast<VectorXd (MN_RC::*)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const bool)>(&MN_RC::moveJointTorqueStep))
        .def("moveJointTorqueCubic",                                                                                                                                  &MN_RC::moveJointTorqueCubic)
        .def("CLIK",                                                                                                         &MN_RC_CLIK_tuple)
        .def("CLIK",                                                                                                         &MN_RC_CLIK_no_null_tuple)
        .def("CLIKStep",                                                                                                     &MN_RC_CLIKStep_tuple)
        .def("CLIKStep",                                                                                                     &MN_RC_CLIKStep_no_null_tuple)
        .def("CLIKCubic",                                                                                                    &MN_RC_CLIKCubic_tuple)
        .def("CLIKCubic",                                                                                                    &MN_RC_CLIKCubic_no_null_tuple)
        .def("OSF",                                                                                                          &MN_RC_OSF_tuple)
        .def("OSF",                                                                                                          &MN_RC_OSF_no_null_tuple)
        .def("OSFStep",                                                                                                      &MN_RC_OSFStep_tuple)
        .def("OSFStep",                                                                                                      &MN_RC_OSFStep_no_null_tuple)
        .def("OSFCubic",                                                                                                     &MN_RC_OSFCubic_tuple)
        .def("OSFCubic",                                                                                                     &MN_RC_OSFCubic_no_null_tuple)
        .def("QPIK",                                                                                 &MN_RC_QPIK_tuple)
        .def("QPIKStep",                                                                             &MN_RC_QPIKStep_tuple)
        .def("QPIKCubic",                                                                            &MN_RC_QPIKCubic_tuple)
        .def("QPID",                                                                                 &MN_RC_QPID_tuple)
        .def("QPIDStep",                                                                             &MN_RC_QPIDStep_tuple)
        .def("QPIDCubic",                                                                            &MN_RC_QPIDCubic_tuple)
        .def("resetQPID",                                                                            &MN_RC::resetQPID)
        .def("HQPIK",                                                                                &MN_RC_HQPIK_tuple)
        .def("HQPIKStep",                                                                            &MN_RC_HQPIKStep_tuple)
        .def("HQPIKCubic",                                                                           &MN_RC_HQPIKCubic_tuple)
        .def("HQPID",                                                                                &MN_RC_HQPID_tuple)
        .def("HQPIDStep",                                                                            &MN_RC_HQPIDStep_tuple)
        .def("HQPIDCubic",                                                                           &MN_RC_HQPIDCubic_tuple)
        .def("setBackupCBFParam",                                                             &MN_RC::setBackupCBFParam)
        .def("calibrateBackupCBFParam",                                                       &MN_RC::calibrateBackupCBFParam)
        .def("setBackupCBFGain", static_cast<void (MN_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setBackupCBFGain))
        .def("setBackupCBFGain", static_cast<void (MN_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MN_RC::setBackupCBFGain))
        .def("setBackupCBFThread",                                                            &MN_RC::setBackupCBFThread)
        .def("BackupCBF",                                                                     &MN_RC_BackupCBF_tuple)
        .def("BackupCBFStep",                                                                 &MN_RC_BackupCBFStep_tuple)
        .def("BackupCBFCubic",                                                                &MN_RC_BackupCBFCubic_tuple)
        .def("getBackupCBFInfo",                                                              &MN_RC::getBackupCBFInfo)
        .def("resetBackupCBFInfo",                                                            &MN_RC::resetBackupCBFInfo)
        .def("resetBackupCBF",                                                                &MN_RC::resetBackupCBF)
        ;

    typedef VectorXd (MN_RC::*CLIKStep1)(const Affine3d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const std::string&);

    bp::class_<MM_RC, boost::noncopyable>("MobileManipulatorRobotController", bp::init<std::shared_ptr<MM_RD>>())
        .def("setQPSolver",                                                                  &MM_RC::setQPSolver)
        .def("getQPSolver",                                                                  &MM_RC::getQPSolver)
        .def("setManipulatorJointGain",                                                                                      &MM_RC::setManipulatorJointGain)
        .def("setManipulatorJointKpGain",                                                                                    &MM_RC::setManipulatorJointKpGain)
        .def("setManipulatorJointKvGain",                                                                                    &MM_RC::setManipulatorJointKvGain)
        .def("setIKGain",                                                   static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&)>(&MM_RC::setIKGain))
        .def("setIKGain",                                                   static_cast<void (MM_RC::*)(const Vector6d&)>(&MM_RC::setIKGain))
        .def("setIDGain",                                                   static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&, const std::map<std::string, Vector6d>&)>(&MM_RC::setIDGain))
        .def("setIDGain",                                                   static_cast<void (MM_RC::*)(const Vector6d&, const Vector6d&)>(&MM_RC::setIDGain))
        .def("setIDKpGain",                                                 static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&)>(&MM_RC::setIDKpGain))
        .def("setIDKpGain",                                                 static_cast<void (MM_RC::*)(const Vector6d&)>(&MM_RC::setIDKpGain))
        .def("setIDKvGain",                                                 static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&)>(&MM_RC::setIDKvGain))
        .def("setIDKvGain",                                                 static_cast<void (MM_RC::*)(const Vector6d&)>(&MM_RC::setIDKvGain))
        .def("setQPIKGain", static_cast<void (MM_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setQPIKGain))
        .def("setQPIKGain", static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setQPIKGain))
        .def("setQPIKTrackingGain",                        static_cast<void (MM_RC::*)(const Vector6d&)>(&MM_RC::setQPIKTrackingGain))
        .def("setQPIKTrackingGain",                        static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&)>(&MM_RC::setQPIKTrackingGain))
        .def("setQPIKJointVelGain",                                            &MM_RC::setQPIKJointVelGain)
        .def("setQPIKJointAccGain",                                            &MM_RC::setQPIKJointAccGain)
        .def("setQPIDGain", static_cast<void (MM_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setQPIDGain))
        .def("setQPIDGain", static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setQPIDGain))
        .def("setQPIDTrackingGain",                        static_cast<void (MM_RC::*)(const Vector6d&)>(&MM_RC::setQPIDTrackingGain))
        .def("setQPIDTrackingGain",                        static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&)>(&MM_RC::setQPIDTrackingGain))
        .def("setQPIDJointVelGain",                                            &MM_RC::setQPIDJointVelGain)
        .def("setQPIDJointAccGain",                                            &MM_RC::setQPIDJointAccGain)
        .def("setHQPIKGain", static_cast<void (MM_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setHQPIKGain))
        .def("setHQPIKGain", static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setHQPIKGain))
        .def("setHQPIKTrackingGain",                       static_cast<void (MM_RC::*)(const Vector6d&)>(&MM_RC::setHQPIKTrackingGain))
        .def("setHQPIKTrackingGain",                       static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&)>(&MM_RC::setHQPIKTrackingGain))
        .def("setHQPIKJointVelGain",                                           &MM_RC::setHQPIKJointVelGain)
        .def("setHQPIKJointAccGain",                                           &MM_RC::setHQPIKJointAccGain)
        .def("setHQPIDGain", static_cast<void (MM_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setHQPIDGain))
        .def("setHQPIDGain", static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setHQPIDGain))
        .def("setHQPIDTrackingGain",                       static_cast<void (MM_RC::*)(const Vector6d&)>(&MM_RC::setHQPIDTrackingGain))
        .def("setHQPIDTrackingGain",                       static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&)>(&MM_RC::setHQPIDTrackingGain))
        .def("setHQPIDJointVelGain",                                           &MM_RC::setHQPIDJointVelGain)
        .def("setHQPIDJointAccGain",                                           &MM_RC::setHQPIDJointAccGain)
        .def("computeMobileWheelVel",                                                                                        &MM_RC::computeMobileWheelVel)
        .def("computeMobileIKJacobian",                                                                                      &MM_RC::computeMobileIKJacobian)
        .def("MobileVelocityCommand",                                                                                        &MM_RC::MobileVelocityCommand)
        .def("moveManipulatorJointPositionCubic",                                                                            &MM_RC::moveManipulatorJointPositionCubic)
        .def("moveManipulatorJointVelocityCubic",                                                                            &MM_RC::moveManipulatorJointVelocityCubic)
        .def("moveManipulatorJointTorqueStep",                  static_cast<VectorXd(MM_RC::*)(const Eigen::Ref<const VectorXd>&, const bool)>(&MM_RC::moveManipulatorJointTorqueStep))
        .def("moveManipulatorJointTorqueStep", static_cast<VectorXd(MM_RC::*)(const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&, const bool)>(&MM_RC::moveManipulatorJointTorqueStep))
        .def("moveManipulatorJointTorqueCubic",                                                                              &MM_RC::moveManipulatorJointTorqueCubic)
        .def("CLIK",                                                                                                         &MM_RC_CLIK_tuple)
        .def("CLIK",                                                                                                         &MM_RC_CLIK_no_null_tuple)
        .def("CLIKStep",                                                                                                     &MM_RC_CLIKStep_tuple)
        .def("CLIKStep",                                                                                                     &MM_RC_CLIKStep_no_null_tuple)
        .def("CLIKCubic",                                                                                                    &MM_RC_CLIKCubic_tuple)
        .def("CLIKCubic",                                                                                                    &MM_RC_CLIKCubic_no_null_tuple)
        .def("OSF",                                                                                                          &MM_RC_OSF_tuple)
        .def("OSF",                                                                                                          &MM_RC_OSF_no_null_tuple)
        .def("OSFStep",                                                                                                      &MM_RC_OSFStep_tuple)
        .def("OSFStep",                                                                                                      &MM_RC_OSFStep_no_null_tuple)
        .def("OSFCubic",                                                                                                     &MM_RC_OSFCubic_tuple)
        .def("OSFCubic",                                                                                                     &MM_RC_OSFCubic_no_null_tuple)
        .def("QPIK",                                                                                                         &MM_RC_QPIK_tuple)
        .def("QPIKStep",                                                                                                     &MM_RC_QPIKStep_tuple)
        .def("QPIKCubic",                                                                                                    &MM_RC_QPIKCubic_tuple)
        .def("QPID",                                                                                                         &MM_RC_QPID_tuple)
        .def("QPIDStep",                                                                                                     &MM_RC_QPIDStep_tuple)
        .def("QPIDCubic",                                                                                                    &MM_RC_QPIDCubic_tuple)
        .def("resetQPID",                                                                                                    &MM_RC::resetQPID)
        .def("HQPIK",                                                                                                        &MM_RC_HQPIK_tuple)
        .def("HQPIKStep",                                                                                                    &MM_RC_HQPIKStep_tuple)
        .def("HQPIKCubic",                                                                                                   &MM_RC_HQPIKCubic_tuple)
        .def("HQPID",                                                                                                        &MM_RC_HQPID_tuple)
        .def("HQPIDStep",                                                                                                    &MM_RC_HQPIDStep_tuple)
        .def("HQPIDCubic",                                                                                                   &MM_RC_HQPIDCubic_tuple)
        .def("setBackupCBFParam",                                                                                     &MM_RC::setBackupCBFParam)
        .def("calibrateBackupCBFParam",                                                                               &MM_RC::calibrateBackupCBFParam)
        .def("setBackupCBFGain", static_cast<void (MM_RC::*)(const Vector6d&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setBackupCBFGain))
        .def("setBackupCBFGain", static_cast<void (MM_RC::*)(const std::map<std::string, Vector6d>&, const Eigen::Ref<const VectorXd>&, const Eigen::Ref<const VectorXd>&)>(&MM_RC::setBackupCBFGain))
        .def("setBackupCBFThread",                                                                                    &MM_RC::setBackupCBFThread)
        .def("BackupCBF",                                                                                             &MM_RC_BackupCBF_tuple)
        .def("BackupCBFStep",                                                                                         &MM_RC_BackupCBFStep_tuple)
        .def("BackupCBFCubic",                                                                                        &MM_RC_BackupCBFCubic_tuple)
        .def("getBackupCBFInfo",                                                                                      &MM_RC::getBackupCBFInfo)
        .def("resetBackupCBFInfo",                                                                                    &MM_RC::resetBackupCBFInfo)
        .def("resetBackupCBF",                                                                                        &MM_RC::resetBackupCBF)
        .add_property("mani", bp::make_function(+[](MM_RC& self) -> MN_RC& { return self.mani; }, bp::return_internal_reference<>()))
        .add_property("mobi", bp::make_function(+[](MM_RC& self) -> MO_RC& { return self.mobi; }, bp::return_internal_reference<>()))
        .add_property("moma", bp::make_function(+[](MM_RC& self) -> MM_RC& { return self.moma; }, bp::return_internal_reference<>()))
        ;
}
