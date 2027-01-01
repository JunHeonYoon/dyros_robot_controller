# Copyright 2026 Electronics and Telecommunications Research Institute (ETRI)
#
# Developed by Yoon Junheon at the Dynamic Robotic Systems Laboratory (DYROS),
# Seoul National University, under a research agreement with ETRI.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from typing import List, Tuple
import numpy as np
from drc import KinematicParam, JointIndex, ActuatorIndex
import dyros_robot_controller_cpp_wrapper as drc_cpp
from ._proxy import _ManiDataProxy, _MobiDataProxy


class RobotData(drc_cpp.MobileManipulatorRobotData):
    """
    Abstract base class for mobile manipulator robot data.
    
    This class combines the functionality of a mobile base and a manipulator base.
    It provides methods for updating the state, computing kinematics and dynamics,
    and accessing kinematic parameters for both the mobile base and the manipulator.
    It supports a mobile manipulator with a floating base, manipulator joints, and mobile wheel joints.
    """
    def __init__(self,
                 dt: float,
                 mobile_param: KinematicParam,
                 joint_idx: JointIndex,
                 actuator_idx: ActuatorIndex,
                 urdf_path: str,
                 srdf_path: str="",
                 packages_path: str="",
                 use_xml: bool=False,
                 ):
        """
        Constructor.

        Parameters:
            dt            : (float) Control loop time step in seconds.
            mobile_param  : (KinematicParam) Kinematic parameter structure of the mobile base containing drive type and geometry.
            joint_idx     : (JointIndex) Joint index structure containing starting indices for virtual, manipulator, and mobile joints.
            actuator_idx  : (ActuatorIndex) Actuator index structure containing starting indices for manipulator and mobile actuators.
            urdf_path     : (str) URDF file path or URDF XML string when use_xml is True.
            srdf_path     : (str) SRDF file path or SRDF XML string when use_xml is True.
            packages_path : (str) Path to the packages directory.
            use_xml       : (bool) If True, treat urdf_path/srdf_path as XML strings.
        """
        self._dt = float(dt)
        self._mobile_kine_param = mobile_param
        self._joint_idx = joint_idx
        self._actuator_idx = actuator_idx
        super().__init__(self._dt,
                         self._mobile_kine_param.cpp(),
                         self._joint_idx.cpp(),
                         self._actuator_idx.cpp(),
                         urdf_path,
                         srdf_path,
                         packages_path,
                         use_xml,
                         )
        self.mani_dof     = int(super().getManipulatorDof())
        self.mobi_dof     = int(super().getMobileDof())
        self.virtual_dof  = 3
        self.actuated_dof = int(super().getActuatorDof())

        # Backing stores for sub-object proxies
        self._mani_proxy = _ManiDataProxy(super().mani, self)
        self._mobi_proxy = _MobiDataProxy(super().mobi, self)

    @property
    def moma(self):
        """Return self as the mobile manipulator sub-object."""
        return self

    @property
    def mani(self):
        """Return the manipulator sub-object proxy."""
        return self._mani_proxy

    @property
    def mobi(self):
        """Return the mobile base sub-object proxy."""
        return self._mobi_proxy

    def get_verbose(self) -> str:
        """
        Print current mobile manipulator state and parameters in formatted text.

        Return:
            (str) Human-readable debug information string.
        """
        return super().getVerbose()

    def get_dt(self) -> float:
        """
        Get control time step.

        Return:
            (float) Control loop time step in seconds.
        """
        return float(super().getDt())

    def update_state(self,
                     q_virtual: np.ndarray,
                     q_mobile: np.ndarray,
                     q_mani: np.ndarray,
                     qdot_virtual: np.ndarray,
                     qdot_mobile: np.ndarray,
                     qdot_mani: np.ndarray,
                     ) -> bool:
        """
        Update internal mobile manipulator robot data.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_virtual : (np.ndarray) Joint velocities of the floating base.
            qdot_mobile  : (np.ndarray) Joint velocities of the wheels.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.

        Return:
            (bool) True if state update is successful.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        qdot_virtual = qdot_virtual.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert qdot_virtual.size == self.virtual_dof, f"Size of qdot_virtual {qdot_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().updateState(q_virtual,
                                   q_mobile,
                                   q_mani,
                                   qdot_virtual,
                                   qdot_mobile,
                                   qdot_mani,
                                   )

    # ================================ Compute Functions ================================
    # Wholebody joint space
    def compute_mass_matrix(self, q_virtual: np.ndarray, q_mobile: np.ndarray, q_mani: np.ndarray) -> np.ndarray:
        """
        Compute the mass matrix of the whole body.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.

        Return:
            (np.ndarray) Mass matrix of the whole body.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeMassMatrix(q_virtual, q_mobile, q_mani)

    def compute_gravity(self, q_virtual: np.ndarray, q_mobile: np.ndarray, q_mani: np.ndarray) -> np.ndarray:
        """
        Compute the gravity vector of the whole body.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.

        Return:
            (np.ndarray) Gravity vector of the whole body.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeGravity(q_virtual, q_mobile, q_mani)

    def compute_coriolis(self,
                         q_virtual: np.ndarray,
                         q_mobile: np.ndarray,
                         q_mani: np.ndarray,
                         qdot_virtual: np.ndarray,
                         qdot_mobile: np.ndarray,
                         qdot_mani: np.ndarray,
                         ) -> np.ndarray:
        """
        Compute the coriolis vector of the whole body.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_virtual : (np.ndarray) Joint velocities of the floating base.
            qdot_mobile  : (np.ndarray) Joint velocities of the wheels.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.

        Return:
            (np.ndarray) Coriolis vector of the whole body.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        qdot_virtual = qdot_virtual.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert qdot_virtual.size == self.virtual_dof, f"Size of qdot_virtual {qdot_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeCoriolis(q_virtual, q_mobile, q_mani, qdot_virtual, qdot_mobile, qdot_mani)

    def compute_nonlinear_effects(self,
                                  q_virtual: np.ndarray,
                                  q_mobile: np.ndarray,
                                  q_mani: np.ndarray,
                                  qdot_virtual: np.ndarray,
                                  qdot_mobile: np.ndarray,
                                  qdot_mani: np.ndarray,
                                  ) -> np.ndarray:
        """
        Compute the nonlinear effects vector of the whole body.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_virtual : (np.ndarray) Joint velocities of the floating base.
            qdot_mobile  : (np.ndarray) Joint velocities of the wheels.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.

        Return:
            (np.ndarray) Nonlinear effects vector of the whole body.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        qdot_virtual = qdot_virtual.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert qdot_virtual.size == self.virtual_dof, f"Size of qdot_virtual {qdot_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeNonlinearEffects(q_virtual, q_mobile, q_mani, qdot_virtual, qdot_mobile, qdot_mani)

    def compute_mass_matrix_actuated(self, q_virtual: np.ndarray, q_mobile: np.ndarray, q_mani: np.ndarray) -> np.ndarray:
        """
        Compute the mass matrix of the whole body, excluding the floating base.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.

        Return:
            (np.ndarray) Mass matrix of the actuated joints.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeMassMatrixActuated(q_virtual, q_mobile, q_mani)

    def compute_gravity_actuated(self, q_virtual: np.ndarray, q_mobile: np.ndarray, q_mani: np.ndarray) -> np.ndarray:
        """
        Compute the gravity vector of the whole body, excluding the floating base.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.

        Return:
            (np.ndarray) Gravity vector of the actuated joints.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeGravityActuated(q_virtual, q_mobile, q_mani)

    def compute_coriolis_actuated(self,
                                  q_virtual: np.ndarray,
                                  q_mobile: np.ndarray,
                                  q_mani: np.ndarray,
                                  qdot_mobile: np.ndarray,
                                  qdot_mani: np.ndarray,) -> np.ndarray:
        """
        Compute the coriolis vector of the whole body, excluding the floating base.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_mobile  : (np.ndarray) Wheel velocities.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.

        Return:
            (np.ndarray) Coriolis vector of the actuated joints.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeCoriolisActuated(q_virtual, q_mobile, q_mani, qdot_mobile, qdot_mani)

    def compute_nonlinear_effects_actuated(self,
                                           q_virtual: np.ndarray,
                                           q_mobile: np.ndarray,
                                           q_mani: np.ndarray,
                                           qdot_mobile: np.ndarray,
                                           qdot_mani: np.ndarray,
                                           ) -> np.ndarray:
        """
        Compute the nonlinear effects vector of the whole body, excluding the floating base.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_mobile  : (np.ndarray) Wheel velocities.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.

        Return:
            (np.ndarray) Nonlinear effects vector of the actuated joints.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeNonlinearEffectsActuated(q_virtual, q_mobile, q_mani, qdot_mobile, qdot_mani)

    # Wholebody task space
    def compute_pose(self, q_virtual: np.ndarray, q_mobile: np.ndarray, q_mani: np.ndarray, link_name: str) -> np.ndarray:
        """
        Compute the pose of the link in the task space.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            link_name    : (str) Name of the link.

        Return:
            (np.ndarray) Pose of the link in the task space.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computePose(q_virtual, q_mobile, q_mani, link_name)

    def compute_jacobian(self, q_virtual: np.ndarray, q_mobile: np.ndarray, q_mani: np.ndarray, link_name: str) -> np.ndarray:
        """
        Compute the Jacobian of the link.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            link_name    : (str) Name of the link.

        Return:
            (np.ndarray) Jacobian of the link.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeJacobian(q_virtual, q_mobile, q_mani, link_name)

    def compute_jacobian_time_variation(self,
                                        q_virtual: np.ndarray,
                                        q_mobile: np.ndarray,
                                        q_mani: np.ndarray,
                                        qdot_virtual: np.ndarray,
                                        qdot_mobile: np.ndarray,
                                        qdot_mani: np.ndarray,
                                        link_name: str,
                                        ) -> np.ndarray:
        """
        Compute the Jacobian time variation of the link.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_virtual : (np.ndarray) Joint velocities of the floating base.
            qdot_mobile  : (np.ndarray) Wheel velocities.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.
            link_name    : (str) Name of the link.

        Return:
            (np.ndarray) Jacobian time variation of the link.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        qdot_virtual = qdot_virtual.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert qdot_virtual.size == self.virtual_dof, f"Size of qdot_virtual {qdot_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeJacobianTimeVariation(q_virtual, q_mobile, q_mani, qdot_virtual, qdot_mobile, qdot_mani, link_name)

    def compute_velocity(self,
                         q_virtual: np.ndarray,
                         q_mobile: np.ndarray,
                         q_mani: np.ndarray,
                         qdot_virtual: np.ndarray,
                         qdot_mobile: np.ndarray,
                         qdot_mani: np.ndarray,
                         link_name: str,
                         ) -> np.ndarray:
        """
        Compute the velocity of the link in the task space.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_virtual : (np.ndarray) Joint velocities of the floating base.
            qdot_mobile  : (np.ndarray) Wheel velocities.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.
            link_name    : (str) Name of the link.

        Return:
            (np.ndarray) Velocity of the link in the task space.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        qdot_virtual = qdot_virtual.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert qdot_virtual.size == self.virtual_dof, f"Size of qdot_virtual {qdot_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeVelocity(q_virtual, q_mobile, q_mani, qdot_virtual, qdot_mobile, qdot_mani, link_name,)

    def compute_min_distance(self,
                             q_virtual: np.ndarray,
                             q_mobile: np.ndarray,
                             q_mani: np.ndarray,
                             qdot_virtual: np.ndarray,
                             qdot_mobile: np.ndarray,
                             qdot_mani: np.ndarray,
                             with_grad: bool,
                             with_graddot: bool,
                             verbose: bool = False,
                             )->Tuple[float, np.ndarray, np.ndarray]:
        """
        Compute the minimum pairwise distance between the robot's collision meshes and (optionally) its time variations.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_virtual : (np.ndarray) Joint velocities of the floating base.
            qdot_mobile  : (np.ndarray) Wheel velocities.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.
            with_grad    : (bool) If true, computes the gradient of the minimum distance.
            with_graddot : (bool) If true, computes the gradient time variation of the minimum distance.
            verbose      : (bool) If true, prints the closest pair of links and their minimum distance.

        Return:
            (Tuple[float, np.ndarray, np.ndarray]) Minimum distance, its gradient, and its gradient time variation.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        qdot_virtual = qdot_virtual.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert qdot_virtual.size == self.virtual_dof, f"Size of qdot_virtual {qdot_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        min_result = super().computeMinDistance(q_virtual, q_mobile, q_mani, qdot_virtual, qdot_mobile, qdot_mani, with_grad, with_graddot, verbose)
        return min_result.distance, min_result.grad, min_result.grad_dot
    
    def compute_selection_matrix(self, q_virtual: np.ndarray, q_mobile: np.ndarray) -> np.ndarray:
        """
        Compute the selection matrix that excludes floating base.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.

        Return:
            (np.ndarray) Selection matrix.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        return super().computeSelectionMatrix(q_virtual, q_mobile)

    def compute_jacobian_actuated(self, q_virtual: np.ndarray, q_mobile: np.ndarray, q_mani: np.ndarray, link_name: str) -> np.ndarray:
        """
        Compute the Jacobian of the link excluding the floating base.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            link_name    : (str) Name of the link.

        Return:
            (np.ndarray) Jacobian of the link for the actuated joints.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        return  super().computeJacobianActuated(q_virtual, q_mobile, q_mani, link_name)

    def compute_jacobian_time_variation_actuated(self,
                                                 q_virtual: np.ndarray,
                                                 q_mobile: np.ndarray,
                                                 q_mani: np.ndarray,
                                                 qdot_virtual: np.ndarray,
                                                 qdot_mobile: np.ndarray,
                                                 qdot_mani: np.ndarray,
                                                 link_name: str,
                                                 ) -> np.ndarray:
        """
        Compute the Jacobian time variation of the link excluding the floating base.

        Parameters:
            q_virtual    : (np.ndarray) Joint positions of the floating base.
            q_mobile     : (np.ndarray) Wheel positions.
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_virtual : (np.ndarray) Joint velocities of the floating base.
            qdot_mobile  : (np.ndarray) Wheel velocities.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.
            link_name    : (str) Name of the link.

        Return:
            (np.ndarray) Jacobian time variation of the link for the actuated joints.
        """
        q_virtual = q_virtual.reshape(-1)
        q_mobile = q_mobile.reshape(-1)
        q_mani = q_mani.reshape(-1)
        qdot_virtual = qdot_virtual.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_virtual.size    == self.virtual_dof, f"Size of q_virtual {q_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert qdot_virtual.size == self.virtual_dof, f"Size of qdot_virtual {qdot_virtual.size} is not equal to virtual_dof {self.virtual_dof}"
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        return super().computeJacobianTimeVariationActuated(q_virtual, q_mobile, q_mani, qdot_virtual, qdot_mobile, qdot_mani, link_name)

    # Manipulator taskspace
    def compute_manipulability(self,
                               q_mani: np.ndarray,
                               qdot_mani: np.ndarray,
                               with_grad: bool,
                               with_graddot: bool,
                               link_name: str,
                               ):
        """
        Compute the manipulability of the link.(which indicates how well the link can move at current joint configuration) and (optionally) its time variations.

        Parameters:
            q_mani       : (np.ndarray) Joint positions of the manipulator.
            qdot_mani    : (np.ndarray) Joint velocities of the manipulator.
            with_grad    : (bool) If true, computes the gradient of the manipulability.
            with_graddot : (bool) If true, computes the gradient time variation of the manipulability.
            link_name    : (str) Name of the link.

        Return:
            (Tuple[float, np.ndarray, np.ndarray]) Manipulability, its gradient, and its gradient time variation.
        """
        q_mani = q_mani.reshape(-1)
        qdot_mani = qdot_mani.reshape(-1)
        assert q_mani.size       == self.mani_dof, f"Size of q_mani {q_mani.size} is not equal to mani_dof {self.mani_dof}"
        assert qdot_mani.size    == self.mani_dof, f"Size of qdot_mani {qdot_mani.size} is not equal to mani_dof {self.mani_dof}"
        mani_result = super().computeManipulability(q_mani, qdot_mani, with_grad, with_graddot, link_name)
        return mani_result.manipulability, mani_result.grad, mani_result.grad_dot

    # Mobile
    def compute_mobile_FK_jacobian(self, q_mobile: np.ndarray) -> np.ndarray:
        """
        Compute the Jacobian of the mobile base specific to the configured drive type.

        Parameters:
            q_mobile     : (np.ndarray) Wheel positions.

        Return:
            (np.ndarray) Jacobian of the mobile base.
        """
        q_mobile = q_mobile.reshape(-1)
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        return super().computeMobileFKJacobian(q_mobile)

    def compute_mobile_base_vel(self, q_mobile: np.ndarray, qdot_mobile: np.ndarray) -> np.ndarray:
        """
        Compute the velocity of the mobile base.

        Parameters:
            q_mobile    : (np.ndarray) Wheel positions.
            qdot_mobile : (np.ndarray) Wheel velocities.

        Return:
            (np.ndarray) Base velocity vector [vx, vy, wz].
        """
        q_mobile = q_mobile.reshape(-1)
        qdot_mobile = qdot_mobile.reshape(-1)
        assert q_mobile.size     == self.mobi_dof, f"Size of q_mobile {q_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        assert qdot_mobile.size  == self.mobi_dof, f"Size of qdot_mobile {qdot_mobile.size} is not equal to mobi_dof {self.mobi_dof}"
        return super().computeMobileBaseVel(q_mobile, qdot_mobile)

    # ================================ Get Functions ================================
    def get_urdf_path(self) -> str:
        """
        Get the configured URDF source path.

        Return:
            (str) URDF path string.
        """
        return super().getURDFPath()
    def get_srdf_path(self) -> str:
        """
        Get the configured SRDF source path.

        Return:
            (str) SRDF path string.
        """
        return super().getSRDFPath()
    def get_packages_path(self) -> str:
        """
        Get the configured package search path.

        Return:
            (str) Package path string.
        """
        return super().getPackagePath()
    def get_root_link_name(self) -> str:
        """
        Get the root link name of the current robot model.

        Return:
            (str) Root link name.
        """
        return super().getRootLinkName()
    def get_link_frame_vector(self) -> list:
        """
        Get all link frame names discovered from the model.

        Return:
            (list) Link frame name list.
        """
        return super().getLinkFrameVector()
    def get_joint_frame_vector(self) -> list:
        """
        Get all joint frame names discovered from the model.

        Return:
            (list) Joint frame name list.
        """
        return super().getJointFrameVector()
    def has_link_frame(self, name:str) -> bool:
        """
        Check whether a link frame exists in the model.

        Parameters:
            name : (str) Link frame name.

        Return:
            (bool) True if the link frame exists.
        """
        return super().hasLinkFrame(name)
    def has_joint_frame(self, name:str) -> bool:
        """
        Check whether a joint frame exists in the model.

        Parameters:
            name : (str) Joint frame name.

        Return:
            (bool) True if the joint frame exists.
        """
        return super().hasJointFrame(name)
    
    def get_dof(self) -> int:
        """
        Get the degrees of freedom of the manipulator.

        Return:
            (int) Degrees of freedom of the manipulator.
        """
        return super().getDof()
    
    def get_actuator_dof(self) -> int:
        """
        Get the number of actuated joints.

        Return:
            (int) Number of actuated joints.
        """
        return int(super().getActuatorDof())

    def get_manipulator_dof(self) -> int:
        """
        Get the degrees of freedom of the manipulator.

        Return:
            (int) Degrees of freedom of the manipulator.
        """
        return int(super().getManipulatorDof())

    def get_mobile_dof(self) -> int:
        """
        Get the degrees of freedom of the mobile base.

        Return:
            (int) Degrees of freedom of the mobile base.
        """
        return int(super().getMobileDof())

    def get_joint_index(self) -> JointIndex:
        """
        Get the full joint index.

        Return:
            (JointIndex) Joint index structure containing starting indices for virtual, manipulator, and mobile joints.
        """
        return self._joint_idx

    def get_actuator_index(self) -> ActuatorIndex:
        """
        Get the actuator joint index.

        Return:
            (ActuatorIndex) Joint index structure containing starting indices for manipulator and mobile joints.
        """
        return self._actuator_idx
    
    def get_joint_position(self) -> np.ndarray:
        """
        Get the joint positions of the whole body.

        Return:
            (np.ndarray) Joint positions of the whole body.
        """
        return super().getJointPosition()

    def get_joint_velocity(self) -> np.ndarray:
        """
        Get the joint velocities of the whole body.

        Return:
            (np.ndarray) Joint velocities of the whole body.
        """
        return super().getJointVelocity()

    def set_effort_limit_without_gravity(self, without_gravity: bool) -> None:
        """
        Select whether the joint effort limit is applied to the torque without gravity.

        Parameters:
            without_gravity : (bool) If True, tau_min <= tau - g <= tau_max (the robot adds the gravity torque itself);
                              if False (default), tau_min <= tau <= tau_max.
        """
        super().setEffortLimitWithoutGravity(bool(without_gravity))

    def set_joint_acceleration_limit(self, joint_limits: List[Tuple[str, float, float]]) -> None:
        """
        Set the acceleration limits of joints by name. A joint that is not given keeps the limits read from the URDF.
        Temporary: a URDF carries acceleration limits only from version 1.2, which the URDF tools of ROS 2 Humble
        do not read. Call it before the robot controller is created.

        Parameters:
            joint_limits : (List[Tuple[str, float, float]]) Joint name with its lower and upper acceleration limits.
                           A name that is not a joint of the model is ignored with a warning.
        """
        super().setJointAccelerationLimit([(str(name), float(lower), float(upper)) for name, lower, upper in joint_limits])

    def set_joint_armature(self, joint_armature: List[Tuple[str, float]]) -> None:
        """
        Set the armature of joints by name: the inertia of the actuator seen at the joint, which is added to the
        diagonal of the mass matrix. A joint that is not given keeps its armature, zero unless it was set.
        Call it before the robot controller is created.

        Parameters:
            joint_armature : (List[Tuple[str, float]]) Joint name with its armature [kg m^2].
                             A name that is not a joint of the model or a negative value is ignored with a warning.
        """
        super().setJointArmature([(str(name), float(value)) for name, value in joint_armature])

    def set_joint_damping(self, joint_damping: List[Tuple[str, float]]) -> None:
        """
        Set the damping of joints by name: the torque damping * qdot, which is added to the nonlinear effects.
        A joint that is not given keeps its damping, zero unless it was set.
        Call it before the robot controller is created.

        Parameters:
            joint_damping : (List[Tuple[str, float]]) Joint name with its damping [N m s/rad].
                            A name that is not a joint of the model or a negative value is ignored with a warning.
        """
        super().setJointDamping([(str(name), float(value)) for name, value in joint_damping])

    def set_joint_friction(self, joint_friction: List[Tuple[str, float]]) -> None:
        """
        Set the friction of joints by name: the torque friction * tanh(qdot / JOINT_FRICTION_VELOCITY), which is
        added to the nonlinear effects. A joint that is not given keeps its friction, zero unless it was set.
        Call it before the robot controller is created.

        Parameters:
            joint_friction : (List[Tuple[str, float]]) Joint name with its friction [N m].
                             A name that is not a joint of the model or a negative value is ignored with a warning.
        """
        super().setJointFriction([(str(name), float(value)) for name, value in joint_friction])

    def get_joint_armature(self) -> List[Tuple[str, float]]:
        """
        Get the armature of the joints.

        Return:
            (List[Tuple[str, float]]) Joint name with its armature [kg m^2], for every joint.
        """
        return list(super().getJointArmature())

    def get_joint_damping(self) -> List[Tuple[str, float]]:
        """
        Get the damping of the joints.

        Return:
            (List[Tuple[str, float]]) Joint name with its damping [N m s/rad], for every joint.
        """
        return list(super().getJointDamping())

    def get_joint_friction(self) -> List[Tuple[str, float]]:
        """
        Get the friction of the joints.

        Return:
            (List[Tuple[str, float]]) Joint name with its friction [N m], for every joint.
        """
        return list(super().getJointFriction())

    def get_joint_position_limit(self, margin_ratio: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
        """
        Get lower and upper joint position limits of the manipulator.
        
        Parameters:
            margin_ratio : (float) Margin on each side of the limits, ratio of the joint range in [0, 0.5).

        Return:
            (Tuple[np.ndarray, np.ndarray]) Joint position limits (lower, upper) of the manipulator.
        """
        return super().getJointPositionLimit(margin_ratio)

    def get_joint_velocity_limit(self, margin_ratio: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
        """
        Get lower and upper joint velocity limits of the manipulator.
        
        Parameters:
            margin_ratio : (float) Margin on each side of the limits, ratio of the joint range in [0, 0.5).

        Return:
            (Tuple[np.ndarray, np.ndarray]) Joint velocity limits (lower, upper) of the manipulator.
        """
        return super().getJointVelocityLimit(margin_ratio)

    def get_mobile_joint_position(self) -> np.ndarray:
        """
        Get the wheel positions.
        
        Return:
            (np.ndarray) Wheel positions.
        """
        return super().getMobileJointPosition()

    def get_virtual_joint_position(self) -> np.ndarray:
        """
        Get the mobile base pose w.r.t world.
        
        Return:
            (np.ndarray) Mobile base pose w.r.t world[x, y, yaw].
        """
        return super().getVirtualJointPosition()

    def get_manipulator_joint_position(self) -> np.ndarray:
        """
        Get the joint positions of the manipulator.
        
        Return:
            (np.ndarray) Joint positions of the manipulator.
        """
        return super().getManiJointPosition()

    def get_joint_velocity_actuated(self) -> np.ndarray:
        """
        Get the joint velocities of the actuated joints.
        
        Return:
            (np.ndarray) Joint velocities of the actuated joints.
        """
        return super().getJointVelocityActuated()

    def get_mobile_joint_velocity(self) -> np.ndarray:
        """
        Get the wheel velocities of the mobile base.
        
        Return:
            (np.ndarray) Wheel velocities of the mobile base.
        """
        return super().getMobileJointVelocity()

    def get_virtual_joint_velocity(self) -> np.ndarray:
        """
        Get the mobile base velocity w.r.t world.
        
        Return:
            (np.ndarray) Mobile base velocity w.r.t world[vx, vy, wz].
        """
        return super().getVirtualJointVelocity()

    def get_manipulator_joint_velocity(self) -> np.ndarray:
        """
        Get the joint velocities of the manipulator.
        
        Return:
            (np.ndarray) Joint velocities of the manipulator.
        """
        return super().getManiJointVelocity()

    def get_joint_position_actuated(self) -> np.ndarray:
        """
        Get the joint positions of the actuated joints.
        
        Return:
            (np.ndarray) Joint positions of the actuated joints.
        """
        return super().getJointPositionActuated()

    #  Wholebody joint space
    def get_mass_matrix(self) -> np.ndarray:
        """
        Get the mass matrix of the whole body.
        
        Return:
            (np.ndarray) Mass matrix of the whole body.
        """
        return super().getMassMatrix()

    def get_mass_matrix_inv(self) -> np.ndarray:
        """
        Get the inversed mass matrix of the whole body.
        
        Return:
            (np.ndarray) Inversed mass matrix of the whole body.
        """
        return super().getMassMatrixInv()

    def get_coriolis(self) -> np.ndarray:
        """
        Get the coriolis vector of the whole body.
        
        Return:
            (np.ndarray) Coriolis vector of the whole body.
        """
        return super().getCoriolis()

    def get_gravity(self) -> np.ndarray:
        """
        Get the gravity vector of the whole body.
        
        Return:
            (np.ndarray) Gravity vector of the whole body.
        """
        return super().getGravity()

    def get_nonlinear_effects(self) -> np.ndarray:
        """
        Get the nonlinear effects vector of the whole body.
        
        Return:
            (np.ndarray) Nonlinear effects vector of the whole body.
        """
        return super().getNonlinearEffects()
    
    def get_mass_matrix_actuated(self) -> np.ndarray:
        """
        Get the mass matrix of the actuated joints.
        
        Return:
            (np.ndarray) Mass matrix of the actuated joints.
        """
        return super().getMassMatrixActuated()

    def get_mass_matrix_actuated_inv(self) -> np.ndarray:
        """
        Get the inversed mass matrix of the actuated joints.
        
        Return:
            (np.ndarray) Inversed mass matrix of the actuated joints.
        """
        return super().getMassMatrixActuatedInv()

    def get_gravity_actuated(self) -> np.ndarray:
        """
        Get the gravity vector of the actuated joints.
        
        Return:
            (np.ndarray) Gravity vector of the actuated joints.
        """
        return super().getGravityActuated()

    def get_coriolis_actuated(self) -> np.ndarray:
        """
        Get the coriolis vector of the actuated joints.
        
        Return:
            (np.ndarray) Coriolis vector of the actuated joints.
        """
        return super().getCoriolisActuated()

    def get_nonlinear_effects_actuated(self) -> np.ndarray:
        """
        Get the nonlinear effects vector of the actuated joints.
        
        Return:
            (np.ndarray) Nonlinear effects vector of the actuated joints.
        """
        return super().getNonlinearEffectsActuated()

    # Wholebody task space
    def get_pose(self, link_name: str) -> np.ndarray:
        """
        Get the pose of the link in the task space.

        Parameters:
            link_name : (str) Name of the link.
        
        Return:
            (np.ndarray) Pose of the link in the task space.
        """
        return super().getPose(link_name)

    def get_jacobian(self, link_name: str) -> np.ndarray:
        """
        Get the Jacobian of the link.

        Parameters:
            link_name : (str) Name of the link.
        
        Return:
            (np.ndarray) Jacobian of the link.
        """
        return super().getJacobian(link_name)

    def get_jacobian_time_variation(self, link_name: str) -> np.ndarray:
        """
        Get the Jacobian time variation of the link.

        Parameters:
            link_name : (str) Name of the link.
        
        Return:
            (np.ndarray) Jacobian time variation of the link.
        """
        return super().getJacobianTimeVariation(link_name)

    def get_velocity(self, link_name: str) -> np.ndarray:
        """
        Get the velocity of the link in the task space.

        Parameters:
            link_name : (str) Name of the link.
        
        Return:
            (np.ndarray) Velocity of the link in the task space.
        """
        return super().getVelocity(link_name)
    
    def get_min_distance(self, with_grad: bool, with_graddot: bool):
        """
        Get the minimum pairwise distance between the robot's collision meshes and (optionally) its time variations.

        Parameters:
            with_grad    : (bool) If true, computes the gradient of the minimum distance.
            with_graddot : (bool) If true, computes the gradient time variation of the minimum distance.
        
        Return:
            (Tuple[float, np.ndarray, np.ndarray]) Minimum distance, its gradient, and its gradient time variation.
        """
        min_result = super().getMinDistance(with_grad, with_graddot, False)
        return min_result.distance, min_result.grad, min_result.grad_dot
    
    def get_jacobian_actuated(self, link_name: str) -> np.ndarray:
        """
        Get the Jacobian of the link for the actuated joints.

        Parameters:
            link_name : (str) Name of the link.
        
        Return:
            (np.ndarray) Jacobian of the link for the actuated joints.
        """
        return super().getJacobianActuated(link_name)

    def get_jacobian_actuated_time_variation(self, link_name: str) -> np.ndarray:
        """
        Get the Jacobian time variation of the link for the actuated joints.

        Parameters:
            link_name : (str) Name of the link.
        
        Return:
            (np.ndarray) Jacobian time variation of the link for the actuated joints.
        """
        return super().getJacobianActuatedTimeVariation(link_name)

    def get_selection_matrix(self) -> np.ndarray:
        """
        Get the selection matrix that excludes floating base.

        Return:
            (np.ndarray) Selection matrix.
        """
        return super().getSelectionMatrix()

    def get_manipulability(self, with_grad: bool, with_graddot: bool, link_name:str):
        """
        Get the manipulability of the link (which indicates how well the link can move at current joint configuration) and (optionally) its time variations.

        Parameters:
            with_grad    : (bool) If true, get the gradient of the manipulability.
            with_graddot : (bool) If true, get the time variation of the gradient.
            link_name    : (str) Name of the link.

        Return:
            (Tuple[float, np.ndarray, np.ndarray]) Manipulability, its gradient, and its gradient time variation.
        """
        min_result = super().getManipulability(with_grad, with_graddot, link_name)
        return min_result.manipulability, min_result.grad, min_result.grad_dot
    
    # mobile getters
    def get_mobile_FK_jacobian(self) -> np.ndarray:
        """
        Get the Jacobian of the mobile base specific to the configured drive type.

        Returns:
            (np.ndarray) Jacobian of the mobile base.
        """
        return super().getMobileFKJacobian()

    def get_mobile_base_vel(self) -> np.ndarray:
        """
        Get the velocity of the mobile base.

        Returns:
            (np.ndarray) Base velocity vector [vx, vy, wz].
        """
        return super().getMobileBaseVel()
    
    def get_joint_names(self) -> list:
        """
        Get all joint names, excluding the universe joint.

        Return:
            (list) List of joint names.
        """
        return list(super().getJointNames())

    def get_joint_q_index(self, name: str) -> int:
        """
        Get the start index of the given joint in the generalized position vector q.

        Parameters:
            name : (str) Joint name.

        Return:
            (int) Start index in q. Returns -1 if no joint with the given name exists.
        """
        return super().getJointQIndex(name)

    def get_joint_v_index(self, name: str) -> int:
        """
        Get the start index of the given joint in the generalized velocity vector v.

        Parameters:
            name : (str) Joint name.

        Return:
            (int) Start index in v. Returns -1 if no joint with the given name exists.
        """
        return super().getJointVIndex(name)
