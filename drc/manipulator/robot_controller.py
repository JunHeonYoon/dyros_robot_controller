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

import numpy as np
import dyros_robot_controller_cpp_wrapper as drc_cpp
from .robot_data import RobotData
from drc import TaskSpaceData, QPSolverType, BackupCBFType, BackupCBFParam


def _as_vector(value, name: str, size: int) -> np.ndarray:
    value = np.asarray(value, dtype=float).reshape(-1)
    assert value.size == size, f"Size of {name} {value.size} is not equal to {size}"
    return value


def _as_gain_map(gain_map: dict[str, np.ndarray], name: str) -> dict[str, np.ndarray]:
    return {link: _as_vector(gain, f"{name} at link {link}", 6) for link, gain in gain_map.items()}


def _as_task_map(link_task_data: dict[str, TaskSpaceData]) -> dict:
    return {link: task.cpp() if hasattr(task, "cpp") else task for link, task in link_task_data.items()}


def _as_task_hierarchy(task_hierarchy: list[dict[str, TaskSpaceData]]) -> list[dict]:
    return [_as_task_map(level) for level in task_hierarchy]


class RobotController(drc_cpp.ManipulatorRobotController):
    """
    Controller-side base class for single manipulator controller.
    
    This class consists of functions that compute manipulator control inputs and helpers that generate smooth trajectories.
    Joint space functions compute control inputs to track desired joint positions, velocities, or accelerations.
    Task space functions compute control inputs to track desired position, velocity, or acceleration of a link.
    """
    def __init__(self, robot_data: RobotData):
        """
        Constructor.

        Parameters:
            robot_data : (RobotData) Shared RobotData object.

        Raises:
            TypeError: If robot_data is not an instance of RobotData.
        """
        if not isinstance(robot_data, RobotData):
            raise TypeError("robot_data must be an instance of RobotData")

        self._robot_data = robot_data
        self._dt = float(self._robot_data.get_dt())
        super().__init__(self._robot_data)

    def set_qp_solver(self, solver: QPSolverType):
        """Select the QP backend used by QPIK, QPID, HQPIK and HQPID.

        Args:
            solver : (QPSolverType) QPSolverType.DAQP (default), QPSolverType.OSQP or QPSolverType.QPOASES.

        Notes:
            Only backends compiled into the library can be selected; requesting an
            unavailable one falls back to another with a warning. Check with
            :func:`drc.qp_solver_available`.
        """
        super().setQPSolver(drc_cpp.QPSolverType(int(solver)))

    def get_qp_solver(self) -> QPSolverType:
        """QP backend currently used by the QP-based controllers.

        Returns:
            (QPSolverType) The active backend.
        """
        return QPSolverType(int(super().getQPSolver()))

    def set_joint_gain(self, 
                       kp: np.ndarray | None = None, 
                       kv: np.ndarray | None = None,
                       ):
        """
        Set joint space PD gains for the manipulator.

        Parameters:
            kp : (np.ndarray) Proportional gains; its size must same as dof.
            kv : (np.ndarray) Derivative gains; its size must same as dof.
        """
        if kp is not None:
            kp = kp.reshape(-1)
            assert kp.size == self._robot_data.dof, f"Size of kp {kp.size} is not equal to dof {self._robot_data.dof}"
            super().setJointKpGain(kp)
            
        if kv is not None:
            kv = kv.reshape(-1)
            assert kv.size == self._robot_data.dof, f"Size of kv {kv.size} is not equal to dof {self._robot_data.dof}"
            super().setJointKvGain(kv)

    def set_IK_gain(self,
                    kp: np.ndarray | dict[str, np.ndarray] | None = None,
                    *,
                    link_kp: dict[str, np.ndarray] | None = None):
        """
        Set IK task-space proportional gains.

        Parameters:
            kp      : (np.ndarray | None) 6D task-space proportional gain applied to every link frame.
            link_kp : (dict[str, np.ndarray] | None) Link-name to 6D task gain map for specified links.
        """
        if isinstance(kp, dict):
            if link_kp is not None:
                raise ValueError("Only one of kp dict or link_kp can be set")
            link_kp = kp
            kp = None

        if kp is not None and link_kp is not None:
            raise ValueError("Only one of kp or link_kp can be set")
        if kp is not None:
            super().setIKGain(_as_vector(kp, "kp", 6))
        if link_kp is not None:
            super().setIKGain(_as_gain_map(link_kp, "kp"))

    def set_ID_gain(self,
                    kp: np.ndarray | dict[str, np.ndarray] | None = None,
                    kv: np.ndarray | dict[str, np.ndarray] | None = None,
                    *,
                    link_kp: dict[str, np.ndarray] | None = None,
                    link_kv: dict[str, np.ndarray] | None = None):
        """
        Set ID task-space proportional/derivative gains.

        Parameters:
            kp      : (np.ndarray | None) 6D proportional gain applied to every link frame.
            kv      : (np.ndarray | None) 6D derivative gain applied to every link frame.
            link_kp : (dict[str, np.ndarray] | None) Link-name to 6D proportional gain map for specified links.
            link_kv : (dict[str, np.ndarray] | None) Link-name to 6D derivative gain map for specified links.
        """
        if isinstance(kp, dict):
            if link_kp is not None:
                raise ValueError("Only one of kp dict or link_kp can be set")
            link_kp = kp
            kp = None
        if isinstance(kv, dict):
            if link_kv is not None:
                raise ValueError("Only one of kv dict or link_kv can be set")
            link_kv = kv
            kv = None

        if kp is not None and link_kp is not None:
            raise ValueError("Only one of kp or link_kp can be set")
        if kv is not None and link_kv is not None:
            raise ValueError("Only one of kv or link_kv can be set")

        if kp is not None:
            super().setIDKpGain(_as_vector(kp, "kp", 6))
        if kv is not None:
            super().setIDKvGain(_as_vector(kv, "kv", 6))
        if link_kp is not None:
            super().setIDKpGain(_as_gain_map(link_kp, "kp"))
        if link_kv is not None:
            super().setIDKvGain(_as_gain_map(link_kv, "kv"))
        
    def set_QPIK_gain(self,
                      *,
                      w_tracking: np.ndarray | None = None,
                      link_w_tracking: dict[str, np.ndarray] | None = None,
                      w_vel_damping: np.ndarray | None = None,
                      w_acc_damping: np.ndarray | None = None,
                      ):
        """
        Set the weight vector for the cost terms of the QPIK.

        Parameters:
            w_tracking      : (np.ndarray | None) Weight for task velocity tracking for every link.
            link_w_tracking : (dict[str, np.ndarray] | None) Weight for task velocity tracking per links.
            w_vel_damping   : (np.ndarray | None) Weight for joint velocity damping; its size must same as dof.
            w_acc_damping   : (np.ndarray | None) Weight for joint acceleration damping; its size must same as dof.
        """
        if w_tracking is not None and link_w_tracking is not None:
            raise ValueError("Only one of w_tracking or link_w_tracking can be set")

        if w_tracking is not None:
            super().setQPIKTrackingGain(_as_vector(w_tracking, "w_tracking", 6))

        if link_w_tracking is not None:
            super().setQPIKTrackingGain(_as_gain_map(link_w_tracking, "link_w_tracking"))

        if w_vel_damping is not None:
            super().setQPIKJointVelGain(_as_vector(w_vel_damping, "w_vel_damping", self._robot_data.dof))
        
        if w_acc_damping is not None:
            super().setQPIKJointAccGain(_as_vector(w_acc_damping, "w_acc_damping", self._robot_data.dof))
        
    def set_QPID_gain(self,
                      *,
                      w_tracking: np.ndarray | None = None,
                      link_w_tracking: dict[str, np.ndarray] | None = None,
                      w_vel_damping: np.ndarray | None = None,
                      w_acc_damping: np.ndarray | None = None,
                      ):
        """
        Set the weight vector for the cost terms of the QPID.

        Parameters:
            w_tracking     : (np.ndarray | None) Weight for task acceleration tracking for every link.
            link_w_tracking: (dict[str, np.ndarray] | None) Weight for task acceleration tracking per links.
            w_vel_damping  : (np.ndarray | None) Weight for joint velocity damping; its size must same as dof.
            w_acc_damping  : (np.ndarray | None) Weight for joint acceleration damping; its size must same as dof.
        """
        if w_tracking is not None and link_w_tracking is not None:
            raise ValueError("Only one of w_tracking or link_w_tracking can be set")

        if w_tracking is not None:
            super().setQPIDTrackingGain(_as_vector(w_tracking, "w_tracking", 6))

        if link_w_tracking is not None:
            super().setQPIDTrackingGain(_as_gain_map(link_w_tracking, "link_w_tracking"))

        if w_vel_damping is not None:
            super().setQPIDJointVelGain(_as_vector(w_vel_damping, "w_vel_damping", self._robot_data.dof))

        if w_acc_damping is not None:
            super().setQPIDJointAccGain(_as_vector(w_acc_damping, "w_acc_damping", self._robot_data.dof))

    def set_HQPIK_gain(self,
                       *,
                       w_tracking: np.ndarray | None = None,
                       link_w_tracking: dict[str, np.ndarray] | None = None,
                       w_vel_damping: np.ndarray | None = None,
                       w_acc_damping: np.ndarray | None = None,
                       ):
        """
        Set the weight vector for the cost terms of the HQPIK.

        Parameters:
            w_tracking      : (np.ndarray | None) Weight for task velocity tracking for every link.
            link_w_tracking : (dict[str, np.ndarray] | None) Weight for task velocity tracking per links.
            w_vel_damping   : (np.ndarray | None) Weight for joint velocity damping; its size must same as dof.
            w_acc_damping   : (np.ndarray | None) Weight for joint acceleration damping; its size must same as dof.
        """
        if w_tracking is not None and link_w_tracking is not None:
            raise ValueError("Only one of w_tracking or link_w_tracking can be set")
        if w_tracking is not None:
            super().setHQPIKTrackingGain(_as_vector(w_tracking, "w_tracking", 6))
        if link_w_tracking is not None:
            super().setHQPIKTrackingGain(_as_gain_map(link_w_tracking, "link_w_tracking"))
        if w_vel_damping is not None:
            super().setHQPIKJointVelGain(_as_vector(w_vel_damping, "w_vel_damping", self._robot_data.dof))
        if w_acc_damping is not None:
            super().setHQPIKJointAccGain(_as_vector(w_acc_damping, "w_acc_damping", self._robot_data.dof))

    def set_HQPID_gain(self,
                       *,
                       w_tracking: np.ndarray | None = None,
                       link_w_tracking: dict[str, np.ndarray] | None = None,
                       w_vel_damping: np.ndarray | None = None,
                       w_acc_damping: np.ndarray | None = None,
                       ):
        """
        Set the weight vector for the cost terms of the HQPID.

        Parameters:
            w_tracking      : (np.ndarray | None) Weight for task acceleration tracking for every link.
            link_w_tracking : (dict[str, np.ndarray] | None) Weight for task acceleration tracking per links.
            w_vel_damping   : (np.ndarray | None) Weight for joint velocity damping; its size must same as dof.
            w_acc_damping   : (np.ndarray | None) Weight for joint acceleration damping; its size must same as dof.
        """
        if w_tracking is not None and link_w_tracking is not None:
            raise ValueError("Only one of w_tracking or link_w_tracking can be set")
        if w_tracking is not None:
            super().setHQPIDTrackingGain(_as_vector(w_tracking, "w_tracking", 6))
        if link_w_tracking is not None:
            super().setHQPIDTrackingGain(_as_gain_map(link_w_tracking, "link_w_tracking"))
        if w_vel_damping is not None:
            super().setHQPIDJointVelGain(_as_vector(w_vel_damping, "w_vel_damping", self._robot_data.dof))
        if w_acc_damping is not None:
            super().setHQPIDJointAccGain(_as_vector(w_acc_damping, "w_acc_damping", self._robot_data.dof))

    # ================================ Joint space Functions ================================
    def move_joint_position_cubic(self,
                                  q_target: np.ndarray,
                                  qdot_target: np.ndarray,
                                  q_init: np.ndarray,
                                  qdot_init: np.ndarray,
                                  current_time: float,
                                  init_time: float,
                                  duration: float,
                                  ) -> np.ndarray:
        """
        Perform cubic interpolation between the initial and desired joint configurations over the given duration.

        Parameters:
            q_target     : (np.ndarray) Desired manipulator joint positions at the end of the segment.
            qdot_target  : (np.ndarray) Desired manipulator joint velocities at the end of the segment.
            q_init       : (np.ndarray) Initial manipulator joint positions at the start of the segment.
            qdot_init    : (np.ndarray) Initial manipulator joint velocities at the start of the segment.
            current_time : (float) Current time.
            init_time    : (float) Start time of the segment.
            duration     : (float) Time duration.

        Returns:
            (np.ndarray) Desired joint positions.
        """
        q_target = q_target.reshape(-1)
        qdot_target = qdot_target.reshape(-1)
        q_init = q_init.reshape(-1)
        qdot_init = qdot_init.reshape(-1)
        assert q_target.size == self._robot_data.dof, f"Size of q_target {q_target.size} is not equal to dof {self._robot_data.dof}"
        assert qdot_target.size == self._robot_data.dof, f"Size of qdot_target {qdot_target.size} is not equal to dof {self._robot_data.dof}"
        assert q_init.size == self._robot_data.dof, f"Size of q_init {q_init.size} is not equal to dof {self._robot_data.dof}"
        assert qdot_init.size == self._robot_data.dof, f"Size of qdot_init {qdot_init.size} is not equal to dof {self._robot_data.dof}"
        return super().moveJointPositionCubic(q_target,
                                              qdot_target,
                                              q_init,
                                              qdot_init,
                                              current_time,
                                              init_time,
                                              duration, 
                                              )
        
    def move_joint_velocity_cubic(self,
                                  q_target: np.ndarray,
                                  qdot_target: np.ndarray,
                                  q_init: np.ndarray,
                                  qdot_init: np.ndarray,
                                  current_time: float,
                                  init_time: float,
                                  duration: float,
                                  ) -> np.ndarray:
        """
        Perform cubic interpolation between the initial and desired joint configurations over the given duration.

        Parameters:
            q_target     : (np.ndarray) Desired manipulator joint positions at the end of the segment.
            qdot_target  : (np.ndarray) Desired manipulator joint velocities at the end of the segment.
            q_init       : (np.ndarray) Initial manipulator joint positions at the start of the segment.
            qdot_init    : (np.ndarray) Initial manipulator joint velocities at the start of the segment.
            current_time : (float) Current time.
            init_time    : (float) Start time of the segment.
            duration     : (float) Time duration.

        Returns:
            (np.ndarray) Desired joint velocities.
        """
        q_target = q_target.reshape(-1)
        qdot_target = qdot_target.reshape(-1)
        q_init = q_init.reshape(-1)
        qdot_init = qdot_init.reshape(-1)
        assert q_target.size == self._robot_data.dof, f"Size of q_target {q_target.size} is not equal to dof {self._robot_data.dof}"
        assert qdot_target.size == self._robot_data.dof, f"Size of qdot_target {qdot_target.size} is not equal to dof {self._robot_data.dof}"
        assert q_init.size == self._robot_data.dof, f"Size of q_init {q_init.size} is not equal to dof {self._robot_data.dof}"
        assert qdot_init.size == self._robot_data.dof, f"Size of qdot_init {qdot_init.size} is not equal to dof {self._robot_data.dof}"
        return super().moveJointVelocityCubic(q_target,
                                              qdot_target,
                                              q_init,
                                              qdot_init,
                                              current_time,
                                              init_time,
                                              duration, 
                                              )

    
    def move_joint_torque_step(self,
                               q_target:     np.ndarray | None = None,
                               qdot_target:  np.ndarray | None = None,
                               qddot_target: np.ndarray | None = None,
                               use_mass:     bool              = True,
                               ) -> np.ndarray:
        """
        Computes joint torques to achieve desired joint configurations using equations of motion and PD control law.

        Parameters:
            q_target     : (np.ndarray) [Required if qddot_target is None]
                            Desired manipulator joint positions.
            qdot_target  : (np.ndarray) [Required if qddot_target is None]
                            Desired manipulator joint velocities.
            qddot_target : (np.ndarray) [Required if q_target and qdot_target are None]
                            Desired manipulator joint accelerations.
            use_mass     : (bool) Whether use mass matrix.

        Returns:
            (np.ndarray) Desired joint torques.
        """
        if qddot_target is not None:
            qddot_target = qddot_target.reshape(-1)
            assert qddot_target.size == self._robot_data.dof, f"Size of qddot_target {qddot_target.size} is not equal to dof {self._robot_data.dof}"
            return super().moveJointTorqueStep(qddot_target, use_mass)

        if q_target is not None and qdot_target is not None:
            q_target = q_target.reshape(-1)
            qdot_target = qdot_target.reshape(-1)
            assert q_target.size == self._robot_data.dof, f"Size of q_target {q_target.size} is not equal to dof {self._robot_data.dof}"
            assert qdot_target.size == self._robot_data.dof, f"Size of qdot_target {qdot_target.size} is not equal to dof {self._robot_data.dof}"
            return super().moveJointTorqueStep(q_target, qdot_target, use_mass)

    def move_joint_torque_cubic(self,
                                q_target: np.ndarray,
                                qdot_target: np.ndarray,
                                q_init: np.ndarray,
                                qdot_init: np.ndarray,
                                current_time: float,
                                init_time: float,
                                duration: float,
                                use_mass: bool = True,
                                ) -> np.ndarray:
        """
        Perform cubic interpolation between the initial and desired joint configurations over the given duration, then compute joint torques to follow the resulting trajectory.

        Parameters:
            q_target     : (np.ndarray) Desired manipulator joint positions at the end of the segment.
            qdot_target  : (np.ndarray) Desired manipulator joint velocities at the end of the segment.
            q_init       : (np.ndarray) Initial manipulator joint positions at the start of the segment.
            qdot_init    : (np.ndarray) Initial manipulator joint velocities at the start of the segment.
            current_time : (float) Current time.
            init_time    : (float) Start time of the segment.
            duration     : (float) Time duration.
            use_mass     : (bool) Whether use mass matrix.

        Returns:
            (np.ndarray) Desired joint torques.
        """
        q_target = q_target.reshape(-1)
        qdot_target = qdot_target.reshape(-1)
        q_init = q_init.reshape(-1)
        qdot_init = qdot_init.reshape(-1)
        assert q_target.size == self._robot_data.dof, f"Size of q_target {q_target.size} is not equal to dof {self._robot_data.dof}"
        assert qdot_target.size == self._robot_data.dof, f"Size of qdot_target {qdot_target.size} is not equal to dof {self._robot_data.dof}"
        assert q_init.size == self._robot_data.dof, f"Size of q_init {q_init.size} is not equal to dof {self._robot_data.dof}"
        assert qdot_init.size == self._robot_data.dof, f"Size of qdot_init {qdot_init.size} is not equal to dof {self._robot_data.dof}"
        return super().moveJointTorqueCubic(q_target,
                                            qdot_target,
                                            q_init,
                                            qdot_init,
                                            current_time,
                                            init_time,
                                            duration,
                                            use_mass
                                            )

    # ================================ Task space Functions ================================
    def CLIK(self,
             link_task_data: dict[str, TaskSpaceData],
             null_qdot: np.ndarray | None = None,
             ) -> tuple[bool, np.ndarray]:
        """
        Computes joint velocities to achieve desired velocity of a link by using closed-loop inverse kinematics, projecting null_qdot into null space to exploit redundancy if provided.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include xdot_desired.
            null_qdot      : (np.ndarray) [Optional] Desired joint velocity to be projected on null space.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint velocities.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        if null_qdot is None:
            return super().CLIK(link_task_data_cpp)
        else:
            null_qdot = _as_vector(null_qdot, "null_qdot", self._robot_data.dof)
            return super().CLIK(link_task_data_cpp, null_qdot)

    def CLIK_step(self,
                  link_task_data: dict[str, TaskSpaceData],
                  null_qdot: np.ndarray | None = None,
                  ) -> tuple[bool, np.ndarray]:
        """
        Computes joint velocity to achieve desired position (x_desired) & velocity (xdot_desired) of a link using closed-loop inverse kinematics, projecting null_qdot into null space to exploit redundancy if provided.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include (x_desired, xdot_desired).
            null_qdot      : (np.ndarray) [Optional] Desired joint velocity to be projected on null space.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint velocities.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        if null_qdot is None:
            return super().CLIKStep(link_task_data_cpp)
        else:
            null_qdot = _as_vector(null_qdot, "null_qdot", self._robot_data.dof)
            return super().CLIKStep(link_task_data_cpp, null_qdot)

    def CLIK_cubic(self,
                   link_task_data: dict[str, TaskSpaceData],
                   duration: float,
                   null_qdot: np.ndarray | None = None,
                   ) -> tuple[bool, np.ndarray]:
        """
        Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) and velocity (xdot_desired) over the given duration, then compute joint velocities with null_qdot to follow the resulting trajectory if provided.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
            duration     : (float) Time duration.
            null_qdot    : (np.ndarray) [Optional] Desired joint velocity to be projected on null space.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint velocities.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        if null_qdot is None:
            return super().CLIKCubic(link_task_data_cpp, duration)
        else:
            null_qdot = _as_vector(null_qdot, "null_qdot", self._robot_data.dof)
            return super().CLIKCubic(link_task_data_cpp, duration, null_qdot)


    def OSF(self,
            link_task_data: dict[str, TaskSpaceData],
            null_torque: np.ndarray | None = None,
            ) -> tuple[bool, np.ndarray]:
        """
        Computes joint torque to achieve desired acceleration (xddot_desired) of a link using operational space control, projecting null_torque into null space to exploit redundancy if provided.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include xddot_desired.
            null_torque    : (np.ndarray) [Optional] Desired joint torque to be projected on null space.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint torques.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        if null_torque is None:
            return super().OSF(link_task_data_cpp)
        else:
            null_torque = _as_vector(null_torque, "null_torque", self._robot_data.dof)
            return super().OSF(link_task_data_cpp, null_torque)

    def OSF_step(self,
                 link_task_data: dict[str, TaskSpaceData],
                 null_torque: np.ndarray | None = None,
                 ) -> tuple[bool, np.ndarray]:
        """
        Computes joint torque to achieve desired position (x_desired) & velocity (xdot_desired) of a link using operational space control, projecting null_torque into null space to exploit redundancy if provided.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Desired position of a link; it must include (x_desired, xdot_desired).
            null_torque    : (np.ndarray) [Optional] Desired joint torque to be projected on null space.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint torques.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        if null_torque is None:
            return super().OSFStep(link_task_data_cpp)
        else:
            null_torque = _as_vector(null_torque, "null_torque", self._robot_data.dof)
            return super().OSFStep(link_task_data_cpp, null_torque)

    def OSF_cubic(self,
                  link_task_data: dict[str, TaskSpaceData],
                  duration: float,
                  null_torque: np.ndarray | None = None,
                  ) -> tuple[bool, np.ndarray]:
        """
        Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) and velocity (xdot_desired) over the given duration, then compute joint torques with null_torque to follow the resulting trajectory if provided.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
            duration     : (float) Time duration.
            null_torque  : (np.ndarray) [Optional] Desired joint torque to be projected on null space.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint torques.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        if null_torque is None:
            return super().OSFCubic(link_task_data_cpp, duration)
        else:
            null_torque = _as_vector(null_torque, "null_torque", self._robot_data.dof)
            return super().OSFCubic(link_task_data_cpp, duration, null_torque)
        
    def QPIK(self,
             link_task_data: dict[str, TaskSpaceData],
             ) -> tuple[bool, np.ndarray]:
        """
        Computes joint velocities to achieve desired velocity (xdot_desired) of a link by solving inverse kinematics QP.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include xdot_desired.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint velocities.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        return super().QPIK(link_task_data_cpp)

    def QPIK_step(self,
                  link_task_data: dict[str, TaskSpaceData],
                  ) -> tuple[bool, np.ndarray]:
        """
        Computes joint velocities to achieve desired position (x_desired) & velocity (xdot_desired) of a link by solving inverse kinematics QP.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include (x_desired, xdot_desired).

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint velocities.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        return super().QPIKStep(link_task_data_cpp)

    def QPIK_cubic(self,
                   link_task_data: dict[str, TaskSpaceData],
                   duration: float,
                   ) -> tuple[bool, np.ndarray]:
        """
        Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) & velocity (xdot_desired) over the given duration, then compute joint velocities using QP to follow the resulting trajectory.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
            duration       : (float) Time duration.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint velocities.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        return super().QPIKCubic(link_task_data_cpp, duration)

    def QPID(self,
             link_task_data: dict[str, TaskSpaceData],
             ) -> tuple[bool, np.ndarray]:
        """
        Computes joint torques to achieve desired acceleration (xddot_desired) of a link by solving inverse dynamics QP.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include xddot_desired.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint torques.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        return super().QPID(link_task_data_cpp)

    def QPID_step(self,
                  link_task_data: dict[str, TaskSpaceData],
                  ) -> tuple[bool, np.ndarray]:
        """
        Computes joint torques to achieve desired position (x_desired) & velocity (xdot_desired) of a link by solving inverse dynamics QP.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include (x_desired, xdot_desired).

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint torques.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        return super().QPIDStep(link_task_data_cpp)

    def QPID_cubic(self,
                   link_task_data: dict[str, TaskSpaceData],
                   duration: float,
                   ) -> tuple[bool, np.ndarray]:
        """
        Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) & velocity (xdot_desired) over the given duration, then compute joint torques using QP to follow the resulting trajectory.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
            duration     : (float) Time duration.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint torques.
        """
        link_task_data_cpp = _as_task_map(link_task_data)
        return super().QPIDCubic(link_task_data_cpp, duration)

    def reset_QPID(self):
        """
        Reset QPID before a new motion. QPID penalises the change of its input from the last call, and the input of the last call belongs to the previous motion; the next call has no such cost.
        """
        super().resetQPID()

    def HQPIK(self,
              task_hierarchy: list[dict[str, TaskSpaceData]],
              ) -> tuple[bool, np.ndarray]:
        """
        Computes joint velocities to achieve desired velocity (xdot_desired) of a link hierarchy by solving hierarchical inverse kinematics QP.

        Parameters:
            task_hierarchy : (list[dict[str, TaskSpaceData]]) Priority-ordered task hierarchy; each level must include xdot_desired.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint velocities.
        """
        return super().HQPIK(_as_task_hierarchy(task_hierarchy))

    def HQPIK_step(self,
                   task_hierarchy: list[dict[str, TaskSpaceData]],
                   ) -> tuple[bool, np.ndarray]:
        """
        Computes joint velocities to achieve desired position (x_desired) & velocity (xdot_desired) of a link hierarchy by solving hierarchical inverse kinematics QP.

        Parameters:
            task_hierarchy : (list[dict[str, TaskSpaceData]]) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint velocities.
        """
        return super().HQPIKStep(_as_task_hierarchy(task_hierarchy))

    def HQPIK_cubic(self,
                    task_hierarchy: list[dict[str, TaskSpaceData]],
                    duration: float,
                    ) -> tuple[bool, np.ndarray]:
        """
        Perform cubic interpolation then compute joint velocities using hierarchical QP.

        Parameters:
            task_hierarchy : (list[dict[str, TaskSpaceData]]) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
            duration       : (float) Time duration.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint velocities.
        """
        return super().HQPIKCubic(_as_task_hierarchy(task_hierarchy), duration)

    def HQPID(self,
              task_hierarchy: list[dict[str, TaskSpaceData]],
              ) -> tuple[bool, np.ndarray]:
        """
        Computes joint torques to achieve desired acceleration (xddot_desired) of a link hierarchy by solving hierarchical inverse dynamics QP.

        Parameters:
            task_hierarchy : (list[dict[str, TaskSpaceData]]) Priority-ordered task hierarchy; each level must include xddot_desired.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint torques.
        """
        return super().HQPID(_as_task_hierarchy(task_hierarchy))

    def HQPID_step(self,
                   task_hierarchy: list[dict[str, TaskSpaceData]],
                   ) -> tuple[bool, np.ndarray]:
        """
        Computes joint torques to achieve desired position (x_desired) & velocity (xdot_desired) of a link hierarchy by solving hierarchical inverse dynamics QP.

        Parameters:
            task_hierarchy : (list[dict[str, TaskSpaceData]]) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint torques.
        """
        return super().HQPIDStep(_as_task_hierarchy(task_hierarchy))

    def HQPID_cubic(self,
                    task_hierarchy: list[dict[str, TaskSpaceData]],
                    duration: float,
                    ) -> tuple[bool, np.ndarray]:
        """
        Perform cubic interpolation then compute joint torques using hierarchical QP.

        Parameters:
            task_hierarchy : (list[dict[str, TaskSpaceData]]) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
            duration       : (float) Time duration.

        Returns:
            (tuple[bool, np.ndarray]) Success flag, desired joint torques.
        """
        return super().HQPIDCubic(_as_task_hierarchy(task_hierarchy), duration)

    def set_backup_CBF_param(self, param: BackupCBFParam):
        """
        Set the parameters of the backup CBF and build it. A type of constraints whose coefficients are not valid is not applied, with a warning; so is the manipulability if task_links is empty.

        Parameters:
            param : (BackupCBFParam) N, rho, task_links and the coefficients calibrated by calibrate_backup_CBF_param. N < 3, rho <= 0, a task link which is not a link of the robot, or no type of constraints with valid coefficients raises an error and the previous backup CBF stays.
        """
        super().setBackupCBFParam(param.cpp(mobile_manipulator=False))

    def calibrate_backup_CBF_param(self, param: BackupCBFParam) -> BackupCBFParam:
        """
        Calibrate the coefficients of the backup CBF on random states, which takes minutes. The calibrated parameters are printed and returned; they are not set.

        Parameters:
            param : (BackupCBFParam) N, rho and task_links; its coefficients are not used.

        Returns:
            (BackupCBFParam) param with the calibrated coefficients.
        """
        return BackupCBFParam.from_cpp(super().calibrateBackupCBFParam(param.cpp(mobile_manipulator=False)))

    def set_backup_CBF_gain(self,
                            *,
                            w_tracking: np.ndarray | None = None,
                            link_w_tracking: dict[str, np.ndarray] | None = None,
                            w_vel_damping: np.ndarray,
                            w_acc_damping: np.ndarray,
                            ):
        """
        Set the weights of the backup CBF's QP.

        Parameters:
            w_tracking     : (np.ndarray | None) Weight for task acceleration tracking for every link.
            link_w_tracking: (dict[str, np.ndarray] | None) Weight for task acceleration tracking per links.
            w_vel_damping  : (np.ndarray) Weight for velocity damping; its size must same as dof.
            w_acc_damping  : (np.ndarray) Weight for acceleration damping; its size must same as dof.
        """
        if (w_tracking is None) == (link_w_tracking is None):
            raise ValueError("One of w_tracking or link_w_tracking must be set")

        tracking = _as_vector(w_tracking, "w_tracking", 6) if w_tracking is not None else _as_gain_map(link_w_tracking, "link_w_tracking")
        super().setBackupCBFGain(tracking,
                                 _as_vector(w_vel_damping, "w_vel_damping", self._robot_data.dof),
                                 _as_vector(w_acc_damping, "w_acc_damping", self._robot_data.dof))

    def set_backup_CBF_thread(self, cpu: int, realtime: bool):
        """
        Set the CPU and the scheduling of the backup CBF's thread (the rollout loop of MULTI_RATE, the control update of SINGLE_RATE).

        Parameters:
            cpu      : (int) CPU to which the thread is pinned, not pinned if negative.
            realtime : (bool) If true, SCHED_FIFO with priority 60 is used.
        """
        super().setBackupCBFThread(int(cpu), bool(realtime))

    def backup_CBF(self,
                   link_task_data: dict[str, TaskSpaceData],
                   type: BackupCBFType = BackupCBFType.MULTI_RATE,
                   ) -> tuple[bool, np.ndarray]:
        """
        Filtered joint torques for the desired task accelerations (xddot_desired), by the backup CBF. The time of the update is the tasks' current_time. If the backup policy was applied, the output is its command and False is returned.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include xddot_desired and current_time.
            type           : (BackupCBFType) MULTI_RATE or SINGLE_RATE; a change of the type discards the rollout data.

        Returns:
            (tuple[bool, np.ndarray]) Success flag (True if the QP's solution was applied), desired joint torques.
        """
        return super().BackupCBF(_as_task_map(link_task_data), drc_cpp.BackupCBFType(int(type)))

    def backup_CBF_step(self,
                        link_task_data: dict[str, TaskSpaceData],
                        type: BackupCBFType = BackupCBFType.MULTI_RATE,
                        ) -> tuple[bool, np.ndarray]:
        """
        backup_CBF for the desired pose (x_desired) and velocity (xdot_desired) of a link, through the task-space PD of set_ID_gain, as QPID_step.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include x_desired, xdot_desired and current_time.
            type           : (BackupCBFType) MULTI_RATE or SINGLE_RATE; a change of the type discards the rollout data.

        Returns:
            (tuple[bool, np.ndarray]) Success flag (True if the QP's solution was applied), desired joint torques.
        """
        return super().BackupCBFStep(_as_task_map(link_task_data), drc_cpp.BackupCBFType(int(type)))

    def backup_CBF_cubic(self,
                         link_task_data: dict[str, TaskSpaceData],
                         duration: float,
                         type: BackupCBFType = BackupCBFType.MULTI_RATE,
                         ) -> tuple[bool, np.ndarray]:
        """
        backup_CBF_step along a cubic between the initial and the desired pose over the duration, as QPID_cubic.

        Parameters:
            link_task_data : (dict[str, TaskSpaceData]) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
            duration       : (float) Time duration.
            type           : (BackupCBFType) MULTI_RATE or SINGLE_RATE; a change of the type discards the rollout data.

        Returns:
            (tuple[bool, np.ndarray]) Success flag (True if the QP's solution was applied), desired joint torques.
        """
        return super().BackupCBFCubic(_as_task_map(link_task_data), duration, drc_cpp.BackupCBFType(int(type)))

    def get_backup_CBF_info(self):
        """
        The status of the backup CBF and the record of its last control update.

        Returns:
            (BackupCBFInfo) updates, backup_updates, rollouts, C_c, C_r, T_c, qp_success, t, x, v_dot, torque, t_r, x_r, N, delta_x.
        """
        return super().getBackupCBFInfo()

    def reset_backup_CBF_info(self):
        """
        Clear the counters of the backup CBF (after a preparation call whose input is not applied).
        """
        super().resetBackupCBFInfo()

    def reset_backup_CBF(self):
        """
        Reset the backup CBF before a new motion: the next call starts as the first one, with new rollout data, the control period of one time step and no input change cost.
        """
        super().resetBackupCBF()
