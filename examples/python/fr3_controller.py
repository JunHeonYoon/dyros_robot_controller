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

# ============================ FR3 Manipulator Controller ============================
import os
import numpy as np
from typing import Dict
from pynput import keyboard  # Non-blocking, global keyboard listener
from drc import TaskSpaceData, BackupCBFType, BackupCBFParam, BackupCBFCoeff
from drc.manipulator.robot_data import RobotData
from drc.manipulator.robot_controller import RobotController


class FR3Controller:
    """
    FR3Controller
    -------------
    Minimal example of using Dyros Robot Controller for a 7-DoF FR3 arm.

    - Keeps internal state (q, qdot, EE pose/velocity).
    - Switches control modes via global hotkeys (1/2/3).
    - On every mode switch, snapshots current state as initial references.

    Parameters
    ----------
    dt : float
        Simulation/control timestep [s].
    """

    def __init__(self, dt: float):
        # --- Core configuration/state ---
        self.dt: float = dt
        self.sim_time: float = 0.0

        # Paths to URDF/SRDF (model files). The URDF references its meshes with paths
        # relative to its own folder (e.g. "assets/link0.dae"), so that folder is handed
        # over as the package search path.
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        packages_path = os.path.join(root, "robots", "fr3")
        urdf_file_path = os.path.join(packages_path, "fr3.urdf")
        srdf_file_path = os.path.join(packages_path, "fr3.srdf")

        # Instantiate dyros robot model/controller
        self.robot_data = RobotData(dt=self.dt,
                                    urdf_path=urdf_file_path,
                                    srdf_path=srdf_file_path,
                                    packages_path=packages_path)
        self.robot_data.set_effort_limit_without_gravity(True)  # the FR3 adds the gravity torque itself
        self.robot_controller = RobotController(robot_data=self.robot_data)

        # Degree of freedom
        self.dof: int = self.robot_data.get_dof()

        # --- Joint space states (measured/desired/snapshots) ---
        self.q            = np.zeros(self.dof)  # measured joints
        self.qdot         = np.zeros(self.dof)  # measured joint velocities
        self.q_desired    = np.zeros(self.dof)  # desired joints
        self.qdot_desired = np.zeros(self.dof)  # desired joint velocities
        self.q_init       = np.zeros(self.dof)  # snapshot at mode entry
        self.qdot_init    = np.zeros(self.dof)  # snapshot at mode entry
        self.tau_desired  = np.zeros(self.dof)  # output torques

        # --- Task space (end-effector) states (measured/desired/snapshots) ---
        self.ee_link_name = "fr3_link8"
        self.link_ee_task = {self.ee_link_name : TaskSpaceData.Zero()}

        # --- Mode bookkeeping (naming/style unified with XLSController) ---
        self.control_mode: str = "Home"
        self.is_control_mode_changed: bool = True
        self.control_start_time: float = 0.0
        
        # --- Gain
        self.joint_kp = np.array([600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0])
        self.joint_kv = np.array([30.0, 30.0, 30.0, 30.0, 10.0, 10.0, 5.0])
        self.task_ik_kp = np.array([10.0, 10.0, 10.0, 30.0, 30.0, 30.0])
        self.task_id_kp = np.array([600.0, 600.0, 600.0, 1000.0, 1000.0, 1000.0])
        self.task_id_kv = np.array([20.0, 20.0, 20.0, 30.0, 30.0, 30.0])
        self.qpik_tracking = np.array([10.0, 10.0, 10.0, 40.0, 40.0, 40.0])
        self.qpik_vel_damping = np.array([0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01])
        self.qpik_acc_damping = np.array([0.00001, 0.00001, 0.00001, 0.00001, 0.00001, 0.00001, 0.00001])
        self.qpid_tracking = np.array([10.0, 10.0, 10.0, 1.0, 1.0, 1.0])
        self.qpid_vel_damping = np.array([0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1])
        self.qpid_acc_damping = np.array([5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0])
        
        self.robot_controller.set_joint_gain(kp=self.joint_kp, kv=self.joint_kv)
        self.robot_controller.set_IK_gain(kp=self.task_ik_kp)
        self.robot_controller.set_ID_gain(kp=self.task_id_kp, kv=self.task_id_kv)
        self.robot_controller.set_QPIK_gain(w_tracking=self.qpik_tracking,
                                            w_vel_damping=self.qpik_vel_damping,
                                            w_acc_damping=self.qpik_acc_damping)
        self.robot_controller.set_QPID_gain(w_tracking=self.qpid_tracking,
                                            w_vel_damping=self.qpid_vel_damping,
                                            w_acc_damping=self.qpid_acc_damping)

        # Backup CBF: N, rho, the task links and the coefficients of its margins, which calibrate_backup_CBF_param printed
        # for this robot with N, rho and the task links
        self.robot_controller.set_backup_CBF_param(BackupCBFParam(
            N=28, rho=0.858627, task_links=["fr3_link8"],
            joint_position=BackupCBFCoeff(c_disc=0.0, c_reuse_1=0.00733306025, c_reuse_2=0.05499795188, L_w=0.5259088118),
            joint_velocity=BackupCBFCoeff(c_disc=0.0, c_reuse_1=0.0, c_reuse_2=0.0, L_w=1.0),
            manipulability=BackupCBFCoeff(c_disc=0.0001936974851, c_reuse_1=0.03581696601, c_reuse_2=0.268627245, L_w=0.05086103401),
            self_collision=BackupCBFCoeff(c_disc=0.002072541386, c_reuse_1=0.108654517, c_reuse_2=0.8149088771, L_w=0.278525959)))
        self.robot_controller.set_backup_CBF_gain(w_tracking=self.qpid_tracking,
                                                  w_vel_damping=self.qpid_vel_damping,
                                                  w_acc_damping=self.qpid_acc_damping)
        
        # Print FR3 URDF info
        print("info:")
        print(self.robot_data.get_verbose())
        
        print("link frame info:")
        print(self.robot_data.get_link_frame_vector())
        
        print("joint frame info:")
        print(self.robot_data.get_joint_frame_vector())
        
        print("joint name info:")
        print(self.robot_data.get_joint_names())
        

        # Global keyboard listener (non-blocking)
        self._listener = keyboard.Listener(on_press=self._on_key_press)
        self._listener.daemon = True
        self._listener.start()
        print("[FR3Controller] Keyboard: [1]=Home, [2]=QPIK, [3]=Gravity Compensation, [4]=Gravity Compensation W QPID, [5]=Backup CBF")

    def update_model(self, current_time: float, qpos_dict: Dict[str, float], qvel_dict: Dict[str, float]) -> None:
        """
        Update internal model/state from simulator readings.

        Parameters
        ----------
        current_time : float
            Simulator time [s].
        qpos_dict : Dict[str, float]
            Mapping of joint name -> position (rad).
        qvel_dict : Dict[str, float]
            Mapping of joint name -> velocity (rad/s).
        """
        # Time update (shared convention)
        self.sim_time = current_time

        # Read joint states (joint naming must match the simulator)
        for i in range(self.dof):
            jn = f"fr3_joint{i+1}"
            self.q[i] = qpos_dict[jn]
            self.qdot[i] = qvel_dict[jn]

        # Push to dyros robot model and cache EE pose/twist
        self.robot_data.update_state(self.q, self.qdot)
        self.link_ee_task[self.ee_link_name].x = self.robot_data.get_pose(self.ee_link_name).copy()
        self.link_ee_task[self.ee_link_name].xdot = self.robot_data.get_velocity(self.ee_link_name).copy()
        self.link_ee_task[self.ee_link_name].current_time = self.sim_time

    def compute(self) -> Dict[str, float]:
        """
        Compute control command for the current mode.

        Returns
        -------
        Dict[str, float]
            Actuator torque map: joint name -> tau [Nm].
        """
        # One-time init per mode entry
        if self.is_control_mode_changed:
            self.is_control_mode_changed = False
            self.control_start_time = self.sim_time

            # Snapshot current measured states as new references
            self.q_init = self.q.copy()
            self.qdot_init = self.qdot.copy()
            self.link_ee_task[self.ee_link_name].setInit()

            # Reset desired trajectories to snapshots
            self.q_desired = self.q_init.copy()
            self.qdot_desired = np.zeros_like(self.qdot_init)
            self.link_ee_task[self.ee_link_name].setDesired()
            self.link_ee_task[self.ee_link_name].xdot_desired = np.zeros(6)

        # --- Mode: Home (joint-space cubic to a predefined posture) ---
        if self.control_mode == "Home":
            q_home = np.array([0.0, 0.0, 0.0, -np.pi/2.0, 0.0, np.pi/2.0, np.pi/4.0])
            self.q_desired = self.robot_controller.move_joint_position_cubic(
                q_target=q_home,
                qdot_target=np.zeros(self.dof),
                q_init=self.q_init,
                qdot_init=self.qdot_init,
                init_time=self.control_start_time,
                current_time=self.sim_time,
                duration=3.0,
            )
            self.qdot_desired = self.robot_controller.move_joint_velocity_cubic(
                q_target=q_home,
                qdot_target=np.zeros(self.dof),
                q_init=self.q_init,
                qdot_init=self.qdot_init,
                init_time=self.control_start_time,
                current_time=self.sim_time,
                duration=3.0,
            )
            self.tau_desired = self.robot_controller.move_joint_torque_step(
                q_target=self.q_desired, qdot_target=self.qdot_desired, use_mass=False
            )

        # --- Mode: QPIK (task-space, QP-based IK with cubic profiling) ---
        elif self.control_mode == "QPIK":
            self.link_ee_task[self.ee_link_name].x_desired = self.link_ee_task[self.ee_link_name].x_init.copy()
            self.link_ee_task[self.ee_link_name].x_desired[0:3, 3] += np.array([0, 0.1, 0.1])  # +10 cm in Y and Z

            _, self.qdot_desired = self.robot_controller.QPIK_cubic(
                link_task_data=self.link_ee_task,
                duration=2.0,
            )
            # Simple Euler integrate desired joint positions from qdot_desired
            self.q_desired = self.q + self.qdot_desired * self.dt

            # Map (q, qdot) -> torque (PD + gravity)
            self.tau_desired = self.robot_controller.move_joint_torque_step(
                q_target=self.q_desired, qdot_target=self.qdot_desired, use_mass=False
            )
            
        # --- Mode: Gravity Compensation W QPID (no tracking) ---
        elif self.control_mode == "Gravity Compensation":
            self.tau_desired = self.robot_data.get_gravity()

        # --- Mode: Gravity Compensation W QPID (no tracking) ---
        elif self.control_mode == "Gravity Compensation W QPID":
            self.link_ee_task[self.ee_link_name].xddot_desired = np.zeros(6)
            _, self.tau_desired = self.robot_controller.QPID(link_task_data=self.link_ee_task)

        # --- Mode: Backup CBF (task-space, inverse dynamics QP filtered by the backup CBF, with cubic profiling) ---
        elif self.control_mode == "Backup CBF":
            self.link_ee_task[self.ee_link_name].x_desired = self.link_ee_task[self.ee_link_name].x_init.copy()
            self.link_ee_task[self.ee_link_name].x_desired[0:3, 3] += np.array([0, 0.1, 0.1])  # +10 cm in Y and Z

            _, self.tau_desired = self.robot_controller.backup_CBF_cubic(
                link_task_data=self.link_ee_task,
                duration=3.0,
                type=BackupCBFType.MULTI_RATE,
            )

        # Format output for simulator actuators (the simulated FR3 compensates gravity by itself, as the real robot)
        gravity = self.robot_data.get_gravity()
        return {f"fr3_joint{i+1}": float(self.tau_desired[i] - gravity[i]) for i in range(self.dof)}

    def _set_mode(self, control_mode: str) -> None:
        """
        Switch control mode and trigger per-mode re-initialization.

        Parameters
        ----------
        control_mode : str
            One of {"Home", "QPIK", "Gravity Compensation", "Gravity Compensation W QPID", "Backup CBF"}.
        """
        self.is_control_mode_changed = True
        self.control_mode = control_mode
        print(f"Control Mode Changed: {self.control_mode}")

    def _on_key_press(self, key) -> None:
        """Global hotkeys for mode switching: 1=Home, 2=QPIK, 3=Gravity Compensation, 4=Gravity Compensation W QPID, 5=Backup CBF."""
        try:
            if key.char == '1':
                self._set_mode("Home")
            elif key.char == '2':
                self._set_mode("QPIK")
            elif key.char == '3':
                self._set_mode("Gravity Compensation")
            elif key.char == '4':
                self._set_mode("Gravity Compensation W QPID")
            elif key.char == '5':
                self._set_mode("Backup CBF")
        except AttributeError:
            # Ignore non-character keys
            pass
