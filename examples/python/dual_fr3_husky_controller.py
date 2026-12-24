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

# ============================ Dual FR3 Husky Mobile Manipulator Controller ============================
import os
import numpy as np
from typing import Dict
from pynput import keyboard  # Non-blocking, global keyboard listener
from drc import TaskSpaceData, BackupCBFType, BackupCBFParam, BackupCBFCoeff
from drc.mobile_manipulator.robot_data import RobotData
from drc.mobile_manipulator.robot_controller import RobotController
from drc import KinematicParam, DriveType, JointIndex, ActuatorIndex


class DUALFR3HUSKYController:
    """
    DUALFR3HUSKYController
    -------------
    Minimal example of using Dyros Robot Controller for two 7-DoF FR3 arms with a differential-drive base.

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
        # relative to its own folder (e.g. "assets/fr3/link0.dae"), so that folder is
        # handed over as the package search path.
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        packages_path = os.path.join(root, "robots", "dual_fr3_husky")
        urdf_file_path = os.path.join(packages_path, "dual_fr3_husky.urdf")
        srdf_file_path = os.path.join(packages_path, "dual_fr3_husky.srdf")

        # Define mobile base kinematics (Differential drive) and constraints
        #  - wheel_radius: radius of the wheels
        #  - base_width: distance between the left and the right wheels
        #  - max_*: saturation limits (used by controller for velocity/acceleration limits)
        mobile_param = KinematicParam(
            type=DriveType.Differential,
            wheel_radius=0.1651,
            base_width=0.5708,
            max_lin_speed=1.0,
            max_ang_speed=1.0,
            max_lin_acc=1.0,
            max_ang_acc=1.0,
        )

        # Joint order of the model: [virtual; left arm; right arm; wheels]
        joint_idx = JointIndex(virtual_start=0, mani_start=3, mobi_start=17)
        actuator_idx = ActuatorIndex(mani_start=0, mobi_start=14)

        # Instantiate dyros robot model/controller
        self.robot_data = RobotData(dt=self.dt,
                                    mobile_param=mobile_param,
                                    joint_idx=joint_idx,
                                    actuator_idx=actuator_idx,
                                    urdf_path=urdf_file_path,
                                    srdf_path=srdf_file_path,
                                    packages_path=packages_path)
        self.robot_data.set_effort_limit_without_gravity(True)  # the FR3 adds the gravity torque itself
        self.robot_controller = RobotController(robot_data=self.robot_data)

        # Degree of freedom
        self.virual_dof: int = 3
        self.mani_dof: int = self.robot_data.get_manipulator_dof()
        self.mobi_dof: int = self.robot_data.get_mobile_dof()
        self.actuated_dof: int = self.robot_data.get_actuator_dof()

        # --- Joint space states (measured/desired/snapshots) ---
        # Mobile Base (computed base twist [vx, vy, wz] in base frame
        self.base_vel             = np.zeros(self.virual_dof)
        self.base_vel_desired     = np.zeros(self.virual_dof)
        self.base_vel_init        = np.zeros(self.virual_dof)

        # Virtual joint state (integrated planar base pose and twist: [x, y, yaw])
        self.q_virtual            = np.zeros(self.virual_dof)
        self.q_virtual_desired    = np.zeros(self.virual_dof)
        self.q_virtual_init       = np.zeros(self.virual_dof)
        self.qdot_virtual         = np.zeros(self.virual_dof)
        self.qdot_virtual_desired = np.zeros(self.virual_dof)
        self.qdot_virtual_init    = np.zeros(self.virual_dof)

        # Manipulator joint state
        self.q_mani               = np.zeros(self.mani_dof)
        self.q_mani_desired       = np.zeros(self.mani_dof)
        self.q_mani_init          = np.zeros(self.mani_dof)
        self.qdot_mani            = np.zeros(self.mani_dof)
        self.qdot_mani_desired    = np.zeros(self.mani_dof)
        self.qdot_mani_init       = np.zeros(self.mani_dof)
        self.tau_mani_desired     = np.zeros(self.mani_dof) # Manipulator torque command [Nm]

        # Mobile wheel joint state
        self.q_mobile             = np.zeros(self.mobi_dof)
        self.q_mobile_desired     = np.zeros(self.mobi_dof)
        self.q_mobile_init        = np.zeros(self.mobi_dof)
        self.qdot_mobile          = np.zeros(self.mobi_dof)
        self.qdot_mobile_desired  = np.zeros(self.mobi_dof) # Wheel velocity command (mapped directly to output)
        self.qdot_mobile_init     = np.zeros(self.mobi_dof)

        # --- Task space (end-effector) states (measured/desired/snapshots) ---
        self.ee_link_names = ["left_fr3_hand_tcp", "right_fr3_hand_tcp"]
        self.link_ee_task = {ee_link_name : TaskSpaceData.Zero() for ee_link_name in self.ee_link_names}

        # --- Mode bookkeeping ---
        self.control_mode: str = "Home"
        self.is_control_mode_changed: bool = True
        self.control_start_time: float = 0.0

        # --- Gain
        self.mani_joint_kp = np.tile(np.array([600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0]), 2)
        self.mani_joint_kv = np.tile(np.array([30.0, 30.0, 30.0, 30.0, 10.0, 10.0, 5.0]), 2)
        self.task_ik_kp = np.array([10.0, 10.0, 10.0, 30.0, 30.0, 30.0])
        self.task_id_kp = np.array([400.0, 400.0, 400.0, 80.0, 80.0, 80.0])
        self.task_id_kv = np.array([40.0, 40.0, 40.0, 18.0, 18.0, 18.0])
        self.qpik_tracking = np.array([10.0, 10.0, 10.0, 40.0, 40.0, 40.0])
        self.qpik_vel_damping = np.zeros(self.mani_dof + 3)   # [manipulator; v_x, v_y, omega]
        self.qpik_vel_damping[:self.mani_dof] = 0.01
        self.qpik_vel_damping[self.mani_dof:] = 0.1
        self.qpik_acc_damping = np.zeros(self.mani_dof + 3)
        self.qpik_acc_damping[:self.mani_dof] = 0.00001
        self.qpik_acc_damping[self.mani_dof:] = 0.1
        self.qpid_tracking = np.array([10.0, 10.0, 10.0, 1.0, 1.0, 1.0])
        self.qpid_vel_damping = np.zeros(self.mani_dof + 3)
        self.qpid_vel_damping[:self.mani_dof] = 0.1
        self.qpid_vel_damping[self.mani_dof:] = 1000000.0     # the base moves only when the arms alone cannot track
        self.qpid_acc_damping = np.zeros(self.mani_dof + 3)
        self.qpid_acc_damping[:self.mani_dof] = 0.5
        self.qpid_acc_damping[self.mani_dof:] = 20.0

        self.robot_controller.set_manipulator_joint_gain(kp=self.mani_joint_kp, kv=self.mani_joint_kv)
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
            N=28, rho=0.858627, task_links=["left_fr3_hand_tcp", "right_fr3_hand_tcp"],
            joint_position=BackupCBFCoeff(c_disc=0.0, c_reuse_1=0.007333151637, c_reuse_2=0.05499863728, L_w=0.525922453),
            joint_velocity=BackupCBFCoeff(c_disc=0.0, c_reuse_1=0.0, c_reuse_2=0.0, L_w=1.0),
            manipulability=BackupCBFCoeff(c_disc=0.0002037700569, c_reuse_1=0.04006461241, c_reuse_2=0.3004845931, L_w=0.05014887526),
            self_collision=BackupCBFCoeff(c_disc=0.01584583107, c_reuse_1=0.1278739071, c_reuse_2=0.9590543031, L_w=0.5017344134),
            base_position=BackupCBFCoeff(c_disc=0.0001607007779, c_reuse_1=0.08983601749, c_reuse_2=0.6737701312, L_w=0.9964489879),
            base_velocity=BackupCBFCoeff(c_disc=0.0, c_reuse_1=0.0, c_reuse_2=0.0, L_w=1.0)))
        self.robot_controller.set_backup_CBF_gain(w_tracking=self.qpid_tracking,
                                                  w_vel_damping=self.qpid_vel_damping,
                                                  w_acc_damping=self.qpid_acc_damping)

        # Print dual FR3 Husky URDF info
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
        print("[DUALFR3HUSKYController] Keyboard: [1]=Home, [2]=QPIK, [3]=Gravity Compensation W QPID, [4]=Backup CBF")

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
        for i in range(self.mani_dof // 2):
            jn = f"fr3_joint{i+1}"
            self.q_mani[i] = qpos_dict["left_" + jn]
            self.q_mani[self.mani_dof // 2 + i] = qpos_dict["right_" + jn]
            self.qdot_mani[i] = qvel_dict["left_" + jn]
            self.qdot_mani[self.mani_dof // 2 + i] = qvel_dict["right_" + jn]

        self.q_mobile[:] = np.array([
            qpos_dict["left_wheel_joint"],
            qpos_dict["right_wheel_joint"],
        ])
        self.qdot_mobile[:] = np.array([
            qvel_dict["left_wheel_joint"],
            qvel_dict["right_wheel_joint"],
        ])

        # Compute base twist [vx, vy, wz] from mobile kinematics, then integrate planar base pose q_virtual=[x,y,yaw]
        self.base_vel = self.robot_data.compute_mobile_base_vel(q_mobile=self.q_mobile, qdot_mobile=self.qdot_mobile)
        self.qdot_virtual[2] = self.base_vel[2]
        self.q_virtual[2] += self.qdot_virtual[2] * self.dt

        R_w_m = np.array([[np.cos(self.q_virtual[2]), -np.sin(self.q_virtual[2]), 0],
                          [np.sin(self.q_virtual[2]),  np.cos(self.q_virtual[2]), 0],
                          [0,                          0,                         1]])
        # Rotate base-frame twist into world frame for integrating x/y
        self.qdot_virtual = R_w_m @ self.base_vel
        self.q_virtual[:2] += self.qdot_virtual[:2] * self.dt

        # Push to dyros robot model and cache EE pose/twist
        self.robot_data.update_state(q_virtual=self.q_virtual,
                                     q_mobile=self.q_mobile,
                                     q_mani=self.q_mani,
                                     qdot_virtual=self.qdot_virtual,
                                     qdot_mobile=self.qdot_mobile,
                                     qdot_mani=self.qdot_mani)
        for ee_link_name in self.ee_link_names:
            self.link_ee_task[ee_link_name].x = self.robot_data.get_pose(ee_link_name).copy()
            self.link_ee_task[ee_link_name].xdot = self.robot_data.get_velocity(ee_link_name).copy()
            self.link_ee_task[ee_link_name].current_time = self.sim_time


    def compute(self) -> Dict[str, float]:
        """
        Compute control command for the current mode.

        Returns
        -------
        Dict[str, float]
            Actuator command map:
              - wheels: commanded wheel angular velocity [rad/s]
              - arm joints: commanded joint torque [Nm]
        """
        # One-time init per mode entry
        if self.is_control_mode_changed:
            self.is_control_mode_changed = False
            self.control_start_time = self.sim_time

            # Snapshot current measured states as new references
            self.q_virtual_init = self.q_virtual.copy()
            self.q_mobile_init  = self.q_mobile.copy()
            self.q_mani_init    = self.q_mani.copy()
            self.qdot_virtual_init = self.qdot_virtual.copy()
            self.qdot_mobile_init  = self.qdot_mobile.copy()
            self.qdot_mani_init    = self.qdot_mani.copy()
            for ee_link_name in self.ee_link_names:
                self.link_ee_task[ee_link_name].setInit()

            # Reset desired trajectories to snapshots
            self.q_virtual_desired = self.q_virtual_init.copy()
            self.q_mobile_desired  = self.q_mobile_init.copy()
            self.q_mani_desired    = self.q_mani_init.copy()
            self.qdot_virtual_desired = np.zeros_like(self.qdot_virtual_init)
            self.qdot_mobile_desired  = np.zeros_like(self.qdot_mobile_init)
            self.qdot_mani_desired    = np.zeros_like(self.qdot_mani_init)
            for ee_link_name in self.ee_link_names:
                self.link_ee_task[ee_link_name].setDesired()
                self.link_ee_task[ee_link_name].xdot_desired = np.zeros(6)

        # --- Mode: Home (joint-space cubic to a predefined posture) ---
        if self.control_mode == "Home":
            q_mani_home = np.array([-np.pi/6.0, -np.pi/4.0, 0.0, -3.0*np.pi/4.0, 0.0, np.pi/2.0, np.pi/4.0,
                                     np.pi/6.0, -np.pi/4.0, 0.0, -3.0*np.pi/4.0, 0.0, np.pi/2.0, np.pi/4.0])
            self.tau_mani_desired = self.robot_controller.move_manipulator_joint_torque_cubic(
                q_mani_target=q_mani_home,
                qdot_mani_target=np.zeros(self.mani_dof),
                q_mani_init=self.q_mani_init,
                qdot_mani_init=self.qdot_mani_init,
                current_time=self.sim_time,
                init_time=self.control_start_time,
                duration=3.0,
                use_mass=False,
            )
            self.qdot_mobile_desired = np.zeros(self.mobi_dof)

        # --- Mode: QPIK (task-space, QP-based IK with cubic profiling) ---
        elif self.control_mode == "QPIK":
            for ee_link_name in self.ee_link_names:
                self.link_ee_task[ee_link_name].x_desired = self.link_ee_task[ee_link_name].x_init.copy()
                self.link_ee_task[ee_link_name].x_desired[0:3, 3] += np.array([0, 0.1, 0.1])  # +10 cm in Y and Z

            _, self.qdot_mobile_desired, self.qdot_mani_desired = self.robot_controller.QPIK_cubic(
                link_task_data=self.link_ee_task,
                duration=2.0,
            )
            # Simple Euler integration for generating a joint-position target from qdot_desired (one-step lookahead)
            self.q_mani_desired = self.q_mani + self.qdot_mani_desired * self.dt

            # Map (q_target, qdot_target) -> manipulator torque command (joint PD + gravity compensation inside)
            self.tau_mani_desired = self.robot_controller.move_manipulator_joint_torque_step(
                q_mani_target=self.q_mani_desired, qdot_mani_target=self.qdot_mani_desired, use_mass=False
            )

        # --- Mode: Gravity Compensation W QPID (task-space QPID with zero desired acceleration) ---
        elif self.control_mode == "Gravity Compensation W QPID":
            for ee_link_name in self.ee_link_names:
                self.link_ee_task[ee_link_name].xddot_desired = np.zeros(6)
            _, qddot_mobile_desired, self.tau_mani_desired = self.robot_controller.QPID(link_task_data=self.link_ee_task)
            # Integrate mobile acceleration output to wheel velocity command
            self.qdot_mobile_desired = self.qdot_mobile + qddot_mobile_desired * self.dt

        # --- Mode: Backup CBF (task-space, inverse dynamics QP filtered by the backup CBF, with cubic profiling) ---
        elif self.control_mode == "Backup CBF":
            for ee_link_name in self.ee_link_names:
                self.link_ee_task[ee_link_name].x_desired = self.link_ee_task[ee_link_name].x_init.copy()
                self.link_ee_task[ee_link_name].x_desired[0:3, 3] += np.array([0, 0.1, 0.1])  # +10 cm in Y and Z

            _, qddot_mobile_desired, self.tau_mani_desired = self.robot_controller.backup_CBF_cubic(
                link_task_data=self.link_ee_task,
                duration=3.0,
                type=BackupCBFType.MULTI_RATE,
            )
            # Integrate mobile acceleration output to wheel velocity command, from the base velocity of the previous command
            # (the wheel velocity that gives the same base velocity at the current wheel positions; it differs from the previous command only for a caster, whose wheels steer)
            if self.sim_time == self.control_start_time:
                self.qdot_mobile_desired = self.qdot_mobile.copy()
            self.base_vel_desired = self.robot_data.compute_mobile_base_vel(q_mobile=self.q_mobile, qdot_mobile=self.qdot_mobile_desired)
            self.qdot_mobile_desired = self.robot_controller.mobi.compute_wheel_vel(self.base_vel_desired) + qddot_mobile_desired * self.dt

        # Format output for simulator actuators (the simulated FR3 compensates gravity by itself, as the real robot)
        gravity = self.robot_data.mani.get_gravity()
        output = {
            "left_wheel_joint":  float(self.qdot_mobile_desired[0]),
            "right_wheel_joint": float(self.qdot_mobile_desired[1]),
        }
        for i in range(self.mani_dof // 2):
            output[f"left_fr3_joint{i+1}"]  = float(self.tau_mani_desired[i] - gravity[i])
            output[f"right_fr3_joint{i+1}"] = float(self.tau_mani_desired[self.mani_dof // 2 + i] - gravity[self.mani_dof // 2 + i])
        return output

    def _set_mode(self, control_mode: str) -> None:
        """
        Switch control mode and trigger per-mode re-initialization.

        Parameters
        ----------
        control_mode : str
            One of {"Home", "QPIK", "Gravity Compensation W QPID", "Backup CBF"}.
        """
        self.is_control_mode_changed = True
        self.control_mode = control_mode
        print(f"Control Mode Changed: {self.control_mode}")

    def _on_key_press(self, key) -> None:
        """Global hotkeys for mode switching: 1=Home, 2=QPIK, 3=Gravity Compensation W QPID, 4=Backup CBF."""
        try:
            if key.char == '1':
                self._set_mode("Home")
            elif key.char == '2':
                self._set_mode("QPIK")
            elif key.char == '3':
                self._set_mode("Gravity Compensation W QPID")
            elif key.char == '4':
                self._set_mode("Backup CBF")
        except AttributeError:
            # Ignore non-character keys
            pass
