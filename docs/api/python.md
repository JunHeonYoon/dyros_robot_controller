# Python API

The Python package is installed as `drc` under `<install-folder>/lib/python<X.Y>/site-packages/`. After setting the environment variables (see [Installation](../getting-started/installation.md)):

```python
import drc
from drc.manipulator        import RobotData, RobotController
from drc.mobile             import RobotData as MobileData, RobotController as MobileController
from drc.mobile_manipulator import RobotData as MomaData,   RobotController as MomaController
from drc.type_define        import TaskSpaceData
```

The Python API mirrors the C++ API. Most method names are the `snake_case` form of the C++ names (`updateState` → `update_state`, `QPIKCubic` → `QPIK_cubic`); the methods of `TaskSpaceData` keep the C++ names (`setZero`, `setInit`, `setDesired`). Poses are 4×4 NumPy arrays.

---

## Modules

| Module | Contents |
| --- | --- |
| `drc.manipulator` | `RobotData`, `RobotController` for single-arm robots |
| `drc.mobile` | `RobotData`, `RobotController` for mobile bases |
| `drc.mobile_manipulator` | `RobotData`, `RobotController` for whole-body mobile manipulators |
| `drc.type_define` | `TaskSpaceData`, `KinematicParam`, `DriveType`, `JointIndex`, `ActuatorIndex`, `QPSolverType`, `qp_solver_available`, `BackupCBFType` |

---

## Manipulator

### Initialization

```python
import numpy as np
from drc.manipulator import RobotData, RobotController

robot_data = RobotData(
    dt=0.001,
    urdf_path="path/to/robot.urdf",
    srdf_path="path/to/robot.srdf",   # optional
    packages_path="path/to/packages", # optional
    use_xml=False,                    # optional; True: urdf_path and srdf_path hold the XML text, not a path
)
robot_ctrl = RobotController(robot_data)

dof = robot_data.get_dof()
```

### State update

```python
robot_data.update_state(q, qdot)   # numpy arrays of shape (dof,)
```

### Model quantities

```python
M = robot_data.get_mass_matrix()                # at the state of update_state
g = robot_data.get_gravity()
T = robot_data.get_pose("fr3_link8")            # 4×4
J = robot_data.get_jacobian("fr3_link8")        # (6, dof)
J = robot_data.compute_jacobian(q, "fr3_link8") # at a given q; the stored state is unchanged

q_min, q_max = robot_data.get_joint_position_limit(margin_ratio=0.05)   # also velocity and effort limits

d, grad, grad_dot = robot_data.get_min_distance(with_grad=True, with_graddot=False)
w, grad, grad_dot = robot_data.get_manipulability(with_grad=True, with_graddot=False, link_name="fr3_link8")
```

`margin_ratio` is the margin on each side of the limits as a ratio of the range (default 0). The distances of all collision pairs (`getAllPairDistances` in C++) have no Python binding.

### Joint effort limit

```python
robot_data.set_effort_limit_without_gravity(True)   # for a robot that adds the gravity torque itself
```

By default the joint effort limit is applied to the torque. With `set_effort_limit_without_gravity(True)` it is applied to the torque without gravity, see [C++ Joint limits](cpp.md#joint-limits).

### Joint acceleration limit

```python
robot_data.set_joint_acceleration_limit([("fr3_joint1", -10.0, 10.0),
                                         ("fr3_joint2", -10.0, 10.0)])   # joint name, lower, upper [rad/s^2]
```

It sets the acceleration limits of the named joints for a URDF that does not carry them, see [C++ Joint limits](cpp.md#joint-limits).

### Gain setters

All C++ gain setters have Python equivalents with the same semantics.  
See [C++ Gain Setters](cpp.md#gain-setters) for the mathematical meaning of each gain.

```python
# Joint-space PD gains  (default Kp=400, Kv=40 per joint)
robot_ctrl.set_joint_gain(Kp, Kv)         # numpy arrays (dof,)
robot_ctrl.set_joint_gain(kp=Kp)          # one of the two
robot_ctrl.set_joint_gain(kv=Kv)

# IK proportional gain  (used by CLIKStep, QPIKStep, HQPIKStep)
robot_ctrl.set_IK_gain({"end_effector": np.ones(6) * 5.0})
robot_ctrl.set_IK_gain(np.ones(6) * 5.0)   # same gain for all links

# ID proportional + derivative gains  (used by OSFStep, QPIDStep, HQPIDStep)
robot_ctrl.set_ID_gain({"end_effector": np.ones(6) * 100}, {"end_effector": np.ones(6) * 20})
robot_ctrl.set_ID_gain(np.ones(6) * 100, np.ones(6) * 20)

# QPIK weights
robot_ctrl.set_QPIK_gain(
    w_tracking    = np.array([100.0]*6),
    w_vel_damping = np.ones(dof) * 0.01,
    w_acc_damping = np.ones(dof) * 0.1,
)

# QPID weights
robot_ctrl.set_QPID_gain(
    w_tracking    = np.array([100.0]*6),
    w_vel_damping = np.ones(dof) * 0.01,
    w_acc_damping = np.ones(dof) * 0.1,
)

# HQPIK / HQPID weights
robot_ctrl.set_HQPIK_gain(w_tracking=w_tracking, w_vel_damping=w_vel_damping, w_acc_damping=w_acc_damping)
robot_ctrl.set_HQPID_gain(w_tracking=w_tracking, w_vel_damping=w_vel_damping, w_acc_damping=w_acc_damping)

# Tracking weight per link
robot_ctrl.set_QPIK_gain(link_w_tracking={"end_effector": np.array([100.0]*6)})
```

The QP gain setters take keyword arguments only, and each argument is optional.

### Joint-space control

```python
# Cubic reference trajectory
q_ref    = robot_ctrl.move_joint_position_cubic(
    q_target, qdot_target, q_init, qdot_init, current_time, init_time, duration)
qdot_ref = robot_ctrl.move_joint_velocity_cubic(...)  # same args

# PD torque from desired position/velocity: τ = M(Kp*eq + Kv*eqdot) + g
tau = robot_ctrl.move_joint_torque_step(q_target, qdot_target, use_mass=True)

# Torque from desired acceleration: τ = M*qddot_d + g  (qddot_target must be given by keyword)
tau = robot_ctrl.move_joint_torque_step(qddot_target=qddot_target, use_mass=True)

# Cubic trajectory + PD torque
tau = robot_ctrl.move_joint_torque_cubic(
    q_target, qdot_target, q_init, qdot_init, current_time, init_time, duration)
```

### Task-space — CLIK

```python
from drc.type_define import TaskSpaceData

task = TaskSpaceData.Zero()          # identity poses, zero vectors

# CLIK: requires xdot_desired
task.xdot_desired = np.zeros(6)
ok, qdot = robot_ctrl.CLIK({"end_effector": task})
ok, qdot = robot_ctrl.CLIK({"end_effector": task}, null_qdot=np.zeros(dof))

# CLIKStep: requires x_desired, xdot_desired
task.x_desired    = T_desired        # 4x4 homogeneous matrix
task.xdot_desired = np.zeros(6)
ok, qdot = robot_ctrl.CLIK_step({"end_effector": task})

# CLIKCubic: requires x_init, xdot_init, x_desired, xdot_desired,
#             control_start_time, current_time
# once, at the start of the motion:
task.x            = robot_data.get_pose("end_effector")
task.xdot         = robot_data.get_velocity("end_effector")
task.current_time = t_now
task.setInit()                       # copies x, xdot, xddot, current_time into the *_init fields and control_start_time
task.x_desired    = T_desired
task.xdot_desired = np.zeros(6)
# every cycle:
task.current_time = t_now
ok, qdot = robot_ctrl.CLIK_cubic({"end_effector": task}, duration=3.0)
```

`"end_effector"` stands for a link name of the URDF.

### Task-space — OSF

```python
# OSF: requires xddot_desired
task.xddot_desired = np.zeros(6)
ok, tau = robot_ctrl.OSF({"end_effector": task})
ok, tau = robot_ctrl.OSF({"end_effector": task}, null_torque=np.zeros(dof))

# OSFStep: requires x_desired, xdot_desired
ok, tau = robot_ctrl.OSF_step({"end_effector": task})

# OSFCubic: requires cubic fields (same as CLIKCubic)
ok, tau = robot_ctrl.OSF_cubic({"end_effector": task}, duration=3.0)
```

### QP inverse kinematics

```python
# QPIK (velocity-level QP with CBF safety constraints)
ok, qdot = robot_ctrl.QPIK({"end_effector": task})

# QPIKStep: adds IK gain feedback before solving QP
ok, qdot = robot_ctrl.QPIK_step({"end_effector": task})

# QPIKCubic: cubic trajectory + IK gain + QP solver
ok, qdot = robot_ctrl.QPIK_cubic({"end_effector": task}, duration=3.0)
```

Returns `(False, zeros)` if the QP has no solution.

### QP inverse dynamics

```python
ok, tau = robot_ctrl.QPID({"end_effector": task})
ok, tau = robot_ctrl.QPID_step({"end_effector": task})
ok, tau = robot_ctrl.QPID_cubic({"end_effector": task}, duration=3.0)
```

QPID has no slack variables: where the constraints cannot be met the QP has no solution, and the call returns `(False, g(q))`, the gravity compensation torque. Check the flag.

### Hierarchical QP

```python
hierarchy = [
    {"fr3_hand_tcp": high_priority_task},   # level 0: highest priority
    {"fr3_link4":    lower_priority_task},  # level 1
]

# HQPIKStep
ok, qdot = robot_ctrl.HQPIK_step(hierarchy)

# HQPIKCubic
ok, qdot = robot_ctrl.HQPIK_cubic(hierarchy, duration=3.0)

# HQPIDStep / HQPIDCubic
ok, tau = robot_ctrl.HQPID_step(hierarchy)
ok, tau = robot_ctrl.HQPID_cubic(hierarchy, duration=3.0)
```

### QP solver

```python
from drc.type_define import QPSolverType

from drc.type_define import qp_solver_available

robot_ctrl.set_qp_solver(QPSolverType.DAQP)  # default; or QPSolverType.OSQP, QPSolverType.QPOASES
solver = robot_ctrl.get_qp_solver()
qp_solver_available(QPSolverType.OSQP)       # False if the library was built without this solver
```

A solver that is not built in is replaced by an available one; `get_qp_solver()` returns the solver in use. The mobile manipulator controller has the same two methods.

### Backup CBF

For the formulation and the parameters see [Backup CBF](../concepts/qp-and-hqp.md#backup-cbf).

```python
from drc.type_define import BackupCBFType, BackupCBFParam, BackupCBFCoeff

# Once per robot, N, rho and the task links: calibrate the coefficients of the margins (minutes).
# The calibrated parameters are printed and returned; they are not set.
param = robot_ctrl.calibrate_backup_CBF_param(BackupCBFParam(N=28, rho=0.86, task_links=["fr3_link8"]))

# Once, with the calibrated parameters
param = BackupCBFParam(
    N=28, rho=0.86, task_links=["fr3_link8"],
    joint_position=BackupCBFCoeff(c_disc=0.0, c_reuse_1=0.0073, c_reuse_2=0.055, L_w=0.53),
    # ... joint_velocity, manipulability, self_collision
)
dof = robot_data.get_dof()
robot_ctrl.set_backup_CBF_param(param)
robot_ctrl.set_backup_CBF_gain(
    w_tracking    = np.array([100.0] * 6),
    w_vel_damping = np.ones(dof) * 0.01,
    w_acc_damping = np.ones(dof) * 0.1,
)

# Every control cycle, after update_state; the task must include current_time
ok, tau = robot_ctrl.backup_CBF({"end_effector": task}, type=BackupCBFType.MULTI_RATE)
ok, tau = robot_ctrl.backup_CBF_step({"end_effector": task}, type=BackupCBFType.MULTI_RATE)
ok, tau = robot_ctrl.backup_CBF_cubic({"end_effector": task}, duration=3.0, type=BackupCBFType.MULTI_RATE)

info = robot_ctrl.get_backup_CBF_info()  # status and record of the last control update
```

`ok` is `False` when the input of the backup policy was applied instead of the solution of the QP.

---

## Mobile Base

```python
from drc.type_define import KinematicParam, DriveType
from drc.mobile      import RobotData

from drc.mobile      import RobotController

param = KinematicParam(
    type=DriveType.Differential,
    wheel_radius=0.1,
    base_width=0.5,
    max_lin_speed=1.0, max_ang_speed=1.0,   # optional, default 2.0
    max_lin_acc=1.0,   max_ang_acc=1.0,     # optional, default 2.0
)

mobile_data = RobotData(dt=0.001, param=param)
mobile_ctrl = RobotController(mobile_data)

mobile_data.update_state(wheel_pos, wheel_vel)             # shape (wheel_num,)
base_vel  = mobile_data.get_base_vel()                     # (3,) [v_x, v_y, omega]
wheel_vel = mobile_ctrl.velocity_command(desired_base_vel) # limited, then inverse kinematics
wheel_vel = mobile_ctrl.compute_wheel_vel(base_vel)        # inverse kinematics only
J_ik      = mobile_ctrl.compute_IK_jacobian()
```

The parameters are given to the constructor of `KinematicParam`; `type` and `wheel_radius` are required. A mecanum base takes `roller_angles`, `base2wheel_positions` and `base2wheel_angles`, and a caster base `base2wheel_positions` and `wheel_offset`. `velocity_command` is described in [C++ Mobile Base](cpp.md#robotcontroller).

See [C++ Mobile hard-coded assumptions](cpp.md#drive-type-requirements-and-hard-coded-assumptions) for wheel ordering and joint-count constraints — the same rules apply to Python.

---

## Mobile Manipulator

### Initialization

```python
from drc.type_define        import KinematicParam, DriveType, JointIndex, ActuatorIndex
from drc.mobile_manipulator import RobotData, RobotController

# Mobile-base kinematics (differential drive example)
param = KinematicParam(type=DriveType.Differential, wheel_radius=0.1, base_width=0.5)

# Joint index: where each group starts in the Pinocchio joint vector
joint_idx = JointIndex(
    virtual_start=0,   # x, y, yaw (always 3 joints)
    mani_start=3,      # first arm joint
    mobi_start=10,     # first wheel joint
)

# Actuator index: where each group starts in the actuator command vector
actuator_idx = ActuatorIndex(
    mani_start=0,      # arm torques/velocities start here
    mobi_start=7,      # wheel commands start here
)

moma_data = RobotData(
    dt=0.001,
    mobile_param=param,
    joint_idx=joint_idx,
    actuator_idx=actuator_idx,
    urdf_path="path/to/robot.urdf",
    srdf_path="path/to/robot.srdf",   # optional
    packages_path="path/to/packages"  # optional
)
```

`KinematicParam`, `JointIndex` and `ActuatorIndex` take their values in the constructor.

### DOF attributes

After construction `RobotData` exposes integer attributes for convenience:

```python
mani_dof = moma_data.mani_dof   # number of arm joints
mobi_dof = moma_data.mobi_dof   # number of wheel joints
act_dof  = moma_data.get_actuator_dof()  # mani_dof + mobi_dof
```

### Sub-object accessors — `RobotData`

`RobotData` exposes three Python properties that mirror the C++ sub-object API:

| Property | Type | Description |
| --- | --- | --- |
| `moma_data.moma` | `RobotData` | Returns `self` — whole-body view |
| `moma_data.mani` | `_ManiDataProxy` | Arm-only kinematics/dynamics in the mobile-base frame |
| `moma_data.mobi` | `_MobiDataProxy` | Mobile-base kinematics |

#### `mani` — arm-only data proxy

All `compute_*` methods take **arm-only** joint vectors (`q_mani`, `qdot_mani`) and return results expressed in the **mobile-base frame**.  
The `get_*` cached accessors are valid after `moma_data.update_state(...)`.

```python
mani = moma_data.mani

# DOF
n = mani.dof        # int, equivalent to moma_data.mani_dof

# Cached (after update_state)
q    = mani.get_joint_position()            # (mani_dof,)
qdot = mani.get_joint_velocity()            # (mani_dof,)
J    = mani.get_jacobian("fr3_hand_tcp")      # (6, mani_dof) — mobile-base frame
T    = mani.get_pose("fr3_hand_tcp")          # 4×4 SE(3)
v    = mani.get_velocity("fr3_hand_tcp")      # (6,)
M    = mani.get_mass_matrix()               # (mani_dof, mani_dof)
g    = mani.get_gravity()                   # (mani_dof,)

# Explicit compute (supply q_mani)
J    = mani.compute_jacobian(q_mani, "fr3_hand_tcp")   # (6, mani_dof)
T    = mani.compute_pose(q_mani, "fr3_hand_tcp")        # 4×4
M    = mani.compute_mass_matrix(q_mani)              # (mani_dof, mani_dof)
g    = mani.compute_gravity(q_mani)                  # (mani_dof,)
```

#### `mobi` — mobile-base data proxy

```python
mobi = moma_data.mobi

n     = mobi.wheel_num             # int

# Cached (after update_state)
pos   = mobi.get_wheel_pos()       # (mobi_dof,) wheel positions
vel   = mobi.get_wheel_vel()       # (mobi_dof,) wheel velocities
v_b   = mobi.get_base_vel()        # (3,) [vx, vy, wz]
J_fk  = mobi.get_fk_jacobian()    # forward-kinematics Jacobian

# Explicit compute
v_b   = mobi.compute_base_vel(wheel_pos, wheel_vel)  # (3,)
J_fk  = mobi.compute_fk_jacobian(wheel_pos)          # FK Jacobian
```

### Sub-object accessors — `RobotController`

`RobotController` exposes matching controller proxies:

| Property | Type | Description |
| --- | --- | --- |
| `moma_ctrl.moma` | `RobotController` | Returns `self` — whole-body controller |
| `moma_ctrl.mani` | `_ManiCtrlProxy` | Arm-only controller (arm-frame Jacobians, arm-sized outputs) |
| `moma_ctrl.mobi` | `_MobiCtrlProxy` | Mobile-base controller |

#### `mani` — arm-only controller proxy

The joint-space methods and the gain setters call the whole-body controller `moma_ctrl`. The task-space methods run on a separate arm-only controller: they use arm-only Jacobians in the mobile-base frame and return *arm-only* velocity or torque vectors.

!!! warning "Gains of the task-space methods of `mani`"
    The gain setters of `mani` set the gains of the whole-body controller. The arm-only controller behind the task-space methods of `mani` does not read them and keeps its default gains.

```python
mani_ctrl = moma_ctrl.mani

# Gain setters (same effect as calling on moma_ctrl)
mani_ctrl.set_joint_gain(Kp_arm, Kv_arm)
mani_ctrl.set_IK_gain({"fr3_hand_tcp": np.ones(6) * 5.0})
mani_ctrl.set_QPIK_gain(w_tracking=np.ones(6)*100, w_vel_damping=np.ones(mani_dof + 3)*0.01)

# Joint-space (arm only); positional arguments only
q_ref = mani_ctrl.move_joint_position_cubic(q_target, qdot_target, q_init, qdot_init,
                                             current_time, init_time, duration)
tau   = mani_ctrl.move_joint_torque_step(q_target, qdot_target)

# Task-space: returns (ok, qdot_arm) or (ok, tau_arm) — mani_dof-sized output
ok, qdot_arm = mani_ctrl.CLIK({"fr3_hand_tcp": task})
ok, qdot_arm = mani_ctrl.CLIK_step({"fr3_hand_tcp": task})
ok, qdot_arm = mani_ctrl.CLIK_cubic({"fr3_hand_tcp": task}, duration=3.0)

ok, tau_arm  = mani_ctrl.OSF({"fr3_hand_tcp": task})
ok, qdot_arm = mani_ctrl.QPIK({"fr3_hand_tcp": task})
ok, tau_arm  = mani_ctrl.QPID({"fr3_hand_tcp": task})

ok, qdot_arm = mani_ctrl.HQPIK_step([{"fr3_hand_tcp": task0}, {"fr3_link4": task1}])
ok, tau_arm  = mani_ctrl.HQPID_step([{"fr3_hand_tcp": task0}, {"fr3_link4": task1}])
```

#### `mobi` — mobile controller proxy

```python
mobi_ctrl = moma_ctrl.mobi

wheel_vel = mobi_ctrl.compute_wheel_vel(cmd_base_vel)        # (mobi_dof,)
wheel_vel = mobi_ctrl.velocity_command(desired_base_vel)     # (mobi_dof,)
J_ik      = mobi_ctrl.compute_IK_jacobian()                  # IK Jacobian
```

### State update

```python
moma_data.update_state(
    q_virtual,    # shape (3,)       — [x, y, yaw]
    q_mobile,     # shape (mobi_dof,) — wheel positions
    q_mani,       # shape (mani_dof,) — arm joint positions
    qdot_virtual, # shape (3,)
    qdot_mobile,  # shape (mobi_dof,)
    qdot_mani,    # shape (mani_dof,)
)
```

### Gain setup

Gains are set directly on `RobotController` using the same methods as the Manipulator API.  
The tracking weights have 6 entries (or `{link: (6,)}`). The damping weights `w_vel_damping` and `w_acc_damping` have `mani_dof + 3` entries, ordered `[manipulator; v_x, v_y, omega]`:

```python
moma_ctrl = RobotController(moma_data)
mani_dof  = moma_data.mani_dof

# Arm PD gains (size = mani_dof)
moma_ctrl.set_manipulator_joint_gain(Kp_arm, Kv_arm)

# IK proportional gain (for CLIK / QPIK Step variants)
moma_ctrl.set_IK_gain({"fr3_hand_tcp": np.ones(6) * 5.0})

# Whole-body QP-IK weights
moma_ctrl.set_QPIK_gain(
    w_tracking    = np.array([100.0] * 6),
    w_vel_damping = np.ones(mani_dof + 3) * 0.01,
    w_acc_damping = np.ones(mani_dof + 3) * 0.1,
)

# Whole-body QP-ID weights
moma_ctrl.set_QPID_gain(
    w_tracking    = np.array([100.0] * 6),
    w_vel_damping = np.ones(mani_dof + 3) * 0.01,
    w_acc_damping = np.ones(mani_dof + 3) * 0.1,
)
```

### Control methods

All task-space methods accept a `dict[str, TaskSpaceData]` mapping link names to desired states.

#### CLIK / OSF

```python
ok, qdot_mobile, qdot_mani = moma_ctrl.CLIK({"fr3_hand_tcp": task})
ok, qdot_mobile, qdot_mani = moma_ctrl.CLIK_step({"fr3_hand_tcp": task})
ok, qdot_mobile, qdot_mani = moma_ctrl.CLIK_cubic({"fr3_hand_tcp": task}, duration=3.0)

ok, qddot_mobile, tau_mani = moma_ctrl.OSF({"fr3_hand_tcp": task})
ok, qddot_mobile, tau_mani = moma_ctrl.OSF_step({"fr3_hand_tcp": task})
ok, qddot_mobile, tau_mani = moma_ctrl.OSF_cubic({"fr3_hand_tcp": task}, duration=3.0)
```

#### QP Inverse Kinematics

```python
ok, qdot_mobile, qdot_mani = moma_ctrl.QPIK({"fr3_hand_tcp": task})
ok, qdot_mobile, qdot_mani = moma_ctrl.QPIK_step({"fr3_hand_tcp": task})
ok, qdot_mobile, qdot_mani = moma_ctrl.QPIK_cubic({"fr3_hand_tcp": task}, duration=3.0)
```

#### QP Inverse Dynamics

```python
ok, qddot_mobile, tau_mani = moma_ctrl.QPID({"fr3_hand_tcp": task})
ok, qddot_mobile, tau_mani = moma_ctrl.QPID_step({"fr3_hand_tcp": task})
ok, qddot_mobile, tau_mani = moma_ctrl.QPID_cubic({"fr3_hand_tcp": task}, duration=3.0)
```

`qddot_mobile` holds the wheel accelerations and `tau_mani` the manipulator torques.

When the QP has no solution the flag is `False`: `QPIK` and `HQPIK` return zero velocities, and `QPID` and `HQPID` return zero wheel accelerations and the gravity torque of the manipulator.

#### Hierarchical QP

```python
hierarchy = [
    {"fr3_hand_tcp":  high_priority_task},   # level 0
    {"fr3_link4": lower_priority_task},  # level 1
]
ok, qdot_mobile, qdot_mani = moma_ctrl.HQPIK_step(hierarchy)
ok, qdot_mobile, qdot_mani = moma_ctrl.HQPIK_cubic(hierarchy, duration=3.0)
ok, qddot_mobile, tau_mani = moma_ctrl.HQPID_step(hierarchy)
ok, qddot_mobile, tau_mani = moma_ctrl.HQPID_cubic(hierarchy, duration=3.0)
```

#### Backup CBF

```python
moma_ctrl.set_backup_CBF_param(param)  # BackupCBFParam with base_position and base_velocity
moma_ctrl.set_backup_CBF_gain(
    w_tracking    = np.array([100.0] * 6),
    w_vel_damping = np.ones(mani_dof + 3) * 0.01,
    w_acc_damping = np.ones(mani_dof + 3) * 0.1,
)

ok, qddot_mobile, tau_mani = moma_ctrl.backup_CBF({"fr3_hand_tcp": task}, type=BackupCBFType.MULTI_RATE)
ok, qddot_mobile, tau_mani = moma_ctrl.backup_CBF_step({"fr3_hand_tcp": task}, type=BackupCBFType.MULTI_RATE)
ok, qddot_mobile, tau_mani = moma_ctrl.backup_CBF_cubic({"fr3_hand_tcp": task}, duration=3.0, type=BackupCBFType.MULTI_RATE)
```

#### Joint-space (arm only)

```python
# Cubic reference trajectory for the arm
q_ref    = moma_ctrl.move_manipulator_joint_position_cubic(
    q_target, qdot_target, q_init, qdot_init, current_time, init_time, duration)

# PD torque for the arm: τ = M_arm(Kp*eq + Kv*eqdot) + g_arm
tau_arm  = moma_ctrl.move_manipulator_joint_torque_step(q_target, qdot_target, use_mass=True)
tau_arm  = moma_ctrl.move_manipulator_joint_torque_cubic(
    q_target, qdot_target, q_init, qdot_init, current_time, init_time, duration)
```

#### Mobile-base velocity command

```python
cmd_vel   = np.array([vx, vy, omega])                  # desired base velocity
wheel_vel = moma_ctrl.mobi.velocity_command(cmd_vel)   # limited, then inverse kinematics → shape (mobi_dof,)
wheel_vel = moma_ctrl.mobi.compute_wheel_vel(cmd_vel)  # inverse kinematics only
```

All hard-coded constraints documented in [C++ Mobile Manipulator](cpp.md#mobile-manipulator) apply equally here.

---

## `TaskSpaceData`

```python
from drc.type_define import TaskSpaceData
import numpy as np

task = TaskSpaceData.Zero()        # identity poses, zero vectors
task.setZero()                     # reset an existing object

# Fields (all writable from Python)
task.x                  # 4×4 numpy array — current pose
task.xdot               # (6,) — current velocity
task.xddot              # (6,) — current acceleration
task.x_desired          # 4×4 — target pose
task.xdot_desired       # (6,) — target velocity
task.xddot_desired      # (6,) — target acceleration
task.x_init             # 4×4 — initial pose (set by setInit())
task.xdot_init          # (6,) — initial velocity
task.xddot_init         # (6,) — initial acceleration
task.control_start_time # float — trajectory start time
task.current_time       # float — must be updated each cycle

task.setInit()          # copies the current fields and current_time → init fields and control_start_time
task.setDesired()       # copies the current fields → desired fields
```

`setInit()` must be called once at the start of each motion segment before using any `*Cubic` variant.
