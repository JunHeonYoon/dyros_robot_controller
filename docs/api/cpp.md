# C++ API

```cpp
// Manipulator
#include <dyros_robot_controller/manipulator/robot_data.h>
#include <dyros_robot_controller/manipulator/robot_controller.h>

// Mobile base
#include <dyros_robot_controller/mobile/robot_data.h>
#include <dyros_robot_controller/mobile/robot_controller.h>

// Mobile manipulator
#include <dyros_robot_controller/mobile_manipulator/robot_data.h>
#include <dyros_robot_controller/mobile_manipulator/robot_controller.h>
```

---

## Manipulator

### `RobotData` construction

```cpp
auto robot_data = std::make_shared<drc::Manipulator::RobotData>(
    dt,           // double  — control loop period [s]
    urdf_path,    // std::string — path to URDF file
    srdf_path,    // std::string — path to SRDF (optional)
    packages_path // std::string — path for mesh file resolution (optional)
);
```

A URDF that cannot be loaded throws `std::runtime_error`. Without an SRDF every pair of collision geometries is a collision pair, adjacent links included; give an SRDF that disables the pairs which cannot collide. `getVerbose()` returns the joints of the loaded model with their indices.

#### State update

Call once per control cycle before any controller method:

```cpp
robot_data->updateState(q, qdot);  // q, qdot: Eigen::VectorXd of size dof
```

#### Joint limits

```cpp
auto [q_min, q_max]       = robot_data->getJointPositionLimit();      // limits of the URDF
auto [qdot_min, qdot_max] = robot_data->getJointVelocityLimit(0.05);  // moved inward by 5 % of the range on each side
```

`getJointPositionLimit`, `getJointVelocityLimit`, `getJointAccelerationLimit`, `getJointJerkLimit` and `getJointEffortLimit` take an optional `margin_ratio` in \([0, 0.5)\), the margin on each side of the limits as a ratio of the range. The default is 0; a value outside the range throws `std::invalid_argument`.

```cpp
robot_data->setEffortLimitWithoutGravity(true);  // for a robot that adds the gravity torque itself
```

By default the joint effort limit is applied to the torque, \(\tau_{\min} \leq \tau \leq \tau_{\max}\). With `setEffortLimitWithoutGravity(true)` it is applied to the torque without gravity, \(\tau_{\min} \leq \tau - g(q) \leq \tau_{\max}\): `getJointEffortLimit` then returns the limits of the torque at the current state, and QPID, HQPID and the backup CBF use them.

```cpp
robot_data->setJointAccelerationLimit({{"fr3_joint1", -10.0, 10.0},
                                       {"fr3_joint2", -10.0, 10.0}});  // joint name, lower, upper [rad/s^2]
```

A URDF carries acceleration limits only from version 1.2, which the URDF tools of ROS 2 Humble do not read. Until they do, `setJointAccelerationLimit` sets the acceleration limits of the named joints; the other joints keep the limits read from the URDF, and a name that is not a joint of the model is ignored with a warning. Call it before the robot controller is created.

#### Kinematics and dynamics

The `get*` functions return the quantities of the state given to `updateState`; the `compute*` functions take the joint position (and velocity) as arguments and leave the stored state unchanged.

| Quantity | At the stored state | At a given state |
| --- | --- | --- |
| Mass matrix, its inverse | `getMassMatrix()`, `getMassMatrixInv()` | `computeMassMatrix(q)` |
| Gravity, Coriolis, nonlinear effects | `getGravity()`, `getCoriolis()`, `getNonlinearEffects()` | `computeGravity(q)`, `computeCoriolis(q, qdot)`, `computeNonlinearEffects(q, qdot)` |
| Pose, velocity of a link | `getPose(link)`, `getVelocity(link)` | `computePose(q, link)`, `computeVelocity(q, qdot, link)` |
| Jacobian of a link, its time derivative | `getJacobian(link)`, `getJacobianTimeVariation(link)` | `computeJacobian(q, link)`, `computeJacobianTimeVariation(q, qdot, link)` |

A link name that does not exist prints an error and returns zeros (identity for a pose).

#### Distance and manipulability

```cpp
drc::Manipulator::MinDistResult d = robot_data->getMinDistance(with_grad, with_graddot, verbose);
// d.distance, d.grad, d.grad_dot: minimum distance over the collision pairs

drc::Manipulator::AllPairDistResult a = robot_data->getAllPairDistances(with_grad, with_graddot, is_per_link);
// a.results[i].distance, .grad, .grad_dot, .link1, .link2

drc::Manipulator::ManipulabilityResult m = robot_data->getManipulability(with_grad, with_graddot, link_name);
// m.manipulability, m.grad, m.grad_dot
```

`getAllPairDistances` returns one result per pair of links with `is_per_link = true` (the default), and one result per pair of vertices of every collision pair with `is_per_link = false` (see [Self-collision avoidance](../concepts/qp-and-hqp.md#3-self-collision-avoidance-1st-order-cbf)). `computeMinDistance`, `computeAllPairDistances` and `computeManipulability` take `q` and `qdot` first.

---

### `RobotController` construction

```cpp
auto robot_ctrl = std::make_shared<drc::Manipulator::RobotController>(robot_data);
```

#### QP solver

```cpp
robot_ctrl->setQPSolver(drc::QP::SolverType::DAQP);  // default; or OSQP, QPOASES
drc::QP::SolverType solver = robot_ctrl->getQPSolver();
```

The solver is used by every QP-based controller. A solver that is not compiled into the library is replaced by an available one with a warning.

---

### Gain Setters {#gain-setters}

#### Joint-space gains

| Method | Parameters | Role |
| --- | --- | --- |
| `setJointGain(Kp, Kv)` | `VectorXd Kp, Kv` | Sets both PD gains at once |
| `setJointKpGain(Kp)` | `VectorXd Kp` | Proportional gain only |
| `setJointKvGain(Kv)` | `VectorXd Kv` | Derivative gain only |

These gains appear in the PD torque law — see [Joint-Space Control](../concepts/joint-space-control.md#pd-torque-control).

**Defaults:** \(K_p = 400\,I_n\), \(K_v = 40\,I_n\).

#### IK (CLIK) gains

| Method | Parameters | Role |
| --- | --- | --- |
| `setIKGain(link_Kp)` | `map<string, Vector6d>` | Per-link proportional gain \(K_p\) |
| `setIKGain(Kp)` | `Vector6d` | Same \(K_p\) for every link |

These gains feed the CLIK/QPIK **Step** error term: \(\dot{x}^d_{\text{cmd}} = K_p\,e_x + \dot{x}^d\).  
See [Task-Space Control — CLIK](../concepts/task-space-control.md#clik).

#### ID (OSF / QPID) gains

| Method | Parameters | Role |
| --- | --- | --- |
| `setIDGain(link_Kp, link_Kv)` | `map<string, Vector6d>` | Per-link PD gains |
| `setIDGain(Kp, Kv)` | `Vector6d Kp, Kv` | Same gains for every link |
| `setIDKpGain(...)` | `map` or `Vector6d` | Proportional gain only |
| `setIDKvGain(...)` | `map` or `Vector6d` | Derivative gain only |

These gains feed the OSF/QPID **Step** error term: \(\ddot{x}^d_{\text{cmd}} = K_p\,e_x + K_v\,e_{\dot{x}} + \ddot{x}^d\).  
See [Task-Space Control — OSF](../concepts/task-space-control.md#osf).

#### QP-IK weights

| Method | Parameters | Role |
| --- | --- | --- |
| `setQPIKGain(w_tracking, w_vel, w_acc)` | `Vector6d` or `map`, `VectorXd`, `VectorXd` | All weights at once |
| `setQPIKTrackingGain(w_tracking)` | `Vector6d` or `map` | Task tracking weight \(W_1\) |
| `setQPIKJointVelGain(w_vel)` | `VectorXd` | Velocity damping weight \(W_2\) |
| `setQPIKJointAccGain(w_acc)` | `VectorXd` | Acceleration damping weight \(W_3\) |

**Defaults:** tracking 1, velocity damping 0, acceleration damping 1.

See [QP-IK objective](../concepts/qp-and-hqp.md#qpik-objective) for the full cost formulation.

#### QP-ID weights

| Method | Parameters | Role |
| --- | --- | --- |
| `setQPIDGain(w_tracking, w_vel, w_acc)` | `Vector6d` or `map`, `VectorXd`, `VectorXd` | All weights at once |
| `setQPIDTrackingGain(w_tracking)` | `Vector6d` or `map` | Task tracking weight \(W_1\) |
| `setQPIDJointVelGain(w_vel)` | `VectorXd` | Velocity damping weight \(W_3\) |
| `setQPIDJointAccGain(w_acc)` | `VectorXd` | Acceleration damping weight \(W_2\) |

**Defaults:** 1 for all three.

See [QP-ID objective](../concepts/qp-and-hqp.md#qpid-objective) for the full cost formulation.

#### HQP-IK / HQP-ID weights

Same structure as QP weights but prefixed `setHQPIK*` / `setHQPID*`.
The weights apply **uniformly across all priority levels**.

---

### Joint-Space Control

For detailed mathematics see [Joint-Space Control](../concepts/joint-space-control.md).

#### `moveJointPositionCubic` / `moveJointVelocityCubic`

```cpp
VectorXd q_ref    = robot_ctrl->moveJointPositionCubic(
    q_target, qdot_target, q_init, qdot_init, current_time, init_time, duration);
VectorXd qdot_ref = robot_ctrl->moveJointVelocityCubic(...same args...);
```

Returns the cubic polynomial reference at `current_time`.
[→ Cubic polynomial formula](../concepts/joint-space-control.md#cubic-polynomial-trajectory)

#### `moveJointTorqueStep`

```cpp
// Overload 1: PD control from desired position/velocity
// τ = M(q)(Kp*(q_d − q) + Kv*(qdot_d − qdot)) + g(q)
VectorXd tau = robot_ctrl->moveJointTorqueStep(q_target, qdot_target, use_mass=true);

// Overload 2: from desired acceleration
// τ = M(q)*qddot_d + g(q)
VectorXd tau = robot_ctrl->moveJointTorqueStep(qddot_target, use_mass=true);
```

With `use_mass = false` the mass matrix is replaced by the identity (feedforward + gravity only).

#### `moveJointTorqueCubic`

Generates a cubic joint trajectory then calls `moveJointTorqueStep`.

---

### Task-Space Control — CLIK

For detailed mathematics see [Task-Space Control — CLIK](../concepts/task-space-control.md#clik).

#### `CLIK`

Solves \(\dot{q} = J^+\dot{x}^d + (I-J^+J)\dot{q}_{\text{null}}\) directly.

```cpp
Eigen::VectorXd opt_qdot(dof);  // the outputs must have their size before the call
// link_task_data must include xdot_desired
robot_ctrl->CLIK(link_task_data, opt_qdot);
robot_ctrl->CLIK(link_task_data, opt_qdot, null_qdot);  // with null-space motion
```

The outputs of all controllers are `Eigen::Ref<Eigen::VectorXd>`, which cannot be resized: give vectors of the right size. `CLIKStep`, `CLIKCubic`, `OSFStep` and `OSFCubic` have the same overload with a null-space input as the last argument.

#### `CLIKStep`

Adds IK proportional error feedback before solving CLIK.
`x_desired` and `xdot_desired` must be set in `TaskSpaceData`.

```cpp
robot_ctrl->CLIKStep(link_task_data, opt_qdot);
```

#### `CLIKCubic`

Generates cubic trajectory then calls `CLIKStep`.
`x_init`, `xdot_init`, `x_desired`, `xdot_desired`, `control_start_time`, `current_time` must be set.

```cpp
robot_ctrl->CLIKCubic(link_task_data, duration, opt_qdot);
```

---

### Task-Space Control — OSF

For detailed mathematics see [Task-Space Control — OSF](../concepts/task-space-control.md#osf).

#### `OSF`

Computes torques via operational space formulation: \(\tau = J^T\Lambda\ddot{x}^d + N\tau_{\text{null}} + g\).
`xddot_desired` must be set.

```cpp
robot_ctrl->OSF(link_task_data, opt_torque);
robot_ctrl->OSF(link_task_data, opt_torque, null_torque);
```

#### `OSFStep` / `OSFCubic`

Same pattern as CLIKStep / CLIKCubic but at torque level.

---

### QP Inverse Kinematics

For detailed mathematics see [QPIK](../concepts/qp-and-hqp.md#qpik-objective).

!!! warning "Self-collision: use primitive `<collision>` geometries, not meshes"
    Every call to `QPIK`, `QPID`, and all HQP variants computes the distances of the collision pairs
    with Pinocchio + coal to evaluate self-collision CBF constraints.
    When `<collision>` elements in the URDF reference **mesh files** (STL / OBJ / DAE),
    coal must run GJK/EPA over every triangle — easily **several milliseconds per link pair**,
    which breaks any sub-millisecond control loop. A mesh also gives only its closest point to the constraint, while a primitive gives its vertices.

    **Always replace collision meshes with primitives:**

    | Primitive | URDF snippet |
    |---|---|
    | Sphere | `<geometry><sphere radius="0.05"/></geometry>` |
    | Cylinder | `<geometry><cylinder radius="0.04" length="0.3"/></geometry>` |
    | Box | `<geometry><box size="0.1 0.1 0.2"/></geometry>` |
    | Capsule | `<geometry><capsule radius="0.04" length="0.3"/></geometry>` |

    With all-primitive collision models a 7-DOF robot completes the full pairwise check in **< 0.05 ms** — two orders of magnitude faster than mesh-based queries.

    The `srdf_path` argument to `RobotData` can additionally list collision pairs to **disable** (e.g. adjacent links), reducing the number of checked pairs further.

#### `QPIK`

```cpp
bool ok = robot_ctrl->QPIK(link_task_data, opt_qdot);
bool ok = robot_ctrl->QPIK(link_task_data, opt_qdot, time_verbose);  // string timing output
```

Returns `false` if the QP has no solution; `opt_qdot` is zeroed then.

#### `QPIKStep` / `QPIKCubic`

Same variant pattern as CLIK. `QPIKStep` adds IK proportional error feedback.

---

### QP Inverse Dynamics

For detailed mathematics see [QPID](../concepts/qp-and-hqp.md#qpid-objective).

#### `QPID` / `QPIDStep` / `QPIDCubic`

Same pattern as QPIK but at torque level.
QPID has no slack variables: where the constraints cannot be met the QP has no solution, the call returns `false` and `opt_torque` is set to gravity compensation (`g(q)`). Check the return value.
QPID penalises the change of its input from the last call. Call `resetQPID()` before a new motion, so that the input of the previous motion is not used.

---

### Hierarchical QP

For detailed mathematics see [HQP](../concepts/qp-and-hqp.md#hierarchical-qp).

#### `HQPIK` / `HQPIKStep` / `HQPIKCubic`

```cpp
std::vector<std::map<std::string, drc::TaskSpaceData>> hierarchy;
hierarchy.push_back({{ "fr3_hand_tcp", ee_task }});    // level 0: highest priority
hierarchy.push_back({{ "fr3_link4",    elbow_task }}); // level 1: lower priority

Eigen::VectorXd qdot_desired(dof);
robot_ctrl->HQPIKStep(hierarchy, qdot_desired);
```

The hierarchy structure is rebuilt automatically when the number of tasks per level changes.

#### `HQPID` / `HQPIDStep` / `HQPIDCubic`

Same pattern as HQPIK but at torque level.

---

### Backup CBF

For the formulation and the parameters see [Backup CBF](../concepts/qp-and-hqp.md#backup-cbf).

```cpp
// Once per robot, N, rho and the task links: calibrate the coefficients of the margins (minutes).
// The calibrated parameters are printed and returned; they are not set.
drc::Manipulator::BackupCBFParam param;
param.N          = 28;
param.rho        = 0.86;
param.task_links = {"fr3_link8"};
param = robot_ctrl->calibrateBackupCBFParam(param);

// Once, with the calibrated parameters
param.joint_position = {0.0, 0.0073, 0.055, 0.53};  // c_disc, c_reuse_1, c_reuse_2, L_w
// ... joint_velocity, manipulability, self_collision
robot_ctrl->setBackupCBFParam(param);
robot_ctrl->setBackupCBFGain(w_tracking, w_vel, w_acc);  // weights of its QP, as setQPIDGain
robot_ctrl->setBackupCBFThread(cpu, realtime);           // optional: CPU and SCHED_FIFO of its thread

// Every control cycle, after updateState
bool ok = robot_ctrl->BackupCBFCubic(link_task_data, duration,
                                     drc::Manipulator::BackupCBFType::MULTI_RATE, opt_torque);
```

| Method | Required fields of `TaskSpaceData` |
| --- | --- |
| `BackupCBF` | `xddot_desired`, `current_time` |
| `BackupCBFStep` | `x_desired`, `xdot_desired`, `current_time` — task-space PD of `setIDGain`, as `QPIDStep` |
| `BackupCBFCubic` | the cubic fields, as `QPIDCubic` |

The calls return `false` when the input of the backup policy was applied instead of the solution of the QP.
`getBackupCBFInfo()` returns the status of the backup CBF and the record of its last control update, and `resetBackupCBFInfo()` clears its counters.
Call `resetBackupCBF()` before a new motion: the next call then starts as the first one.

---

## Mobile Base

### `RobotData` construction

```cpp
drc::Mobile::KinematicParam param;
param.type         = drc::Mobile::DriveType::Differential;
param.wheel_radius = 0.1;
param.base_width   = 0.5;

auto mobile_data = std::make_shared<drc::Mobile::RobotData>(dt, param);
```

#### State update

```cpp
// wheel_pos, wheel_vel: Eigen::VectorXd of size wheel_num
mobile_data->updateState(wheel_pos, wheel_vel);
```

### Drive-type requirements and hard-coded assumptions

!!! warning "Differential drive — wheel count is always 2"
    `DriveType::Differential` **hard-codes `wheel_num_ = 2`**.
    The joint/wheel vector is expected in the order **`[left_wheel, right_wheel]`**.
    A positive wheel velocity on the left corresponds to the wheel spinning forward.

The differential drive Jacobian \(J_{\text{diff}} \in \mathbb{R}^{3 \times 2}\) maps wheel velocities to base twist \([\dot{x},\, \dot{y},\, \dot{\theta}]^T\):

\[
J_{\text{diff}} =
\begin{bmatrix}
r/2 & r/2 \\
0   & 0   \\
-r/L & r/L
\end{bmatrix}
\]

where \(r\) = `wheel_radius` and \(L\) = `base_width`.

!!! warning "Mecanum drive — roller-angle vector length determines wheel count"
    `DriveType::Mecanum` sets `wheel_num_` equal to `roller_angles.size()`.
    `roller_angles`, `base2wheel_positions`, and `base2wheel_angles` **must all have the same length**.
    The check is an `assert`, which the default Release build does not compile, so a wrong length is not reported.
    Wheel ordering must match the order these three vectors are filled.

!!! warning "Caster drive — each caster module occupies 2 joints"
    `DriveType::Caster` sets `wheel_num_ = base2wheel_positions.size() * 2`.
    Each caster unit contributes one steering joint and one drive joint.
    The joint order in the input vector must follow the caster-module order given in `base2wheel_positions`: for module \(i\) the steering joint is entry \(2i\) and the drive joint entry \(2i+1\).

### `KinematicParam` field summary

| Field | Type | Required for |
| --- | --- | --- |
| `type` | `DriveType` | all |
| `wheel_radius` | `double` | all |
| `base_width` | `double` | `Differential` |
| `roller_angles` | `vector<double>` | `Mecanum` |
| `base2wheel_positions` | `vector<Vector2d>` | `Mecanum`, `Caster` |
| `base2wheel_angles` | `vector<double>` | `Mecanum` |
| `wheel_offset` | `double` | `Caster` |
| `max_lin_speed` | `double` | optional (default 2.0 m/s) |
| `max_ang_speed` | `double` | optional (default 2.0 rad/s) |
| `max_lin_acc` | `double` | optional (default 2.0 m/s²) |
| `max_ang_acc` | `double` | optional (default 2.0 rad/s²) |

### Kinematics

```cpp
Eigen::MatrixXd J_fk  = mobile_data->getFKJacobian();   // wheel velocities -> base velocity [v_x, v_y, omega]
Eigen::VectorXd v     = mobile_data->getBaseVel();      // base velocity of the stored wheel state
Eigen::Affine2d T     = mobile_data->getBasePose();     // base pose integrated from the base velocity
mobile_data->initBasePose(x, y, yaw);                   // reset the integrated base pose
```

`computeFKJacobian(wheel_pos)`, `computeBaseVel(wheel_pos, wheel_vel)` and `computeBasePose(wheel_pos, wheel_vel)` take the wheel state as arguments.

### `RobotController`

```cpp
auto mobile_ctrl = std::make_shared<drc::Mobile::RobotController>(mobile_data);

Eigen::Vector3d base_vel(v_x, v_y, omega);                           // desired base velocity in the base frame
Eigen::VectorXd wheel_vel = mobile_ctrl->VelocityCommand(base_vel);  // limited, then inverse kinematics
Eigen::VectorXd wheel_raw = mobile_ctrl->computeWheelVel(base_vel);  // inverse kinematics only
Eigen::MatrixXd J_ik      = mobile_ctrl->computeIKJacobian();        // base velocity -> wheel velocities
```

`VelocityCommand` limits the change of each component of the desired base velocity by `max_lin_acc` and `max_ang_acc`, then the norm of \((v_x, v_y)\) by `max_lin_speed` and \(|\omega|\) by `max_ang_speed`, and returns the wheel velocities of the limited base velocity.

---

## Mobile Manipulator

### `RobotData` construction

```cpp
drc::MobileManipulator::JointIndex joint_idx;
joint_idx.virtual_start = 0;   // index of first virtual (floating-base) joint
joint_idx.mani_start    = 3;   // index of first manipulator joint
joint_idx.mobi_start    = 10;  // index of first wheel joint

drc::MobileManipulator::ActuatorIndex actuator_idx;
actuator_idx.mani_start = 0;   // index of manipulator in the actuator vector
actuator_idx.mobi_start = 7;   // index of wheels in the actuator vector

auto moma_data = std::make_shared<drc::MobileManipulator::RobotData>(
    dt, mobile_param, joint_idx, actuator_idx,
    urdf_path, srdf_path, packages_path);
```

#### State update

```cpp
moma_data->updateState(q_virtual, q_mobile, q_mani,
                        qdot_virtual, qdot_mobile, qdot_mani);
```

### Sub-object accessors — `RobotData`

After construction, three named references on `RobotData` provide scoped access to kinematics and dynamics:

| Reference | Type | Scope |
| --- | --- | --- |
| `moma_data->moma` | `MobileManipulator::RobotData&` | Whole-body (world frame, full DOF) — alias for `*this` |
| `moma_data->mani` | `Manipulator::RobotData&` | Arm-only quantities expressed in the **mobile-base frame** |
| `moma_data->mobi` | `Mobile::RobotData&` | Mobile-base kinematic quantities only |

```cpp
// Whole-body Jacobian of a link (world frame, actuated DOF)
Eigen::MatrixXd J = moma_data->moma.getJacobianActuated("fr3_hand_tcp");

// Arm-only Jacobian expressed in the mobile-base frame (mani_dof columns)
Eigen::MatrixXd J_arm = moma_data->mani.getJacobian("fr3_hand_tcp");

// Mobile-base forward-kinematics Jacobian (wheel → base twist)
Eigen::MatrixXd J_mobi = moma_data->mobi.getFKJacobian();

// DOF queries
int mani_dof = moma_data->getManipulatorDof();  // arm joints only
int mobi_dof = moma_data->getMobileDof();        // wheel joints only
```

### Sub-object accessors — `RobotController`

`RobotController` exposes the same three references on the **controller** side:

| Reference | Type | Purpose |
| --- | --- | --- |
| `ctrl->moma` | `MobileManipulator::RobotController&` | Whole-body QP/HQP control — alias for `*this` |
| `ctrl->mani` | `Manipulator::RobotController&` | Arm-only control (treats mobile base as fixed); a controller of its own, with its own gains |
| `ctrl->mobi` | `Mobile::RobotController&` | Mobile-base velocity commands only |

```cpp
auto ctrl = std::make_shared<drc::MobileManipulator::RobotController>(moma_data);

// ── Gain setup ────────────────────────────────────────────────────
// Arm PD gains of the whole-body controller (mani_dof-length vectors)
ctrl->setManipulatorJointGain(Kp_arm, Kv_arm);

// Whole-body QP-IK weights (w_vel, w_acc: mani_dof + 3 entries)
ctrl->moma.setQPIKGain(w_tracking, w_vel, w_acc);

// ── Control outputs ───────────────────────────────────────────────
// Whole-body QP-IK: wheel velocities and manipulator joint velocities
Eigen::VectorXd qdot_mobi(mobi_dof), qdot_mani(mani_dof);
bool ok = ctrl->moma.QPIKCubic(tasks, duration, qdot_mobi, qdot_mani);

// Arm joint-space control of the whole-body controller
Eigen::VectorXd tau_arm = ctrl->moveManipulatorJointTorqueStep(q_arm_target, qdot_arm_target);

// Arm-only CLIK (mobile base treated as stationary):
Eigen::VectorXd qdot_arm(mani_dof);
ctrl->mani.CLIKCubic(tasks, duration, qdot_arm);

// Mobile-base velocity command only:
Eigen::Vector3d cmd_vel(v_x, v_y, omega);
Eigen::VectorXd wheel_vel = ctrl->mobi.VelocityCommand(cmd_vel);
```

!!! note "Gains of `ctrl->mani`"
    `ctrl->mani` is a separate arm-only controller. A gain set through `ctrl->mani` (for example `ctrl->mani.setJointGain()` or `ctrl->mani.setIKGain()`) is used only by the calls made through `ctrl->mani`, and a gain set on the whole-body controller (`setManipulatorJointGain()`, `setIKGain()`, `setQPIKGain()`, ...) only by the whole-body calls. `setQPSolver` applies to both.

The whole-body controller also has `moveManipulatorJointPositionCubic`, `moveManipulatorJointVelocityCubic` and `moveManipulatorJointTorqueCubic`, whole-body `CLIK` / `OSF` (with `Step` and `Cubic`) and `HQPIK` / `HQPID`; like `QPIK` and `QPID` they return one vector for the wheels and one for the manipulator.

### URDF structure requirements

!!! warning "URDF joint ordering must match `JointIndex`"
    The joint ordering of the Pinocchio model **must** exactly match the indices given in `JointIndex`.
    The indices are those of the model, which need not follow the order of the joints in the URDF file; read them with `getVerbose()` or `getJointQIndex(name)`.
    The expected ordering is:

    ```
    [virtual_joint_x, virtual_joint_y, virtual_joint_yaw]   ← indices 0-2
    [arm_joint_1, ..., arm_joint_n]                          ← indices 3 to 3+n-1
    [wheel_joint_1, ..., wheel_joint_m]                      ← indices 3+n to end
    ```

    If `joint_idx.virtual_start`, `joint_idx.mani_start`, or `joint_idx.mobi_start` do not match the Pinocchio joint order, dynamics and Jacobians will be incorrect and silently corrupted.

!!! warning "Virtual DOF is hard-coded to 3"
    The floating base is assumed to have exactly **3 virtual joints** (\(x\), \(y\), \(\text{yaw}\)) regardless of the robot.
    This is hard-coded as `virtual_dof_ = 3` and cannot be changed without modifying the source.
    Full 6-DOF floating-base robots (e.g., aerial manipulators) are not supported by this class.

!!! warning "Manipulator DOF is inferred, not explicit"
    `mani_dof_` is computed as:
    ```
    mani_dof_ = total_dof − virtual_dof_(3) − wheel_num_
    ```
    If the URDF contains additional passive joints, gripper joints, or auxiliary joints beyond the arm and wheels, `mani_dof_` will be incorrect. 
    There is a `TODO` in the source tracking this limitation — always verify `moma_data->getManipulatorDof()` against your expected arm DOF.

!!! warning "Manipulator Jacobians and dynamics are expressed in the mobile-base frame"
    When using `moma_data->mani.*` accessors, the poses, velocities and Jacobians are
    **expressed in the current mobile-base frame**, not the world frame. This is intentional for
    arm-only controllers, but note that the base-frame changes every timestep as the platform moves.
    The mass matrix, gravity, Coriolis and nonlinear effects are the manipulator block of the whole-body quantities.

### QP / HQP outputs for mobile manipulators

`QPIK` and `QPID` methods on `MobileManipulator::RobotController` return two separate vectors:

```cpp
Eigen::VectorXd opt_qdot_mobile(mobi_dof);  // wheel velocities
Eigen::VectorXd opt_qdot_mani(mani_dof);
bool ok = robot_ctrl->QPIKCubic(link_task_data, duration,
                                 opt_qdot_mobile, opt_qdot_mani);
```

The QP is solved for \(v = [\dot{q}_{\text{mani}};\, v_x;\, v_y;\, \omega]\) (see [Mobile manipulator](../concepts/qp-and-hqp.md#mobile-manipulator)), the base velocity is mapped to the wheel velocities with the inverse kinematics of the base, and the result is split with `ActuatorIndex`.

`QPID` returns the wheel accelerations and the manipulator torques:

```cpp
Eigen::VectorXd opt_qddot_mobile(mobi_dof);  // wheel accelerations
Eigen::VectorXd opt_torque_mani(mani_dof);
bool ok = robot_ctrl->QPID(link_task_data, opt_qddot_mobile, opt_torque_mani);
```

When the QP has no solution the calls return `false`: `QPIK` and `HQPIK` give zero velocities, and `QPID` and `HQPID` give zero wheel accelerations and the gravity torque of the manipulator. A wrong output size prints an error and returns `false`.

The damping weights of `setQPIKGain`, `setQPIDGain`, `setHQPIKGain`, `setHQPIDGain` and `setBackupCBFGain` have `mani_dof + 3` entries, ordered `[manipulator; v_x, v_y, omega]`.

### Backup CBF for mobile manipulators

Same calls as the [manipulator](#backup-cbf); the outputs are the wheel accelerations and the manipulator torques.

```cpp
drc::MobileManipulator::BackupCBFParam param;            // with base_position and base_velocity
// ... N, rho, task_links and the calibrated coefficients
robot_ctrl->setBackupCBFParam(param);
robot_ctrl->setBackupCBFGain(w_tracking, w_vel, w_acc);  // w_vel, w_acc: mani_dof + 3 entries

bool ok = robot_ctrl->BackupCBFCubic(link_task_data, duration,
                                     drc::MobileManipulator::BackupCBFType::MULTI_RATE,
                                     opt_qddot_mobile, opt_torque_mani);
```

`backupPolicy(opt_qddot_mobile, opt_torque_mani)` returns the input of the backup policy at the current state, which the caller applies when `QPID` fails.

### NRIC

The nonlinear robust internal-loop compensator of the arms is applied to the control input of each control cycle.

```cpp
drc::MobileManipulator::NRICParam nric_param;  // kr, kp, ki, inertia_floor, reset_error; all zero until set
robot_ctrl->setNRICParam(nric_param);          // once; an invalid value throws
robot_ctrl->resetNRIC();  // nominal state = measured state of this control cycle

// Every control cycle, after the control input is computed
robot_ctrl->NRIC(tau_n, qddot_mobile, tau_out);  // tau_n: manipulator torques of the controller, tau_out: torques to apply
```

Once `NRIC` runs, the `QPID` and backup CBF calls of the next cycle act on its nominal arm state, which replaces the measured arm state written by `updateState`.

The manipulator controller has the same three functions; its step takes no base acceleration: `robot_ctrl->NRIC(tau_n, tau_out)`.

---

## Utility: `TaskSpaceData`

```cpp
#include <dyros_robot_controller/type_define.h>

drc::TaskSpaceData task;
task.setZero();                         // reset all fields

// At the start of a motion segment:
task.x      = robot_data->getPose("end_effector");  // current pose
task.xdot   = robot_data->getVelocity("end_effector");
task.current_time = t_now;
task.setInit();                         // snapshot into *_init fields

// Set target:
task.x_desired         = T_target;
task.xdot_desired      = Vector6d::Zero();
task.xddot_desired     = Vector6d::Zero();
task.current_time      = t_now;        // updated each cycle
```

`setInit()` copies `x`, `xdot`, `xddot`, and `current_time` into `x_init`, `xdot_init`, `xddot_init`, and `control_start_time` respectively — call it once at trajectory start. `setDesired()` copies `x`, `xdot` and `xddot` into the desired fields, and `TaskSpaceData::Zero()` returns a zero-initialized object.
