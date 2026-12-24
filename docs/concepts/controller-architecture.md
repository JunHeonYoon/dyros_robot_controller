# Controller Architecture

Dyros Robot Controller separates **robot state** from **controller computation**: every robot type has a `RobotData` class and a `RobotController` class.

## Class Hierarchy

```
RobotData          ← owns model, state, and all derived kinematics/dynamics
    │
    └─► RobotController   ← consumes RobotData; computes control commands
            │
            ├─ QPIK / QPID         (single-priority QP solvers)
            └─ HQPIK / HQPID       (hierarchical QP solvers)
```

There are three robot types, each in its own namespace:

| Namespace | `RobotData` | `RobotController` |
| --- | --- | --- |
| `drc::Manipulator` | Pinocchio model of a fixed-base manipulator | Joint-space, CLIK, OSF, QP and HQP controllers |
| `drc::Mobile` | Kinematics of a differential, mecanum or caster base | Base velocity command |
| `drc::MobileManipulator` | Derives from the `RobotData` of both `Manipulator` and `Mobile` | Derives from `Mobile::RobotController`; whole-body controllers |

The rest of this page describes the manipulator classes; the mobile manipulator classes follow the same structure, with the differences given in [Mobile Manipulator Outputs](#mobile-manipulator-outputs).

## RobotData

`RobotData` wraps a [Pinocchio](https://stack-of-tasks.github.io/pinocchio/) model and caches every quantity that the controller needs at each timestep.

| Quantity | Method | Symbol |
| --- | --- | --- |
| Joint positions / velocities | `getJointPosition()` / `getJointVelocity()` | \(q,\;\dot{q}\) |
| Link SE(3) pose | `getPose(link_name)` | \(T \in SE(3)\) |
| Link Jacobian | `getJacobian(link_name)` | \(J \in \mathbb{R}^{6 \times n}\) |
| Link Jacobian time-derivative | `getJacobianTimeVariation(link_name)` | \(\dot{J}\) |
| Mass matrix / inverse | `getMassMatrix()` / `getMassMatrixInv()` | \(M,\;M^{-1}\) |
| Coriolis vector | `getCoriolis()` | \(c\) |
| Gravity vector | `getGravity()` | \(g\) |
| Nonlinear effects | `getNonlinearEffects()` | \(\text{nle} = c + g\) |
| Minimum self-collision distance | `getMinDistance(...)` | \(d_{\min}\) |
| Manipulability + gradient | `getManipulability(...)` | \(w,\;\nabla_q w\) |

Call `updateState(q, qdot)` once per control cycle to refresh all cached quantities before calling any controller method. For a mobile manipulator the call is `updateState(q_virtual, q_mobile, q_mani, qdot_virtual, qdot_mobile, qdot_mani)`.

## RobotController

`RobotController` consumes a shared `RobotData` pointer and exposes the following controller groups:

| Group | Methods | Details |
| --- | --- | --- |
| Joint-space | `moveJoint*` | [Joint-Space Control](joint-space-control.md) |
| CLIK | `CLIK*`, `CLIKStep*`, `CLIKCubic*` | [Task-Space Control → CLIK](task-space-control.md#clik) |
| OSF | `OSF*`, `OSFStep*`, `OSFCubic*` | [Task-Space Control → OSF](task-space-control.md#osf) |
| QP-IK | `QPIK*`, `QPIKStep*`, `QPIKCubic*` | [QP and HQP → QPIK](qp-and-hqp.md#qpik-objective) |
| QP-ID | `QPID*`, `QPIDStep*`, `QPIDCubic*` | [QP and HQP → QPID](qp-and-hqp.md#qpid-objective) |
| HQP-IK | `HQPIK*`, `HQPIKStep*`, `HQPIKCubic*` | [QP and HQP → HQP](qp-and-hqp.md#hierarchical-qp) |
| HQP-ID | `HQPID*`, `HQPIDStep*`, `HQPIDCubic*` | [QP and HQP → HQP](qp-and-hqp.md#hierarchical-qp) |

### Method naming convention

Each controller has three variants:

| Suffix | Input | Description |
| --- | --- | --- |
| (none) | `xdot_desired` / `xddot_desired` | Desired velocity or acceleration fed directly to the solver. |
| `Step` | `x_desired`, `xdot_desired` (and `xddot_desired` for the torque-level controllers) | Adds the feedback of the pose error (and of the velocity error for the torque-level controllers) to the desired velocity or acceleration, then calls the bare solver. |
| `Cubic` | `x_init`, `xdot_init`, `x_desired`, `xdot_desired`, `control_start_time`, `current_time`, and the argument `duration` | Generates a cubic reference from the initial to the desired state, then calls `Step`. |

## Task Data Flow

Task-space methods accept a `std::map<std::string, TaskSpaceData>` keyed by link name.
`TaskSpaceData` bundles all fields needed by any variant:

```cpp
struct TaskSpaceData {
    Affine3d  x;                   // current SE(3) pose        (copied by setInit / setDesired)
    Vector6d  xdot;                // current 6D velocity
    Vector6d  xddot;               // current 6D acceleration
    Affine3d  x_desired;           // target SE(3) pose
    Vector6d  xdot_desired;        // target 6D velocity
    Vector6d  xddot_desired;       // target 6D acceleration
    Affine3d  x_init;              // initial SE(3) pose  (Cubic variants)
    Vector6d  xdot_init;           // initial 6D velocity (Cubic variants)
    Vector6d  xddot_init;          // initial 6D acceleration
    double    control_start_time;  // trajectory start time (Cubic variants)
    double    current_time;        // current simulation time (Cubic variants)
};
```

Unused fields are ignored silently.

## Mobile Manipulator Outputs

The task-space methods of a mobile manipulator return two separate command vectors, one for the wheels and one for the manipulator:

| Controllers | Wheels | Manipulator |
| --- | --- | --- |
| `CLIK*`, `QPIK*`, `HQPIK*` | wheel velocities | joint velocities |
| `OSF*`, `QPID*`, `HQPID*` | wheel accelerations | joint torques |

```cpp
Eigen::VectorXd opt_qdot_mobile(mobi_dof);       // wheels
Eigen::VectorXd opt_qdot_manipulator(mani_dof);  // manipulator
```

The QP and HQP controllers are written with \(v = [\dot{q}_{\text{mani}};\, v_x;\, v_y;\, \omega]\), the manipulator joint velocities and the velocity of the base: QPIK and HQPIK optimize \(v\), HQPID optimizes \(\dot{v}\), and QPID optimizes the manipulator torques and the base acceleration. The base velocity is mapped to the wheels with the inverse kinematics of the base, and the result is split with `ActuatorIndex`.
