# QP and HQP Control

QP-based controllers formulate the control problem as a **Quadratic Program** so that task tracking, joint constraints, singularity avoidance (QPID and HQPID), and self-collision avoidance can all be handled simultaneously.

---

## QPIK — QP Inverse Kinematics {#qpik-objective}

QPIK computes joint velocities \(\dot{q}\) from desired task-space velocities.

### Objective function

\[
\min_{\dot{q},\,s} \quad
\underbrace{\sum_i \left\| \dot{x}^d_i - J_i\dot{q} \right\|^2_{W_{1,i}}}_{\text{task tracking}}
+ \underbrace{\left\| \dot{q} \right\|^2_{W_2}}_{\text{velocity damping}}
+ \underbrace{\left\| \frac{\dot{q} - \dot{q}_{\text{now}}}{\Delta t} \right\|^2_{W_3}}_{\text{accel. damping}}
+ w_s\,\mathbf{1}^T s
\]

\(s\) stacks the slack variables of the constraints: one per joint for the lower position limit, one per joint for the upper position limit, and one for self collision. Their weight is \(w_s = 100\) for manipulators and \(w_s = 1000\) for mobile manipulators. \(\dot{q}_{\text{now}}\) is the measured joint velocity.

Rewritten in standard QP form \(\min \tfrac{1}{2}z^TPz + q^Tz\) with \(z = [\dot{q};\, s]\):

\[
P = \begin{bmatrix}
2\sum_i J_i^T W_{1,i} J_i + 2W_2 + \dfrac{2}{\Delta t^2}W_3 & 0 \\
0 & 0
\end{bmatrix}
\]

\[
q = \begin{bmatrix}
-2\sum_i J_i^T W_{1,i}\dot{x}^d_i - \dfrac{2}{\Delta t^2}W_3\dot{q}_{\text{now}} \\
w_s\,\mathbf{1}
\end{bmatrix}
\]

### Weight parameters

| Parameter | API setter | Role |
| --- | --- | --- |
| \(W_{1,i} = \text{diag}(w_{\text{tracking},i})\) | `setQPIKTrackingGain` | Per-axis task velocity tracking penalty |
| \(W_2 = \text{diag}(w_{\text{vel}})\) | `setQPIKJointVelGain` | Joint velocity magnitude penalty (regularisation) |
| \(W_3 = \text{diag}(w_{\text{acc}})\) | `setQPIKJointAccGain` | Joint acceleration penalty (smoothness) |

The defaults are \(w_{\text{tracking}} = 1\), \(w_{\text{vel}} = 0\) and \(w_{\text{acc}} = 1\).

!!! tip "Tuning guidance"
    - Increase \(W_{1,i}\) to track the task more aggressively.
    - Increase \(W_2\) to keep the joint velocities small.
    - Increase \(W_3\) to smooth out velocity commands between steps.
    - All three together form a weighted regulariser; if only one task is given and no constraints are active, the solution degenerates to a damped pseudoinverse.

### Bounds

\[
\dot{q}_{\min} \leq \dot{q} \leq \dot{q}_{\max}, \qquad s \geq 0
\]

Velocity limits are read from the URDF via Pinocchio and moved inward by 5 % of their range on each side.

### CBF Inequality Constraints

Safety constraints are enforced using **Control Barrier Functions (CBF)**.

#### 1. Joint angle limits (1st-order CBF)

Define \(h_{\min}(q) = q - q_{\min} \geq 0\) and \(h_{\max}(q) = q_{\max} - q \geq 0\), where \(q_{\min}\) and \(q_{\max}\) are the limits of the URDF moved inward by 5 % of the joint range on each side.
The 1st-order CBF conditions with the slack variables \(s_{\min} \geq 0\) of the lower and \(s_{\max} \geq 0\) of the upper limits, and the decay rate \(\alpha = 100\), yield:

\[
\begin{bmatrix} I & I & 0 \\ -I & 0 & I \end{bmatrix}
\begin{bmatrix} \dot{q} \\ s_{\min} \\ s_{\max} \end{bmatrix}
\geq
\begin{bmatrix} -\alpha(q - q_{\min}) \\ -\alpha(q_{\max} - q) \end{bmatrix}
\]

#### 2. Singularity avoidance (1st-order CBF)

Define \(h_{\text{sing}}(q) = w(q) - w_{\min} \geq 0\) where \(w(q) = \sqrt{\det(JJ^T)}\) is the Yoshikawa manipulability index.

\[
\nabla_q w^T\dot{q} + s \geq -\alpha\bigl(w(q) - w_{\min}\bigr)
\]

The gradient \(\nabla_q w\) is computed by `RobotData::getManipulability`.

!!! note "Singularity CBF in QPIK"
    A singularity CBF row is allocated but **currently inactive** in the QPIK and HQPIK implementations. QPIK and HQPIK do not avoid singularities.

#### 3. Self-collision avoidance (1st-order CBF)

Every collision pair is separated by a plane with the normal vector \(n\) between its closest points. For a vertex \(p_1\) of the first and a vertex \(p_2\) of the second geometry with the radii \(r_1\) and \(r_2\),

\[
d(q) = n^T(p_2 - p_1) - r_1 - r_2 ,
\]

and the smallest \(d\) of a pair is its distance. Define \(h_{\text{col}}(q) = d(q) - d^{\text{safe}} \geq 0\) with \(d^{\text{safe}} = 0.01\) m. There is one row per pair of vertices, and all rows share one slack variable:

\[
\nabla_q d^T\dot{q} + s \geq -\alpha\bigl(d(q) - d^{\text{safe}}\bigr)
\]

The vertices and the radius of a geometry are

| Geometry | Vertices | Radius |
| --- | --- | --- |
| Sphere | its center | its radius |
| Capsule | the two ends of the axis | its radius |
| Cylinder | the two ends of the axis | \(r\sqrt{1 + 0.05^2 - (n^T a)^2}\) with the cylinder radius \(r\) and the axis direction \(a\): the reach of the end discs along \(n\), at most 5 % of \(r\) larger |
| Box | its eight corners | 0 |
| Mesh | its closest point | 0 |

Vertices more than 0.3 m apart along \(n\) are left out, and so are the collision pairs whose bounding spheres are more than 0.3 m apart. The collision pairs are all pairs of collision geometries of the URDF except those disabled in the SRDF.

!!! warning "Use primitive collision geometries — mesh shapes cause real-time deadline misses"
    The self-collision distances are computed every control step via **Pinocchio + coal**.
    When the URDF `<collision>` elements reference **mesh files** (STL / OBJ / DAE), coal must perform full GJK/EPA on every triangle — this can take **several milliseconds per link pair**, easily exceeding a 1 ms control budget.

    **Strongly recommended**: replace every `<collision>` mesh with a **primitive shape** in the URDF/SRDF:

    | Primitive | URDF tag |
    |---|---|
    | Sphere | `<sphere radius="..."/>` |
    | Cylinder | `<cylinder radius="..." length="..."/>` |
    | Box | `<box size="... ... ..."/>` |
    | Capsule | `<capsule radius="..." length="..."/>` |

    Primitive-vs-primitive distance queries run in **O(1)** closed form. A robot with 7 links and all-primitive collision models typically completes the full pairwise check in **< 0.05 ms**.

### Mobile manipulator

For a mobile manipulator the variables are \([v;\, s]\) with \(v = [\dot{q}_{\text{mani}};\, v_x;\, v_y;\, \omega]\), the manipulator joint velocities and the velocity of the mobile base in the base frame. A component of the base velocity that the drive does not have, \(v_y\) of a differential drive, is not a variable. In addition to the constraints above, each component of the base velocity is limited: \(|v_x| \leq\) `max_lin_speed`, \(|v_y| \leq\) `max_lin_speed` and \(|\omega| \leq\) `max_ang_speed` of `KinematicParam`. The joint limits and the self-collision rows are those of the manipulator joints.

The damping weights \(W_2\) and \(W_3\) have `mani_dof + 3` entries for every drive type, ordered \([\text{manipulator};\, v_x;\, v_y;\, \omega]\); the entry of a component that is not a variable is not used. The outputs are the wheel velocities, from the inverse kinematics of the base, and the manipulator joint velocities.

---

## QPID — QP Inverse Dynamics {#qpid-objective}

QPID computes torques \(\tau\) from desired task-space accelerations. The torque is the only variable; the joint acceleration \(\ddot{q}\) follows from it by the robot dynamics. Its constraints have no slack variables.

### Robot dynamics

\[
M(q)\,\ddot{q} + \text{nle}(q,\dot{q}) = \tau
\quad\Leftrightarrow\quad
\ddot{q} = f + g\,\tau, \qquad
f = -M^{-1}\,\text{nle}, \quad g = M^{-1}
\]

where \(\text{nle} = c(q,\dot{q}) + g(q)\). The cost and the constraints below are written with \(\ddot{q}\) and brought to the torque by this relation, so the QP has no equality constraint: a constraint \(l \leq A\,\ddot{q} \leq u\), which the acceleration limits and the CBF constraints are, enters the QP as \(l - A f \leq A\,g\,\tau \leq u - A f\), and the torque limits are the bounds of the variable.

### Objective function

\[
\min_{\tau} \quad
\underbrace{\sum_i \left\| \ddot{x}^d_i - J_i\ddot{q} - \dot{J}_i\dot{q} \right\|^2_{W_{1,i}}}_{\text{task tracking}}
+ \underbrace{\left\| \ddot{q} \right\|^2_{W_2}}_{\text{accel. damping}}
+ \underbrace{\left\| \Delta t\,\ddot{q} + \dot{q} \right\|^2_{W_3}}_{\text{velocity damping}}
+ \underbrace{10\left\| \tau - \tau_{\text{prev}} \right\|^2}_{\text{input change}}
\]

where \(\tau_{\text{prev}}\) is the torque of the last call that had a solution; the term is left out until there is one.

The first three terms are \(\tfrac{1}{2}\ddot{q}^T H\,\ddot{q} + h^T\ddot{q}\) with

\[
H = 2\sum_i J_i^T W_{1,i} J_i + 2W_2 + 2\Delta t^2 W_3, \qquad
h = -2\sum_i J_i^T W_{1,i}(\ddot{x}^d_i - \dot{J}_i\dot{q}) + 2\Delta t\, W_3\dot{q}
\]

In standard QP form \(z = \tau\):

\[
P = g^T H\, g + 20\,I, \qquad
q = g^T (H f + h) - 20\,\tau_{\text{prev}}
\]

### Weight parameters

| Parameter | API setter | Role |
| --- | --- | --- |
| \(W_{1,i} = \text{diag}(w_{\text{tracking},i})\) | `setQPIDTrackingGain` | Per-axis task acceleration tracking penalty |
| \(W_2 = \text{diag}(w_{\text{acc}})\) | `setQPIDJointAccGain` | Joint acceleration penalty |
| \(W_3 = \text{diag}(w_{\text{vel}})\) | `setQPIDJointVelGain` | Penalty of the joint velocity after one control period |

The defaults are 1 for all three. Note that \(W_2\) is the acceleration weight here and the velocity weight in QPIK.

### Bounds

\[
\ddot{q}_{\min} \leq \ddot{q} \leq \ddot{q}_{\max}, \qquad
\tau_{\min} \leq \tau \leq \tau_{\max}
\]

Acceleration and torque limits are read from the URDF; `setJointAccelerationLimit` of the robot data sets the acceleration limits of a URDF that does not carry them. For a robot that adds the gravity torque itself, `setEffortLimitWithoutGravity(true)` of the robot data applies the torque limits to the torque without gravity, \(\tau_{\min} + g(q) \leq \tau \leq \tau_{\max} + g(q)\).

### CBF Inequality Constraints

All rows are hard constraints, with the decay rate \(\alpha = 15\).

#### 1. Joint angle limits (2nd-order CBF)

\[
\begin{bmatrix} I & 0 \\ -I & 0 \end{bmatrix}
\begin{bmatrix} \ddot{q} \\ \tau \end{bmatrix}
\geq
\begin{bmatrix} -2\alpha\dot{q} - \alpha^2(q - q_{\min}) \\ 2\alpha\dot{q} - \alpha^2(q_{\max} - q) \end{bmatrix}
\]

\(q_{\min}\) and \(q_{\max}\) are the limits of the URDF moved inward by 0.01 rad.

#### 2. Joint velocity limits (1st-order CBF)

\[
\begin{bmatrix} I & 0 \\ -I & 0 \end{bmatrix}
\begin{bmatrix} \ddot{q} \\ \tau \end{bmatrix}
\geq
\begin{bmatrix} -\alpha(\dot{q} - \dot{q}_{\min}) \\ -\alpha(\dot{q}_{\max} - \dot{q}) \end{bmatrix}
\]

#### 3. Singularity avoidance (2nd-order CBF)

For every task link, define \(h_{\text{sing}}(q) = w(q) - w_{\min} \geq 0\) with the manipulability \(w(q)\) of the link and \(w_{\min} = 0.03\).

\[
\nabla_q w^T\ddot{q}
\geq -(\dot{\nabla}_q w)^T\dot{q}
    - 2\alpha\,\nabla_q w^T\dot{q}
    - \alpha^2(w - w_{\min})
\]

!!! warning "A task link needs a manipulability above the minimum"
    The row has no slack variable. If the manipulability of a task link is below \(w_{\min}\) at the current configuration, the QP may have no solution.
    A link moved by fewer than six joints has zero manipulability at every configuration and has no row.

#### 4. Self-collision avoidance (2nd-order CBF)

There is one row per pair of vertices of the collision pairs, with the distance \(d\) of the [QPIK section](#3-self-collision-avoidance-1st-order-cbf) and \(d^{\text{safe}} = 0.005\) m.

\[
\nabla_q d^T\ddot{q}
\geq -(\dot{\nabla}_q d)^T\dot{q}
    - 2\alpha\,\nabla_q d^T\dot{q}
    - \alpha^2(d - d^{\text{safe}})
\]

!!! warning "Use primitive collision geometries — mesh shapes cause real-time deadline misses"
    The same Pinocchio + coal distance computation used in QPIK is also performed every step in QPID.
    See the [identical warning in the QPIK section](#3-self-collision-avoidance-1st-order-cbf) — the recommendation to replace `<collision>` meshes with primitive shapes applies equally here.

### When the QP has no solution

The constraints of QPID have no slack variables. When they cannot all be met, for example below the minimum manipulability or beyond a joint limit, the QP has no solution: `QPID` returns `false` and the gravity compensation torque \(g(q)\). The caller has to check the return value. QPIK returns `false` and zero velocities in that case, which its slack variables make rare.

### Mobile manipulator

For a mobile manipulator the variable is the input \(u = [\tau;\, \dot{v}_x;\, \dot{v}_y;\, \dot{\omega}]\), the manipulator torques and the acceleration of the mobile base (without the component that the drive does not have, as in QPIK). With \(v = [\dot{q}_{\text{mani}};\, v_x;\, v_y;\, \omega]\), the rows of the manipulator joints of the whole-body dynamics give \(\dot{v} = f + g\,u\): the base acceleration is its own input, and the manipulator joint acceleration follows from the torque and the base acceleration. The cost and the constraints are written with \(\dot{v}\) and brought to \(u\) as above. The cost of the input change is on all of \(u\). In addition to the constraints above:

- the bounds limit the base acceleration by `max_lin_acc` and `max_ang_acc` of `KinematicParam`;
- each component of the base velocity is limited by `max_lin_speed` (\(v_x\), \(v_y\)) and `max_ang_speed` (\(\omega\)) of `KinematicParam` (1st-order CBF);
- the base position \((x, y)\) is kept within the limits of the virtual joints of the URDF (2nd-order CBF).

The damping weights \(W_2\) and \(W_3\) have `mani_dof + 3` entries, ordered \([\text{manipulator};\, v_x;\, v_y;\, \omega]\). The outputs are the wheel accelerations and the manipulator torques. When the QP has no solution, the wheel accelerations are zero and the manipulator torque is the gravity torque of the manipulator.

---

## Hierarchical QP (HQPIK / HQPID) {#hierarchical-qp}

HQP solves a sequence of QP problems, one per priority level. Higher-priority task results are enforced as **strict equality constraints** for lower-priority solvers.

### Algorithm

For each priority level \(k = 0, 1, \ldots, K-1\):

**1. Cost function** (HQPIK shown; the slack variables are penalized as in QPIK, and HQPID has the task tracking and damping terms of QPID without the cost of the input change):

\[
\min_{\dot{q},\,s^{(k)}} \quad
\sum_i \left\| \dot{x}^d_{k,i} - J_{k,i}\dot{q} \right\|^2_{W_{1,k,i}}
+ \left\| \dot{q} \right\|^2_{W_2}
+ \left\| \frac{\dot{q} - \dot{q}_{\text{prev}}}{\Delta t} \right\|^2_{W_3}
\]

**2. Equality constraint** (preservation of all higher-priority tasks):

\[
J_{\text{eq}}^{(k)} \dot{q} = v_{\text{eq}}^{(k)}
\]

where \(J_{\text{eq}}^{(k)}\) stacks the Jacobians of levels \(0,\ldots,k-1\) and
\(v_{\text{eq}}^{(k)} = J_{\text{eq}}^{(k)} \dot{q}_{k-1}^*\) uses the optimal velocity from the previous level.

**3. Shared inequality constraints** (joint limits, singularity, self-collision) are computed once per cycle and applied identically to all levels.
HQPIK uses the constraints of QPIK, with slack variables, and HQPID those of QPID, without slack variables.
For a mobile manipulator HQPIK and HQPID have the variables and the damping weights of QPIK and QPID. The mobile manipulator HQPID differs from QPID in the base constraints: it has no base position limit, and the base acceleration limit is an inequality row.

### Input format

```cpp
// C++
std::vector<std::map<std::string, drc::TaskSpaceData>> hierarchy;
hierarchy.push_back({{ "fr3_hand_tcp", high_priority_task }});  // level 0 (highest)
hierarchy.push_back({{ "fr3_link3",    lower_priority_task }});  // level 1

Eigen::VectorXd qdot_desired(dof);
robot_controller.HQPIKStep(hierarchy, qdot_desired);
```

The hierarchy is rebuilt automatically when the number of tasks per level changes.

---

## Backup CBF {#backup-cbf}

The backup CBF is a safety filter on QPID. From the current state the backup policy \(\pi_b\), under which the velocity \(v\) decelerates by \(\dot{v}^b = \text{Sat}(-k_b\,v)\) and the robot stops, is rolled out, and the constraint functions \(h_i\) of QPID — joint position and velocity limits, manipulability of the task links, self collision, and the base position of a mobile manipulator — are constrained along the rollout at \(N\) backup time instances, with the class \(\mathcal{K}\) function \(\alpha(h) = \kappa h\). The cost and the bounds are those of QPID; its CBF inequality constraints are replaced by the conditions of the backup CBF,

\[
A\,\dot{v} - c\,\left\| \dot{v} - \dot{v}^b \right\|_1 \geq b ,
\]

where \(\dot{v}\) is the acceleration under the input (\(v = \dot{q}\) for a manipulator). Where the solution of the QP cannot be applied, the input of the backup policy is applied and the call returns `false`.

| Type | Description |
| --- | --- |
| `BackupCBFType::MULTI_RATE` | The rollout loop runs in its own thread, in parallel with the control loop. |
| `BackupCBFType::SINGLE_RATE` | Every control update computes its own rollout. |

### Parameters

`setBackupCBFParam` takes the structure `BackupCBFParam`:

| Member | Meaning |
| --- | --- |
| `N` | Number of backup time instances: \(N_{\max}\) of `MULTI_RATE`, \(N\) of `SINGLE_RATE` |
| `rho` | Radius of the reuse region \(\mathcal{R}(x_r)\) of `MULTI_RATE` |
| `task_links` | Links whose manipulability is constrained |
| `joint_position`, `joint_velocity`, `manipulability`, `self_collision` | Coefficients of the margins of the conditions (`c_disc`, `c_reuse_1`, `c_reuse_2`, `L_w`) of each type of constraints |
| `base_position`, `base_velocity` | The same for the mobile base of a mobile manipulator |

The coefficients depend on the robot, `N`, `rho` and `task_links`. `calibrateBackupCBFParam` calibrates them on random states, which takes minutes, prints the calibrated parameters and returns them; it does not set them. All coefficients are zero at first. A type of constraints whose coefficients are not valid (not finite, a negative `c_disc`, `c_reuse_1` or `c_reuse_2`, or `L_w` not positive) is not applied, with a warning, and so is the manipulability if `task_links` is empty. `N < 3`, `rho <= 0`, an unknown task link or no type of constraints with valid coefficients is an error.

See the [C++ API](../api/cpp.md#backup-cbf) and the [Python API](../api/python.md#backup-cbf) for the calls.

---

## Parameters {#parameters}

The parameters of the QP formulations are `constexpr` values in `include/dyros_robot_controller/qp/QP_base.h`. Edit the values there and build the library again.

| Name | Value | Used by | Meaning |
| --- | --- | --- | --- |
| `QP_TIME_LIMIT` | 3e-4 | OSQP, qpOASES | Time limit of one QP [s]; the default solver DAQP has no time limit |
| `CBF_ALPHA` | 100 | QPIK, HQPIK | Decay rate \(\alpha\) of the CBF constraints |
| `COLLISION_MARGIN` | 0.01 | QPIK, HQPIK | Minimum distance between the links [m] |
| `JOINT_LIMIT_MARGIN` | 0.05 | QPIK, HQPIK | Margin on each side of the joint limits, ratio of the joint range |
| `MANIPULATOR_SLACK_WEIGHT` | 100 | QPIK, HQPIK of a manipulator | Weight of the slack variables |
| `MOBILE_MANIPULATOR_SLACK_WEIGHT` | 1000 | QPIK, HQPIK of a mobile manipulator | Weight of the slack variables |
| `HOCBF_ALPHA` | 15 | QPID, HQPID | Decay rate \(\alpha\) of the CBF constraints |
| `MIN_DISTANCE` | 0.005 | QPID, HQPID, backup CBF | Minimum distance between the links [m] |
| `MIN_MANIPULABILITY` | 0.03 | QPID, HQPID, backup CBF | Minimum manipulability of a task link |
| `MIN_JOINT_LIMIT_DISTANCE` | 0.01 | QPID, HQPID, backup CBF | Minimum distance to the joint position limits [rad] |
| `INPUT_CHANGE_WEIGHT` | 10 | QPID, backup CBF | Weight of the change of the input from the last call |
| `BACKUP_CBF_KAPPA` | 15 | backup CBF | \(\kappa\) of the class \(\mathcal{K}\) function \(\alpha(h) = \kappa h\) |
| `BACKUP_POLICY_GAIN` | 3 | backup CBF | Gain \(k_b\) of the backup policy |

## QP Solver {#qp-solver}

`setQPSolver(drc::QP::SolverType)` of the controller selects the solver of all its QPs: `DAQP` (default), `OSQP` or `QPOASES`. A solver that the library was built without is replaced by an available one, with a warning; `getQPSolver()` returns the solver in use.

---

## Choosing the Right Controller

| Controller | Level | Input required | CBF constraints | When to use |
| --- | --- | --- | --- | --- |
| `CLIK*` | velocity | \(\dot{x}^d\) | none | Simple tracking, no joint-safety requirement |
| `OSF*` | torque | \(\ddot{x}^d\) | none | Dynamics-aware torque control without constraints |
| `QPIK*` | velocity | \(\dot{x}^d\) | ✓ (with slack variables) | Task tracking with safety constraints |
| `QPID*` | torque | \(\ddot{x}^d\) | ✓ (without slack variables) | Torque-level tracking with full constraint set |
| `BackupCBF*` | torque | \(\ddot{x}^d\) | ✓ (backup CBF) | QPID filtered by the backup CBF |
| `HQPIK*` | velocity | hierarchy of \(\dot{x}^d\) | ✓ | Hard task priorities at velocity level |
| `HQPID*` | torque | hierarchy of \(\ddot{x}^d\) | ✓ | Hard task priorities at torque level |
