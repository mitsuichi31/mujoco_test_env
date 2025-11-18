# TwoLegBalance2.py - Technical Explanation

## Overview

`twolegbalance2.py` is a MuJoCo simulation that controls a Unitree Go2 quadruped robot to perform a two-leg balancing maneuver. The robot lifts two diagonal legs (front-left and rear-right) while maintaining balance on the other two legs (front-right and rear-left) using PD control with gravity compensation and base position stabilization.

---

## Architecture

The code follows an object-oriented design with clear separation of concerns:

```
PathConfig          → File path management
SimulationConfig    → Timing and motion parameters
ControlConfig       → PD control gains
RobotGeometry       → Joint indices and robot structure

PDController        → Low-level PD control calculations
TwoLegBalanceController → High-level balance control logic
SimulationRunner    → Simulation lifecycle management
```

---

## Core Components

### 1. Configuration Classes

#### PathConfig
Manages file paths for the robot model.

```python
@dataclass
class PathConfig:
    user_name: str = 'mitz'

    @property
    def full_model_path(self) -> str:
        return '/mitz/docker/ubuntu22.04/mujoco/mujoco_menagerie/unitree_go2/scene.xml'
```

**Purpose**: Centralizes path configuration with property-based path construction.

---

#### SimulationConfig
Defines simulation parameters and motion specifications.

```python
@dataclass
class SimulationConfig:
    lift_start_time: float = 0.5      # When to start lifting legs (seconds)
    lift_thigh_angle: float = 0.8     # Target thigh angle for lifted legs
    lift_calf_angle: float = -1.5     # Target calf angle for lifted legs
    timestep: float = 0.001            # Simulation timestep (1ms)
    tolerance: float = 1e-4            # Solver tolerance
    iterations: int = 50               # Solver iterations
    friction_coef: float = 10.0        # Ground friction coefficient
```

**Key Parameters**:
- `lift_start_time`: Robot maintains hover pose for 0.5s, then lifts diagonal legs
- Joint angles are in radians
- Small timestep (1ms) ensures stable simulation
- High friction prevents slipping

---

#### ControlConfig
Stores PD controller gains.

```python
@dataclass
class ControlConfig:
    kp_joint: float = 70.0          # Joint position proportional gain
    kd_joint: float = 2.0           # Joint velocity damping gain
    kp_base: float = 100.0          # Base position proportional gain
    kd_base: float = 2.0            # Base velocity damping gain
    base_force_scale: float = 1.0   # Scaling factor for base forces
```

**Control Strategy**:
- **Joint PD**: Tracks desired joint angles with high stiffness (Kp=70)
- **Base PD**: Stabilizes robot's horizontal (x, y) position with Kp=100
- Damping (Kd) prevents oscillations

---

#### RobotGeometry
Defines robot joint structure and indices.

```python
@dataclass
class RobotGeometry:
    swing_joint_indices: [0, 1, 2, 9, 10]     # FL + RR legs
    stance_joint_indices: [3, 4, 5, 6, 7, 8]  # FR + RL legs
    torque_start_index: int = 7               # Offset in qpos array
    num_torques: int = 11                     # Total actuated joints
```

**Robot Layout** (Unitree Go2):
```
Joint Indices (0-10):
FL (Front-Left):  0=Ab, 1=Th, 2=Ca    ← Swing leg (lifted)
FR (Front-Right): 3=Ab, 4=Th, 5=Ca    ← Stance leg (ground)
RL (Rear-Left):   6=Ab, 7=Th, 8=Ca    ← Stance leg (ground)
RR (Rear-Right):  9=Ab, 10=Th         ← Swing leg (lifted, missing calf)
```
- **Ab** = Abduction (hip rotation)
- **Th** = Thigh (hip pitch)
- **Ca** = Calf (knee)

---

### 2. Control Classes

#### PDController
Implements basic PD control calculations.

##### Method: `compute_joint_torque()`
Calculates torque to track desired joint positions.

```python
def compute_joint_torque(q_ref, q_current, qdot_current):
    error = q_ref - q_current
    torque = Kp_joint * error - Kd_joint * qdot_current
    return torque
```

**Equation**:
```
τ = Kp(q_ref - q) - Kd(q̇)
```
- Proportional term: Corrects position error
- Derivative term: Damps velocity, prevents overshoot

---

##### Method: `compute_base_force()`
Calculates forces to stabilize robot's horizontal position.

```python
def compute_base_force(pos_ref, pos_current, vel_current):
    error = pos_ref - pos_current
    force = Kp_base * error - Kd_base * vel_current
    return force
```

**Output**: `[F_x, F_y]` forces to counteract base drift

---

#### TwoLegBalanceController
High-level controller orchestrating the balance behavior.

##### Method: `compute_control_torque()`
Main control loop that combines all control components.

**Control Pipeline**:
```
1. Gravity Compensation
   ↓
2. Joint PD Control (all joints)
   ↓
3. Base Position Control (after lift_start_time)
   ↓
4. Swing Motion (update swing leg targets)
   ↓
5. Apply base forces to stance legs
```

**Code Flow**:
```python
# 1. Gravity compensation
mj.mj_inverse(model, data)  # Computes qfrc_bias
gravity_torque = data.qfrc_bias[joints]

# 2. Joint PD
joint_torque = PD(q_ref, q_current, qdot_current)

# 3. Combine
final_torque = -gravity_torque + joint_torque

# 4. If time to lift legs
if sim_time >= lift_start_time:
    # Update swing leg targets
    q_ref[swing_indices] = [lift angles]

    # Apply base stabilization to stance legs
    final_torque[stance_joints] += base_forces
```

---

##### Method: `_apply_swing_motion()`
Updates target angles for legs being lifted.

```python
q_ref[swing_joint_indices] = [
    0.0, 0.8, -1.5,  # FL: Ab=0, Th=0.8, Ca=-1.5
    0.0, 0.8         # RR: Ab=0, Th=0.8
]
```

**Effect**: Lifts FL and RR legs to bent configuration

---

##### Method: `_apply_base_control_to_stance_legs()`
Distributes base stabilization forces to stance legs.

```python
# FR (front-right) stance leg
final_torque[3] += base_force[1] * scale  # Y → Abduction
final_torque[4] += base_force[0] * scale  # X → Thigh

# RL (rear-left) stance leg
final_torque[6] += base_force[1] * scale  # Y → Abduction
final_torque[7] += base_force[0] * scale  # X → Thigh
```

**Strategy**:
- X-direction force → Applied to Thigh joints (pitch)
- Y-direction force → Applied to Abduction joints (roll)
- Only stance legs receive these forces (swing legs controlled to target pose)

---

### 3. Simulation Management

#### SimulationRunner
Manages the entire simulation lifecycle.

##### Method: `load_model()`
Loads and configures the MuJoCo model.

```python
model = mj.MjModel.from_xml_path(path)
model.opt.timestep = 0.001
model.opt.tolerance = 1e-4
model.opt.iterations = 50
model.geom_friction[0:5, 0] = 10.0  # High friction
```

**Stability Settings**:
- Small timestep for accurate integration
- Tight tolerance for convergence
- Many iterations for contact-rich scenarios
- High friction prevents foot slip

---

##### Method: `initialize_data()`
Sets up initial robot pose.

**Initial Configuration**:
```python
ab_angle = 0.0      # Legs aligned with body
th_angle = 0.8      # Thighs angled down
ca_angle = -1.5     # Calves bent back
rl_th_angle = 0.5   # RR thigh (special case)

data.qpos[2] = 0.40  # Base height = 0.4m
```

**Initial Pose**:
- All four legs on ground in "ready" stance
- Base at 0.4m height
- Legs slightly bent for stable stance
- This pose is maintained until `lift_start_time`

---

##### Method: `_simulation_loop()`
Main control loop executed every timestep.

```python
while viewer.is_running():
    # 1. Compute control torque
    torque = controller.compute_control_torque(
        model, data, q_ref, base_pos_ref, time
    )

    # 2. Apply to actuators
    data.ctrl[:] = torque

    # 3. Step physics
    mj.mj_step(model, data)

    # 4. Update viewer
    viewer.sync()
```

**Loop Rate**: 1000 Hz (1ms timestep)

---

## Control Flow Timeline

```
t = 0.0s
├─ Robot spawns in hover pose
├─ All 4 legs on ground
├─ Joint PD tracks initial angles
├─ Gravity compensation active
└─ Base position stabilization OFF

t = 0.5s (lift_start_time)
├─ Swing motion activated
│  ├─ FL leg lifts (joints 0,1,2)
│  └─ RR leg lifts (joints 9,10)
├─ Base position stabilization ON
│  ├─ Measures (x,y) position error
│  ├─ Computes correction forces
│  └─ Applies to FR/RL stance legs
└─ System maintains balance on 2 legs

t > 0.5s
└─ Continuous balance control
   ├─ Swing legs held in air
   ├─ Stance legs actively stabilize
   └─ Base position regulated to reference
```

---

## Key Algorithms

### 1. Gravity Compensation

```python
mj.mj_inverse(model, data)
gravity_torque = data.qfrc_bias[joints]
control_torque = -gravity_torque + pd_torque
```

**Purpose**: Cancel out gravitational torques so PD controller only needs to track motion.

**How it works**:
- `mj_inverse()` computes inverse dynamics
- `qfrc_bias` contains gravity + Coriolis forces
- Negating it cancels gravity in final torque

---

### 2. Base Position Regulation

**Problem**: When legs lift, robot may drift horizontally.

**Solution**: PD control on base (x, y) position
```python
base_error = base_pos_ref - base_pos_current  # [Δx, Δy]
base_force = Kp * base_error - Kd * base_velocity

# Map forces to leg joints
stance_torque[Thigh] += base_force[0]  # X → pitch control
stance_torque[Ab] += base_force[1]     # Y → roll control
```

**Effect**: Stance legs actively push to keep base stationary.

---

### 3. Dual-Mode Control

```python
if time < lift_start_time:
    # Mode 1: All legs track hover pose
    all_joints → PD(q_ref)
else:
    # Mode 2: Split control
    swing_joints → PD(lift_pose)
    stance_joints → PD(hover_pose) + base_stabilization
```

**State Machine**:
- **State 0** (t < 0.5s): Stabilization phase
- **State 1** (t ≥ 0.5s): Two-leg balance phase

---

## Physics Parameters

### Model Configuration

| Parameter | Value | Purpose |
|-----------|-------|---------|
| Timestep | 0.001s | High-frequency control |
| Tolerance | 1e-4 | Solver precision |
| Iterations | 50 | Contact convergence |
| Friction | 10.0 | Prevent foot slip |

### Control Gains

| Gain | Value | Effect |
|------|-------|--------|
| Kp_joint | 70.0 | Joint stiffness |
| Kd_joint | 2.0 | Joint damping |
| Kp_base | 100.0 | Base position stiffness |
| Kd_base | 2.0 | Base velocity damping |

**Tuning Notes**:
- Higher Kp_joint → stiffer joints, faster tracking
- Higher Kp_base → stronger position correction
- Kd values prevent oscillations

---

## Coordinate Systems

### Joint Position Vector (qpos)
```
Index: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17]
       [─────── Free Joint ───────]  [────── Actuated Joints ──────]
       [x, y, z, qw, qx, qy, qz]     [FL, FR, RL, RR joint angles]
                                      [7  ...  17]
```

- Indices 0-6: Base position + quaternion (free joint)
- Indices 7-17: 11 actuated joint angles
- `torque_start_index = 7` to skip free joint

### Control Vector (ctrl)
```
Index: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, (11)]
       [FL ──────] [FR ──────] [RL ──────] [RR ───] (pad)
       [Ab, Th, Ca] [Ab, Th, Ca] [Ab, Th, Ca] [Ab, Th]
```

- 11 actuated joints
- Padded to 12 (model.nu) with zero

---

## Expected Behavior

### Phase 1: Initial Stabilization (0.0s - 0.5s)
1. Robot drops from spawn height to ground
2. All four legs contact surface
3. Joint PD drives legs to hover configuration
4. Robot stabilizes in ready stance

### Phase 2: Lift and Balance (0.5s onwards)
1. FL and RR legs lift simultaneously
2. Weight shifts to FR and RL (diagonal stance)
3. Base position controller activates
4. FR/RL legs actively adjust to prevent tipping
5. Robot maintains balance on two legs indefinitely

### Potential Issues
- **Tipping**: If Kp_base too low or stance legs weak
- **Oscillation**: If Kd_joint/Kd_base too low
- **Drift**: If friction too low or base control ineffective
- **Instability**: If lift_start_time too early (not settled)

---

## Code Organization Benefits

### Modularity
- Each class has single responsibility
- Easy to swap controllers or configurations
- Components testable in isolation

### Maintainability
- Clear parameter grouping in dataclasses
- Self-documenting through type hints
- Configuration changes don't affect logic

### Extensibility
- Add new controllers by subclassing `PDController`
- Change robot by updating `RobotGeometry`
- Modify behavior by adjusting `SimulationConfig`

---

## Usage

### Running the Simulation
```bash
python twolegbalance2.py
```

### Customizing Parameters
```python
# Example: Faster lift, higher gains
sim_config = SimulationConfig(
    lift_start_time=0.3,      # Lift earlier
    lift_thigh_angle=1.2      # Lift higher
)

control_config = ControlConfig(
    kp_joint=100.0,           # Stiffer joints
    kp_base=150.0             # Stronger stabilization
)
```

---

## Summary

`twolegbalance2.py` demonstrates advanced robot control concepts:
- **Gravity compensation** for efficient control
- **Dual-mode state machine** for phased behavior
- **PD control** for position tracking and stabilization
- **Base regulation** for balance maintenance
- **Object-oriented design** for clean architecture

The simulation showcases how a quadruped can achieve static balance on two diagonal legs through coordinated joint control and active base stabilization.
