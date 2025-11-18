import os
from dataclasses import dataclass
from numpy.typing import NDArray
import numpy as np

# MuJoCoは各メソッド内でインポート（テスト時の依存を回避）
try:
    import mujoco as mj
    import mujoco.viewer
except ImportError:
    # テスト環境ではMuJoCoが不要
    pass


@dataclass
class PathConfig:
    """Path configuration for model files."""
    user_name: str = 'mitz'

    @property
    def menagerie_path(self) -> str:
        return f'/{self.user_name}/docker/ubuntu22.04/mujoco/mujoco_menagerie'

    @property
    def model_path(self) -> str:
        return 'unitree_go2/scene.xml'

    @property
    def full_model_path(self) -> str:
        return os.path.join(self.menagerie_path, self.model_path)


@dataclass
class SimulationConfig:
    """Simulation timing and motion parameters."""
    lift_start_time: float = 0.5
    lift_thigh_angle: float = 0.8
    lift_calf_angle: float = -1.5
    timestep: float = 0.001
    tolerance: float = 1e-4
    iterations: int = 50
    friction_coef: float = 10.0


@dataclass
class ControlConfig:
    """PD control gains and parameters."""
    kp_joint: float = 70.0
    kd_joint: float = 2.0
    kp_base: float = 100.0
    kd_base: float = 2.0
    base_force_scale: float = 1.0


@dataclass
class RobotGeometry:
    """Robot joint indices and geometry constants."""
    # XMLアクチュエータ順序 (FL, FR, RL, RR) に基づくDOFインデックス (0〜10)
    # FL (左前) : 0, 1, 2 | FR (右前) : 3, 4, 5 | RL (左後) : 6, 7, 8 | RR (右後) : 9, 10
    swing_joint_indices: NDArray[np.int32] = None  # 持ち上げ脚 (FL, RR)
    stance_joint_indices: NDArray[np.int32] = None  # 接地脚 (FR, RL)
    torque_start_index: int = 7
    num_torques: int = 11

    def __post_init__(self):
        if self.swing_joint_indices is None:
            self.swing_joint_indices = np.array([0, 1, 2, 9, 10])
        if self.stance_joint_indices is None:
            self.stance_joint_indices = np.array([3, 4, 5, 6, 7, 8])


class PDController:
    """PD controller for joint and base position control."""

    def __init__(self, config: ControlConfig):
        self.config = config

    def compute_joint_torque(
        self,
        q_ref: NDArray[np.float64],
        q_current: NDArray[np.float64],
        qdot_current: NDArray[np.float64]
    ) -> NDArray[np.float64]:
        """Compute PD control torque for joints."""
        error = q_ref - q_current
        torque = self.config.kp_joint * error - self.config.kd_joint * qdot_current
        return torque

    def compute_base_force(
        self,
        pos_ref: NDArray[np.float64],
        pos_current: NDArray[np.float64],
        vel_current: NDArray[np.float64]
    ) -> NDArray[np.float64]:
        """Compute PD control force for base position (x, y)."""
        error = pos_ref - pos_current
        force = self.config.kp_base * error - self.config.kd_base * vel_current
        return force


class TwoLegBalanceController:
    """Controller for two-leg balance behavior."""

    def __init__(
        self,
        sim_config: SimulationConfig,
        control_config: ControlConfig,
        geometry: RobotGeometry
    ):
        self.sim_config = sim_config
        self.pd_controller = PDController(control_config)
        self.geometry = geometry
        self.control_config = control_config
        self.base_pos_ref: NDArray[np.float64] = None
        self._base_pos_ref_set: bool = False

    def compute_control_torque(
        self,
        model: 'mj.MjModel',
        data: 'mj.MjData',
        q_ref: NDArray[np.float64],
        sim_time: float
    ) -> NDArray[np.float64]:
        """Compute the complete control torque for the robot."""
        # Gravity compensation
        import mujoco as mj
        mj.mj_inverse(model, data)
        start_idx = self.geometry.torque_start_index
        end_idx = start_idx + self.geometry.num_torques
        gravity_torque = data.qfrc_bias[start_idx:end_idx]

        # Current state
        q_current = data.qpos[start_idx:end_idx]
        qdot_current = data.qvel[start_idx:end_idx]

        # Joint PD control
        joint_torque = self.pd_controller.compute_joint_torque(
            q_ref, q_current, qdot_current
        )

        # Set base position reference just before lifting starts
        if not self._base_pos_ref_set and sim_time >= self.sim_config.lift_start_time:
            self.base_pos_ref = data.qpos[:2].copy()
            self._base_pos_ref_set = True

        # Base position control (only if reference is set)
        base_force = np.zeros(2)
        if self._base_pos_ref_set:
            base_pos_current = data.qpos[:2]
            base_vel_current = data.qvel[:2]
            base_force = self.pd_controller.compute_base_force(
                self.base_pos_ref, base_pos_current, base_vel_current
            )

        # Combine torques
        final_torque = -gravity_torque + joint_torque

        # Apply swing motion and base control after lift start time
        if sim_time >= self.sim_config.lift_start_time:
            self._apply_swing_motion(q_ref)
            if self._base_pos_ref_set:
                self._apply_base_control_to_stance_legs(final_torque, base_force)

        return final_torque

    def _apply_swing_motion(self, q_ref: NDArray[np.float64]) -> None:
        """Update reference position for swing legs."""
        q_ref[self.geometry.swing_joint_indices] = np.array([
            0.0, self.sim_config.lift_thigh_angle, self.sim_config.lift_calf_angle,  # FL
            0.0, self.sim_config.lift_thigh_angle  # RR
        ])

    def _apply_base_control_to_stance_legs(
        self,
        final_torque: NDArray[np.float64],
        base_force: NDArray[np.float64]
    ) -> None:
        """Apply base position control forces to stance legs."""
        scale = self.control_config.base_force_scale

        # FR (右前): Ab(3), Th(4)
        final_torque[3] += base_force[1] * scale  # Y (Abduction)
        final_torque[4] += base_force[0] * scale  # X (Thigh)

        # RL (左後): Ab(6), Th(7)
        final_torque[6] += base_force[1] * scale  # Y (Abduction)
        final_torque[7] += base_force[0] * scale  # X (Thigh)

class SimulationRunner:
    """Manages the MuJoCo simulation execution."""

    def __init__(
        self,
        path_config: PathConfig,
        sim_config: SimulationConfig,
        control_config: ControlConfig,
        geometry: RobotGeometry
    ):
        self.path_config = path_config
        self.sim_config = sim_config
        self.geometry = geometry
        self.controller = TwoLegBalanceController(
            sim_config, control_config, geometry
        )

    def load_model(self) -> 'mj.MjModel':
        """Load MuJoCo model from XML path."""
        try:
            import mujoco as mj
            model = mj.MjModel.from_xml_path(self.path_config.full_model_path)
            self._configure_model(model)
            return model
        except Exception as e:
            raise RuntimeError(f"モデルのロード中にエラーが発生しました: {e}") from e

    def _configure_model(self, model: 'mj.MjModel') -> None:
        """Configure model parameters for stability."""
        model.opt.timestep = self.sim_config.timestep
        model.opt.tolerance = self.sim_config.tolerance
        model.opt.iterations = self.sim_config.iterations

        # Set friction for ground and foot geometries
        model.geom_friction[0, 0] = self.sim_config.friction_coef
        for i in range(1, min(5, model.ngeom)):
            model.geom_friction[i, 0] = self.sim_config.friction_coef

    def initialize_data(self, model: 'mj.MjModel') -> tuple['mj.MjData', NDArray[np.float64]]:
        """Initialize MuJoCo data with initial pose."""
        import mujoco as mj
        data = mj.MjData(model)
        mj.mj_resetData(model, data)

        # Set initial joint angles
        ab_angle = 0.0
        th_angle = 0.8
        ca_angle = -1.5
        rl_th_angle = 0.5

        initial_qpos = np.array([
            ab_angle, th_angle, ca_angle,   # FL (0-2)
            ab_angle, th_angle, ca_angle,   # FR (3-5)
            ab_angle, th_angle, ca_angle,   # RL (6-8)
            ab_angle, rl_th_angle,          # RR (9-10)
        ])

        # Set base height and joint positions
        data.qpos[2] = 0.40
        start_idx = self.geometry.torque_start_index
        num_torques = self.geometry.num_torques
        data.qpos[start_idx:start_idx + num_torques] = initial_qpos[:num_torques]
        data.qvel[:] = 0.0

        # Store reference positions
        q_ref = data.qpos[start_idx:start_idx + num_torques].copy()

        return data, q_ref

    def run(self) -> None:
        """Execute the main simulation loop."""
        try:
            import mujoco as mj
            model = self.load_model()
            data, q_ref = self.initialize_data(model)

            print(f"🚀 MuJoCo Viewerを起動中... LIFT START TIME: {self.sim_config.lift_start_time}s")

            with mj.viewer.launch_passive(model, data) as viewer:
                self._simulation_loop(model, data, viewer, q_ref)

        except RuntimeError as e:
            print(f"❌ {e}")
        except Exception as e:
            print(f"⚠️ Viewerまたはシミュレーション実行中にエラーが発生しました: {e}")

    def _simulation_loop(
        self,
        model: 'mj.MjModel',
        data: 'mj.MjData',
        viewer: 'mj.viewer.Handle',
        q_ref: NDArray[np.float64]
    ) -> None:
        """Main simulation loop."""
        import mujoco as mj
        while viewer.is_running():
            # Compute control torque
            final_torque = self.controller.compute_control_torque(
                model, data, q_ref, data.time
            )

            # Apply torque to all actuators
            full_torque = np.zeros(model.nu)
            full_torque[:self.geometry.num_torques] = final_torque
            data.ctrl[:] = full_torque

            # Step simulation
            mj.mj_step(model, data)
            viewer.sync()


def run_go2_simulation() -> None:
    """Unitree Go2モデルをロードし、2脚立ち制御でシミュレーションを実行します。"""
    path_config = PathConfig()
    sim_config = SimulationConfig()
    control_config = ControlConfig()
    geometry = RobotGeometry()

    runner = SimulationRunner(path_config, sim_config, control_config, geometry)
    runner.run()


if __name__ == '__main__':
    run_go2_simulation()