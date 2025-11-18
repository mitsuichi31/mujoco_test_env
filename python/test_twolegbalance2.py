"""
twolegbalance2.pyのユニットテスト

実行方法:
    python test_twolegbalance2.py
"""

import unittest
import numpy as np
from twolegbalance2 import (
    PathConfig,
    SimulationConfig,
    ControlConfig,
    RobotGeometry,
    PDController,
    TwoLegBalanceController
)


class TestPDController(unittest.TestCase):
    """PDControllerのユニットテスト"""

    def setUp(self):
        """各テストの前に実行"""
        self.config = ControlConfig(kp_joint=70.0, kd_joint=2.0, kp_base=100.0, kd_base=2.0)
        self.controller = PDController(self.config)

    def test_compute_joint_torque_zero_error(self):
        """誤差がゼロの場合、トルクもゼロになることを確認"""
        q_ref = np.array([0.5, 1.0, -1.5])
        q_current = np.array([0.5, 1.0, -1.5])
        qdot_current = np.zeros(3)

        torque = self.controller.compute_joint_torque(q_ref, q_current, qdot_current)

        np.testing.assert_array_almost_equal(torque, np.zeros(3))

    def test_compute_joint_torque_proportional(self):
        """比例項が正しく計算されることを確認"""
        q_ref = np.array([1.0, 1.0, 1.0])
        q_current = np.array([0.0, 0.0, 0.0])
        qdot_current = np.zeros(3)

        torque = self.controller.compute_joint_torque(q_ref, q_current, qdot_current)
        expected = self.config.kp_joint * np.ones(3)

        np.testing.assert_array_almost_equal(torque, expected)

    def test_compute_joint_torque_derivative(self):
        """微分項が正しく計算されることを確認"""
        q_ref = np.zeros(3)
        q_current = np.zeros(3)
        qdot_current = np.array([1.0, 2.0, 3.0])

        torque = self.controller.compute_joint_torque(q_ref, q_current, qdot_current)
        expected = -self.config.kd_joint * qdot_current

        np.testing.assert_array_almost_equal(torque, expected)

    def test_compute_base_force_zero_error(self):
        """位置誤差がゼロの場合、力もゼロになることを確認"""
        pos_ref = np.array([0.0, 0.0])
        pos_current = np.array([0.0, 0.0])
        vel_current = np.zeros(2)

        force = self.controller.compute_base_force(pos_ref, pos_current, vel_current)

        np.testing.assert_array_almost_equal(force, np.zeros(2))

    def test_compute_base_force_proportional(self):
        """ベース位置の比例項が正しく計算されることを確認"""
        pos_ref = np.array([1.0, 2.0])
        pos_current = np.array([0.0, 0.0])
        vel_current = np.zeros(2)

        force = self.controller.compute_base_force(pos_ref, pos_current, vel_current)
        expected = self.config.kp_base * np.array([1.0, 2.0])

        np.testing.assert_array_almost_equal(force, expected)


class TestRobotGeometry(unittest.TestCase):
    """RobotGeometryのユニットテスト"""

    def test_default_swing_joint_indices(self):
        """デフォルトのswing関節インデックスを確認"""
        geometry = RobotGeometry()
        expected = np.array([0, 1, 2, 9, 10])

        np.testing.assert_array_equal(geometry.swing_joint_indices, expected)

    def test_default_stance_joint_indices(self):
        """デフォルトのstance関節インデックスを確認"""
        geometry = RobotGeometry()
        expected = np.array([3, 4, 5, 6, 7, 8])

        np.testing.assert_array_equal(geometry.stance_joint_indices, expected)

    def test_custom_joint_indices(self):
        """カスタム関節インデックスが正しく設定されることを確認"""
        custom_swing = np.array([0, 1])
        custom_stance = np.array([2, 3, 4, 5])

        geometry = RobotGeometry(
            swing_joint_indices=custom_swing,
            stance_joint_indices=custom_stance
        )

        np.testing.assert_array_equal(geometry.swing_joint_indices, custom_swing)
        np.testing.assert_array_equal(geometry.stance_joint_indices, custom_stance)


class TestTwoLegBalanceController(unittest.TestCase):
    """TwoLegBalanceControllerのユニットテスト"""

    def setUp(self):
        """各テストの前に実行"""
        self.sim_config = SimulationConfig(
            lift_start_time=0.5,
            lift_thigh_angle=0.8,
            lift_calf_angle=-1.5
        )
        self.control_config = ControlConfig()
        self.geometry = RobotGeometry()
        self.controller = TwoLegBalanceController(
            self.sim_config,
            self.control_config,
            self.geometry
        )

    def test_apply_swing_motion(self):
        """スイング動作が正しく適用されることを確認"""
        q_ref = np.zeros(11)

        self.controller._apply_swing_motion(q_ref)

        # FL関節 (0, 1, 2)
        self.assertAlmostEqual(q_ref[0], 0.0)
        self.assertAlmostEqual(q_ref[1], 0.8)
        self.assertAlmostEqual(q_ref[2], -1.5)

        # RR関節 (9, 10)
        self.assertAlmostEqual(q_ref[9], 0.0)
        self.assertAlmostEqual(q_ref[10], 0.8)

    def test_apply_base_control_to_stance_legs(self):
        """ベース制御がスタンス脚に正しく適用されることを確認"""
        final_torque = np.zeros(11)
        base_force = np.array([10.0, 5.0])  # [F_x, F_y]

        self.controller._apply_base_control_to_stance_legs(final_torque, base_force)

        # FR関節: Ab(3), Th(4)
        self.assertAlmostEqual(final_torque[3], 5.0)   # Y -> Abduction
        self.assertAlmostEqual(final_torque[4], 10.0)  # X -> Thigh

        # RL関節: Ab(6), Th(7)
        self.assertAlmostEqual(final_torque[6], 5.0)   # Y -> Abduction
        self.assertAlmostEqual(final_torque[7], 10.0)  # X -> Thigh


class TestSimulationConfig(unittest.TestCase):
    """SimulationConfigのユニットテスト"""

    def test_default_values(self):
        """デフォルト値が正しく設定されることを確認"""
        config = SimulationConfig()

        self.assertEqual(config.lift_start_time, 0.5)
        self.assertEqual(config.lift_thigh_angle, 0.8)
        self.assertEqual(config.lift_calf_angle, -1.5)
        self.assertEqual(config.timestep, 0.001)
        self.assertEqual(config.tolerance, 1e-4)
        self.assertEqual(config.iterations, 50)
        self.assertEqual(config.friction_coef, 10.0)

    def test_custom_values(self):
        """カスタム値が正しく設定されることを確認"""
        config = SimulationConfig(
            lift_start_time=1.0,
            lift_thigh_angle=1.2,
            timestep=0.002
        )

        self.assertEqual(config.lift_start_time, 1.0)
        self.assertEqual(config.lift_thigh_angle, 1.2)
        self.assertEqual(config.timestep, 0.002)


class TestPathConfig(unittest.TestCase):
    """PathConfigのユニットテスト"""

    def test_path_construction(self):
        """パスが正しく構築されることを確認"""
        config = PathConfig(user_name='test_user')

        self.assertEqual(config.user_name, 'test_user')
        self.assertIn('test_user', config.menagerie_path)
        self.assertIn('unitree_go2/scene.xml', config.model_path)
        self.assertIn('unitree_go2/scene.xml', config.full_model_path)


def run_tests():
    """テストスイートを実行します。"""
    print("=" * 70)
    print("テストスイートを実行中...")
    print("=" * 70)

    loader = unittest.TestLoader()
    suite = unittest.TestSuite()

    # 各テストクラスを追加
    suite.addTests(loader.loadTestsFromTestCase(TestPDController))
    suite.addTests(loader.loadTestsFromTestCase(TestRobotGeometry))
    suite.addTests(loader.loadTestsFromTestCase(TestTwoLegBalanceController))
    suite.addTests(loader.loadTestsFromTestCase(TestSimulationConfig))
    suite.addTests(loader.loadTestsFromTestCase(TestPathConfig))

    # テストを実行
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)

    # 結果のサマリー
    print("\n" + "=" * 70)
    print("テスト結果サマリー")
    print("=" * 70)
    print(f"実行したテスト数: {result.testsRun}")
    print(f"成功: {result.testsRun - len(result.failures) - len(result.errors)}")
    print(f"失敗: {len(result.failures)}")
    print(f"エラー: {len(result.errors)}")
    print("=" * 70)

    return result.wasSuccessful()


if __name__ == '__main__':
    import sys
    success = run_tests()
    sys.exit(0 if success else 1)
