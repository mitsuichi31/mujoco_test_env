# twolegbalance2.py テストガイド

## 概要

`twolegbalance2.py`のユニットテストは別ファイル`test_twolegbalance2.py`に分離されています。
これにより、テストコードがメインのシミュレーションコードと分離され、保守性が向上します。

## テストファイル構成

```
twolegbalance2.py          # メインのシミュレーションコード
test_twolegbalance2.py     # ユニットテスト
TEST_README.md             # このファイル
```

## テスト内容

### 1. TestPDController
PDコントローラーの動作を検証します。

- `test_compute_joint_torque_zero_error`: 誤差ゼロ時のトルク計算
- `test_compute_joint_torque_proportional`: 比例項の計算
- `test_compute_joint_torque_derivative`: 微分項の計算
- `test_compute_base_force_zero_error`: ベース力誤差ゼロ時の計算
- `test_compute_base_force_proportional`: ベース力比例項の計算

### 2. TestRobotGeometry
ロボットの関節構造を検証します。

- `test_default_swing_joint_indices`: スイング脚の関節インデックス
- `test_default_stance_joint_indices`: スタンス脚の関節インデックス
- `test_custom_joint_indices`: カスタム関節インデックスの設定

### 3. TestTwoLegBalanceController
2脚バランス制御ロジックを検証します。

- `test_apply_swing_motion`: スイング動作の適用
- `test_apply_base_control_to_stance_legs`: スタンス脚へのベース制御適用

### 4. TestSimulationConfig
シミュレーション設定を検証します。

- `test_default_values`: デフォルト値の確認
- `test_custom_values`: カスタム値の設定

### 5. TestPathConfig
パス設定を検証します。

- `test_path_construction`: パスの構築

## テストの実行方法

### 前提条件
- Python 3.x
- numpy
- (MuJoCoは不要)

### 実行コマンド

```bash
# テストを実行
python test_twolegbalance2.py

# または
python3 test_twolegbalance2.py
```

### 期待される出力

```
======================================================================
テストスイートを実行中...
======================================================================
test_compute_base_force_proportional (__main__.TestPDController) ... ok
test_compute_base_force_zero_error (__main__.TestPDController) ... ok
test_compute_joint_torque_derivative (__main__.TestPDController) ... ok
test_compute_joint_torque_proportional (__main__.TestPDController) ... ok
test_compute_joint_torque_zero_error (__main__.TestPDController) ... ok
test_custom_joint_indices (__main__.TestRobotGeometry) ... ok
test_default_stance_joint_indices (__main__.TestRobotGeometry) ... ok
test_default_swing_joint_indices (__main__.TestRobotGeometry) ... ok
test_apply_base_control_to_stance_legs (__main__.TestTwoLegBalanceController) ... ok
test_apply_swing_motion (__main__.TestTwoLegBalanceController) ... ok
test_custom_values (__main__.TestSimulationConfig) ... ok
test_default_values (__main__.TestSimulationConfig) ... ok
test_path_construction (__main__.TestPathConfig) ... ok

----------------------------------------------------------------------
Ran 13 tests in 0.XXXs

OK

======================================================================
テスト結果サマリー
======================================================================
実行したテスト数: 13
成功: 13
失敗: 0
エラー: 0
======================================================================
```

## テストが失敗した場合

### numpyがインストールされていない

```bash
# numpyをインストール
pip install numpy

# または
pip3 install numpy
```

### インポートエラーが発生

test_twolegbalance2.pyと同じディレクトリでテストを実行してください。

```bash
cd /home/mitz/docker/ubuntu22.04/mujoco/python
python test_twolegbalance2.py
```

## 新しいテストの追加方法

1. `test_twolegbalance2.py`に新しいテストクラスまたはテストメソッドを追加
2. テストメソッド名は`test_`で始める
3. `unittest.TestCase`を継承したクラスを作成
4. `run_tests()`関数内のテストスイートに追加

### 例

```python
class TestNewFeature(unittest.TestCase):
    """新機能のテスト"""

    def test_new_functionality(self):
        """新しい機能が正しく動作することを確認"""
        # テストコード
        self.assertEqual(expected, actual)

# run_tests()関数内に追加
suite.addTests(loader.loadTestsFromTestCase(TestNewFeature))
```

## トラブルシューティング

### テストが終了しない

- タイムアウトを設定して実行:
  ```bash
  timeout 30 python test_twolegbalance2.py
  ```

### メモリエラー

- テスト数が多い場合は、個別に実行:
  ```bash
  python -m unittest test_twolegbalance2.TestPDController
  ```

## CI/CDへの統合

GitHub ActionsやGitLab CIなどでテストを自動実行する場合:

```yaml
# .github/workflows/test.yml の例
name: Run Tests
on: [push, pull_request]
jobs:
  test:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v2
      - name: Set up Python
        uses: actions/setup-python@v2
        with:
          python-version: '3.x'
      - name: Install dependencies
        run: pip install numpy
      - name: Run tests
        run: python test_twolegbalance2.py
```

## まとめ

- テストは`test_twolegbalance2.py`で管理
- MuJoCoなしで実行可能（numpyのみ必要）
- 13個のユニットテストで主要機能をカバー
- 新しいテストは簡単に追加可能
