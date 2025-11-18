# TwoLegBalance2.py - 技術解説

## 概要

`twolegbalance2.py`は、Unitree Go2四脚ロボットを制御して2脚バランス動作を実行するMuJoCoシミュレーションです。ロボットは対角線上の2本の脚（左前と右後）を持ち上げ、残りの2本の脚（右前と左後）でバランスを保ちます。制御には重力補償とベース位置安定化を備えたPD制御を使用します。

---

## アーキテクチャ

コードは明確な関心の分離を持つオブジェクト指向設計に従っています：

```
PathConfig          → ファイルパス管理
SimulationConfig    → タイミングと動作パラメータ
ControlConfig       → PD制御ゲイン
RobotGeometry       → 関節インデックスとロボット構造

PDController        → 低レベルPD制御計算
TwoLegBalanceController → 高レベルバランス制御ロジック
SimulationRunner    → シミュレーションライフサイクル管理
```

---

## コアコンポーネント

### 1. 設定クラス

#### PathConfig
ロボットモデルのファイルパスを管理します。

```python
@dataclass
class PathConfig:
    user_name: str = 'mitz'

    @property
    def full_model_path(self) -> str:
        return '/mitz/docker/ubuntu22.04/mujoco/mujoco_menagerie/unitree_go2/scene.xml'
```

**目的**: プロパティベースのパス構築により、パス設定を一元管理します。

---

#### SimulationConfig
シミュレーションパラメータと動作仕様を定義します。

```python
@dataclass
class SimulationConfig:
    lift_start_time: float = 0.5      # 脚を持ち上げ始める時刻（秒）
    lift_thigh_angle: float = 0.8     # 持ち上げた脚の目標大腿角度
    lift_calf_angle: float = -1.5     # 持ち上げた脚の目標下腿角度
    timestep: float = 0.001            # シミュレーションタイムステップ（1ms）
    tolerance: float = 1e-4            # ソルバー許容誤差
    iterations: int = 50               # ソルバー反復回数
    friction_coef: float = 10.0        # 地面摩擦係数
```

**主要パラメータ**:
- `lift_start_time`: ロボットは0.5秒間ホバー姿勢を保持し、その後対角線上の脚を持ち上げます
- 関節角度はラジアン単位
- 小さなタイムステップ（1ms）で安定したシミュレーションを保証
- 高摩擦で滑りを防止

---

#### ControlConfig
PDコントローラーのゲインを格納します。

```python
@dataclass
class ControlConfig:
    kp_joint: float = 70.0          # 関節位置比例ゲイン
    kd_joint: float = 2.0           # 関節速度減衰ゲイン
    kp_base: float = 100.0          # ベース位置比例ゲイン
    kd_base: float = 2.0            # ベース速度減衰ゲイン
    base_force_scale: float = 1.0   # ベース力のスケーリング係数
```

**制御戦略**:
- **関節PD**: 高剛性（Kp=70）で目標関節角度を追従
- **ベースPD**: Kp=100でロボットの水平（x, y）位置を安定化
- 減衰（Kd）で振動を防止

---

#### RobotGeometry
ロボットの関節構造とインデックスを定義します。

```python
@dataclass
class RobotGeometry:
    swing_joint_indices: [0, 1, 2, 9, 10]     # FL + RR脚
    stance_joint_indices: [3, 4, 5, 6, 7, 8]  # FR + RL脚
    torque_start_index: int = 7               # qpos配列のオフセット
    num_torques: int = 11                     # 駆動関節の総数
```

**ロボットレイアウト**（Unitree Go2）:
```
関節インデックス（0-10）:
FL（左前）:  0=Ab, 1=Th, 2=Ca    ← スイング脚（持ち上げ）
FR（右前）:  3=Ab, 4=Th, 5=Ca    ← スタンス脚（接地）
RL（左後）:  6=Ab, 7=Th, 8=Ca    ← スタンス脚（接地）
RR（右後）:  9=Ab, 10=Th         ← スイング脚（持ち上げ、下腿なし）
```
- **Ab** = アブダクション（股関節回転）
- **Th** = 大腿（股関節ピッチ）
- **Ca** = 下腿（膝）

---

### 2. 制御クラス

#### PDController
基本的なPD制御計算を実装します。

##### メソッド: `compute_joint_torque()`
目標関節位置を追従するトルクを計算します。

```python
def compute_joint_torque(q_ref, q_current, qdot_current):
    error = q_ref - q_current
    torque = Kp_joint * error - Kd_joint * qdot_current
    return torque
```

**方程式**:
```
τ = Kp(q_ref - q) - Kd(q̇)
```
- 比例項: 位置誤差を修正
- 微分項: 速度を減衰させ、オーバーシュートを防止

---

##### メソッド: `compute_base_force()`
ロボットの水平位置を安定化する力を計算します。

```python
def compute_base_force(pos_ref, pos_current, vel_current):
    error = pos_ref - pos_current
    force = Kp_base * error - Kd_base * vel_current
    return force
```

**出力**: ベースのドリフトに対抗する`[F_x, F_y]`の力

---

#### TwoLegBalanceController
バランス動作を統括する高レベルコントローラーです。

##### メソッド: `compute_control_torque()`
すべての制御コンポーネントを組み合わせるメイン制御ループです。

**制御パイプライン**:
```
1. 重力補償
   ↓
2. 関節PD制御（全関節）
   ↓
3. ベース位置制御（lift_start_time後）
   ↓
4. スイング動作（スイング脚の目標値更新）
   ↓
5. スタンス脚にベース力を適用
```

**コードフロー**:
```python
# 1. 重力補償
mj.mj_inverse(model, data)  # qfrc_biasを計算
gravity_torque = data.qfrc_bias[joints]

# 2. 関節PD
joint_torque = PD(q_ref, q_current, qdot_current)

# 3. 組み合わせ
final_torque = -gravity_torque + joint_torque

# 4. 脚を持ち上げる時刻の場合
if sim_time >= lift_start_time:
    # スイング脚の目標値を更新
    q_ref[swing_indices] = [持ち上げ角度]

    # スタンス脚にベース安定化を適用
    final_torque[stance_joints] += base_forces
```

---

##### メソッド: `_apply_swing_motion()`
持ち上げる脚の目標角度を更新します。

```python
q_ref[swing_joint_indices] = [
    0.0, 0.8, -1.5,  # FL: Ab=0, Th=0.8, Ca=-1.5
    0.0, 0.8         # RR: Ab=0, Th=0.8
]
```

**効果**: FLとRRの脚を曲げた構成に持ち上げます

---

##### メソッド: `_apply_base_control_to_stance_legs()`
ベース安定化力をスタンス脚に分配します。

```python
# FR（右前）スタンス脚
final_torque[3] += base_force[1] * scale  # Y → アブダクション
final_torque[4] += base_force[0] * scale  # X → 大腿

# RL（左後）スタンス脚
final_torque[6] += base_force[1] * scale  # Y → アブダクション
final_torque[7] += base_force[0] * scale  # X → 大腿
```

**戦略**:
- X方向の力 → 大腿関節（ピッチ）に適用
- Y方向の力 → アブダクション関節（ロール）に適用
- スタンス脚のみがこれらの力を受ける（スイング脚は目標姿勢に制御される）

---

### 3. シミュレーション管理

#### SimulationRunner
シミュレーションのライフサイクル全体を管理します。

##### メソッド: `load_model()`
MuJoCoモデルをロードし、設定します。

```python
model = mj.MjModel.from_xml_path(path)
model.opt.timestep = 0.001
model.opt.tolerance = 1e-4
model.opt.iterations = 50
model.geom_friction[0:5, 0] = 10.0  # 高摩擦
```

**安定化設定**:
- 正確な積分のための小さなタイムステップ
- 収束のための厳しい許容誤差
- 接触が多いシナリオのための多数の反復
- 足の滑りを防ぐ高摩擦

---

##### メソッド: `initialize_data()`
初期ロボット姿勢を設定します。

**初期設定**:
```python
ab_angle = 0.0      # 脚を胴体と平行に
th_angle = 0.8      # 大腿を下向きに
ca_angle = -1.5     # 下腿を後ろに曲げる
rl_th_angle = 0.5   # RRの大腿（特別なケース）

data.qpos[2] = 0.40  # ベース高さ = 0.4m
```

**初期姿勢**:
- 4本の脚すべてが地面に接地した「準備」姿勢
- ベースは0.4mの高さ
- 安定した姿勢のため脚をわずかに曲げる
- この姿勢は`lift_start_time`まで維持されます

---

##### メソッド: `_simulation_loop()`
タイムステップごとに実行されるメイン制御ループです。

```python
while viewer.is_running():
    # 1. 制御トルクを計算
    torque = controller.compute_control_torque(
        model, data, q_ref, base_pos_ref, time
    )

    # 2. アクチュエータに適用
    data.ctrl[:] = torque

    # 3. 物理シミュレーションをステップ
    mj.mj_step(model, data)

    # 4. ビューアを更新
    viewer.sync()
```

**ループレート**: 1000 Hz（1msタイムステップ）

---

## 制御フロータイムライン

```
t = 0.0s
├─ ロボットがホバー姿勢で出現
├─ 4本の脚すべてが接地
├─ 関節PDが初期角度を追従
├─ 重力補償が有効
└─ ベース位置安定化がOFF

t = 0.5s（lift_start_time）
├─ スイング動作が有効化
│  ├─ FL脚が持ち上がる（関節0,1,2）
│  └─ RR脚が持ち上がる（関節9,10）
├─ ベース位置安定化がON
│  ├─ (x,y)位置誤差を測定
│  ├─ 補正力を計算
│  └─ FR/RLスタンス脚に適用
└─ システムが2脚でバランスを維持

t > 0.5s
└─ 継続的なバランス制御
   ├─ スイング脚が空中で保持
   ├─ スタンス脚が積極的に安定化
   └─ ベース位置が基準値に調整される
```

---

## 主要アルゴリズム

### 1. 重力補償

```python
mj.mj_inverse(model, data)
gravity_torque = data.qfrc_bias[joints]
control_torque = -gravity_torque + pd_torque
```

**目的**: 重力トルクをキャンセルし、PDコントローラーが動作追従のみに集中できるようにします。

**仕組み**:
- `mj_inverse()`が逆動力学を計算
- `qfrc_bias`に重力＋コリオリ力が含まれる
- それを否定することで最終トルクから重力がキャンセルされる

---

### 2. ベース位置調整

**問題**: 脚を持ち上げると、ロボットが水平方向にドリフトする可能性があります。

**解決策**: ベース（x, y）位置のPD制御
```python
base_error = base_pos_ref - base_pos_current  # [Δx, Δy]
base_force = Kp * base_error - Kd * base_velocity

# 脚の関節に力をマッピング
stance_torque[Thigh] += base_force[0]  # X → ピッチ制御
stance_torque[Ab] += base_force[1]     # Y → ロール制御
```

**効果**: スタンス脚が積極的に押してベースを静止状態に保ちます。

---

### 3. デュアルモード制御

```python
if time < lift_start_time:
    # モード1: すべての脚がホバー姿勢を追従
    all_joints → PD(q_ref)
else:
    # モード2: 分割制御
    swing_joints → PD(lift_pose)
    stance_joints → PD(hover_pose) + base_stabilization
```

**状態機械**:
- **状態0**（t < 0.5s）: 安定化フェーズ
- **状態1**（t ≥ 0.5s）: 2脚バランスフェーズ

---

## 物理パラメータ

### モデル設定

| パラメータ | 値 | 目的 |
|-----------|-------|---------|
| タイムステップ | 0.001s | 高周波制御 |
| 許容誤差 | 1e-4 | ソルバー精度 |
| 反復回数 | 50 | 接触収束 |
| 摩擦係数 | 10.0 | 足の滑り防止 |

### 制御ゲイン

| ゲイン | 値 | 効果 |
|------|-------|--------|
| Kp_joint | 70.0 | 関節剛性 |
| Kd_joint | 2.0 | 関節減衰 |
| Kp_base | 100.0 | ベース位置剛性 |
| Kd_base | 2.0 | ベース速度減衰 |

**チューニングのヒント**:
- Kp_jointを大きく → 関節がより剛性に、追従が速く
- Kp_baseを大きく → 位置補正が強く
- Kd値で振動を防止

---

## 座標系

### 関節位置ベクトル（qpos）
```
インデックス: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17]
            [─────── フリージョイント ───────]  [────── 駆動関節 ──────]
            [x, y, z, qw, qx, qy, qz]           [FL, FR, RL, RR 関節角度]
                                                 [7  ...  17]
```

- インデックス0-6: ベース位置＋四元数（フリージョイント）
- インデックス7-17: 11個の駆動関節角度
- `torque_start_index = 7`でフリージョイントをスキップ

### 制御ベクトル（ctrl）
```
インデックス: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, (11)]
            [FL ──────] [FR ──────] [RL ──────] [RR ───] (パディング)
            [Ab, Th, Ca] [Ab, Th, Ca] [Ab, Th, Ca] [Ab, Th]
```

- 11個の駆動関節
- 12（model.nu）にゼロでパディング

---

## 期待される動作

### フェーズ1: 初期安定化（0.0s - 0.5s）
1. ロボットが出現高さから地面に降下
2. 4本の脚すべてが表面に接触
3. 関節PDが脚をホバー構成に駆動
4. ロボットが準備姿勢で安定化

### フェーズ2: 持ち上げとバランス（0.5s以降）
1. FLとRRの脚が同時に持ち上がる
2. 重量がFRとRL（対角線姿勢）にシフト
3. ベース位置コントローラーが有効化
4. FR/RL脚が転倒を防ぐために積極的に調整
5. ロボットが2脚で無期限にバランスを維持

### 潜在的な問題
- **転倒**: Kp_baseが低すぎるか、スタンス脚が弱い場合
- **振動**: Kd_joint/Kd_baseが低すぎる場合
- **ドリフト**: 摩擦が低すぎるか、ベース制御が効果的でない場合
- **不安定**: lift_start_timeが早すぎる場合（未安定）

---

## コード構成の利点

### モジュール性
- 各クラスが単一の責任を持つ
- コントローラーや設定の交換が容易
- コンポーネントを独立してテスト可能

### 保守性
- データクラスでパラメータを明確にグループ化
- 型ヒントによる自己文書化
- 設定変更がロジックに影響しない

### 拡張性
- `PDController`をサブクラス化して新しいコントローラーを追加
- `RobotGeometry`を更新してロボットを変更
- `SimulationConfig`を調整して動作を修正

---

## 使用方法

### シミュレーションの実行
```bash
python twolegbalance2.py
```

### パラメータのカスタマイズ
```python
# 例: より速い持ち上げ、より高いゲイン
sim_config = SimulationConfig(
    lift_start_time=0.3,      # より早く持ち上げ
    lift_thigh_angle=1.2      # より高く持ち上げ
)

control_config = ControlConfig(
    kp_joint=100.0,           # より剛性の高い関節
    kp_base=150.0             # より強い安定化
)
```

---

## まとめ

`twolegbalance2.py`は高度なロボット制御の概念を実証します：
- **重力補償**による効率的な制御
- **デュアルモード状態機械**による段階的動作
- **PD制御**による位置追従と安定化
- **ベース調整**によるバランス維持
- **オブジェクト指向設計**によるクリーンなアーキテクチャ

このシミュレーションは、四脚ロボットが協調的な関節制御と積極的なベース安定化によって、対角線上の2脚で静的バランスを達成する方法を示しています。
