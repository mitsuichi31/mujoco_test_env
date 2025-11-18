import mujoco
import os

# モデルを作成（シンプルなXML文字列から）
xml_string = """
<mujoco>
  <worldbody>
    <light pos="0 0 1"/>
    <geom name="floor" type="plane" size="0 0 0.1" rgba=".9 0 0 1"/>
    <body name="box" pos="0 0 0.5">
      <joint type="free"/>
      <geom name="box_geom" type="box" size=".1 .1 .1" rgba="0 .9 0 1"/>
    </body>
  </worldbody>
</mujoco>
"""

try:
    # MuJoCoモデルとデータの作成
    model = mujoco.MjModel.from_xml_string(xml_string)
    data = mujoco.MjData(model)

    # シミュレーションを数ステップ実行
    print("Running simulation for 100 steps...")
    for _ in range(100):
        mujoco.mj_step(model, data)

    # 実行後の位置の確認（例として）
    print(f"Simulation successful! Box position (x, y, z): {data.qpos[0:3]}")

except Exception as e:
    print(f"An error occurred: {e}")
    