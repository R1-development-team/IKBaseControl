"""荷札貼りの簡易シミュレータ（運動学だけ。物理は扱わない）。

  python -m runtime.run_label --sim --until label_attach --box-class A

- 物体: 机、台、荷札の山（60 × 90 mm の厚紙と、裏の中央の面ファスナー）、箱（上面中央に面ファスナー）、右手の押し板（config/labeling.yaml の sim）
- 吸着はルールで扱う（sim/scene.py）
- 頭部カメラの RGB と depth は、物体の直方体に光線を当てて描く（sim/camera.py）
- rt/lowstate と rt/arm_sdk の代わりに、関節を目標へ速度上限つきで動かす（sim/bridge.py）。脚とバランスは扱わない（固定基部）
"""
