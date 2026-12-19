# IKBaseControl

Unitree G1 EDU 29DoF で、机上の箱を左手の上面吸着で持ち上げ、頭部 RealSense に4側面を見せて OCR し、元に戻すシーケンス。IK のみで動かす。仕様は `openspec/changes/add-ik-box-inspection-sequence/`。

| 層 | 役割 |
|---|---|
| `robot_io` | `rt/lowstate` の受信と `rt/arm_sdk` への指令（左腕7軸と腰ピッチ） |
| `perception` | カメラ画像から箱と机を認識する |
| `controller` | FK/IK、関節目標の計算 |
| `runtime` | 工程の進行、設定（`config/sequence.yaml`）、CLI |

## 使い方

工程は `posture → detect → approach → grasp → lift → present → inspect → ocr → return`。手前の工程から順に、IK を確認してから実機で動かす。

```bash
python -m runtime.run_g1 --check-ik --offline --until posture   # DDS につながず、立ち姿勢の記録で確認
python -m runtime.run_g1 --check-ik --until posture             # 実機の状態を読むだけ（指令しない）
python -m runtime.run_g1 --until posture                        # 実機で腰を曲げて保持
python -m runtime.run_g1 --check-ik --until detect              # 腰は動かさず、箱の認識だけ（ROS 2 環境で）
python -m runtime.run_g1 --until detect                         # 腰を曲げてから箱を認識
```

detect は ROS 2 のカメラ画像と tf を使う。`config/sequence.yaml` の `camera` の topic 名と、`tf` のフレーム名を現場に合わせる。tf が使えないときは `tf.source: urdf` にすると、URDF と `rt/lowstate` の腰角度から計算する。

### 工程ごとのスクリプト

各工程を単独で動かすスクリプトが `scripts/` にある（`run_g1 --only <stage>` と同じ）。どれも `--check-ik`（動かさずに確認）を付けられる。

| スクリプト | 工程 | 指令 |
|---|---|---|
| `scripts/1_posture.py` | 腰を 5° から 1°/s でゆっくり曲げながら箱の検出アルゴリズムを回し、検出が動いたところで止める（上限 10°。IMU でバランスが崩れたら 1° 戻して止める） | あり |
| `scripts/2_detect.py` | 箱を認識し、`runs/latest/detect.json` に保存 | なし |
| `scripts/3_approach.py` | 箱の上面の法線の方向からパッドを下ろす。最短の経路から、箱と机（AprilTag から求めた範囲）を避けるように曲げる。候補は並列に解く（posture と detect をこの実行でしてから。保存した古い detect の結果では動かない） | あり |
| `scripts/4_grasp.py` | 吸着 ON、5 秒待つ（approach がまだなら先に動かす） | あり |
| `scripts/5_lift.py` | 5 cm 持上げ、吸着の成否を判定、失敗ならやり直す | あり |
| `scripts/6_present.py` | 箱を傾けて側面をカメラに正対させる（面まで約 0.20 m） | あり |
| `scripts/7_inspect.py` | スピンドルを 90° ずつ送り、4側面を撮る（`runs/<日時>/face_*.png`） | あり |
| `scripts/8_ocr.py` | 撮った面を OCR し、`runs/<日時>/result.json` に書く（読めない面は理由付きで failed） | なし |
| `scripts/9_return.py` | スピンドルを元の向きに戻し、箱を元の位置に下ろして吸着を OFF、approach の経路を逆にたどって開始姿勢へ | あり |

### ダミーの箱で試す（箱を置かない実機試験）

`scripts/test_dummy_grasp.py` は、箱を置かずに、`config/sequence.yaml` の `dummy_box`（pelvis 座標の仮想の箱）をつかみにいく。腰を `waist.pitch_deg` まで曲げ（検出は待たない）、ダミーの箱の上面へ approach、吸着 ON、持上げまで実際と同じに動き、持上げの判定は「箱が手と一緒に動いた」とみなす。最後は Enter で置く高さへ下ろし、吸着 OFF、approach の経路を逆にたどって戻る。机はダミーの箱の底面にあるとみなすので、実際の机の上で試すときは底面の高さを机の面に合わせる。

```bash
python scripts/test_dummy_grasp.py --check-ik --offline   # IK と干渉だけ確認
python scripts/test_dummy_grasp.py                        # 実機: posture → approach → grasp → lift → 戻す
python scripts/test_dummy_grasp.py --until return         # 提示・4面の撮影・返却まで（OCR は箱がないので failed になる）
```

どの工程のスクリプトにも `--dummy-box` を付けられる（`run_g1 --dummy-box`）。

箱を持ったまま工程が終わったとき、または途中で止まったとき（例: 持ち上げた後に箱が見えない）は、Enter で箱を元の高さに下ろして吸着を OFF にし、approach の経路を逆にたどってから、arm_sdk を手放す。下ろせないときや Ctrl-C のときは、箱を落とさないよう吸着を ON のまま終わる。

腕の経路は1本の軌道として（点ごとに止まらずに）たどる。重い計画（approach の経路と干渉の確認、提示の IK）は別プロセスで解く（同じプロセスで解くと `rt/lowstate` の受信が止まり、ブリッジが止まるため）。approach の計画は 4 コアで 10〜20 秒ほどかかる（コア数 − 1 のプロセスで候補を並列に解く）。

前の工程の結果は `runs/latest/` から読む。指令しない工程は `rt/arm_sdk` に触れないので、`1_posture.py` が腰を保持している間に、別の端末で `2_detect.py` を動かせる。

`--until` の工程まで動かすと、姿勢を保持したまま止まる。Enter で `arm_sdk` を徐々に手放す。外部の非常停止を手元に置いて実行すること。

## ROS 2（Foxy）のパッケージとして動かす

このリポジトリは ament_python のパッケージ `ik_base_control` でもある。シーケンスを1つのノード（`sequence_node`）から動かす。ロボットへの指令と状態の受信は、これまでどおり unitree_sdk2py の DDS（`rt/arm_sdk`、`rt/lowstate`）で行い、カメラと tf の購読をこのノードに付ける。

```bash
cd ~/ros2_ws/src && git clone -b ros2-foxy git@github.com:R1-development-team/IKBaseControl.git
cd ~/ros2_ws && rosdep install --from-paths src -y --ignore-src
pip3 install unitree_sdk2py           # rosdep にないので pip で（実機の環境に入っていればよい）
colcon build --symlink-install --packages-select ik_base_control && source install/setup.bash

ros2 launch ik_base_control sequence.launch.py                          # 起動して command を待つ
ros2 launch ik_base_control sequence.launch.py run:="until approach"     # 起動してすぐ動かす
ros2 launch ik_base_control sequence.launch.py dummy_box:=true run:="until lift"
```

| 名前 | 型 | 役割 |
|---|---|---|
| `/ik_base_control/command` | std_msgs/String（購読） | 動かす工程。`until approach`、`only lift`、`check until return`、`until lift dummy`（`check` = `--check-ik`、`offline` = `--offline`、`dummy` = `--dummy-box`） |
| `/ik_base_control/status` | std_msgs/String（配信） | JSON。`state` は idle / running / waiting / done / failed。waiting のとき `prompt` に確認の文 |
| `/ik_base_control/continue` | std_srvs/Trigger | 確認に「はい」（CLI の Enter） |
| `/ik_base_control/cancel` | std_srvs/Trigger | 確認に「いいえ」（CLI の Ctrl-C。開始前なら中止、箱を持って止まったときは吸着したまま止める） |

```bash
ros2 topic pub --once /ik_base_control/command std_msgs/String "data: 'until approach'"
ros2 topic echo /ik_base_control/status
ros2 service call /ik_base_control/continue std_srvs/srv/Trigger   # 非常停止を手元に置いてから
```

CLI も `ros2 run ik_base_control run_g1 --until approach` で使える（引数は `python -m runtime.run_g1` と同じ）。
設定とアセットは、`--symlink-install` ならリポジトリの中、そうでなければ `share/ik_base_control` を使う。実行結果は `--symlink-install` ならリポジトリの `runs/`、そうでなければ `~/.ros/ik_base_control/runs/`（環境変数 `IKBC_RUNS_DIR` で変えられる）。

## 試験

```bash
python3.8 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python -m pytest -q tests
```
