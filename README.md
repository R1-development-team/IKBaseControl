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
| `scripts/1_posture.py` | 腰を曲げる | あり |
| `scripts/2_detect.py` | 箱を認識し、`runs/latest/detect.json` に保存 | なし |
| `scripts/3_approach.py` | 箱の上面へパッドを下ろす（detect の結果を読む。腰が曲がっていなければ先に曲げる） | あり |
| `scripts/4_grasp.py` | 吸着 ON、5 秒待つ（approach がまだなら先に動かす） | あり |
| `scripts/5_lift.py` | 5 cm 持上げ、吸着の成否を判定、失敗ならやり直す | あり |
| `scripts/6_present.py` | 箱を傾けて側面をカメラに正対させる（面まで約 0.20 m） | あり |
| `scripts/7_inspect.py` 〜 `9_return.py` | 以降の工程（未実装のものは「未実装」と出る） | — |

箱を持ったまま工程が終わったときは、Enter で箱を元の高さに下ろして吸着を OFF にしてから、arm_sdk を手放す。

前の工程の結果は `runs/latest/` から読む。指令しない工程は `rt/arm_sdk` に触れないので、`1_posture.py` が腰を保持している間に、別の端末で `2_detect.py` を動かせる。

`--until` の工程まで動かすと、姿勢を保持したまま止まる。Enter で `arm_sdk` を徐々に手放す。外部の非常停止を手元に置いて実行すること。

## 試験

```bash
python3.8 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python -m pytest -q tests
```
