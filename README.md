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

腕の経路は1本の軌道として（点ごとに止まらずに）たどる。重い計画（approach の経路と干渉の確認、提示の IK）は別プロセスで解く（同じプロセスで解くと `rt/lowstate` の受信が止まり、ブリッジが止まるため）。approach の計画は 4 コアで 15〜30 秒ほどかかる（自分の体を障害物に加えたため）（コア数 − 1 のプロセスで候補を並列に解く）。

前の工程の結果は `runs/latest/` から読む。指令しない工程は `rt/arm_sdk` に触れないので、`1_posture.py` が腰を保持している間に、別の端末で `2_detect.py` を動かせる。

`--until` の工程まで動かすと、姿勢を保持したまま止まる。Enter で `arm_sdk` を徐々に手放す。外部の非常停止を手元に置いて実行すること。

## 荷札貼りのシーケンス（右手）

箱検査で置いた箱に、右手の荷札ハンドで荷札を1枚取って貼る。入口は `runtime/run_label.py`、設定は `config/labeling.yaml`、設計は [openspec/changes/add-right-hand-labeling-sequence](openspec/changes/add-right-hand-labeling-sequence/)。右手の CAD は [g1_hand_assembly](https://github.com/R1-development-team/g1_hand_assembly) の `Source/SC064/Ejector_B (1).scasm`（ゲル面とマーカーの位置をここから取った）。

工程は `posture` → `label_detect` → `label_take` → `box_detect` → `label_attach`。posture は箱検査と同じもの。どの工程も単独で動かせ、前の工程の結果は `runs/latest/<工程>.json` に torso と pelvis の両方の座標で保存される（単独で動かすときは、いまの tf で torso 座標に直す）。

```bash
python -m runtime.run_label --check-ik --offline --until label_attach   # 実機なしで IK・干渉・画角を確認
python -m runtime.run_label --until label_attach --box-class A         # 最初から最後まで
python scripts/labeling/3_label_take.py                # label_take だけ（scripts/labeling/1_posture.py 〜 5_label_attach.py）
python scripts/labeling/3_label_take.py --check-ik     # 動かさずに確認
python scripts/labeling/check_reach.py                 # 腰 5, 7.5, 10° の、届く範囲と画角の地図
python scripts/measure_pelvis_height.py                # 立った姿勢の pelvis の高さと机の pelvis z（読むだけ）
python -m runtime.run_label --sim --until label_attach --box-class A   # 簡易シミュレータで一本通す
```

- 取る・貼るは同じ動き: ゲル面を面（山の上面、箱の上面）の `standoff_m`（5 mm）上へ IK で水平に合わせ、そこから垂直に `stroke_m`（8 mm）下ろして押し当て、持ち上げる。荷札や面ファスナーの厚さは数えない。
- 荷札は 60 × 90 mm、厚さ 1 mm の厚紙で、裏の中央に直径 2 cm くらい、厚さ 3 mm の面ファスナーが貼ってある。山では印刷面が上で面ファスナーが下。
- `--sim` は運動学だけの簡易シミュレータ（`sim/`）。工程のコードはそのまま通し、頭部カメラの RGB と depth を合成して山を検出する。吸着はルールで扱う（ゲル面が最上段に 1 mm 入れば付く、荷札の面ファスナーが箱の面ファスナーに 1 mm 入れば移る。傾き 5° と中心のずれ 10 mm まで）。posture は検出を待たず、箱の姿勢は真値、マーカーの補正はしない。結果は `runs/sim-<時刻>/`（画像と、取った・貼ったときのずれ・押し込みの量）。
- 箱検査の `ocr` は、撮った順の面の名前 `side_order` と、面ごとのラベルの文字の配列 `labels_by_side`（ラベルのない面は `[]`、読めなかった面は `null`）を `runs/latest/ocr.json` に保存する。荷札貼りは起動時にこれを読んで `result.json` に記録する（判定にはまだ使わない）。
- 箱の判定はスタブ（`--box-class`、なければ `box_class.stub`。既定の `random` なら A、B、C、除外からランダム）。`excluded` なら、`rt/arm_sdk` も右手のシリアルも開かずに終わる。
- 指令する工程は、腰が曲がっていなければ先に `posture` を行う。途中で止めたときは、Enter で通った経路を逆にたどって右手を開始姿勢へ戻す。
- 要所ごとに頭部カメラの画像を `runs/<時刻>/<箱の判定>_<時点>_<i>.png` に `capture.frames` 枚保存する。
- 荷札の山と箱は、右手が自分の体に当たらずに届き、頭部カメラに写る範囲に置く。山の位置は決め打ちせず、検出した位置へ右手を伸ばす。腰は posture で 5〜10° のどこかに止まるので、両方で満たす範囲は次のとおり（pelvis 座標。x は前、y は左。机は床から 72 cm、pelvis z −0.07 m と仮定）。

  | 置く物 | 置いてよい範囲 |
  | --- | --- |
  | 荷札の山（高さ 10 cm 前後の台に載せる。長辺を前向き） | x 0.28〜0.36 m では y +0.08〜−0.12 m、x 0.42 m では y 0〜−0.16 m、x 0.44 m では y −0.04〜−0.20 m。山の間隔は 8 cm 以上 |
  | 箱（机の上） | 上面中央が x 0.26〜0.40 m、y +0.08〜−0.16 m。台に重ねない（台は山の外形を 3 cm 広げた板とみなす） |

  オフラインの確認（`--check-ik --offline`）は、山を右奥 (x 0.44; y −0.04, −0.12, −0.20)、箱を左手前 (0.28, 0.08) に置いた配置で行う。箱は台に重ねず（台は x 0.365 から）、山 A から y で 12 cm 以上離す（近いと山 A を押すときに前腕が箱に当たる）。箱を左に置きすぎると、右手が胸の前を横切って肘が胴体に近づく。

  机に平置きすると、手前は画像の下に外れ、奥は手が届かず、3つの山が並ばない。台や机の高さが変わったら `scripts/labeling/check_reach.py --height <机から山の上面まで>` で確かめ直す。label_detect は、検出した山ごとに右手が届くかを表示する。
- 自己干渉: 腕・手・持った物（箱、荷札）が、胴体・頭、骨盤・脚、もう一方の腕に `self_collision.clearance_m`（1 cm）より近づかないように、箱検査と荷札のすべての経路を計画し（体の点は `assets/g1/body_points.npz`。URDF のメッシュから `scripts/build_body_points.py` で作る）、指令の直前（腕の経路、腰ピッチの曲げ）にも全身で確かめて止める。脚は立ち姿勢の目安で固めて数える。
- 実機で決める値は、`config/labeling.yaml` で「実測」「現場で設定」と書かれている項目（机の pelvis z、ROI、`stroke_m`、`hold_s` など）。

## 試験

```bash
python3.8 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python -m pytest -q tests            # 荷札貼りの時間のかかる確認も含む
.venv/bin/python -m pytest -q -m "not slow" tests
```
