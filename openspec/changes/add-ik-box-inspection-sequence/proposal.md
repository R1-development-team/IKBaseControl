## Why

box_picking_R1 は ACT と多数の検証を前提に作られており、実機で一本のシーケンスを最初から最後まで通すには規模が大きい。そこで、IK だけで動く最小のシーケンスを IKBaseControl に作り直す。G1 の手元は頭部 RealSense から見えにくいので、腰を少し前に曲げて画角を確保してから作業する。

## What Changes

- box_picking_R1 と同じ4層（controller / robot_io / perception / runtime）の新しいパッケージ構成を IKBaseControl に作る。必要なモジュールは box_picking_R1 からコピーし、実行時には box_picking_R1 に依存しない。
- 初期姿勢では `rt/arm_sdk` で `waist_pitch_joint` を YAML に定義した角度（5〜10°）まで前に曲げ、その姿勢を作業中ずっと保つ。
- perception は sumborwonpob さんの実装を引き継ぐ。
  - 箱: `cuboid_tracker.py` / `camera_tracker.py`（203bceb、901bac8 の 125 mm 制約、393b70b）
  - 机: `desk.py`（076a4ab、AprilTag 16h5 を `cv2.aruco` で検出し、机の平面と法線を推定する）
- シーケンス（一本道）:
  1. 腰を曲げた初期姿勢をとる
  2. RGB と depth を使って箱を3次元で認識する
  3. 箱の上面に向けて、IK で左手の吸着グリッパーを移動する
  4. IK のゴールに着いたら吸着を ON にし、5 秒待ってから持ち上げる。箱が手と一緒に動かなければ吸着失敗とみなし、もう一度アプローチする
  5. 5 cm 持ち上げられたら、IK で箱を傾けて側面を頭部カメラに正対させ、面まで約 20 cm の位置へ運ぶ
  6. 手先のスピンドルモーターで 90° ずつ回し、止まるたびに側面を撮る（4面）
  7. 各面を OCR する。失敗した面は記録して次の面へ進む
  8. 4面撮り終えたら、箱を元の位置に戻す
- 段階的に試験する。実行は工程ごとに打ち切れるようにし（`--until <stage>`）、各工程の IK が解けるかだけを事前に確認する（`--check-ik`）。

## Non-goals

- ACT による動作生成、学習データの収集
- 歩行、右手の動作、机の間の搬送、登録リストとの照合（箱の特定）
- Isaac Sim 上での実行（後で robot_io にアダプターを足せる形にはしておく）

## Capabilities

### New Capabilities

- `ik-box-inspection`: 腰の初期姿勢、箱の3次元認識、IK での上面吸着とリトライ、提示、4側面の撮影と OCR、元の位置への返却までの一本のシーケンス

### Modified Capabilities

なし（新規リポジトリ）

## Impact

- 新規: `controller/`、`robot_io/`、`perception/`、`runtime/`、`config/sequence.yaml`
- box_picking_R1 からコピーするもの: `robot_io/g1_arm.py`・`g1_bridge.py`・`suction_hand.py`・`spindle_encoder.py` とその依存、`controller/top_ik.py`・`kinematics.py`・`spindle.py`、`r1_perception/cuboid_tracker.py`・`camera_tracker.py`・`desk.py`・`side_ocr.py` とその依存、G1 の URDF
- 実機での出力: `rt/arm_sdk`（左腕7軸と腰ピッチ）、左手 ESP32 のシリアル（ポンプ、スピンドル）
