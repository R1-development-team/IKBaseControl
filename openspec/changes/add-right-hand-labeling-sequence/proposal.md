## Why

IKBaseControl の main は、左手の吸盤で箱を持ち上げ、4側面を頭部カメラで確認して、元の位置に置くところまでを扱う。次の工程は、確認の結果で決まった荷札を右手の荷札ハンド（Ejector B）で取り、置いた箱の上面に貼ることである。荷札貼りのシーケンスを、IKBaseControl の既存のモジュール（posture、clearance、path_opt、検出、tf、別プロセスの計画、結果の保存）をそのまま使って、このリポジトリに作る。右手の CAD は g1_hand_assembly（https://github.com/R1-development-team/g1_hand_assembly）にあり、ここでは値を参照するだけにする。

## What Changes

- 既存の4層（controller / robot_io / perception / runtime）に、荷札貼りのモジュールを足す。共通のモジュールへの変更は追加だけにとどめ、main の箱検査シーケンス（`runtime/run_g1.py`）の動作は変えない。
- 右腕を IK で動かせるようにする。`rt/arm_sdk` で右腕7軸を指令し、腰ピッチは初期姿勢の角度、左腕は計測値で保つ。IK は torso 座標で、右手の荷札ハンドの作業点 `H`（押し板のゲル面の中央）までの位置と姿勢を解く。
- シーケンス（一本道）:
  1. IKBaseControl main と同じ posture で腰ピッチを前に曲げる（5° から箱の検出が続くまで、上限 10°。荷札と箱を頭部カメラの画角に入れるため）
  2. 右手付近の台（高さ 10 cm 前後、形は既知としない）に載せた 60 × 90 mm の荷札の山3つを、画像の ROI の中で検出し、それぞれの荷札座標（上面中央、鉛直上向きの +z、長辺の方向）を torso 座標で求める
  3. 箱検査の OCR（box_picking_R1 由来、`runtime/ocr.py`）の結果を、撮った順の4面ごとのラベルの文字の配列として読み、記録する。箱の判定（当面はスタブで、A、B、C、除外からランダム）で取る山を選ぶ。山は A・B・C の3種類で、箱 A には A の山、箱 B には B の山、箱 C には C の山の札を貼る（並びは左から A、B、C。設定で変えられる）。除外ならこのシーケンスに進まない
  4. 右手のゲル面を、選んだ山の上面の 5 mm 上（`take.standoff_m`）へ IK で水平に動かす。右手に付けた ArUco マーカー（ID7、ID10）を頭部カメラで測り、手首の関節角からの FK と比べて手の姿勢のずれを補正する（任意）
  5. そこから垂直に 8 mm（`take.stroke_m`）下ろして平行に押し当て、鉛直上向きに持ち上げて荷札を取る（押し板のトリモチ面に最上段の1枚が付く。傾きは 5° まで許す）
  6. 置いた箱を認識し直し、ゲル面を上面中央の 5 mm 上（`attach.standoff_m`）へ IK で動かす。同じくマーカーで補正する
  7. そこから垂直に 8 mm（`attach.stroke_m`）下ろして面ファスナーを合わせ、鉛直上向きに手を動かして荷札を手から離す
  8. 右手を開始姿勢へ戻す
- 工程ごとに打ち切れるようにし（`--until <stage>`）、各工程の IK が解けるかだけを事前に確認できる（`--check-ik`）。工程は `posture`、`label_detect`、`label_take`、`box_detect`、`label_attach`。

## Non-goals

- 実際の箱の判定（ラベルの読取り結果から A/B/C/除外を決めること）。今回はスタブで、ランダム、または指定・設定の値を返す（OCR の配列は記録だけする）
- 荷札ハンドのカムによる押し出し（`PRESS`、`EJECT`）。今回は押し付けと持上げだけで取り、貼る
- 荷札を1枚だけ取れたか、貼れたかの自動判定。撮った画像を残すだけにする
- 荷札の山の補充、山の高さの管理、歩行、左手の動作
- 貼ったあとの仕分け（箱を A/B/C の仕分け先や除外先へ運ぶこと）。このブランチでは行わず、箱は貼った場所に置いたままにする

## Capabilities

### New Capabilities

- `right-hand-labeling`: 腰の初期姿勢、荷札の山の検出と選択、右手のマーカーで水平に合わせた荷札の取得、置いた箱の上面への貼付と離脱までの一本のシーケンス

### Modified Capabilities

なし（箱検査シーケンスの仕様は変えない）

## Impact

- 新規: `controller/right_ik.py`・`label.py`・`right_path.py`、`perception/label_stacks.py`・`hand_marker.py`、`robot_io/labeler_hand.py`、`runtime/run_label.py`・`label_detect.py`・`label_take.py`・`box_detect.py`・`label_attach.py`・`motion.py`・`plans.py`・`world.py`・`box_class.py`・`label_config.py`、`config/labeling.yaml`、`scripts/labeling/`、`scripts/measure_pelvis_height.py`
- 共通のモジュールへの追加（既存の動作は変えない）: `robot_io/g1_upper.py`・`g1_bridge.py`（右腕の指令。`right_bounds` を渡したときだけ）、`robot_io/hand_link.py`（右手のファーム v1 と v2 を識別し、版を `Identity.version` に入れる）、`runtime/config.py`（`from_raw` に分ける）、`runtime/results.py`（`run_dir`、`save_result`）、`runtime/offload.py`（荷札貼りの準備）
- そのまま使うもの: `runtime/posture.py`、`controller/clearance.py`・`path_opt.py`・`g1_kinematics.py`・`waist.py`・`box_frame.py`、`perception/` の箱と机の検出、`runtime/frames.py`・`ros_camera.py`・`trajectory.py`（`profile`、`sampler`）、G1 の URDF
- 参照する CAD: g1_hand_assembly `Source/SC064/Ejector_B (1).scasm`（ゲル面の位置、マーカーの位置）
- 右手 ESP32（labeler_hand_esp32 v2）は識別と `HOME`（カム 45°）にだけ使う
- 実機での出力: `rt/arm_sdk`（右腕7軸と腰ピッチ）、右手 ESP32 のシリアル
