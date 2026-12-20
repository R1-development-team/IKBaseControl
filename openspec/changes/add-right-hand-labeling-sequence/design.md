## Context

- 機体は G1 EDU 29DoF（固定基部）。左手に NIDEC V2 の単吸盤、右手に荷札ハンド Ejector B（STS3032 1台と偏心カム、押し板。押し板の下面に 8 mm 角のゲル 4 枚）がある。CAD は g1_hand_assembly の `Source/SC064/Ejector_B (1).scasm`。運動学は IKBaseControl の URDF（`G1_EDU_29DOF_NIDEC_V2_Ejector_B.urdf`）を使う。URDF の工具は CAD より手首からカムまでが 45 mm 短い古い版だが、ユーザーの判断でこのまま進める（Open Questions）。右手は ESP32（labeler_hand_esp32 v2）のシリアルでつながる。頭部には RealSense（RGB と、RGB に位置合わせした depth）がある。
- IKBaseControl main は、腰を曲げた姿勢で、左手で箱を持ち上げ、4側面を確認して元の位置に置き、左腕を開始姿勢に戻すところまで動く。右腕は計測値で固定している。荷札貼りは同じリポジトリの別の入口（`runtime/run_label.py`）にする。
- 荷札は 60 × 90 mm、厚さ 1 mm の厚紙で、裏の中央に直径 2 cm くらい、厚さ 3 mm の面ファスナーが貼ってある。山では印刷面が上、面ファスナーが下で、1枚の高さは 4 mm。箱（125 mm 角）の上面中央にも面ファスナーがある。荷札の山は、右手付近の台に3つ並べてある。
- 荷札ハンドの押し板の面はトリモチ材で、荷札の山に平行に押し当てると最上段の1枚だけが粘着で付く。付いた荷札を箱の上面に押し当てると、荷札と箱の面ファスナーの保持力がトリモチに勝ち、荷札はハンドから外れる（ユーザーの実機での確認）。押し当ての傾きは 5° 程度まで許す。カムでの押し出し（`PRESS`）は使わない。

## Goals / Non-Goals

**Goals**
- 箱の判定（スタブで A/B/C/除外）を受けて、対応する荷札を右手で取り、置いた箱の上面に貼り、手を戻すまでが実機で一本で動くこと。
- 各工程を単独で打ち切り・確認できること。

**Non-Goals**
- 実際の箱の判定（今回はスタブ）、荷札の取得・貼付の自動判定、カムでの押し出し（`PRESS`）。
- 貼ったあとの仕分け（仕分け先・除外先への配置）。このブランチでは行わない。

## Decisions

### 1. 層の役割（既存の4層に足す）

| 層 | 役割 | 主なモジュール |
|---|---|---|
| `robot_io` | 機体と右手の入出力。指令の送信、状態の受信、最小限の制限 | `g1_upper.py`・`g1_bridge.py`（右腕の指令を追加）、`hand_link.py`（v2 の識別を追加）、`labeler_hand.py`（新規） |
| `perception` | 画像から荷札の山、箱、机、右手のマーカーの観測を作る | `label_stacks.py`（新規）、`hand_marker.py`（新規）、`cuboid_tracker.py`、`camera_tracker.py`、`desk.py`、`box_model.py` |
| `controller` | 目標を関節目標に変換する | `g1_kinematics.py`、`kinematics.py`、`right_ik.py`（新規、`top_ik.py` を元に一般化）、`right_path.py`（新規、`path_opt.py` で開始姿勢から待機位置への経路）、`clearance.py`、`box_frame.py`、`waist.py`、`label.py`（新規。予備位置・押し付け・持上げの目標） |
| `runtime` | 工程の進行、記録、YAML、CLI | `run_label.py`・`label_detect.py`・`label_take.py`・`box_detect.py`・`label_attach.py`・`motion.py`（右腕の軌道）・`plans.py`・`world.py`・`label_config.py`（新規）、`posture.py`、`trajectory.py`、`offload.py`、`frames.py`、`ros_camera.py`、`config.py`、`results.py` |

共通のモジュールへの変更は追加だけにし、main の箱検査シーケンスの動作は変えない。右腕の軌道は `trajectory.py` の `profile` と `sampler` を使って `motion.py` に置く。

### 2. 腰の初期姿勢と座標系

- main の posture（`runtime/posture.py`）をそのまま使う。`waist.pitch_deg`（5°）から箱の検出を回しながら `waist.max_pitch_deg`（10°）までゆっくり曲げ、検出が続いたところで止める。IMU でバランスを見て、崩れたら戻して止める。範囲 5〜10° 以外は拒否する（10° はバランスを崩しすぎない上限）。止まる角度は 5〜10° のどこかなので、置き場所は両端で確かめる。
- IK は torso 座標で解く。カメラの観測は tf の `torso_link ← head_optical` で、鉛直は `torso_link ← pelvis` で pelvis の +z を直したもの（以下 `UP`）で扱う。
- 左右はロボットから見た向き。torso の +y が左。

### 3. 右手の作業点 `H` と右腕の IK

- `H` は、カム 45°（保持）での押し板の**ゲル面の中央**。+x が荷札の幅 60 mm、+y が長さ 90 mm（前腕の方向 = `right_ejector_tcp` の +x）、+z が手の上側、押し付けは −z。荷札の厚さは数えない（押し当ては面から standoff 上で IK、そこから stroke だけ下ろすので、厚さの誤差は押し込みに吸収される。§6、§8）。
- URDF の `right_ejector_tcp`（押し板の下面中央）から `H` への変換 `T_tcp_H` は、CAD から z まわり −90°、z −0.745 mm（押し板の下面からゲル面まで）、xy は 0（ゲル 4 枚の中心は TCP の真下）。`hand.T_tcp_H` が null ならこの値を使う。
- `right_ik.py`: `top_ik.py` の最小二乗の IK を右腕の鎖（`torso_link` → `right_ejector_tcp`）に一般化し、`H` の位置、`H` の z 軸と `UP` の角度、`H` の y 軸と目標の長辺の角度を残差にする。関節の可動範囲は URDF から取る。初期値は前の点の解（経路の点を順に解き、解の枝をつなぐ）。
- 判定は、目標（マーカーで補正したときは補正後の目標）に対する `ik.max_residual_m`（既定 5 mm）、`ik.max_tilt_deg`（既定 5°。押し当ての許容角度）、`ik.max_yaw_deg`（既定 5°）。補正後の目標は `E` の回転の分だけ鉛直から傾いているので、鉛直との角度では判定しない。
- **届く範囲**: 押し出しの向きは `right_wrist_yaw_link` の −z で、TCP は手首より 0.132 m 前・0.039 m 下にある。手を水平にすると前腕もほぼ水平になるので、届く高さに下限がある。
  - 荷札の山は、机の上の高さ 10 cm 前後の台に載せる。台の形や高さは既知のデータとして持たない。実行時は山の上面を ROI の中で検出し、depth から3次元座標を求めて、そこへ右腕を伸ばす（§4）。機体は純正のコントローラーで脚で床に立ち、`rt/arm_sdk` は脚に触れない。机の面は床から 0.72 m。
  - 机の pelvis z は、立った姿勢の脚の関節角から求める（`scripts/measure_pelvis_height.py`）。脚を伸ばしきったときの足裏は pelvis の 0.792 m 下なので机は pelvis z −0.072 m、膝が曲がるほど机は相対的に高くなる。実測するまでは −0.07 m を仮の値（`labels.desk_z_pelvis_m`）とし、実行時は box_detect で見た机の AprilTag の高さを使う。山の周りの面は台の上面かもしれないので、机の高さには使わない。以前の「机は約 −0.16 m」は IKBaseControl のダミーの箱の値で、実測ではない。
  - 腰は 5〜10°（§2）。posture はこの間のどこで止まるか分からないので、置き場所は両端で確かめる。腰 5° と 10° の両方で、水平の右手が届き（押し当ての許容 5°）、山の4隅が画像に入る範囲は、`scripts/labeling/check_reach.py` で次のとおり（机は pelvis z −0.07 m と仮定、荷札の長辺は前向き）。
    - 台なし（机に平置き）: x 0.30〜0.32 m、左右の幅は最大 0.12 m。3つの山（幅 60 mm）は並ばない。手前は画像の下に外れ、奥は手が届かない。
    - 台 3 cm: x 0.30〜0.38 m、左右の幅は最大 0.22 m。台 6〜9 cm: x 0.28〜0.40 m、y おおむね +0.08〜−0.16 m。台 12 cm: x 0.26〜0.40 m、y おおむね +0.08〜−0.14 m。
    - 箱の上面（机 + 0.125 m）: x 0.24〜0.38 m、y −0.08〜+0.12 m（x 0.24〜0.30 では +0.16 m まで）。
  - 長辺（前腕の方向）が torso の x 軸からおよそ 0〜45° のときに解けるので、`labels.preferred_yaw_deg` はこの範囲にする。
  - 山の位置は決め打ちしない。山は、右手が届いて画角に入る範囲（置いてよい範囲）のどこかに置かれ、実行時は検出した位置を使う。置いてよい範囲は `scripts/labeling/check_reach.py` の地図で、腰 5° と 10° の両方で満たすところとして求め、README に書く（tasks 1.6）。`labels.workspace` と `attach.box_region` は `--check-ik --offline` で仮定する代表の置き場所。
- 指令: `g1_upper.py` を右腕7軸も指令できるようにする。右腕を動かす工程では、腰ピッチを初期姿勢の目標、腰 yaw・roll と左腕を計測値で保持する。経路は `trajectory.py` と同じ台形の速度の1本の軌道（`motion.py` の `follow`）にし、計画は `offload.py` で別プロセスで解く（`rt/lowstate` の途切れを避けるため）。

### 4. 荷札の山の検出（label_detect）

- `labels.roi`（画像の画素の矩形）の中で RGB を二値化し（明るい厚紙と机の差）、輪郭を `minAreaRect` で四角形に当てはめる。腰の角度は作業中は一定なので、画素の ROI で足りる（腰の角度を変えたら ROI も設定し直す）。
- 四角形の4隅を、山の上面の平面へ逆投影し、torso 座標の辺の長さを求める。短辺 60 mm・長辺 90 mm に ±`labels.size_tol_m`（既定 8 mm）で合うものだけを残す。
- 山の上面の高さは、同じ depth どうしの差で求める。四角形の外側 10〜30 mm の帯の depth に机の面を当てはめ、四角形を内側へ 10 mm 縮めた範囲の depth の中央値との差を山の高さとし、0〜`labels.max_stack_m`（既定 0.03 m）に切り詰める（depth と RGB の AprilTag を混ぜると、センサー間のずれが押し込み量と同じ桁の数 mm になるため）。
- 荷札座標: 原点を上面中央、+z を `UP`、+y を長辺の方向とする。長辺の向きは 180° 反転の2通りがあるので、`labels.preferred_yaw_deg`（torso の x 軸から測った右手の自然な向き）に近い方を選ぶ。印刷面は上のまま、手首は回さない。
- 連続 `labels.stable_frames` フレームで3つとも中心の変化が `labels.stable_tol_m` 以内なら採用する。torso の y の大きい順（ロボットから見て左から）に並べ、`labels.stack_order`（既定 `[A, B, C]`）で各山に A・B・C を割り当てる。箱の判定と同じ名前の山を選ぶ。
- 結果は torso と pelvis の両方の座標で `runs/latest/label_detect.json` に保存する（単独で動かすとき、いまの tf で torso 座標に直す）。
- 採用したらすぐ、各山の予備位置と押し付けの下端の IK を解き、右手が届くかを山ごとに表示する（山の位置は決め打ちしないため）。届かない山を選んだときは、label_take で腕を動かす前に停止する。

### 5. マーカーでの水平合わせ

- 右手のカバーに ArUco マーカーが2枚ある（DICT_4X4_50 の ID7 と ID10、20 mm 角、押し板の上で +z 向き）。`marker.T_tcp_marker`（ID ごとの `right_ejector_tcp` ← マーカー）を g1_hand_assembly の CAD から設定に持ち、`T_marker_H = T_tcp_marker⁻¹ · T_tcp_H` とする。見えたマーカーそれぞれから `H` を1つ測る。`marker.T_tcp_marker` が null なら補正しない（補正は任意。押し当ては standoff と stroke で決まるので、FK の誤差が standoff より小さければ補正なしで足りる）。
- 水平の基準は、同じカメラで測った机の AprilTag の平面の法線とする（tf の `UP` を使うと、頭部カメラの取付けの傾きが手の傾きとして現れる）。山の上面と箱の上面は机と平行とみなす。
- 予備位置で腕が止まったら、`marker.frames`（既定 10）フレームの見えたマーカーごとに `cv2.aruco` の姿勢推定（`solvePnP`、IPPE_SQUARE）を行い、`T_torso_H_meas = T_torso_head_optical · T_optical_marker · T_marker_H` を得る。同じ時刻の計測した右腕の関節角（手首3軸を含む）から FK で `T_torso_H_fk` を求め、ずれ `E = T_torso_H_meas · T_torso_H_fk⁻¹` の中央値（並進は成分ごと、回転は回転ベクトルの成分ごと）をとる。
- 補正した目標 `E⁻¹ · T_target` で IK を解き直し（判定は補正後の目標に対して行う。§3）、予備位置へ動き直して測り直す。前回との `E` の変化が回転 `marker.converge_deg`（既定 1°）以内かつ並進 `marker.converge_m`（既定 2 mm）以内で収束とし、`marker.max_iters`（既定 3）回までくり返す。マーカーの姿勢の誤差（1〜3°）を傾きの閾値で判定すると収束しないことがあるため、`E` の変化で判定する。
- `E` はカメラの外部パラメーターの誤差と、関節のオフセットやたわみをまとめたもの。押し付けは予備位置から 8 mm の鉛直の移動なので、収束したときの `E` をそのまま使う（押し付け中は手が荷札の山や箱に近く、マーカーが隠れることがあるため測らない）。
- `--check-ik` と `--offline` では `E` を単位行列とする。

### 6. 荷札を取る（label_take）

- 開始時に右手の ESP32 を識別し（`?` → `ID,R,LABELER,2,...`。v1 のファームは拒否する。main の左手の識別では v1・v2 とも「右手」と見分ける）、干渉のない開始姿勢で `HOME` を送り、`DONE,…,HOME` を待つ。`PRESS` と `EJECT` は送らない。
- 経路: 開始姿勢 → 待機位置（予備位置から鉛直上に `take.wait_height_m`、既定 0.10 m。解けなければ 0.15、0.05 m）→ 予備位置（ゲル面が山の上面から鉛直上に `take.standoff_m`、既定 5 mm）。開始姿勢 → 待機位置は main の approach と同じく、関節の直線、障害物を避ける最適化（`path_opt.py`）、手を真上に上げる経路からの最適化の順に試す（`right_path.py`）。待機位置 → 予備位置は鉛直の直線。
- 予備位置でマーカーの補正（§5）を行う。
- 押し付け: 予備位置から `H` を `UP` の逆向きに `take.stroke_m`（既定 8 mm）、2 mm ごとに IK を解いた直線で、`arm.max_speed_rad_s` の 0.25 倍で下ろす。ゲル面は上面より stroke − standoff（3 mm）下を狙うので、山の高さや荷札の厚さの数 mm の誤差は押し込みに吸収される。下で `take.hold_s`（既定 0.5 s）止まり、粘着させる。
- 押し付ける力は、目標と実際の関節角の差と `arm.kp` で決まる（位置制御のまま押し込む）。押し当ての傾きは `ik.max_tilt_deg`（5°）まで許す。
- 持上げ: `UP` の向きに `take.lift_m`（既定 0.05 m）同じ速さで上げる。止まったら画像を撮る（§10）。
- 戻りの経路（予備位置 → 待機位置）を記録する。

### 7. 箱を認識し直す（box_detect）

- main の detect と同じ処理（`CameraTracker`、採用の条件、上面の選び方、高さを 125 mm で置き換える）。荷札を持った右手が視野に入らないよう、右手は待機位置の高さに保持したまま、または `--only box_detect` では手を動かさずに認識する。
- 保存は pelvis と torso の両方の座標（§4 と同じ）。

### 8. 貼る（label_attach）

- 向き: 荷札の長辺を箱の上面の x 辺または y 辺にそろえ、それぞれ 180° 反転を含む4つの向きを候補にする（印刷面は上のまま）。待機位置・予備位置・押し付けの下端の IK がすべて解けるもののうち、関節の可動範囲までの余裕がもっとも大きいものを選ぶ。
- 経路: 取ったあとの待機位置 → 箱の待機位置（予備位置から鉛直上に 0.10 m）→ 予備位置（ゲル面が上面中央から鉛直上に `attach.standoff_m`、既定 5 mm）。待機位置の間は高さを保って水平に移る。干渉するときは高さを 0.05 m ずつ（最大 0.15 m）上げて試す。
- 予備位置でマーカーの補正（§5）を行う。
- 押し付け: 予備位置から `attach.stroke_m`（既定 8 mm）垂直に、§6 と同じ速さで下ろし、`attach.hold_s`（既定 1.0 s）止まる。荷札と面ファスナーの厚さは数えない（stroke − standoff の押し込みに吸収される）。面ファスナーが掛からなければ `attach.stroke_m` を増やす（tasks 7.3）。
- 離脱: `UP` の向きに `attach.lift_m`（既定 0.08 m）同じ速さで手を動かす。面ファスナーの保持力がトリモチより強いので、荷札は箱に残り、ハンドから外れる（ユーザーの実機での確認）。
- 止まったら画像を撮り（§10）、通った経路を逆にたどって開始姿勢に戻る。

### 9. 干渉の確認

- `clearance.py` を使い、右腕の前腕〜手首は関節原点を結ぶ線分（半径はメッシュから 0.045 / 0.034 / 0.032 m）、荷札ハンドは URDF の collision の表面を約 1 cm 間隔の点、保持した荷札は `H` の xy 面の 60 × 90 mm の長方形の点で近似する。
- 比べる相手: 机（机の高さを上面とし、手前の縁 `labels.desk_edge_x_m` より奥の板）、山（上面から机まで続く柱。山の外形を `labels.support_margin_m` 広げる）、台（形は分からないので、すべての山の外形を `labels.platform_margin_m`（既定 0.03 m）広げた板。上面は山の下面、下は机）、置いた箱（125 mm の立方体）、自分の体（§9.1）。
- 箱は台や山と重ねて置かない。箱の表面の点が台か山の中に入れば、貼る計画を「箱が台に重なっている」で止める（箱の置き場所 `attach.box_region` は台の手前に取る）。
- 余裕が `labeling.clearance_m`（既定 0.01 m）未満なら干渉。待機位置 → 予備位置 → 押し当ての下端 → 持上げの鉛直の区間は、選んだ山または箱の上面にゲル面が近づき触れてよいので、その上面だけを stroke − standoff ＋クリアランスだけ下げて比べる（取るときは台の上面も下げる。山が薄いと台の上面にも近づくため。ほかの障害物はそのまま）。

#### 9.1 自己干渉（全工程）

- 形: URDF の visual のメッシュの表面を約 1 cm 間隔の点にしたもの（`assets/g1/body_points.npz`、`scripts/build_body_points.py` で作る）。全身の FK は URDF の木を pelvis からたどる。脚は `arm_sdk` で動かさないので、立った姿勢の目安（`LEG_Q`）で固める。
- 組: 前腕〜手（肘より先、ハンド、持った箱）↔ 胴体・頭、骨盤・脚、もう一方の腕。上腕 ↔ 骨盤・脚。肩と付け根は常に触れているので数えない。
- 余裕 = 点どうしの距離 − `self_collision.clearance_m`（既定 0.01 m）。立ち姿勢では、左の前腕と骨盤・脚の組で約 30 mm。
- 計画: 動かす腕以外（胴体、脚、もう一方の腕）をいまの関節角で固めた点を、計画の座標に置いた障害物（`BodyObstacle`）として、経路の最適化と経路の確認に加える。
  - 右腕（荷札）: 体とは、線分の半径では胸の近くで大きすぎるので、前腕〜手のメッシュの点（最適化は 3 cm、確認は 1.5 cm 間隔に間引く）と保持した荷札の点で比べる。机・箱・山とは従来どおり線分で比べる。
  - 右腕の IK: 一様サンプルからの解は、自分の体（と持った荷札）に近づきすぎない解だけを通し、通った解のうち開始姿勢に近いものを選ぶ。右手を左寄りに伸ばすと肘が胸の前に入る解があり、また大きく組み替える解は途中で腕が机や山を通るため。
  - 左腕（箱検査）: approach と提示の経路の最適化に、自分の体を加える。体とは、右腕と同じく前腕〜手のメッシュの点で比べる（細かい形状は 2 cm 間隔、最適化に使う粗い形状は 5 cm 間隔で、隙間を半径で埋めて細かい形状より太くする）。提示は、持った箱を回す角度（30° ごと）と回す経路でも調べる。approach の計画は約 2 倍（オフラインの確認で 12 → 24 秒）になる。
- 実行の直前: 腕の経路を指令する前（`trajectory.follow`、`motion.follow`）と、腰ピッチを曲げる前（posture、現在から目標まで 0.01 rad ごと）に、いまの残りの関節角と合わせて全身で調べる。余裕が負で、開始時より悪くなる経路は指令せずに止める（開始時にすでに近いときは、それより悪くならなければ動かす）。

### 10. 工程と記録

- 工程: `posture` → `label_detect` → `label_take` → `box_detect` → `label_attach`。`--until`、`--only`、`--check-ik`、`--offline` は `run_g1.py` と同じ扱い。スクリプトは `scripts/labeling/1_posture.py` 〜 `5_label_attach.py`（main の `scripts/1_posture.py` 〜 `9_return.py` とは別）。
- OCR: 箱検査の `ocr` の工程（box_picking_R1 7584484 の `side_ocr.py` をそのまま使う。box_picking_R1 のどのブランチもこれより新しい OCR はない）が、`runs/latest/ocr.json` に4面の結果を保存する。ここに、撮った順（inspect でスピンドルを 90° ずつ送った順）の面の名前 `side_order`（例 `["+x", "+y", "-x", "-y"]`）と、面ごとのラベルの文字（品番 品名 数量）の配列 `labels_by_side`（例 `[["A123 紙コップ 10個"], [], null, ["B456 紙コップ 5個"]]`。`[]` はラベルのない面、`null` は読めなかった面）を足す。
- 箱の判定はスタブ（`runtime/box_class.py` の `classify_box()`）。返す値は `A`、`B`、`C`、`excluded` の4通りで、`--box-class` の指定、なければ `config/labeling.yaml` の `box_class.stub`。stub が `random`（既定）なら4通りからランダムに選ぶ。判定のロジックはまだ作らず、OCR の配列は `result.json` の `ocr` に記録するだけにする。あとで OCR の結果から判定する実装に差し替えるときも、この関数の入出力（4通りの文字列）は変えない。
- `excluded` なら、`rt/arm_sdk` も右手のシリアルも開かずに、判定だけを `result.json` に書いて終わる（`--check-ik` でも同じ）。
- 画像: 要所ごとに、頭部カメラの RGB を `capture.frames` 枚（既定 3 枚、`capture.interval_s` 間隔）、`runs/<timestamp>/<箱の判定>_<時点>_<i>.png` に保存する。時点は `1_label_detect`（採用した山の枠と名前を描く）、`2_take_pre`（山の予備位置、押し付ける前）、`3_take`（取って持ち上げた後）、`4_box_detect`（箱の上面中央を描く）、`5_attach_pre`、`6_attach`（貼って手を離した後）、`7_end`（開始姿勢に戻った後）。A・B・C の全パターンを通すとき（tasks 7.4）に、取れたか・貼れたかを後で確かめるのに使う（自動判定はしない）。
- `runs/<timestamp>/result.json` に、箱の判定、選んだ山、各工程の目標と IK の残差、マーカーで測った傾きと `E`、保存した画像のパスを書く。

### 11. 簡易シミュレータ（`sim/`、`--sim`）

実機の代わりに、工程のコード（label_detect、label_take、label_attach、右腕の軌道、別プロセスの計画）をそのまま通して動かす。物理は扱わず、運動学と次のルールだけで動かす。

- 物体（pelvis 座標、`config/labeling.yaml` の `sim`）: 机（床から 72 cm、pelvis z は `labels.desk_z_pelvis_m`）、3つの山を載せる台（高さ `labels.offline_platform_m`、山の外形を `labels.platform_margin_m` 広げた板）、荷札の山（`labels.workspace` に `sim.labels_per_stack` 枚。荷札は 60 × 90 × 1 mm の厚紙と、裏の中央の 20 mm 角 × 3 mm の面ファスナー）、箱（`attach.box_region`、125 mm、上面中央に面ファスナー `sim.box_velcro_thickness_m`）、右手の押し板（`H` の上の直方体）。
- 頭部カメラ: 物体の直方体に光線を当て、RGB と RGB に位置合わせした depth（mm）を `camera.nominal_fx` で描く。荷札の山の検出（`perception/label_stacks.py`）は実機と同じものを通す。
- 腕: `rt/arm_sdk` と `rt/lowstate` の代わりに、関節を目標へ `arm.max_speed_rad_s`（腰は `waist.max_speed_deg_s`）の速度上限つきで動かす（200 Hz）。目標の範囲の確認は `UpperBody` に任せる。脚とバランスは扱わない（固定基部、IMU は水平で静止）。
- 吸着のルール:
  - 取る: 手が空で、ゲル面（`H`）が山の最上段の印刷面より `sim.pick_press_m`（1 mm）以上下に入り、傾きが `sim.max_tilt_deg`（5°）以内、中心の水平のずれが `sim.max_offset_m`（10 mm）以内なら、最上段の1枚がそのときの相対姿勢のまま手に付く。
  - 貼る: 持った荷札の面ファスナーの下面が箱の面ファスナーの上面より `sim.release_press_m`（1 mm）以上下に入り、傾きと中心のずれが同じ条件を満たせば、荷札は箱に移る。満たさなければ手に付いたまま。
  - 押し込み: ゲル面（持っているときは荷札の面ファスナーの下面）が相手の面より下に入った量を、相手ごとに最大値で記録する。位置制御のまま押すので、実機ではこの量だけ山や面ファスナーを押しつぶす。
- 実機と違うところ: posture は箱の検出を待たずに `waist.pitch_deg` で止める。box_detect は箱の真値を使う（箱の検出器は机の AprilTag を要るため）。右手のマーカーは描かないので補正しない。腕と台・机の接触は判定しない（干渉は計画の側で確かめる）。
- 結果: `runs/sim-<時刻>/` に要所の画像と `result.json`（取った・貼ったときのずれ・傾き・押し込み、貼った荷札の向き、山の残り）。工程の結果は `runs/sim_latest/` に置き、実機の `runs/latest/` は上書きしない。

### 12. 設定（`config/labeling.yaml` の既定値）

| キー | 既定値 |
|---|---|
| `waist.pitch_deg` / `waist.max_pitch_deg` / `waist.tolerance_deg` / `waist.settle_s` | 5.0 / 10.0（範囲 5〜10）/ 0.5 / 1.0。ほかは `sequence.yaml` と同じ |
| `labels.desk_z_pelvis_m` | −0.07（実測までの仮の値。`--offline` と `--check-ik` で机の AprilTag がないときに使う） |
| `arm.kp` / `arm.kd` / `arm.max_speed_rad_s` | 60.0 / 1.5 / 0.2（右腕） |
| `hand.port` | `/dev/right_hand` |
| `hand.T_tcp_H` | null（CAD の値: z まわり −90°、z −0.745 mm） |
| `box_class.stub` | `random`（`random` / `A` / `B` / `C` / `excluded`） |
| `labels.stack_order` | `[A, B, C]`（左から） |
| `labels.roi` | 現場で設定（画素の矩形） |
| `labels.workspace` / `attach.box_region` | `--check-ik --offline` で仮定する代表の置き場所（実機では検出した位置を使う）。台 10 cm で山 (0.44, −0.04 / −0.12 / −0.20)、箱 (0.28, 0.08)（台の左手前。山 A から y で 12 cm 離す。右手が胸の前を横切らない） |
| `labels.offline_platform_m` / `labels.support_margin_m` / `labels.platform_margin_m` | 0.10（オフラインで仮定する台の高さ）/ 0（台は platform_margin_m で別に持つ）/ 0.03 |
| `self_collision.enabled` / `self_collision.clearance_m` | true / 0.01（`config/sequence.yaml` にも同じ節） |
| `labels.size_m` / `labels.size_tol_m` | [0.060, 0.090] / 0.008 |
| `labels.max_stack_m` | 0.03 |
| `labels.stable_frames` / `labels.stable_tol_m` | 5 / 0.005 |
| `labels.preferred_yaw_deg` | 0〜45° の範囲で現場で設定 |
| `marker.dictionary` / `marker.size_m` / `marker.T_tcp_marker` | DICT_4X4_50 / 0.02 / ID7 と ID10 の CAD の値 |
| `marker.frames` / `marker.timeout_s` / `marker.max_iters` | 10 / 2.0 / 3 |
| `marker.converge_deg` / `marker.converge_m` | 1.0 / 0.002 |
| `take.wait_height_m` / `take.standoff_m` / `take.stroke_m` / `take.hold_s` / `take.lift_m` | 0.10 / 0.005 / 0.008 / 0.5 / 0.05 |
| `attach.standoff_m` / `attach.stroke_m` / `attach.hold_s` / `attach.lift_m` | 0.005 / 0.008 / 1.0 / 0.08 |
| `ik.max_residual_m` / `ik.max_tilt_deg` / `ik.max_yaw_deg` | 0.005 / 5.0（押し当ての許容角度）/ 5.0 |
| `ik.joint_tol_rad` / `ik.settle_s` | `sequence.yaml` と同じ |
| `labeling.clearance_m` | 0.01 |
| `capture.frames` / `capture.interval_s` | 3 / 0.2 |

## Risks / Trade-offs

- **トリモチの粘着の変化。** 粘着が弱まると荷札が付かない、強すぎると箱で外れない。→ `take.hold_s`、`take.stroke_m`、`attach.stroke_m`、`attach.hold_s` を実機で決める（tasks 5.4、7.3）。外れなければ持ち帰り、`6_attach` の画像で分かる。
- **机の高さと置き場所。** 机の pelvis z は実測前（仮に −0.07 m）。腰は 5〜10° に限るので、机に平置きでは届いて画角に入る範囲が足りず、山は 10 cm 前後の台に載せる。机が仮の値より高ければ範囲は広がる。→ 立った姿勢の脚の関節角で机の pelvis z を測り、`scripts/labeling/check_reach.py` と `--check-ik --offline` で確かめ直す（tasks 1.6）。検出した山に届かなければ、label_detect の直後に表示する。
- **押し込み量。** standoff と stroke の差（既定 3 mm）が、山の上面の depth の誤差と FK の誤差より小さいとトリモチが触れず、大きすぎると山を押しつぶす。→ `take.stroke_m` を実機で決める（tasks 5.4）。FK の誤差が大きければマーカーの補正を使う。
- **マーカーが頭部カメラから見えるか。** 予備位置で手が水平のとき、マーカーがカメラに向いている必要がある。→ `--check-ik` で、予備位置の FK からマーカーの法線と光軸の角度、画像上の位置を表示して事前に確かめる（tasks 4.3）。
- **マーカーで測る傾きの精度。** 一辺の小さいマーカーを 0.4〜0.6 m から見ると、姿勢の誤差は 1〜3° 程度になる。→ 複数フレームの中央値を使い、収束は `E` の変化で判定する。`marker.converge_deg` は実機の測定のばらつきを見て決める。
- **右手の作業範囲。** 山は右手付近、箱は体の正面にある。右手が箱の上面中央に水平に届くかは、箱の位置による。→ `--check-ik --until label_attach` で、main の place が置いた位置で確かめる。

## Open Questions

- 左右はロボットから見た向き（torso の +y が左）とした。カメラ画像（見る人）から見た左右であれば、並びを逆にする。
- URDF の工具の版。CAD（ゲル式）は手首の取付からカム軸までが URDF より 45 mm 長い（カムの関節の x が 0.132 ではなく 0.177 m）。ユーザーの判断で URDF のまま進める。実機が CAD の版なら、URDF の取付を直して置き場所を確かめ直す。`T_tcp_H` と `T_tcp_marker` は TCP からの値なので影響しない。
- 立った姿勢での机の pelvis z（`measure_pelvis_height.py` で実測する）。箱の置き場所を右寄り・手前（pelvis (0.22〜0.25, −0.05〜−0.10)）にするなら、IKBaseControl の place の位置も合わせる必要がある。
