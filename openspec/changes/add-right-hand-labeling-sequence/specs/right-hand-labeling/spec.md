## ADDED Requirements

### Requirement: Layered architecture
システムは IKBaseControl の `robot_io`、`perception`、`controller`、`runtime` の役割分担に従い、既存のモジュールを使って構成されなければならない (SHALL)。共通のモジュールへの変更で、箱検査シーケンス（`runtime/run_g1.py`）の動作を変えてはならない (MUST NOT)。

#### Scenario: 層の依存
- **WHEN** `runtime` がシーケンスを実行する
- **THEN** 機体と右手への指令は `robot_io` だけを通し、関節目標は `controller` が作り、荷札・箱・マーカーの観測は `perception` が作る
- **AND** `controller` と `perception` は互いを import しない

### Requirement: Box classification stub
システムは箱の判定をスタブで行い、結果を `A`、`B`、`C`、`excluded`（除外）のいずれかにしなければならない (SHALL)。`excluded` のときは荷札貼りのシーケンスに進んではならない (MUST NOT)。

#### Scenario: スタブで判定する
- **WHEN** シーケンスを起動する
- **THEN** スタブ `classify_box()` が、`--box-class A|B|C|excluded` の指定、なければ設定の `box_class.stub` の値を返す。`box_class.stub` が `random` なら4通りからランダムに選ぶ
- **AND** 結果を `runs/<timestamp>/result.json` に記録する

#### Scenario: OCR の結果を配列で持つ
- **WHEN** 箱検査の `ocr` の工程が4面を読んだ
- **THEN** 撮った順の面の名前 `side_order` と、面ごとのラベルの文字の配列 `labels_by_side`（ラベルのない面は空の配列、読めなかった面は null）を `runs/latest/ocr.json` に保存する
- **AND** 荷札貼りのシーケンスは起動時にこれを読み、`result.json` の `ocr` に記録する（判定にはまだ使わない）。なければ null を記録して進む

#### Scenario: A、B、C のとき
- **WHEN** 判定が `A`、`B`、`C` のどれかである
- **THEN** 荷札貼りのシーケンス（`posture` から）に進み、判定を取る山の選択に使う

#### Scenario: 除外のとき
- **WHEN** 判定が `excluded` である
- **THEN** 荷札貼りのシーケンスに進まず、腕・腰・右手に何も指令しないで終わる

#### Scenario: 4通り以外
- **WHEN** 指定や設定の値が `A`、`B`、`C`、`excluded` 以外である
- **THEN** 起動時に拒否し、何も指令しない

### Requirement: Waist-pitch initial posture
システムは作業の開始前に、`runtime/posture.py`（箱検査シーケンスと同じ posture）で `waist_pitch_joint` を前に曲げ、作業中その角度を保たなければならない (SHALL)。曲げる上限は 10° とし、これを超えてはならない (MUST NOT)。

#### Scenario: 箱の検出が動くまで曲げる
- **WHEN** `waist.pitch_deg` と `waist.max_pitch_deg` が 5〜10° の範囲にあり、機体の状態が新しい
- **THEN** 腰 yaw と roll、左腕、右腕は計測値のまま固定し、`waist.pitch_deg` まで曲げてから、箱の検出を回しながら `waist.search_speed_deg_s` で `waist.max_pitch_deg` までゆっくり曲げる
- **AND** 検出が `waist.detect_frames` 枚続いたら、その角度で止めて保つ

#### Scenario: バランスが崩れる
- **WHEN** 曲げている間に、IMU の roll / pitch の変化が `waist.max_tilt_change_deg` を超える、または角速度が `waist.max_gyro_rad_s` を超える
- **THEN** `waist.back_off_deg` だけ戻して止め、IK には進まない

#### Scenario: 範囲外の設定
- **WHEN** `waist.pitch_deg` または `waist.max_pitch_deg` が 5〜10° の範囲外である
- **THEN** 起動時に拒否し、何も指令しない

#### Scenario: torso 座標で扱う
- **WHEN** 初期姿勢の後にカメラの観測を IK の座標に変換する
- **THEN** 画像のタイムスタンプに合わせて tf から `torso_link ← head_optical` と `torso_link ← pelvis` を取得し、観測と鉛直方向を torso 座標に直す
- **AND** IK は torso 座標で解き、腰の角度を IK に入れない

### Requirement: Right-arm IK to the labeler work point
システムは torso 座標で、右手の作業点 `H`（カム 45° での押し板のゲル面の中央。+x が荷札の幅 60 mm、+y が長さ 90 mm、+z が手の上側、押し付けの向きは −z）の位置と姿勢を目標として右腕7軸の IK を解かなければならない (SHALL)。右腕を動かす間、腰ピッチは初期姿勢の角度に、左腕は計測値に保たなければならない (SHALL)。

#### Scenario: 解ける
- **WHEN** 目標（マーカーで補正したときは補正後の目標）に対して、位置の残差が `ik.max_residual_m` 以内、`H` の z 軸の角度の差が `ik.max_tilt_deg` 以内、`H` の y 軸の角度の差が `ik.max_yaw_deg` 以内で、関節がすべて可動範囲内にある
- **THEN** その解を使う

#### Scenario: 解けない
- **WHEN** 上の条件のどれかを満たさない
- **THEN** 腕を動かさず、その工程で停止する

### Requirement: Label stack detection
システムは右手付近の ROI の中で 60 × 90 mm の荷札の山を3つ検出し、それぞれの荷札座標を torso 座標で求めなければならない (SHALL)。

#### Scenario: 山の置き場所
- **WHEN** 荷札の山を並べる
- **THEN** 山は、右手を水平にした IK が届き、かつ頭部カメラの画角に入る範囲（腰 5° と 10° の両方で満たす「置いてよい範囲」。README に書く）のどこかに置かれていなければならない。机に平置きでは範囲が足りないので、高さ 10 cm 前後の台に載せる。台は既知のデータとして持たず、山の上面を ROI で検出し、depth から求めた3次元座標へ右腕を伸ばす

#### Scenario: 検出した山に右手が届くかを示す
- **WHEN** 3つの山を採用した
- **THEN** 各山について、予備位置（ゲル面が上面の `take.standoff_m` 上）と押し当ての下端の IK が解けるかを表示する
- **AND** 選んだ山に届かなければ、label_take で腕を動かす前に停止する

#### Scenario: 3つの山を採用する
- **WHEN** `labels.roi` の中に、上面の短辺と長辺がそれぞれ 60 mm と 90 mm の ±`labels.size_tol_m` 以内の四角形がちょうど3つあり、連続 `labels.stable_frames` フレームで各中心の変化が `labels.stable_tol_m` 以内である
- **THEN** 各山について、上面中央を原点、鉛直上向き（pelvis の +z を torso 座標に直したもの）を +z、長辺の方向を +y とする荷札座標を作る
- **AND** torso の +y が大きい順（ロボットから見て左から）に並べ、`labels.stack_order`（既定 `[A, B, C]`）の順に A の山、B の山、C の山とする

#### Scenario: 山を採用できない
- **WHEN** 四角形が3つ見つからない、寸法が合わない、または安定しない
- **THEN** 腕を動かさず、見つかった数と理由を記録して停止する

#### Scenario: 箱の判定で山を選ぶ
- **WHEN** 3つの山を採用した
- **THEN** 箱 A なら A の山、箱 B なら B の山、箱 C なら C の山を取る対象にする

### Requirement: Marker-based horizontal alignment
システムは `marker.T_tcp_marker` が設定されているとき、右手を押し付ける前に、予備位置で右手の ArUco マーカー（ID7、ID10）を頭部カメラで測り、手首までの計測した関節角からの FK と比べて手の姿勢のずれを求め、`H` が水平で目標の長辺とそろうように補正しなければならない (SHALL)。設定されていなければ補正せずに押し付けに進む。

#### Scenario: マーカーで補正する
- **WHEN** 右手が予備位置で止まり、`marker.frames` フレームでマーカー（ID7 と ID10 の見えたもの）が検出される
- **THEN** マーカーから求めた `T_torso_H_meas = T_torso_head_optical · T_optical_marker · T_marker_H` と、計測した関節角の FK `T_torso_H_fk` から、ずれ `E = T_torso_H_meas · T_torso_H_fk⁻¹` を求める（各フレームの中央値）
- **AND** 目標を `E⁻¹` で補正して IK を解き直して動かし、測り直す
- **AND** 水平の基準は、同じカメラで測った机の AprilTag の平面の法線とする
- **AND** 補正の前後で `E` の変化が回転 `marker.converge_deg` 以内かつ並進 `marker.converge_m` 以内になったら、そのときの `E` を固定して押し付けに進む

#### Scenario: 補正が収まらない
- **WHEN** `marker.max_iters` 回補正しても `E` の変化が収まらない
- **THEN** 腕をその位置で保持して停止する

#### Scenario: マーカーが見えない
- **WHEN** `marker.timeout_s` の間にマーカーが検出されない
- **THEN** 腕をその位置で保持して停止する

### Requirement: Take a label from the stack
システムは右手のゲル面を選んだ山の上面の `take.standoff_m` 上へ IK で動かし、そこから垂直に `take.stroke_m` 下ろして押し当て、鉛直上向きに持ち上げて荷札を取らなければならない (SHALL)。荷札の厚さは目標に入れない。

#### Scenario: 荷札を取る
- **WHEN** 右手の ESP32（ファーム v2）を識別して `HOME`（カム 45°）が完了し、右手が予備位置（ゲル面が山の上面から鉛直上に `take.standoff_m`、既定 5 mm）に着き、マーカーの補正を終えた（補正しないときは着いた）
- **THEN** 固定した `E` で補正した目標で、`H` を鉛直下向きに `take.stroke_m`（既定 8 mm）低速で下ろし、`take.hold_s` 止まる
- **AND** 鉛直上向きに `take.lift_m` 持ち上げ、押し付ける前と持ち上げた後の画像を `runs/<timestamp>/` にそれぞれ `capture.frames` 枚保存する

#### Scenario: 他の山に当てない
- **WHEN** 開始姿勢から予備位置への経路で、右腕・荷札ハンドと机、選んでいない山、山を載せた台、置いた箱までの余裕が `labeling.clearance_m` 未満になる
- **THEN** 障害物を避ける経路の最適化（箱検査の approach と同じ）と、待機位置の高さの候補を試し、干渉しない経路がなければ腕を動かさずに停止する

### Requirement: Attach the label to the placed box
システムは荷札を持った右手のゲル面を、置いた箱の上面中央の `attach.standoff_m` 上へ IK で動かし、そこから垂直に `attach.stroke_m` 下ろして押し当ててから、鉛直上向きに手を動かして荷札を箱に残さなければならない (SHALL)。

#### Scenario: 箱を認識し直す
- **WHEN** 荷札を取り終えた
- **THEN** 頭部カメラで箱を認識し直し（採用の条件は箱検査の detect と同じ、高さは 125 mm で置き換える）、上面中央を torso 座標で求める。place より前の箱の座標は使わない
- **AND** 箱を採用できなければ、右手を山の待機位置の高さに保持して停止する

#### Scenario: 荷札を貼る
- **WHEN** 箱を採用した
- **THEN** 荷札の長辺を箱の上面の辺のどちらかにそろえた2つの向き（それぞれ 180° 反転も含む）のうち、IK が解けて関節の可動範囲までの余裕がもっとも大きいものを選ぶ
- **AND** ゲル面が上面中央から鉛直上に `attach.standoff_m`（既定 5 mm）の予備位置へ動き、マーカーで水平に補正する
- **AND** `H` を鉛直下向きに `attach.stroke_m`（既定 8 mm）低速で下ろし、`attach.hold_s` 止まる（面ファスナーの保持力がトリモチに勝ち、荷札はハンドから外れる）
- **AND** 鉛直上向きに `attach.lift_m` 手を動かし、押し付ける前と手を離した後の画像を `runs/<timestamp>/` にそれぞれ `capture.frames` 枚保存してから、来た経路を逆にたどって開始姿勢へ戻る

#### Scenario: 箱と左腕に当てない
- **WHEN** 取った位置から箱の予備位置への経路で、右腕・荷札ハンド・保持した荷札と、箱、机、山、台、自分の体（左腕を含む）までの余裕が `labeling.clearance_m`（自分の体は `self_collision.clearance_m`）未満になる
- **THEN** 待機位置の高さを保ったまま水平に移る経路、または手を高く上げてから移る経路を試し、干渉しない経路がなければ腕を保持して停止する

#### Scenario: 箱が台に重なっている
- **WHEN** 置いた箱の表面が、山を載せた台（すべての山の外形を `labels.platform_margin_m` 広げた板）か山の柱の中に入る
- **THEN** 貼る計画を「箱が台に重なっている」として、腕を動かさずに停止する

### Requirement: Self-collision across the flow
システムは、箱検査（approach、提示）と荷札（取る、貼る）のすべての腕の経路と、腰ピッチの曲げで、腕・手・持った物が自分の体（胴体・頭、骨盤・脚、もう一方の腕）に `self_collision.clearance_m` より近づかないようにしなければならない (SHALL)。

#### Scenario: 計画で避ける
- **WHEN** 腕の経路を計画する
- **THEN** 動かす腕以外をいまの関節角で固めた体の点（URDF のメッシュの表面、約 1 cm 間隔）を障害物に加えて、経路の最適化と経路の確認を行う
- **AND** 右腕の IK は、自分の体（と持った荷札）に近づきすぎない解だけを通し、そのうち開始姿勢に近い解を選ぶ

#### Scenario: 指令の直前に止める
- **WHEN** 腕の経路を指令する直前、または腰ピッチを曲げる直前に、いまの残りの関節角と合わせた全身の余裕が負で、開始時より悪くなる
- **THEN** 指令せずに「自己干渉」として停止し、近づいた組（例: 右腕の前腕・手と胴体・頭）を表示する

### Requirement: Staged execution and IK-only checks
システムは工程ごとに実行を打ち切れ、実機を動かさずに IK が解けるかだけを確認できなければならない (SHALL)。

#### Scenario: 指定した工程まで動かす
- **WHEN** `--until <stage>` を指定して実行する
- **THEN** `posture`、`label_detect`、`label_take`、`box_detect`、`label_attach` の順に、指定した工程まで実行し、腕を保持したまま止まる

#### Scenario: 1つの工程だけを動かす
- **WHEN** `scripts/labeling/<番号>_<stage>.py`（`--only <stage>` と同じ）を実行する
- **THEN** その工程だけを実行し、結果を `runs/latest/<stage>.json` に保存する
- **AND** 前の工程の結果が必要なら `runs/latest/` から読む。`rt/arm_sdk` に指令しない工程（`label_detect`、`box_detect`）は、指令の接続を開かない

#### Scenario: IK だけを確認する
- **WHEN** `--check-ik --until <stage>` を指定して実行する
- **THEN** `rt/arm_sdk` に指令を出さず、指定した工程までの IK 目標それぞれについて、解けたか、残差、傾き、関節の可動範囲との余裕を表示する（マーカーの補正は `E` を単位行列として扱う）

### Requirement: Kinematic simulation
システムは `--sim` で、実機の代わりに簡易シミュレータ（運動学と吸着のルール）を使い、荷札貼りの工程のコードをそのまま動かせなければならない (SHALL)。シミュレータは `rt/arm_sdk`、右手のシリアル、ROS に接続してはならない (MUST NOT)。

#### Scenario: シミュレーションで一本通す
- **WHEN** `python -m runtime.run_label --sim --until label_attach --box-class A` を実行する
- **THEN** 合成の RGB と depth で荷札の山を検出し、計画した経路で関節を動かし、ルールで荷札を取って箱に貼る
- **AND** `runs/sim-<timestamp>/` に要所の画像と、取った・貼ったときのずれ・傾き・押し込みの量を保存し、実機の `runs/latest/` は上書きしない

#### Scenario: 吸着のルール
- **WHEN** ゲル面が最上段の印刷面より `sim.pick_press_m` 以上下に入り、傾きが `sim.max_tilt_deg` 以内、中心のずれが `sim.max_offset_m` 以内である
- **THEN** 最上段の1枚が手に付く
- **AND** 持った荷札の面ファスナーが箱の面ファスナーより `sim.release_press_m` 以上下に入り、同じ傾きとずれの条件を満たすと、荷札は箱に移る
