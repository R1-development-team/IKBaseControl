## ADDED Requirements

### Requirement: Layered architecture
システムは box_picking_R1 と同じ役割分担で `robot_io`、`perception`、`controller`、`runtime` に分けて構成されなければならない (SHALL)。実行時に box_picking_R1 を import してはならない (MUST NOT)。

#### Scenario: 層の依存
- **WHEN** `runtime` がシーケンスを実行する
- **THEN** 機体と工具への指令は `robot_io` だけを通し、関節目標は `controller` が作り、箱と机の観測は `perception` が作る
- **AND** `controller` と `perception` は互いを import しない

### Requirement: Waist-pitch initial posture
システムは作業の開始前に、`rt/arm_sdk` で `waist_pitch_joint` を YAML の `waist.pitch_deg` まで前に曲げ、作業中その角度を保たなければならない (SHALL)。

#### Scenario: 設定した角度に曲げる
- **WHEN** `waist.pitch_deg` が 5〜10° の範囲にあり、機体の状態が新しい
- **THEN** 腰ピッチを速度上限内で目標へ動かし、腰 yaw と roll、右腕は計測値のまま固定する
- **AND** 目標の ±`waist.tolerance_deg` に `waist.settle_s` の間とどまったら、初期姿勢の完了とする

#### Scenario: 範囲外の設定
- **WHEN** `waist.pitch_deg` が 5〜10° の範囲外である
- **THEN** 起動時に拒否し、何も指令しない

#### Scenario: torso 座標で扱う
- **WHEN** 初期姿勢の後にカメラの観測を IK の座標に変換する
- **THEN** 画像のタイムスタンプに合わせて tf から `torso_link ← head_optical` と `torso_link ← pelvis` を取得し、観測と鉛直方向を torso 座標に直す
- **AND** IK は torso 座標で解き、腰の角度を IK に入れない

### Requirement: Box and table perception
システムは sumborwonpob さんの `cuboid_tracker` と `desk`（AprilTag 16h5）を引き継ぎ、RGB と depth から箱の3次元の姿勢と寸法を推定しなければならない (SHALL)。

#### Scenario: 箱を採用する
- **WHEN** 連続 `perception.stable_frames` フレームで、箱の位置の変化が `perception.stable_tol_m` 以内、寸法が想定の ±`perception.size_tol_m` 以内で、箱の底面が机の平面から `perception.desk_tol_m` 以内にある
- **THEN** その箱の姿勢を torso 座標で採用し、鉛直上向きにもっとも近い法線を持つ面を上面として、上面の法線を +z とする右手系に箱座標を並べ直す

#### Scenario: 箱を採用できない
- **WHEN** 箱が見えない、寸法が合わない、または机の平面が求まらない
- **THEN** 腕を動かさず、理由を記録して停止する

### Requirement: IK approach to the box top
システムは IK で、左手の吸着パッドを箱の上面中心の予備位置へ、次に接触位置へ、上面の法線の方向から動かさなければならない (SHALL)。経路は腕と吸着ハンドが箱・机に干渉しないものでなければならない (SHALL)。

#### Scenario: ゴールに着く
- **WHEN** torso 座標で、予備位置と接触位置の IK がともに位置の残差 `ik.max_residual_m` 以内、パッドの傾き `ik.max_tilt_deg` 以内で解ける
- **THEN** 予備位置から接触位置へ順に動く
- **AND** 計測した関節角と目標の差がすべて `ik.joint_tol_rad` 以内で `ik.settle_s` の間止まったら、ゴールに着いたとする

#### Scenario: 上面の法線から近づく
- **WHEN** 箱の上面が鉛直から傾いている
- **THEN** 予備位置は上面中心から法線方向に `pick.pre_height_m` の点とし、予備位置から接触位置へは法線に沿って下ろし、パッドは法線の逆向きに向ける

#### Scenario: 干渉を避ける
- **WHEN** 開始姿勢から待機位置、予備位置、接触位置への経路で、腕・吸着ハンドと箱（接触の区間は吸着カップが触れる分を除く）または箱の周りの机までの余裕が `pick.clearance_m` 未満になる
- **THEN** その経路は使わず、手を体の近くで待機位置の高さまで上げてから水平に動かす経路、または別のパッドの方位を試す
- **AND** 干渉しない経路がなければ、腕を動かさずに停止する

#### Scenario: IK が解けない
- **WHEN** どちらかの IK の残差が `ik.max_residual_m` を超える、傾きが `ik.max_tilt_deg` を超える、または関節の可動範囲を外れる
- **THEN** 腕を動かさず、その工程で停止する

### Requirement: Suction, lift and retry
システムは IK のゴールに着いたら吸着を ON にし、`pick.suction_wait_s`（既定 5 s）後に `pick.lift_m`（既定 5 cm）持ち上げ、箱が手と一緒に動いたかを判定しなければならない (SHALL)。

#### Scenario: 吸着に成功する
- **WHEN** 持上げの前後で、手先から見た箱の位置の変化 `|Δp_ee_box|` が `pick.fail_ratio` × 手の移動量より小さい
- **THEN** 吸着に成功したとし、提示の工程に進む

#### Scenario: 吸着に失敗する
- **WHEN** `|Δp_ee_box|` が `pick.fail_ratio` × 手の移動量以上である（箱が残った）
- **THEN** 吸着を OFF にして予備位置へ戻り、箱を認識し直してもう一度アプローチする
- **AND** 失敗が `pick.max_retries` 回に達したら停止する

#### Scenario: 持上げ後に箱が見えない
- **WHEN** 持上げ後の `pick.observe_s` の間に箱の観測が得られない
- **THEN** 成功とも失敗とも判定せず、吸着を ON のまま箱を元の位置に下ろし、吸着を OFF にして退避してから停止する（吸着を先に OFF にして箱を落とさない）

### Requirement: Present the box to the head camera
システムは持上げに成功した箱を IK で傾け、側面を頭部カメラに正対させて、面までの距離が `present.face_distance_m`（目標 0.20 m）付近になる位置へ運ばなければならない (SHALL)。距離は `present.face_distance_range_m` の範囲で幅を持たせ、面がきちんと見える条件を満たす距離だけを使わなければならない (SHALL)。

#### Scenario: 面が見える提示位置へ運ぶ
- **WHEN** 吸着に成功し、スピンドル軸を光軸上に置いて光軸と直交させた姿勢で、箱をスピンドル軸まわりに k×90°（k=0..3）回した向きのどれかについて、範囲内のある距離の IK が解ける
- **AND** その解の FK と記録した `T_tcp_box` で、スピンドル 0/90/180/270° の4面すべてについて、カメラ側の面の法線と光軸の角度が `present.max_incidence_deg` 以内、面の4隅が画像の縁から `present.margin_px` 以上内側、面の短辺が `present.min_face_px` 以上で、吸着している面の法線と光軸の角度が 70°〜110° である
- **THEN** 条件を満たす向きと距離のうち 0.20 m にもっとも近いものを選び、吸着を保ったままその位置へ動き、ゴールに着いたら側面の撮影に進む

#### Scenario: 面が見える提示位置がない
- **WHEN** 範囲内のどの距離でも、IK が解けないか、面が見える条件を満たさない
- **THEN** 腕と吸着を保持したまま停止する

### Requirement: Four-side capture with the spindle
システムは手先のスピンドルを正方向に 90° ずつ送り、止まるたびに頭部カメラで側面を撮らなければならない (SHALL)。撮影時の箱の姿勢は FK と持上げ時に記録した手先から見た箱の姿勢から求めなければならない (SHALL)。

#### Scenario: 4面を撮る
- **WHEN** 箱が提示位置にあり、ポンプ ON が報告されている
- **THEN** デューティ指令とエンコーダーで 0°、90°、180°、270° に送り、止まるたびに `spin.settle_s` 待ってから撮影する
- **AND** 各面の RGB、スピンドル角、`camera_from_box = T_torso_head_optical⁻¹ · T_torso_tcp · T_tcp_box`（`T_torso_head_optical` は tf から取得） を保存し、法線がもっとも光軸の逆向きに近い面をその面とする

#### Scenario: 回転が終わらない
- **WHEN** `spin.timeout_s` 以内にスピンドルが次の 90° に着かない
- **THEN** スピンドルを止め、それまでの面を記録し、残りの面は打ち切って、スピンドルを途中の角度のまま返却の工程に進む

### Requirement: OCR with failure recording
システムは撮影した各面を OCR し、失敗した面は記録して次の面へ進まなければならない (SHALL)。

#### Scenario: OCR の結果を記録する
- **WHEN** 4面の撮影が終わる
- **THEN** 各面について読めた文字列、または `failed` と理由を `runs/<timestamp>/result.json` に書く
- **AND** 1面以上が失敗しても、返却の工程に進む

### Requirement: Return the box
システムは撮影の後、箱を持ち上げる前の位置へ戻し、吸着を解除して退避しなければならない (SHALL)。

#### Scenario: 元の位置に戻す
- **WHEN** 側面の撮影と OCR が終わる
- **THEN** 4面撮れたときはスピンドルを正方向に 90° 送って 360°（元の向き）に戻し（タイムアウトしたときは戻さない）、計測したスピンドル角を差し引いた手先の座標でパッドの方位を合わせて、記録した接触位置から `pick.press_m` だけ上に `place.clearance_m` を足した高さへ、その 5 cm 上を経由して IK で下ろす
- **AND** 吸着を OFF にして `place.release_wait_s` 待ち、予備位置から、approach で通った経路を逆にたどって開始姿勢へ戻る

### Requirement: Staged execution and IK-only checks
システムは工程ごとに実行を打ち切れ、実機を動かさずに IK が解けるかだけを確認できなければならない (SHALL)。

#### Scenario: 指定した工程まで動かす
- **WHEN** `--until <stage>` を指定して実行する
- **THEN** `posture`、`detect`、`approach`、`grasp`、`lift`、`present`、`inspect`、`ocr`、`return` の順に、指定した工程まで実行し、腕を保持したまま止まる

#### Scenario: 1つの工程だけを動かす
- **WHEN** `scripts/<番号>_<stage>.py`（`--only <stage>` と同じ）を実行する
- **THEN** その工程だけを実行し、結果を `runs/latest/<stage>.json` に保存する
- **AND** 前の工程の結果が必要なら `runs/latest/` から読む。`rt/arm_sdk` に指令しない工程（detect、ocr）は、指令の接続を開かない

#### Scenario: IK だけを確認する
- **WHEN** `--check-ik --until <stage>` を指定して実行する
- **THEN** `rt/arm_sdk` に指令を出さず、指定した工程までの IK 目標それぞれについて、解けたか、残差、関節の可動範囲との余裕を表示する
