## Context

- 機体は G1 EDU 29DoF（固定基部）。左手に NIDEC V2 の上面吸着ハンド（ポンプ、スピンドル、エンコーダー）があり、ESP32 のシリアルでつながっている。頭部には RealSense（RGB と、RGB に位置合わせした depth）がある。
- box_picking_R1 の `robot_io/g1_arm.py` は、腰と右腕を計測値のまま固定し、左腕だけを動かす。今回は腰ピッチも指令する必要がある。
- 左腕の鎖も頭部カメラも torso_link から始まるので、torso 座標で IK を解けば腰の角度の影響を受けない（§3）。

## Goals / Non-Goals

**Goals**
- 実機で一本のシーケンスが最後まで動くこと。
- 各工程を単独で打ち切り・確認できること。前の工程が実機で動いたことを確認してから、次の工程に進める。

**Non-Goals**
- box_picking_R1 にある ACT、学習、Minimum 受入れの判定一式。

## Decisions

### 1. 層の役割（box_picking_R1 と同じ）

| 層 | 役割 | 主なモジュール |
|---|---|---|
| `robot_io` | 機体と工具の入出力だけを持つ。指令の送信、状態の受信、最小限の制限（速度、追従誤差、状態の途切れ）。判断はしない | `g1_upper.py`（box_picking_R1 の `g1_arm.py` に腰ピッチを追加）、`g1_bridge.py`、`suction_hand.py`、`spindle_encoder.py` |
| `perception` | カメラ画像から箱と机の観測を作る。ロボットを動かさない | `cuboid_tracker.py`、`camera_tracker.py`、`desk.py`、`side_ocr.py`、`box_model.py` |
| `controller` | 目標を関節目標に変換する。IK、軌道、手先から見た箱の相対姿勢の計算 | `g1_kinematics.py`（torso 座標の FK）、`top_ik.py`、`kinematics.py`、`spindle.py`、`waist.py`（新規）、`pick.py`（新規）、`present.py`（新規） |
| `runtime` | 工程の進行、待ち時間、リトライ、記録、YAML の読み込み、CLI | `sequence.py`（新規）、`stages.py`（新規）、`config.py`（新規）、`run_g1.py`（新規） |

依存の向きは runtime → controller / perception → robot_io の契約（データ型）だけとする。controller と perception は互いを import しない（座標変換の共通型は `perception/box_model.py` に置き、controller からも使う）。

### 2. 腰ピッチの初期姿勢

- YAML `waist.pitch_deg` で指定する。5〜10° の範囲外なら起動時に拒否する。
- `robot_io/g1_arm.py` の固定姿勢のうち、腰ピッチ（motor index 14）だけを目標値へ `waist.max_speed_deg_s` で動かす。腰 yaw と roll、右腕は計測値で固定する。
- 腰が目標の ±`waist.tolerance_deg` に入り、`waist.settle_s` の間止まったら、初期姿勢の完了とする。
- 腰を曲げるとカメラも動くが、IK は torso 座標で解くので（§3）、腰の角度は IK に入らない。

### 3. 座標系

- **IK は torso 座標（`torso_link`）で解く。** 左腕の鎖も頭部カメラ（`d435_link`）も torso から始まるので、torso 座標なら腰の角度に関係なく、box_picking_R1 の `TopIK`（腰を 0° とみなす鎖）をそのまま使える。腰の角度を入れずに pelvis 座標で解くと、腰 7° で TCP が約 38 mm ずれ、パッドが 7° 傾く。
  - `TopIK` の基準は腰 0° の pelvis なので、torso 座標の目標に、腰 0° のときの固定の変換 `T_pelvis0_torso`（URDF から計算）を掛けてから渡す。
- **座標変換は ROS の tf から取得する。** 次の2つを、画像のタイムスタンプに合わせて `lookup_transform` で取る。
  - `torso_link ← head_optical`（カメラの観測を torso 座標に直す）
  - `torso_link ← pelvis`（鉛直方向を torso 座標に直す）
- perception は `head_optical` 座標（mm を m に換算）で箱と机を出し、runtime が tf で torso 座標に直して controller に渡す。
- 鉛直に関わるもの（パッドを下に向ける向き `DOWN`、持上げと下ろす方向、上面の選び方）は、pelvis の +z を `torso_link ← pelvis` の回転で torso 座標に直して使う。直さないと、腰の角度の分（7°）パッドが傾く。
- 提示の目標は `head_optical`（torso に固定）から見た相対姿勢なので、もともと腰の角度によらない。
- 実機の tf のフレーム名（`pelvis`、`torso_link`、カメラの光学座標系）と、tf に腰の実際の角度が反映されているかは、detect の工程の最初に確認する（tasks 3.1）。
- `--check-ik` も同じ tf の値を使う。保存した観測で確認するときは、その時刻の2つの変換も一緒に保存する。
- 机は AprilTag から求めた平面で、箱の底面の高さが机の高さと合うかを確認するのに使う。

### 4. 箱の3次元認識

- `CameraTracker.update(depth, gray, K, stamp)` で、depth の平面抽出と cuboid のフィットから箱の姿勢と寸法を得る（125 mm 制約あり）。
- 採用する条件: 連続 `perception.stable_frames` フレームで位置の変化が `perception.stable_tol_m` 以内、上面の2辺が想定の ±`perception.size_tol_m` 以内、箱の底面と机の平面との距離が `perception.desk_tol_m` 以内。
- 高さは測った値を使わず、既知の値（`perception.box_size_m`、125 mm）で置き換える。上面の位置と向きはそのまま使う。箱が体の近く（pelvis x 0.30 m 付近）にあるとカメラがほぼ真上から見下ろし、側面がほとんど写らないため、測った高さが小さく出る（合成 depth で 88 mm）。そのため `cuboid_tracker` 側の寸法の制約（`sizes_mm`）は外し、寸法は runtime で上面だけ確かめる。
- 上面は、鉛直上向き（pelvis の +z を torso 座標に直したもの）にもっとも近い法線を持つ面とする。
- 箱座標は、上面の法線を +z とする右手系に並べ直してから使う（cuboid のフィットの軸の並びは不定。`SideOCR` は側面が ±x/±y で、面の上が +z であることを前提にしている）。持上げで記録する `T_tcp_box` もこの並びで持つ。

### 5. アプローチと IK のゴール判定

- 上方の待機位置（予備位置のさらに 0.10 m 上）へ関節空間で移り、予備位置（上面中心の `pick.pre_height_m` 上方）→ 接触位置（上面中心 + `pick.press_m` 押し込み）へ直線で下ろす（直線は 5 mm、最後の区間は 2 mm ごとに IK を解いた点を順に追う）。
- パッドの方位は、box_picking_R1 の G1_AZIMUTH（箱の辺から 9.57°）を箱の向きに合わせた4候補をすべて解き、関節の可動範囲までの余裕がもっとも大きいものを選ぶ。
- 箱の姿勢は detect が pelvis 座標でも保存し、approach の開始時のいまの `torso_link ← pelvis` で torso 座標に直す（単独で動かしたとき、detect から腰の角度が変わっていても使える）。指令する工程を単独で動かすときは、最初に posture の角度に腰を曲げる。
- IK は §3 のとおり torso 座標で `TopIK` の残差の式を使って解く。位置の残差が `ik.max_residual_m`（既定 5 mm）を超える、またはパッドの傾きが `ik.max_tilt_deg`（既定 10°）を超えたら解けなかったとし、その時点で止める。判定はこの2つの値に一本化する（`TopIK` 内部の 5 mm / 30° は使わない）。
- ゴールに着いたとみなす条件: 計測した関節角と目標の差がすべて `ik.joint_tol_rad` 以内で、`ik.settle_s` の間止まっていること。

### 6. 吸着、持上げ、失敗の判定

- ゴールに着いたら吸着を ON にし、`pick.suction_wait_s`（既定 5.0 s）待つ。
- 手先を鉛直に `pick.lift_m`（既定 0.05 m）持ち上げる。
- 判定: 持上げの前後で、手先の吸着パッド中心から見た箱の位置 `p_ee_box` を比べる。
  - 箱が手について動けば `p_ee_box` はほとんど変わらない → 成功
  - 箱が残れば `p_ee_box` は手の移動量と同じだけ変わる → 失敗
  - `|Δp_ee_box| >= pick.fail_ratio × 手の移動量`（既定 0.5）なら失敗とする。
- 持上げ前の箱の中心は detect の結果（pelvis 固定）をいまの torso 座標に直したもの、持上げ後は `pick.observe_s` の間に認識した中心の中央値を使う。成功したら、手先から見た箱の姿勢 `T_tcp_box` を `runs/latest/lift.json` に保存する（提示と OCR で使う）。
- 失敗したら: 吸着を OFF にし、予備位置へ戻り、箱を認識し直してもう一度アプローチする。`pick.max_retries`（既定 3）回失敗したら、シーケンスを止める。

### 7. 提示と4側面の撮影

**提示の姿勢**（box_picking_R1 の `G1InspectionIK.present` と同じ形）
- 光軸は腰 7° で約 55° 下を向くので、スピンドル軸を鉛直のままでは側面が正対しない。そこで、スピンドル軸（TCP の +X）を光軸と直交させ、箱を傾けて側面をカメラに向ける。
- 目標は `head_optical` から見た相対姿勢で決める: スピンドル軸（箱の中心ではない）を光軸上に置き、カメラ側の面までの距離が `present.face_distance_m`（目標 0.20 m）になる位置にする。吸着位置が上面の中心からずれていても、4面とも画像の縦方向にずれにくくするため。
- スピンドル軸まわりの向きは、箱を k×90°（k=0..3）回した4つの目標を作り、IK が解けて下の条件を満たすものを選ぶ。机の上の箱の yaw によっては、1つの向きに固定すると解けないことがある（4つのうち1つは必ず解ける範囲に入る）。
- 腕とカメラはどちらも torso に付いているので、この相対目標は腰の角度によらず同じ関節解になる。
- 距離は `present.face_distance_range_m`（既定 0.18〜0.26 m）の範囲で幅を持たせる。0.20 m で解けなければ、範囲内でもっとも近い解ける距離を使う。

**面がきちんと見える条件**（IK の解と FK、記録した `T_tcp_box` から、スピンドル 0/90/180/270° の4面すべてについて撮影前に計算して確認する）
1. 正対: カメラ側の面の法線と光軸の角度が `present.max_incidence_deg`（既定 20°）以内
2. 画角: 面の4隅を投影したとき、すべて画像の内側にあり、縁から `present.margin_px`（既定 20 px）以上離れている（縦画角 42° のとき、面までの距離 0.20 m で写る高さは約 154 mm、125 mm の面が入る）
3. 解像度: 投影した面の短辺が `present.min_face_px`（既定 200 px、640×480 のとき）以上（0.20 m で約 390 px、0.28 m で約 280 px）
4. 隠れない: 手先（TCP とスピンドル）がカメラと面の間に入らない。吸着している面（箱の +z 面）の法線と光軸の角度が 70°〜110°（傾け方で手先を光軸の脇に出す）
- depth は提示位置では使わない（D435 の depth は解像度によって最短距離が 0.105〜0.195 m あり、0.20 m 付近では取れないことがあるため）。箱の姿勢は §8 のとおり FK から求める。
- 4つの条件のうち1つでも満たさない距離は使わない。範囲内に満たす距離がなければ停止する。

**4側面の撮影**
- ESP32 はスピンドルの角度指令を受けない（`request_angle` は未対応）。box_picking_R1 の `controller/spindle.py` の `QuarterTurnSpindle`（デューティ指令とエンコーダーで 90° ずつ正方向に送る）を使う。
- 保持の条件は、`QuarterTurnSpindle` の電流による HELD の代わりに「ポンプ ON が報告されていること」にする。
- スピンドル角: ESP32 が出すのは、モーター（9 歯側）の Nidec 24H のエンコーダーの累積カウント `enc_count` で、1 回転 400 カウントです。角度は出しません。スピンドル（89 歯側）の角度は `enc_count × 360/400 × 9/89 × encoder_sign` で、`robot_io/spindle_encoder.py` の `SpindleCounter` をそのまま使う。分解能は約 0.09°/カウント。ギアで回転の向きが逆になるので、`encoder_sign` は実機で一度確認する（ESP32 の `enc_rpm` もモーター側の値）。
- モーターの保護で止まったときの復帰: ファームウェアは、軸が約 1 秒止まるとモーターの出力を止め、`x` のあとに速度を指定し直すまで復帰しない。`QuarterTurnSpindle` は 90° ごとに `request_spindle(0)`（`x`）で止め、次の 90° の始めにデューティを送り直すので、撮影で止めても毎回この手順になり、追加の処理は要らない。
- 設定は box_picking_R1 の station.json の値を既定にする: `spin.drive_pct` 10、`spin.brake_lead_deg` 2.0、`spin.timeout_s` 3.0。
- 0°、90°、180°、270° で止まるたびに、`spin.settle_s`（既定 0.5 s）待ってから撮影する。
- 面を光軸に合わせるのは腕の IK で行い、スピンドルは 90° 送りだけにする。スピンドル軸は光軸と直交しているので、90° 送るたびに別の側面がカメラを向く。
- 回転が `spin.timeout_s` 以内に終わらなければ、スピンドルを止めてそれまでの面を記録し、残りの面は打ち切って返却に進む（スピンドルは途中の角度のまま。§9）。
- 各面について、RGB、スピンドル角、`camera_from_box` を保存する。

### 8. 撮影時の箱の姿勢と OCR

- 提示位置の箱は机から約 0.5 m 上にあり、`CameraTracker` の対象範囲（机の平面から 300 mm 以内）の外なので、認識はしない。
- `camera_from_box = T_torso_head_optical⁻¹ · T_torso_tcp(計測した左腕の関節角, スピンドル角) · T_tcp_box`。`T_torso_head_optical` は tf から取り、`T_torso_tcp` は URDF の FK で求める。`T_tcp_box` は、lift の判定で記録した、手先から見た箱の位置と姿勢。
- 撮る面（`face`）は、`camera_from_box` で法線がもっとも光軸の逆向きに近い面とする（スピンドル角からの対応表は作らない）。
- `SideOCR.observe(rgb, K, camera_from_box, face)` で各面を読む。例外が出たときや、文字が読めなかったときは、その面を `failed`（理由付き）として記録し、次の面へ進む。
- 結果は `runs/<timestamp>/result.json` に書く。

### 9. 返却

- 4面撮れたときは、スピンドルをもう一度 90° 送って 360°（元の向き）に戻す（逆回転はしない）。回転がタイムアウトしたときは、スピンドルを戻さずに返却する（`QuarterTurnSpindle` は fault の後に動かせないため）。
- 置くときのパッドの方位は、計測したスピンドル角を差し引いた手先の座標で IK を解く。スピンドル軸は鉛直なので、箱の yaw がずれても置く高さには影響しない。
- 置く位置は「接触位置から `pick.press_m` だけ上」（箱の底が机の面に来る高さ）に `place.clearance_m`（既定 0.003 m）を足した高さ。その 5 cm 上を経由して IK で下ろす。押し込み込みの接触位置には戻らない（机に押し付けてゴール判定が成り立たなくなるため）。
- 吸着を OFF にし、`place.release_wait_s`（既定 1.0 s）待ってから、予備位置へ退避し、初期姿勢の腕の位置へ戻る。

### 10. 段階試験

工程を次の enum で表す: `posture` → `detect` → `approach` → `grasp` → `lift` → `present` → `inspect` → `ocr` → `return`

- `run_g1 --until <stage>`: 指定した工程まで実機で動かし、そこで腕を保持したまま止まる。
- `run_g1 --check-ik --until <stage>`: 実機は動かさず、その時点の観測（または保存した観測）から、指定した工程までの IK 目標がすべて解けるか（残差と関節の可動範囲）だけを確認して表示する。
- `scripts/1_posture.py` 〜 `scripts/9_return.py`: 各工程を単独で動かす（`run_g1 --only <stage>` と同じ）。結果は `runs/latest/<stage>.json` に保存し、次の工程を単独で動かすときはそこから読む（例: approach は detect の箱の姿勢を読む）。指令しない工程（detect、ocr）は `rt/arm_sdk` に触れないので、posture のスクリプトが腰を保持している間に、別の端末で動かせる。
- 運用の手順: `posture` を確認して実機で動かす → `detect` → `approach` の IK を確認して動かす → … と一工程ずつ進める。全工程をまとめて確認してから動かすことはしない。

### 11. 設定値（config/sequence.yaml の既定値）

| キー | 既定値 | 用途 |
|---|---|---|
| `perception.stable_frames` / `stable_tol_m` / `size_tol_m` / `desk_tol_m` | 5 / 0.005 / 0.008 / 0.015 | 箱の採用 |
| `pick.pre_height_m` / `press_m` | 0.05 / 0.005 | 予備位置の高さ、押し込み量 |
| `pick.suction_wait_s` / `lift_m` / `fail_ratio` / `max_retries` / `observe_s` | 5.0 / 0.05 / 0.5 / 3 / 1.0 | 吸着と持上げの判定 |
| `ik.max_residual_m` / `max_tilt_deg` / `joint_tol_rad` / `settle_s` | 0.005 / 10 / 0.02 / 0.5 | IK とゴール判定 |
| `present.face_distance_m` / `face_distance_range_m` | 0.20 / [0.18, 0.26] | 提示の距離（0.175 m 未満は画角の条件を満たさず、0.28 m 付近は関節の余裕がほぼない） |
| `present.max_incidence_deg` / `margin_px` / `min_face_px` | 20 / 20 / 200 | 面が見える条件 |
| `spin.drive_pct` / `brake_lead_deg` / `timeout_s` / `settle_s` | 10 / 2.0 / 3.0 / 0.5 | 4面の回転 |
| `place.clearance_m` / `release_wait_s` | 0.003 / 1.0 | 返却 |

値は現場で調整する。

### 12. 実行時の注意（実装で分かったこと）

- `rt/lowstate` の受信は Python のスレッドなので、メインスレッドが止まると状態が 100 ms 途切れたと判定して止まる。次の2つで防ぐ。
  - 行列計算のスレッドを1本にする（`OPENBLAS_NUM_THREADS=1` など、`runtime/__init__.py`）。全コアで回ると受信のスレッドに CPU が回らない。
  - arm_sdk を握る前に、重い import と IK の初回呼び出しを済ませる（`warmup`、約 5 秒）。初回の import は他のスレッドを 120 ms ほど止める。
- present は、持上げ位置からさらに 0.10 m 上げてから関節空間で提示姿勢へ移る。戻るときは逆順。

## Risks / Trade-offs

- 腰を曲げると、カメラの外部パラメーターは FK の精度に依存する → `detect` 工程で、机の AprilTag から求めた机の高さと FK から予想した高さの差を表示して確認する。
- 持上げ中の箱の認識は、手やグリッパーで隠れて不安定になりうる → 判定には持上げ後 `pick.observe_s` の間の観測の中央値を使う。箱が見えないときは失敗とせず、停止する（誤ってリトライしないため）。
- box_picking_R1 の検証（電流による保持判定など）は持ち込まないので、安全余裕は小さい → 速度上限を低めに設定し、外部の非常停止を前提とする。

## Open Questions

- 決定済み（2026-12-20）: 提示は側面を正対させ、面まで 0.20 m を目標に幅を持たせる（§7 の条件を満たす距離）。リトライ上限は 3 回。OCR は box_picking_R1 の `side_ocr.py` を使う。
- 未決: なし
