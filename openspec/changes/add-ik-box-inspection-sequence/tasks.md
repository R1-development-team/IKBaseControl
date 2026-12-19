## 1. 骨組みと移植

- [x] 1.1 `controller/`、`robot_io/`、`perception/`、`runtime/`、`config/` を作り、Python 3.8 で import できるようにする
- [x] 1.2 box_picking_R1 から G1 の URDF、`kinematics.py`、`top_ik.py` をコピーし、出典のコミットを各ファイルの先頭に書く（perception、吸着ハンド、スピンドルは、使う工程で取り込む）
- [x] 1.3 `config/sequence.yaml` に design §11 の既定値を入れ、読み込み（`runtime/config.py`）を作る。`waist.pitch_deg` は 5〜10° 以外を拒否する

- [x] 1.4 各工程を単独で動かすスクリプト（`scripts/1_posture.py` 〜 `9_return.py`、`--only`）と、結果の保存・読み込み（`runtime/results.py`）を作る

## 2. posture（腰ピッチ）

- [x] 2.1 `robot_io/g1_upper.py`（box_picking_R1 の `g1_arm.py` を元にする）に腰ピッチの目標（速度上限、許容誤差）を追加し、腰 yaw・roll と右腕は固定のままにする
- [x] 2.2 `controller/waist.py` で、腰ピッチの目標と、URDF の可動範囲との余裕を求める
- [x] 2.3 `--check-ik --until posture` で目標と可動範囲を確認する（`--offline` で立ち姿勢の記録から確認済み。実機の状態での確認は 2.4 の前に行う）
- [x] 2.5 ゆっくり曲げながら箱の検出アルゴリズムを回し、検出が動いたところで止める（上限 10°）。IMU でバランスを見て、崩れたら戻して止める
- [ ] 2.4 実機: `--until posture` で腰が曲がり、止まることを確認する

## 3. detect（箱と机の認識）

- [ ] 3.1 実機の tf のフレーム名（`pelvis`、`torso_link`、カメラの光学座標系）と、腰の実際の角度が tf に反映されているかを確認する
- [x] 3.2 `perception` に RGB と depth を受けて箱と机を出すノード（または関数）を作り、runtime で tf を使って torso 座標に直す
- [x] 3.3 採用条件（安定、上面の寸法、机との距離）、上面の選び方、箱座標の並べ直し、既知の高さでの置き換えを実装する（合成 depth で確認済み）
- [ ] 3.4 実機: `--until detect` で、torso 座標の箱の姿勢と、AprilTag から求めた机の高さを表示する

## 4. approach（IK で上面へ）

- [x] 4.1 `controller/pick.py` で、torso 座標の予備位置と接触位置の目標を作り、`T_pelvis0_torso` を掛けて `TopIK` で解く（鉛直は tf の `torso_link ← pelvis` で直す）
- [x] 4.2 ゴール判定（関節誤差と停止時間）を実装する
- [x] 4.3 `--check-ik --until approach` で IK が解けることを確認する（オフラインと偽の SDK で確認済み。実機の状態での確認は 4.4 の前に行う）
- [x] 4.5 上面の法線の方向から近づき、腕・吸着ハンドと箱・机の干渉を避ける経路にする（`controller/clearance.py`。開始姿勢からの関節空間の直線が箱を通るときは、手を体の近くで上げてから水平に動かす）。戻りは同じ経路を逆にたどる
- [x] 4.6 開始姿勢 → 待機位置を、最短の直線から箱・机（AprilTag から求めた範囲）を避けるように最適化する（TrajOpt 風）。候補は並列に解き、最短の経路を選ぶ。腕を動かす工程は、同じ実行で認識した箱だけを使う
- [ ] 4.4 実機: `--until approach` でパッドが上面に着くことを確認する

## 5. grasp と lift（吸着、持上げ、リトライ）

- [x] 5.1 吸着 ON と 5 秒待ちを実装する
- [x] 5.2 5 cm 持ち上げ、`|Δp_ee_box|` による成功・失敗の判定を実装する
- [x] 5.3 失敗時のリトライ（OFF、予備位置、再認識、再アプローチ、上限回数）を実装する
- [x] 5.4 `--check-ik --until lift` を確認する（オフライン。失敗→やり直し→成功の流れは偽の SDK・ハンド・観測で確認済み）
- [x] 5.7 ダミーの箱（`--dummy-box`、`scripts/test_dummy_grasp.py`）で、箱を置かずに posture → approach → grasp → lift → 戻す、を実機で試せるようにする
- [ ] 5.5 実機: 成功と、わざと失敗させたときのリトライを確認する

- [x] 5.6 途中の工程で止めたとき、箱を元の高さに下ろして吸着を OFF にしてから arm_sdk を手放す（`put_back`）

## 6. present（カメラの前へ）

- [x] 6.1 `controller/present.py` で、側面を正対させる提示姿勢の IK（`G1InspectionIK.present` と同じ形）と、面が見える4条件の計算を実装し、箱の4つの向き（k×90°）と 0.18〜0.26 m の距離から、4面すべてが条件を満たし 0.20 m にもっとも近いものを選ぶ
- [x] 6.2 `--check-ik --until present` を確認する（オフラインと偽の SDK で確認済み。吸着位置が 2 cm ずれても距離を延ばして成立）
- [ ] 6.3 実機: 側面が画像に収まって正対し、文字が読める大きさで写ることを画像で確認する

## 7. inspect と ocr（4面の撮影と OCR）

- [x] 7.1 `QuarterTurnSpindle` をコピーし、保持の条件をポンプ ON の報告に置き換えて、90° 送り、停止待ち、撮影、`camera_from_box` の保存を実装する
- [x] 7.2 各面の OCR と、失敗時の記録を実装する（`runs/<timestamp>/result.json`）
- [ ] 7.3 実機: `--until ocr` で4面の画像と結果ファイルを確認する

## 8. return（箱を戻す）

- [x] 8.1 スピンドルを 360° まで送り、押し込み量を除いた置く高さへ下ろして吸着を解除し、退避する動作を実装する
- [x] 8.2 `--check-ik --until return` を確認する
- [ ] 8.3 実機: 全工程を通しで動かす
