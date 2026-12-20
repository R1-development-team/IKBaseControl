## 1. 骨組みと移植

- [x] 1.1 既存の4層に荷札貼りのモジュールを足し、Python 3.8 で import できるようにする
- [x] 1.2 共通のモジュール（g1_upper、g1_bridge、hand_link、config、results、offload）に追加だけの変更を入れ、main のテストが通ることを確かめる
- [x] 1.3 `config/labeling.yaml` に design §12 の既定値を入れ、読み込み（`runtime/label_config.py`）を作る。`waist.pitch_deg` と `waist.max_pitch_deg` は 5〜10° 以外を拒否する
- [x] 1.4 `runtime/run_label.py` に工程の並び、`--until`、`--only`、`--check-ik`、`--offline`、`--box-class` を作る
- [x] 1.7 `runtime/box_class.py` に判定のスタブ `classify_box()`（`--box-class`、なければ `box_class.stub`。`random` なら A/B/C/excluded からランダム、4通り以外は拒否）を作り、`excluded` なら何も指令せずに終わるようにする
- [x] 1.5 各工程を単独で動かすスクリプト（`scripts/labeling/1_posture.py` 〜 `5_label_attach.py`）と、結果の保存・読み込みを作る
- [x] 1.6 2.3 の IK ができたら、`--check-ik` と `scripts/labeling/check_reach.py` で、水平の右手が届く範囲と頭部カメラの画角（山の4隅とマーカーの画像上の位置）を表示する。机の pelvis z（`labels.desk_z_pelvis_m`、実測まで −0.07 m）で、腰 5° と 10° の両方で満たす「山と箱を置いてよい範囲」を求めて README に書き、代表の置き場所（`labels.workspace`、`attach.box_region`）を決める
- [ ] 1.8 実機: 立った姿勢で `scripts/measure_pelvis_height.py` を動かし、机の pelvis z を `labels.desk_z_pelvis_m` に入れる

- [x] 1.9 箱検査の `ocr` の結果に、撮った順の面の名前 `side_order` と面ごとのラベルの文字の配列 `labels_by_side` を足し、荷札貼りの起動時に読んで `result.json` に記録する

## 2. 右腕と右手

- [x] 2.1 `robot_io/g1_upper.py` に右腕7軸の指令を追加する。右腕を動かすときは腰ピッチを目標に、腰 yaw・roll と左腕を計測値で保持する
- [x] 2.2 g1_hand_assembly の CAD（`Source/SC064/Ejector_B (1).scasm`）と URDF から `T_tcp_H`（`right_ejector_tcp` → ゲル面の中央）を求める（既定値と一致: z まわり −90°、z −0.745 mm）
- [x] 2.3 `controller/right_ik.py`: `torso_link` → `right_ejector_tcp` の鎖で、`H` の位置・傾き・長辺の方向を残差にした IK を作る（`top_ik.py` を元にする）
- [x] 2.4 `robot_io/labeler_hand.py`: 右手 ESP32 の識別と `HOME`（`DONE,…,HOME` を待つ）。`PRESS` と `EJECT` は実装しない
- [ ] 2.5 実機: 右手の識別と `HOME` を確認する

## 3. posture

- [ ] 3.1 IKBaseControl main の posture をそのまま使い、実機で箱の検出が続く角度（10° 以下）で止まることを確認する

## 4. マーカー

- [x] 4.1 右手のマーカー（DICT_4X4_50 の ID7 と ID10、20 mm）の `T_tcp_marker` を CAD から求めて設定に入れる
- [x] 4.2 `perception/hand_marker.py`: ArUco の検出と姿勢推定（IPPE_SQUARE）、複数フレームの中央値
- [x] 4.3 `--check-ik` で、山と箱の予備位置の FK から、マーカーの法線と光軸の角度、画像上の位置を表示する（1.6 と合わせて行う）
- [x] 4.4 `controller/label.py` に、ずれ `E` の計算（水平の基準は机の AprilTag の法線）、補正した目標で解き直す処理、`E` の変化での収束判定を作る
- [ ] 4.5 実機: 右手を山の上に出し、マーカーで測った `H` の姿勢と FK の差、くり返しの補正が収束することを確認する

## 5. label_detect と label_take

- [x] 5.1 `perception/label_stacks.py`: ROI の中の四角形の検出、山の上面への逆投影、寸法の確認、周りの机の面との depth の差での山の高さ、荷札座標
- [x] 5.2 3つの山の採用（安定）と、torso の y の順での並べ方、`labels.stack_order` での A/B/C の割り当てと、箱の判定と同じ名前の山の選択。採用直後に各山へ右手が届くかを表示する
- [x] 5.3 `controller/label.py` に山の待機位置・予備位置・押し付けの下端・持上げの目標と、干渉を避ける経路（机、選んでいない山、箱、左腕）を作り、`--check-ik --until label_take` で解けることを確認する
- [ ] 5.4 実機: `--until label_detect` で3つの山の荷札座標を表示し、続けて `--until label_take` で荷札が1枚掛かる `take.stroke_m` を決める

## 6. box_detect

- [x] 6.1 main の detect を使い、右手を待機位置の高さに保持したまま箱を認識し直す
- [ ] 6.2 実機: main の place で置いた箱の上面中央を torso 座標で表示する

## 7. label_attach

- [x] 7.1 4つの向きの候補から IK が解けて余裕の大きいものを選び、山の待機位置 → 箱の待機位置 → 予備位置の経路（高さを上げる候補を含む）を作る
- [x] 7.2 押し付け（ゲル面を上面の `attach.standoff_m` 上から `attach.stroke_m` 下ろす）、保持、鉛直の離脱、画像の保存、来た経路を逆にたどる戻りを作り、`--check-ik --until label_attach` で確認する
- [ ] 7.3 実機: `--until label_attach` で、荷札が箱に残って手から離れる `attach.stroke_m` と `attach.hold_s` を決める
- [x] 7.5 簡易シミュレータ（`sim/`、`runtime.run_label --sim`）: 物体（机、台、山、箱、面ファスナー）、合成の RGB と depth、関節の速度上限つきの追従、吸着のルール（design §11）
- [x] 7.7 自己干渉（全工程）: 体の点（`assets/g1/body_points.npz`）、計画の障害物（箱検査の approach・提示、荷札の取る・貼る）、右腕の IK の解の選び方、指令の直前の確認（腕の経路、腰ピッチ）。山を載せた台を障害物にし、箱を台の手前に置く（design §9、§9.1）
- [ ] 7.6 シミュレータで A・B・C を一本通し、取った・貼ったときのずれと押し込みの量を確かめる
- [ ] 7.4 実機: `posture` から `label_attach` まで箱 A・B・C それぞれで一本通す。要所ごとの画像（`<箱の判定>_1_label_detect` 〜 `7_end`、各 `capture.frames` 枚）を残す
