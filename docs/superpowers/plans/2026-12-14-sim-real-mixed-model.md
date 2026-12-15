# 시뮬·실사 겸용 모델 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 실사 통계를 따르는 무작위화 합성 데이터(자동 라벨) + 혼합 학습 데이터 + 후보 선택 도구를 만든다.
**Spec:** `docs/superpowers/specs/2026-12-14-sim-real-mixed-model-design.md`

## Global Constraints
- 폴더 `ros_ws/src/Hoteasik/sim_adapt/`. 커밋 금지. 긴 실행(합성 생성, 학습, 후보 평가)은 사용자가 실행.
- 클래스 0 ripe, 1 unripe. 키포인트 순서 [stem, calyx, tip], 보임 0 없음 / 1 가려짐 / 2 보임 (imanlab 규칙).
- 합성 이름 `syn_<split>_<scene>_<view>`, 운용 시험 이름 `sim_<zone>_<side>_v<n>` (build_mix 가 `sim_` 을 train 에서 거부).
- 학습 이미지에 실사 픽셀을 쓰지 않는다.

## Review Focus
1. 화면 밖 키포인트 → 보임 0, 좌표 0 (Ultralytics 규칙).
2. 카메라 뒤(깊이 ≤ 0) 점 → 보임 0.
3. 딸기 박스는 있는데 키포인트가 모두 화면 밖 → 행은 남기고 키포인트 0.
4. build_mix 에 시험 이미지가 들어오면 실패.
5. 실사 이미지에 EXIF 가 없거나 깨진 경우 → 점검이 죽지 않음.

---

### Task 1: `real_stats.py` — `features_from_labels(rows, W, H) -> dict[str, list]` (box side640, ripe flag, axis angle deg [calyx→tip 화면 각도, 키포인트 있을 때], count), `hsv_of_box(img_bgr, xyxy) -> (h, s, v)` (가운데 50 % 영역 중앙값), `collect(data_yaml, split, max_images) -> dict`, `main` → `real_stats.json`. 테스트: 합성 라벨 2개로 각 feature 값.
### Task 2: `synth_math.py` — `intrinsics(focal, h_ap, W, H) -> (fx, fy, cx, cy)`, `project(T_world_cam, K, pts_w) -> (uv, depth)` (USD 카메라 −Z 전방, +Y 위), `kpt_flags(uv, depth, depth_img, W, H, tol=0.01) -> list[int]`, `pose_row(cls, box_row, kpts_uv, flags, W, H) -> tuple`, `berry_keypoints_local(calyx_to_top, tip_z, stem_offset=0.01) -> (3,3)`, `Randomizer(seed)` 샘플러 (`light()`, `berry_tint(ripe)`, `camera_jitter(T)`, `plant_assignment(n_slots, variants)`). 테스트: 투영 정면 점이 화면 중앙, 뒤쪽 점 flag 0, 가림 flag 1, 화면 밖 0, 샘플 범위·결정성.
### Task 3: `privacy_check.py` — `exif_flags(path) -> dict(has_exif, has_gps)`, `main` (사람 검출은 `$D/models/yolov8s.pt` COCO class 0, conf ≥ 0.5) → `privacy_exclude.txt` + 요약. 테스트: EXIF 없는 PNG, GPS 있는 JPEG.
### Task 4: `generate_synth.py` + `run_generate.sh` (Isaac). `--mode train|val|test --scenes N --views M --seed`. 점검 `--scenes 1 --views 4` → vis (박스 + 키포인트).
### Task 5: `stats_compare.py` — `compare_features(real: dict, synth: dict) -> list[row]` (feature, n, KS stat, p, Wasserstein, 실사·합성 중앙값). 테스트: 같은 분포 p 큼, 다른 분포 p 작음.
### Task 6: `build_mix.py` — `mix_lists(real, synth, ratio, seed) -> list[str]`, yaml 쓰기 (B, C1, C2). 테스트: 비율, `sim_` 거부, privacy 제외 반영.
### Task 7: `select_model.py` — `rank(results) -> list` (두 시험 중 나쁜 누락률 오름차순, 동률이면 포즈 mAP). 테스트: 순위.
### Task 8: README (실행 순서 전체) + 전체 테스트.
