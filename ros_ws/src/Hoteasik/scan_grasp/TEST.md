# scan_grasp 단위 테스트 목록

"준비" (README) 를 마친 터미널, scan_grasp 폴더에서 (30 passed):

```bash
.venv/bin/python -m pytest tests -q
```

기존 v1 테스트 13 개 + v2 (꼭지에서 고정 거리 파지점) 테스트 17 개.
v2 테스트는 가짜 깊이 이미지와 카메라 행렬로 계산만 확인한다 (Isaac Sim·실제 카메라 아님).

## v1 (13 개)

### `tests/test_pipeline.py` (12 개)

| # | 테스트 | 확인 내용 |
|---|---|---|
| 1 | `test_pack_unpack_roundtrip` | 탐지 결과 → 서비스 응답 배열 → 다시 되돌리면 원래 값과 같다 |
| 2 | `test_pack_empty_result` | 탐지가 없으면 빈 배열 |
| 3 | `test_pack_without_keypoints_gives_nan` | 키포인트가 없으면 nan 으로 채우고, 되돌리면 `kpts = None` |
| 4 | `test_unpack_missing_keypoint_gives_none` | 꼭지 좌표가 nan 인 딸기는 `kpts = None` |
| 5 | `test_unpack_length_mismatch_raises` | 배열 길이가 안 맞으면 `ValueError` |
| 6 | `test_ripeness_of` | 숙도: 익은 딸기는 신뢰도 그대로, 안 익은 딸기는 1 − 신뢰도 |
| 7 | `test_frame_is_after_same_or_later` | 촬영 요청 시각과 같거나 이후에 찍힌 프레임은 받는다 |
| 8 | `test_frame_is_after_earlier_is_false` | 요청 시각보다 먼저 찍힌 프레임은 버린다 |
| 9 | `test_add_grasps_flat_depth` | v1 `add_grasps`: 평평한 깊이에서 꼭지·줄기 점 가운데, 키포인트 없으면 None |
| 10 | `test_select_targets_filters_and_sorts` | 숙도 미달·파지점 없는 딸기 제외, 신뢰도 높은 순 정렬 |
| 11 | `test_select_targets_empty_when_all_unripe` | 모두 안 익었으면 빈 목록 |
| 12 | `test_make_berry_id` | `berry_id` 형식 `초_나노초_순번` |

### `tests/test_grasp_point_server.py` (1 개)

| # | 테스트 | 확인 내용 |
|---|---|---|
| 13 | `test_unexpected_exception_is_stored_not_raised` | 예상 못 한 예외가 나도 노드가 죽지 않고 `PIPELINE_ERROR` 결과로 저장 |

## v2 (17 개)

### `tests/test_grasp_v2.py` (13 개): 파지점 계산

카메라 초점 100 px, 깊이 0.5 m (1 px = 5 mm). 고정 거리 `GRASP_DIST_M` = 1.5 cm.

| # | 테스트 | 확인 내용 |
|---|---|---|
| 1 | `test_far_stem_gives_fixed_distance_toward_stem` | 줄기 점이 10 cm 위 (분기점) 여도 파지점은 꼭지에서 1.5 cm, 줄기 점 쪽 |
| 2 | `test_far_stem_v2_stays_closer_to_calyx_than_v1` | 같은 경우 v1 은 5 cm, v2 는 그보다 꼭지에 가깝다 |
| 3 | `test_distance_does_not_depend_on_stem_point_distance` | 줄기 점이 5·10·20 cm 어디든 파지점 거리는 1.5 cm |
| 4 | `test_custom_distance` | `dist_m=0.03` 이면 3 cm |
| 5 | `test_near_stem_stops_at_stem_point` | 줄기 점이 5 mm 로 가까우면 줄기 점에서 멈춤 |
| 6 | `test_diagonal_stem_keeps_direction` | 대각선 줄기에서도 꼭지→줄기 점 방향, 거리 1.5 cm |
| 7 | `test_stem_depth_used_when_close_to_calyx` | 줄기 점 깊이가 꼭지와 1 cm 차이 (허용 3 cm 안) 면 줄기 점 깊이 사용 |
| 8 | `test_stem_depth_jump_falls_back_to_calyx_depth` | 줄기 점 깊이가 20 cm 튀면 (배경) 꼭지 깊이로 대신 |
| 9 | `test_missing_stem_depth_falls_back_to_calyx_depth` | 줄기 점 깊이가 없으면 꼭지 깊이로 대신 |
| 10 | `test_no_calyx_depth` | 꼭지 깊이가 없으면 실패, `no_depth` |
| 11 | `test_zero_axis` | 꼭지 = 줄기 점이면 실패, `zero_axis` |
| 12 | `test_depth_scale_mm` | mm 단위 깊이 (`depth_scale=0.001`) 도 m 단위와 같은 결과 |
| 13 | `test_project_uv_inverts_backproject` | 3D 점을 `project_uv` 로 투영하면 원래 이미지 좌표 |

### `tests/test_pipeline_v2.py` (4 개): 파이프라인·서버 연결

| # | 테스트 | 확인 내용 |
|---|---|---|
| 14 | `test_add_grasps_fixed_distance_and_uv` | v2 `add_grasps` 가 3D 파지점 (1.5 cm) 과 이미지 좌표 (3 px 위) 를 넣고, 키포인트 없으면 None |
| 15 | `test_add_grasps_no_depth_gives_no_uv` | 깊이가 없으면 이미지 좌표도 None |
| 16 | `test_pipeline_v2_reexports_v1_helpers` | `pipeline_v2` 가 v1 의 나머지 함수·상수를 그대로 쓴다 |
| 17 | `test_server_v2_swaps_add_grasps` | v2 서버를 import 하면 서버의 `add_grasps` 가 v2 로 바뀐다 (테스트 후 v1 으로 되돌림) |
