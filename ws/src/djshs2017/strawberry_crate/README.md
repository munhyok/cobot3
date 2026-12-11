# strawberry_crate

상자 내부 깊이 카메라 높이맵으로 딸기를 놓을 구역을 고르고 적재를 확인하는 패키지.
설계: [`docs/flowchart/crate_height_map_camera_design.md`](../../../../docs/flowchart/crate_height_map_camera_design.md)

## 기능별 단독 테스트

다른 파트와 병합하기 전까지 **기능마다 따로** 돌려볼 수 있게 만든다.

- 각 기능은 `strawberry_crate/core/`의 파일 하나와 `test/`의 테스트 파일 하나로 짝을 이룬다.
- 테스트 파일은 ROS·colcon 설치 없이 **그 파일 하나만** 실행해도 된다 (numpy, PyYAML만 필요).
- pytest가 없어도 `python3 test/<파일>`로 실행된다.

이 폴더(`strawberry_crate/`)에서 실행한다.

| 기능 | 파일 | 단독 테스트 | 직접 돌려보기 | 상태 |
|---|---|---|---|---|
| 구역 격자 (설계 9.2, 9.3) | `core/zone_grid.py` | `python3 test/test_zone_grid.py` | `python3 scripts/generate_zone_grid.py --png zones.png --camera-side 1 --arm-side -1` | 완료 |
| 카메라 모델·역투영 (설계 8.4) | `core/camera_model.py` | `python3 test/test_camera_model.py` | 설정 `config/crate_cam.yaml` | 완료 |
| 프레임 필터 (설계 8.4 a~b) | `core/depth_filter.py` | `python3 test/test_depth_filter.py` | | 완료 |
| 바닥 평면·T0 점검 (설계 8.4 T0, 5.1, 9.5) | `core/floor_plane.py` | `python3 test/test_floor_plane.py` | 합성 장면 `test/synthetic_scene.py` | 완료 |
| 높이맵 (설계 8.4 e~k, b_z) | `core/height_map.py` | `python3 test/test_height_map.py` | 합성 장면에 딸기 타원체·라벨 | 완료 |
| 딸기 마스크 (설계 8.5 ②) | `core/crate_segmenter.py` | `python3 test/test_crate_segmenter.py` | 설정 `config/crate_segmenter.yaml`, 합성 장면 컬러 렌더링 `render_rgb` | 완료 |
| 구역 선택 (설계 9.4) | `core/zone_selector.py` | `python3 test/test_zone_selector.py` | | 완료 |
| 적재 이중 확인 (설계 8.5 ③) | `core/placement_verifier.py` | `python3 test/test_placement_verifier.py` | T1·T2 합성 장면, 쌓임 예외 포함 | 완료 |
| D435 노이즈 모델 (설계 8.6) | `core/noise_model.py` | `python3 test/test_noise_model.py` | 높이맵 통합 확인 포함 (k = 3, ±5 mm) | 완료 |

전체 실행: `python3 -m pytest test -q`

## 구역 격자 만들기

1. `config/crate_type.yaml`에 실측한 상자 안쪽 치수를 넣는다 (지금은 600 × 400 상자 예시값).
2. `python3 scripts/generate_zone_grid.py`를 실행하면 `config/zones_<crate_type>.yaml`이 만들어진다.
3. 이 YAML은 직접 고치지 않는다. 불러올 때 입력값으로 다시 계산해 값이 다르면 거부한다.
