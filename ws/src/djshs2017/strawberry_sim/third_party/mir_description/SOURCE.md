# mir_description (MiR250 URDF) 출처

| 항목 | 값 |
|---|---|
| 원본 | <https://github.com/DFKI-NI/mir_robot> 의 `mir_description` 패키지 |
| 브랜치 / 커밋 | `noetic` / `0f32785392019e19dc8919e573f63ab3c85b5c0c` (2026-11-17) |
| 라이선스 | BSD-3-Clause (`LICENSE`, DFKI GmbH) |
| 관리 | DFKI (독일 인공지능연구소). MiR 제조사 공식 자료가 아님 |

## 왜 noetic(ROS 1) 브랜치인가

MiR250 URDF·메시(`mir_type:=mir_250`)는 `noetic` 브랜치에만 있습니다. ROS 2 브랜치(`humble`, `rolling`)는 2021-06 이후 갱신이 없고 MiR100 만 있습니다.
URDF/xacro 파일은 ROS 버전과 상관없어서 Jazzy 의 `xacro` 로 그대로 처리됩니다.

## 가져온 것 / 뺀 것

- 가져옴: `urdf/`, `meshes/visual/{mir_250_base, caster_wheel_base, sick_lms-100}.stl`, `meshes/collision/{mir_250_base, caster_wheel_base}.stl`, `package.xml`, `CMakeLists.txt`, `CHANGELOG.rst`, `LICENSE`(저장소 루트)
- 뺌: MiR100 메시, `launch/`, `config/`, `rviz/` (ROS 1 전용, 시뮬레이션에 불필요)
- 원본 파일은 고치지 않았습니다.

## 추가한 파일

- `urdf/mir_250.urdf` — `python3 mir250_asset.py urdf` 로 생성 (xacro, `mir_type:=mir_250`).
  Gazebo 플러그인·transmission 제거, `base_footprint` 제거(→ `base_link` 가 루트, 원점은 바닥), 메시 경로 `package://` → 상대 경로.
  저장소에 넣어 두었으므로 Isaac Sim 쪽 컴퓨터에는 ROS 가 없어도 됩니다.

## 알아 둘 점

- URDF 의 `surface` 링크 높이 0.352 m 는 MiR100 값 그대로입니다. MiR250 실제 윗면은 메시 기준 **0.300 m** 이고, 우리 코드(`mir250_asset.MIR250.top_z`)는 메시 값을 씁니다.
- 레이저 덮개 메시가 차체 윗면보다 7 mm 높습니다. 상단 모듈과는 충돌 필터로 처리했습니다(`robot_a_conveyor.build_robot_a`).
