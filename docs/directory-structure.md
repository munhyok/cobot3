# cobot3 디렉토리 구조

- 생성일: 2026-12-17
- 범위: 저장소 루트(`cobot3/`) 전체, **폴더만** 전체 깊이로 표기 (파일 제외)
- 기준: git이 추적하는 파일 + 아직 추적되지 않았지만 `.gitignore`에 걸리지 않은 파일이 들어 있는 폴더
  (`build/`, `install/`, `log/`, `__pycache__/` 등 `.gitignore` 대상과 빈 폴더는 제외)
- `.venv/`(파이썬 가상환경)는 git에 추적되고 있지만 라이브러리 폴더뿐이라 하위 폴더를 생략함
- 폴더 수: 323개

```text
cobot3/
├── backend/
│   ├── .venv/   # 가상환경: 하위 폴더 생략
│   └── app/
│       ├── core/
│       ├── model/
│       ├── repository/
│       ├── route/
│       ├── schema/
│       └── service/
├── docs/
│   ├── code/
│   ├── flowchart/
│   │   ├── RL/
│   │   ├── future/
│   │   └── v1/
│   ├── isaac/
│   ├── perception/
│   ├── report/
│   │   ├── 딸기_Isaac_딸기에셋_작업히스토리_자료/
│   │   ├── 딸기_Isaac_수확상자_작업히스토리_자료/
│   │   ├── 딸기_Isaac_파지점_작업히스토리_자료/
│   │   ├── 딸기_ML_색상분포뷰어_자료/
│   │   ├── 딸기_ML_실측분포딸기_자료/
│   │   ├── 딸기_ML_실측분포뷰어_자료/
│   │   ├── 딸기_ML_작업히스토리_자료/
│   │   └── 딸기_ML_학습v2_자료/
│   ├── ros2/
│   ├── superpowers/
│   │   ├── plans/
│   │   └── specs/
│   └── troubleshooting/
│       ├── Hoteasik/
│       ├── munhyok/
│       └── taewon/
├── frontend/
│   ├── assets/
│   ├── tools/
│   └── vendor/
│       └── three/
├── isaac_ws/
│   └── isaacpjt/
│       ├── M0609/
│       │   ├── basic/
│       │   ├── descriptor/
│       │   └── robot/
│       │       ├── m0609/
│       │       │   ├── meshes/
│       │       │   │   ├── m0609_collision/
│       │       │   │   └── m0609_white/
│       │       │   └── urdf/
│       │       ├── m0609_rg2/
│       │       │   └── configuration/
│       │       ├── m0609_rg2_cutter/
│       │       │   └── configuration/
│       │       ├── rg2/
│       │       │   ├── meshes/
│       │       │   │   ├── collision/
│       │       │   │   └── visual/
│       │       │   └── urdf/
│       │       └── rsd455/
│       │           └── Materials/
│       │               └── Base/
│       │                   ├── Metals/
│       │                   │   ├── Aluminum_Anodized/
│       │                   │   └── Aluminum_Cast/
│       │                   └── Plastics/
│       └── taewon/
│           └── rl/
├── logs/
├── ros_ws/
│   └── src/
│       ├── Hoteasik/
│       │   ├── domain_gap/
│       │   │   └── tests/
│       │   ├── harvest_eval/
│       │   │   ├── config/
│       │   │   ├── tests/
│       │   │   └── tools/
│       │   ├── isaac/
│       │   │   ├── strawberry_asset/
│       │   │   │   ├── color_calib/
│       │   │   │   └── tests/
│       │   │   └── world/
│       │   ├── ml/
│       │   │   ├── data/
│       │   │   ├── docs/
│       │   │   ├── evaluation/
│       │   │   ├── inference/
│       │   │   ├── models/
│       │   │   ├── tests/
│       │   │   ├── third_party/
│       │   │   │   ├── HWD/
│       │   │   │   └── lsnet/
│       │   │   │       └── model/
│       │   │   └── train/
│       │   ├── models/
│       │   ├── perception/
│       │   ├── ripeness_v2/
│       │   │   └── tests/
│       │   ├── scan_grasp/
│       │   │   ├── launch/
│       │   │   ├── logs/
│       │   │   └── tests/
│       │   ├── sim_adapt/
│       │   │   └── tests/
│       │   └── strawberry_msgs/
│       │       └── srv/
│       ├── RL/
│       │   ├── agents/
│       │   ├── assets/
│       │   ├── checkpoints/
│       │   │   ├── pc2_o1_push_s42/
│       │   │   ├── pc2_o3_retract_s42/
│       │   │   ├── pc2_smoke_o1/
│       │   │   └── pc2_smoke_o3/
│       │   ├── configs/
│       │   ├── deps/
│       │   │   ├── config/
│       │   │   ├── harvest_test/
│       │   │   ├── scan_grasp/
│       │   │   ├── strawberry_harvest/
│       │   │   └── strawberry_zone_harvest_v2/
│       │   ├── envs/
│       │   ├── hrl_harvest/
│       │   ├── logs/
│       │   │   ├── pc1_approach_seed0/
│       │   │   ├── pc1_observe_seed0/
│       │   │   ├── pc1_push_seed0/
│       │   │   ├── pc1_retract_seed0/
│       │   │   ├── pc2_approach_seed0/
│       │   │   ├── pc2_o1_push_s42/
│       │   │   ├── pc2_o3_retract_s42/
│       │   │   ├── pc2_oc_pure2_seed0/
│       │   │   ├── pc2_oc_pure4_seed0/
│       │   │   ├── pc2_push_seed0/
│       │   │   ├── pc2_retract_seed0/
│       │   │   ├── pc2_smoke_o1/
│       │   │   └── pc2_smoke_o3/
│       │   ├── scripts/
│       │   ├── tests/
│       │   └── training_resume_bundle/
│       ├── djshs2017/
│       │   └── strawberry_sim/
│       │       └── docs_img/
│       ├── integration/
│       │   ├── integration_v2/
│       │   │   ├── config/
│       │   │   ├── integration_v2/
│       │   │   ├── launch/
│       │   │   ├── maps/
│       │   │   ├── resource/
│       │   │   ├── test/
│       │   │   └── tools/
│       │   ├── integration_v3/
│       │   │   ├── config/
│       │   │   ├── integration_v3/
│       │   │   ├── launch/
│       │   │   ├── maps/
│       │   │   ├── resource/
│       │   │   ├── test/
│       │   │   └── tools/
│       │   ├── strawberry_integration/
│       │   │   ├── docs/
│       │   │   ├── launch/
│       │   │   ├── resource/
│       │   │   ├── strawberry_integration/
│       │   │   └── test/
│       │   ├── strawberry_zone_harvest/
│       │   │   ├── config/
│       │   │   ├── launch/
│       │   │   ├── maps/
│       │   │   ├── resource/
│       │   │   ├── strawberry_zone_harvest/
│       │   │   ├── test/
│       │   │   └── tools/
│       │   └── strawberry_zone_harvest_v2/
│       │       ├── config/
│       │       ├── launch/
│       │       ├── maps/
│       │       ├── resource/
│       │       ├── strawberry_zone_harvest_v2/
│       │       ├── test/
│       │       └── tools/
│       ├── munhyok/
│       │   ├── harvest_test/
│       │   ├── strawberry_harvest/
│       │   │   ├── config/
│       │   │   ├── launch/
│       │   │   ├── resource/
│       │   │   └── strawberry_harvest/
│       │   └── strawberry_harvest_msgs/
│       │       ├── action/
│       │       └── srv/
│       └── taewon/
│           └── taewon_nav_vision/
│               ├── config/
│               ├── docs/
│               │   ├── dev_log/
│               │   ├── enhancement/
│               │   ├── notes/
│               │   ├── presentation/
│               │   └── troubleshooting/
│               ├── launch/
│               ├── maps/
│               ├── resource/
│               ├── rviz/
│               ├── taewon_nav_vision/
│               └── test/
├── world/
│   ├── box/
│   │   ├── clumps/
│   │   │   └── lowpoly/
│   │   ├── legacy_v1/
│   │   │   ├── clumps/
│   │   │   │   └── lowpoly/
│   │   │   └── textures/
│   │   └── textures/
│   ├── greenhouse/
│   │   └── house_dev_1m_02_beds/
│   ├── integration/
│   ├── light/
│   ├── materials/
│   ├── plant/
│   │   └── v3_plant_01/
│   ├── robot/
│   │   └── M0609/
│   │       ├── m0609_rg2_cutter/
│   │       │   └── configuration/
│   │       └── rsd455/
│   │           └── Materials/
│   │               └── Base/
│   │                   ├── Metals/
│   │                   │   ├── Aluminum_Anodized/
│   │                   │   └── Aluminum_Cast/
│   │                   └── Plastics/
│   ├── strawberries/
│   │   └── textures/
│   ├── strawberries_final_c/
│   │   └── textures/
│   ├── strawberries_realdist/
│   │   └── textures/
│   ├── strawberries_realdist_c/
│   │   └── textures/
│   ├── strawberries_stageeval_c/
│   │   └── textures/
│   ├── strawberries_v2train/
│   │   └── textures/
│   ├── strawberries_v2train_b/
│   │   └── textures/
│   ├── strawberries_v2train_c/
│   │   └── textures/
│   ├── taewon_part_test/
│   ├── variants/
│   │   ├── final_c40/
│   │   ├── final_c50/
│   │   ├── final_c60/
│   │   ├── final_c70/
│   │   ├── final_c80/
│   │   ├── final_c90/
│   │   ├── v1/
│   │   ├── v2/
│   │   ├── v2_realdist/
│   │   ├── v2_realdist_c/
│   │   ├── v2_ripe4/
│   │   ├── v2_ripe4_b/
│   │   ├── v2_ripe4_c/
│   │   └── v2_stageeval_c/
│   └── y_station/
│       ├── assets/
│       └── docs_img/
└── ws/
    └── src/
        └── djshs2017/
            ├── docs/
            │   └── task/
            ├── strawberry_crate/
            │   ├── config/
            │   ├── docs_img/
            │   ├── isaac/
            │   ├── launch/
            │   ├── resource/
            │   ├── scripts/
            │   ├── strawberry_crate/
            │   │   ├── core/
            │   │   └── nodes/
            │   └── test/
            ├── strawberry_crate_msgs/
            │   ├── action/
            │   ├── msg/
            │   └── srv/
            ├── strawberry_place/
            │   ├── config/
            │   ├── isaac/
            │   ├── resource/
            │   ├── scripts/
            │   ├── strawberry_place/
            │   │   ├── core/
            │   │   └── nodes/
            │   └── test/
            ├── strawberry_sim/
            │   ├── house_dev_1m_02_beds/
            │   ├── out/
            │   │   ├── house_dev_1m_02_beds/
            │   │   ├── house_dev_1m_beds/
            │   │   ├── house_dev_beds/
            │   │   ├── path_portability_checks/
            │   │   │   └── baseline/
            │   │   └── strawberry_house_beds/
            │   └── third_party/
            │       ├── d4_profiles/
            │       └── mir_description/
            │           ├── meshes/
            │           │   ├── collision/
            │           │   └── visual/
            │           └── urdf/
            │               └── include/
            └── strawberry_transport/
                ├── config/
                ├── resource/
                ├── strawberry_transport/
                │   ├── core/
                │   └── nodes/
                └── test/
```
