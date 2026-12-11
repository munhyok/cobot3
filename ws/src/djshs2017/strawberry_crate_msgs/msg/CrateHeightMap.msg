# 상자 높이맵 한 번의 측정 결과 (설계 문서 4.3). 임시 패키지 — 팀 합의 후 strawberry_msgs로 옮긴다.
# 설계 4.3 대비: EventMeta(미정의) 대신 request_id, 구역별 충돌 높이·grid_hash·reused 추가.

uint8 ZONE_VALID=0
uint8 ZONE_UNKNOWN=1        # 커버리지 부족

std_msgs/Header header      # frame_id = <r>/crate_seat, stamp = 판정에 쓴 마지막 프레임 시각
string request_id
string robot_id             # robot_a, robot_b
string crate_id
string reason               # BASELINE, PRE_SELECT, POST_PLACE
string grid_hash            # 구역 격자 YAML의 grid_hash (zone 순서·위치 확인용)

geometry_msgs/Point[] zone_centers   # 구역 id 순서, z = 0
float32[] zone_height_m              # 구역 측정 창 최고 높이 − T0 편향. NaN = UNKNOWN
float32[] zone_collision_height_m    # 구역 충돌 창 최고 높이 (구역 선택 손가락 규칙). NaN = UNKNOWN
float32[] zone_release_height_m      # 놓는 높이: 구역 중심 반경 25 mm 원 안의 최고 높이 − T0 편향. ReserveSlot.slot_pose.z
float32[] zone_valid_ratio           # 측정 창 커버리지 0~1
uint8[] zone_state                   # ZONE_VALID / ZONE_UNKNOWN

uint16 berry_instance_count # 마스크에서 센 딸기 인스턴스 수
string mask_source          # gt_semantic, hsv, model
bool valid
bool uncertain              # 안정화 시간 초과 → 다음 선택 전 T1 강제
bool reused                 # PRE_SELECT에서 저장된 높이맵을 그대로 돌려줌
string error_code
