# 상자 높이맵 한 번의 측정 결과 (설계 문서 4.3). 임시 패키지 — 팀 합의 후 strawberry_msgs로 옮긴다.
# 설계 4.3 대비: EventMeta(미정의) 대신 request_id, grid_hash 추가.
# 2026-12-14: 손목 카메라·채움 비율 방식에 맞춤 — 충돌 높이·놓는 높이·reused 삭제, 구역 평균 높이 추가.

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
float32[] zone_mean_height_m         # 구역 평균 높이 (채움 비율의 재료). NaN = UNKNOWN
float32[] zone_valid_ratio           # 측정 창 커버리지 0~1
uint8[] zone_state                   # ZONE_VALID / ZONE_UNKNOWN

uint16 berry_instance_count # 마스크에서 센 딸기 인스턴스 수
string mask_source          # gt_semantic, hsv, model
bool valid
bool uncertain              # 안정화 시간 초과 → 마지막 묶음으로 판정한 값
string error_code

# 직전에 놓은 딸기 확인 (MeasureCrate 요청에 target_zone_index가 있었을 때만. 아니면 "" / -1).
# 구역 장부(zone_manager)는 NOT_FOUND를 보면 적재 수를 하나 줄인다 (2026-12-14 추가)
string placement_result     # OCCUPIED, ROLLED, NOT_FOUND, UNCERTAIN
int32 detected_zone_index   # 딸기가 실제로 들어간 구역, 없으면 -1
