# 상자 상태 (v3 strawberry_loading_minkwan.md 4.1 ④ + 설계 9.5 제안). 임시 — 팀 합의 후 strawberry_msgs로 옮긴다.
# v3 대비: EventMeta(미정의) 뺌, zone_count·eligible_zones 추가.
# 높이맵 구역 모델 (⚠ 7.1 #2 민관 합의 필요):
#   capacity        = zone_count × 구역당 상한 (zone_manager.yaml max_berries_per_zone, 기본 2 → 30). 상한 0이면 zone_count
#   loaded_count    = COMMIT OCCUPIED된 딸기 수 (손상 포함, 굴러간 것 포함)
#   reserved_count  = 지금 예약 중인 구역 수 (만료 포함)
#   quarantined_count = 격리 구역 수
#   remaining_slots = eligible_zones (최신 높이맵에서 지금 고를 수 있는 구역 수)
#   v3 관계식 remaining_slots = capacity − loaded − reserved − quarantined 는 쓰지 않는다.

string crate_id
string robot_id
string status                 # EMPTY, ACTIVE, FULL (AT_STATION, QUARANTINED는 이 노드가 쓰지 않음)
uint16 capacity
uint16 loaded_count
uint16 damaged_count
uint16 reserved_count
uint16 quarantined_count
uint16 remaining_slots
bool is_locked
uint64 state_version

uint16 zone_count
uint16 eligible_zones
