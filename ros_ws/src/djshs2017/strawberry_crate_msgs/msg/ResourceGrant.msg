# 예약 권한 (v3 strawberry_loading_minkwan.md 4.1 ⑬). 임시 — 팀 합의 후 strawberry_msgs로 옮긴다.
# 토큰은 예약 서버가 만들며 클라이언트가 임의로 만들지 않는다. 잔여 시간은 참고값이고 최종 유효성은 서버가 판정한다.
string token
string owner_id
string resource_id            # 예: robot_a/crate-001/zone/7
float32 lease_remaining_sec
uint64 resource_version
