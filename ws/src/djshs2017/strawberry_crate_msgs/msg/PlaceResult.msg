# 최종 적재 결과 (임시). 통합 명세 5.2 ⑦ + blind (docs/interface_loading_exchange.md 3.6).
# EventMeta가 아직 없어 header + task_id + session_id로 대신한다.
std_msgs/Header header
string session_id
string task_id
string berry_id
string robot_id
string crate_id
int32 slot_index             # 구역 번호. 예약 전에 끝났으면 -1
bool success
string status                # PLACED, PLACEMENT_UNCERTAIN, FAILED, CANCELED
string error_code
bool inside_crate            # inside_known이 false면 의미 없음
bool inside_known            # 놓은 직후에는 false: 이 딸기가 들어갔는지는 다음 딸기를 잴 때 확인된다
string quality_status        # UNKNOWN (품질 평가는 아직 없음)
bool drop_height_valid
float32 drop_height_m        # 놓을 때 파지 위치의 상자 바닥 기준 높이
bool contact_force_valid     # 항상 false (힘 센서 없음)
float32 contact_force_n
bool arm_clear               # 팔이 상자 위에서 벗어나 멈췄는가 (ASCEND까지 끝남 또는 내려가기 전에 멈춤)
string slot_state            # OCCUPIED, RELEASED(예약을 풀었음), "" (예약 전에 끝남)
float32 duration_sec
bool crate_snapshot_valid
CrateStatus crate_after
bool blind                   # 측정 없이 놓았는가
bool holding_berry           # 딸기를 아직 쥐고 있는가 (true면 다시 시도할 수 있다) — 통합 명세에 없는 값
