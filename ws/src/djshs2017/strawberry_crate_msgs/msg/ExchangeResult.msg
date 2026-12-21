# 상자 교환 결과 (임시). 통합 명세 ExchangeResult 와 같은 필드 + session_id · mission_id. EventMeta 자리는 header.
std_msgs/Header header
string session_id
string mission_id
string robot_id
string formation_position
int8 exit_direction
string crate_id              # 가져간 (찬) 상자
string new_crate_id          # 받아 온 빈 상자. 교환 전에 끝났으면 ""
string station_id
bool success
string status                # DONE, FAILED, CANCELED
string error_code
float32 duration_sec
float32 travel_distance_m
uint8 retry_count            # 재도킹 횟수 + 복귀 재계획 횟수
bool docking_measurement_valid       # 접근점에 선 적이 있어 아래 오차가 있다
float32 docking_error_x_m
float32 docking_error_y_m
float32 docking_error_yaw_rad
string final_transfer_phase  # 끝났을 때의 단계: TRANSPORT, DOCKING, EXCHANGE, RETURN, DONE
bool robot_snapshot_valid
strawberry_crate_msgs/RobotStatus robot_after
strawberry_crate_msgs/CrateStatus[] crates_after   # ⚠ 상자 상태를 아는 노드가 아직 없어 비어 있다
