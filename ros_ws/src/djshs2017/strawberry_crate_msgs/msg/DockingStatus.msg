# 도킹 상태 (임시). 통합 명세 DockingStatus 와 같은 필드. EventMeta 자리는 header.
# 오차 = 교환대 좌표계에서 본 로봇 도킹 지점의 자세. 정확히 도킹하면 0, 교환대에서 멀수록 error_x_m 이 음수다.
std_msgs/Header header
string robot_id
string station_id
float32 error_x_m
float32 error_y_m
float32 error_yaw_rad
bool measurement_valid       # 자세가 제때 들어와 위 오차를 믿을 수 있다
bool rear_clear              # ⚠ 뒤쪽 확인 센서가 없어 항상 true (도킹 해제 때 뒤 로봇은 좌표로 본다)
float32 checked_retreat_distance_m   # 도킹 자리 ~ 접근점 거리
bool retreat_path_reserved   # dock 구간과 접근점을 이 로봇이 예약하고 있다
bool estop_active            # ⚠ 비상정지 입력이 없어 항상 false
bool docked                  # 멈춘 뒤 오차가 X/Y ±3 mm, yaw ±0.5° 안으로 판정됐고 아직 떠나지 않았다
