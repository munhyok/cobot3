# 로봇 상태 (임시). 통합 명세 RobotStatus 와 같은 필드. EventMeta 가 아직 없어 header 로 대신한다.
std_msgs/Header header
string robot_id
string robot_type            # LOADER
string formation_position    # FRONT, REAR. 모르면 ""
string state                 # 임무가 없으면 IDLE. 있으면 "<단계>/<상태>" (예: TRANSPORT/DRIVING, DOCKING/APPROACH)
geometry_msgs/PoseStamped pose
geometry_msgs/Twist twist
bool stopped                 # 선속도 0.003 m/s, 각속도 0.01 rad/s 미만
bool motion_locked           # ⚠ 주행 잠금 서비스가 아직 없어 항상 false
string lock_owner
bool arm_clear               # 적재 로봇에는 팔이 없어 항상 true
bool healthy                 # 자세(odom)가 제때 들어오고 있다
bool comm_ok
string active_crate_id
uint64 state_version         # state 가 바뀔 때마다 1 씩 는다
