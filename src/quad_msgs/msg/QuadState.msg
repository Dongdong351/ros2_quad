std_msgs/Header header
uint8 STATE_PASSIVE=0
uint8 STATE_STAND_UP=1
uint8 STATE_STAND=2
uint8 STATE_ALIGN_JOIN=3
uint8 STATE_WALK=4
uint8 STATE_RETURN=5
uint8 STATE_SIT_DOWN=6
uint8 STATE_ERROR=7
uint8 state
uint8 goal_mode                 # 마지막으로 받아들인 요청
uint16 FAULT_NONE=0
uint16 FAULT_JOINT_FEEDBACK_LOST=1
uint16 FAULT_MOTOR_FAULT=2
uint16 FAULT_MOTOR_NOT_RUNNING=3
uint16 FAULT_JOINT_LIMIT=4
uint16 FAULT_JOINT_VELOCITY=5
uint16 FAULT_IMU_STALE=6
uint16 FAULT_TILT=7
uint16 FAULT_POLICY_INVALID=8
uint16 FAULT_POLICY_LATE=9
uint16 FAULT_LOOP_OVERRUN=10
uint16 FAULT_INPUT_INVALID=11
uint16 FAULT_OPERATOR_STOP=12
uint16 FAULT_IK_FAILED=13
uint16 fault_code               # 현재 고장. 0이면 없음 (11.4절의 코드)
uint16 last_stop_code           # 마지막 정지 사유. Error를 벗어나도 남는다
string last_stop_detail         # 예: "IMU 시간 초과", "FL_knee_pitch 피드백 끊김"
bool motor_overheat_warning     # 한 관절이라도 경고 온도 이상
float32 max_motor_temperature   # °C
float32[3] velocity_command     # 정책이 실제로 본 명령 [vx, vy, wz]
uint32 loop_overrun_count
uint32 policy_deadline_miss_count
