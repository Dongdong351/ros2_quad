std_msgs/Header header
uint64 tick
float64[12] q_target
float64[12] dq_target
float64[12] tau_ff
float64[12] kp
float64[12] kd
float32[12] action_raw
uint32[12] feedback_age_ticks
uint64 policy_request_tick      # 마지막으로 적용한 정책 결과의 요청 틱
