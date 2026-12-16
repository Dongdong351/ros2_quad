#pragma once

namespace quad_core {

// Real-time safe: no allocation, no exceptions, no locks.
double min_jerk(double tau);                                          // tau를 [0, 1]로 자른 뒤 10τ³ − 15τ⁴ + 6τ⁵
double min_jerk_duration(double delta, double v_max, double a_max);   // 속도·가속도 한계를 지키는 최소 시간
double blend_kp(double start, double target, double s);               // 유연도(1/kp)를 선형으로. 0 이하 게인이 있으면 선형
double lerp(double a, double b, double s);

}  // namespace quad_core
