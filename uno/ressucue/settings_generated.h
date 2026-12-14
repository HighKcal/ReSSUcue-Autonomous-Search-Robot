// configs/motion.json의 motion에서 자동 생성. 직접 편집하지 마세요.
#pragma once
#include <stdint.h>
namespace cfg {
constexpr int32_t base_pwm = 183L;
constexpr int32_t reverse_pwm = 183L;
constexpr int32_t straight_bias = -9L;
constexpr int32_t align_pwm = 170L;
constexpr int32_t align_tolerance_edges = 1L;
constexpr int32_t align_max_edges = 3L;
constexpr int32_t minimum_pwm = 170L;
constexpr int32_t straight_sample_ms = 200L;
constexpr int32_t straight_deadband_edges = 1L;
constexpr int32_t straight_pwm_per_edge = 4L;
constexpr int32_t straight_trim_limit = 12L;
constexpr int32_t straight_slew_pwm = 8L;
constexpr int32_t um_per_edge = 9425L;
constexpr int32_t track_mm = 171L;
constexpr int32_t turn_pwm = 190L;
constexpr int32_t turn_min_pwm = 170L;
constexpr int32_t turn_decel_mm = 40L;
constexpr int32_t turn_coast_mm = 4L;
constexpr int32_t ramp_pwm_per_second = 900L;
constexpr int32_t control_period_ms = 20L;
constexpr int32_t settle_ms = 220L;
constexpr int32_t front_stop_mm = 150L;
constexpr int32_t turn_clearance_mm = 80L;
constexpr int32_t resume_margin_mm = 20L;
constexpr int32_t recovery_samples = 2L;
constexpr int32_t range_age_ms = 1000L;
constexpr int32_t telemetry_ms = 100L;
constexpr int32_t mapping = 12L;
constexpr int32_t forward_straight_bias = -9L;
constexpr int32_t forward_straight_sample_ms = 100L;
constexpr int32_t forward_straight_deadband_edges = 1L;
constexpr int32_t forward_straight_pwm_per_edge = 6L;
constexpr int32_t forward_straight_trim_limit = 18L;
constexpr int32_t forward_straight_slew_pwm = 12L;
constexpr int32_t forward_align_pwm = 150L;
}
