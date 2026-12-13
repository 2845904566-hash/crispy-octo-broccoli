/* R25 release (R10 base): retain tested wheel CPR/signs; tune station times, rod strokes and yaw trim here. */
#ifndef CALIBRATION_H
#define CALIBRATION_H
#define CALIBRATION_VALID 1
#define CAL_CPR {920.8f,913.2f,929.8f,890.2f}
#define CAL_ENCODER_SIGN {-1,1,-1,1}
#define CAL_MOTOR_SIGN {1,1,1,1}
#define CAL_GRAY_BLACK_LEVEL 1
#define CAL_GRAY_REVERSE 0
#define CAL_APPLY(p) do { \
    (p)->cruise_mps = 0.14f; \
    (p)->curve_mps = 0.075f; \
    (p)->first4_extra_m = 0.010f; \
    (p)->fifth_advance_m = 0.030f; \
    (p)->fifth_turn_scale = 0.7330317f; \
    (p)->fifth_turn_max_rps = 0.350f; \
    (p)->drop_mps = 0.100f; \
    (p)->drop_m = 0.250f; \
    (p)->clear_left_m = 0.200f; \
    (p)->exit_m = 0.300f; \
    (p)->exit_mps = 0.250f; \
    (p)->exit_brake_mps2 = 0.250f; \
    (p)->forward_yaw_trim = 0.020f; \
    (p)->station_follow_ms[0] = 1100u; \
    (p)->station_follow_ms[1] = 1100u; \
    (p)->station_follow_ms[2] = 1100u; \
    (p)->station_follow_ms[3] = 1100u; \
    (p)->station_follow_ms[4] = 800u; \
    (p)->tt_initial_ms[0] = 1000u; \
    (p)->tt_initial_ms[1] = 1000u; \
    (p)->tt_push_ms[0] = 1000u; \
    (p)->tt_push_ms[1] = 1000u; \
    (p)->tt_extend_ms[0] = 1000u; \
    (p)->tt_extend_ms[1] = 1000u; \
    (p)->yaw_kd = 0.20f; \
    (p)->stop_at_markers = true; \
    (p)->finish_after_markers = 5; \
    (p)->finish_offset_m = 0.0f; \
    (p)->marker_min_black = 7; \
    (p)->finish_black_ms = 0u; \
    (p)->station_pause_ms = 3000u; \
    (p)->station_offset_m[0] = 0.000f; \
    (p)->station_offset_m[1] = 0.000f; \
    (p)->station_offset_m[2] = 0.000f; \
    (p)->station_offset_m[3] = 0.000f; \
    (p)->station_offset_m[4] = 0.000f; \
} while(0)
#endif
