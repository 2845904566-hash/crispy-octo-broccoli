/* R07: retain tested wheel CPR/signs; tune station times, rod strokes and yaw trim here. */
#ifndef CALIBRATION_H
#define CALIBRATION_H
#define CALIBRATION_VALID 1
#define CAL_CPR {920.8f,913.2f,929.8f,890.2f}
#define CAL_ENCODER_SIGN {-1,1,-1,1}
#define CAL_MOTOR_SIGN {1,1,1,1}
#define CAL_GRAY_BLACK_LEVEL 1
#define CAL_GRAY_REVERSE 0
#define CAL_APPLY(p) do { \
    (p)->cruise_mps = 0.10f; \
    (p)->curve_mps = 0.055f; \
    (p)->forward_yaw_trim = 0.020f; \
    (p)->station_follow_ms[0] = 1000u; \
    (p)->station_follow_ms[1] = 1000u; \
    (p)->station_follow_ms[2] = 1000u; \
    (p)->station_follow_ms[3] = 1000u; \
    (p)->station_follow_ms[4] = 1000u; \
    (p)->tt_initial_ms[0] = 1300u; \
    (p)->tt_initial_ms[1] = 1300u; \
    (p)->tt_push_ms[0] = 1600u; \
    (p)->tt_push_ms[1] = 1600u; \
    (p)->tt_extend_ms[0] = 1600u; \
    (p)->tt_extend_ms[1] = 1600u; \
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
