/* Native regression fixture only. Never copied into the real firmware source. */
#ifndef CALIBRATION_H
#define CALIBRATION_H
#define CALIBRATION_VALID 0
#define CAL_CPR {0.0f,0.0f,0.0f,0.0f}
#define CAL_ENCODER_SIGN {1,1,1,1}
#define CAL_MOTOR_SIGN {1,-1,1,-1}
#define CAL_GRAY_BLACK_LEVEL 0
#define CAL_GRAY_REVERSE 0
#define CAL_APPLY(p) do { (void)(p); } while(0)
#endif
