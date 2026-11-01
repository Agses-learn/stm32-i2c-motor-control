#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* Measure between the left and right wheel contact lines, in millimetres.
 * Zero keeps rotation commands disabled until the real chassis is measured. */
#define CHASSIS_WHEEL_TRACK_MM 185U

/* Set these from measurements or the driver board documentation.
 * Zero keeps encoder odometry invalid until calibration is complete. */
#define CHASSIS_WHEEL_DIAMETER_MM 65U
#define CHASSIS_ENCODER_CPR_A 1024U
#define CHASSIS_ENCODER_CPR_B 1024U
#define CHASSIS_ENCODER_CPR_C 1024U
#define CHASSIS_ENCODER_CPR_D 1024U

/* Sign of each cumulative encoder count when that wheel moves forward. */
#define CHASSIS_ENCODER_SIGN_A (-1)
#define CHASSIS_ENCODER_SIGN_B (-1)
#define CHASSIS_ENCODER_SIGN_C (-1)
#define CHASSIS_ENCODER_SIGN_D (-1)

/* Existing BaseControl_SetCommand() negated all four motor commands.
 * Confirm each direction with the wheels lifted before driving on the floor. */
#define CHASSIS_MOTOR_SIGN_A (-1)
#define CHASSIS_MOTOR_SIGN_B (-1)
#define CHASSIS_MOTOR_SIGN_C (-1)
#define CHASSIS_MOTOR_SIGN_D (-1)
#define CHASSIS_MAX_WHEEL_MM_S 500U

/* Temporary calibration mode. Set to 0 after CPR and direction signs are
 * confirmed. Keep the wheels lifted while the motor direction test runs. */
#define CHASSIS_CALIBRATION_DEBUG 0U
#define CHASSIS_CALIBRATION_MOTOR_TEST_SPEED 10U
#define CHASSIS_CALIBRATION_MOTOR_TEST_MS 1000U

#if CHASSIS_MAX_WHEEL_MM_S == 0 || CHASSIS_MAX_WHEEL_MM_S > 1270
#error CHASSIS_MAX_WHEEL_MM_S must fit the motor board signed speed byte
#endif

#if (CHASSIS_MOTOR_SIGN_A != 1 && CHASSIS_MOTOR_SIGN_A != -1) || \
    (CHASSIS_MOTOR_SIGN_B != 1 && CHASSIS_MOTOR_SIGN_B != -1) || \
    (CHASSIS_MOTOR_SIGN_C != 1 && CHASSIS_MOTOR_SIGN_C != -1) || \
    (CHASSIS_MOTOR_SIGN_D != 1 && CHASSIS_MOTOR_SIGN_D != -1)
#error Every CHASSIS_MOTOR_SIGN must be +1 or -1
#endif

#if (CHASSIS_ENCODER_SIGN_A != 1 && CHASSIS_ENCODER_SIGN_A != -1) || \
    (CHASSIS_ENCODER_SIGN_B != 1 && CHASSIS_ENCODER_SIGN_B != -1) || \
    (CHASSIS_ENCODER_SIGN_C != 1 && CHASSIS_ENCODER_SIGN_C != -1) || \
    (CHASSIS_ENCODER_SIGN_D != 1 && CHASSIS_ENCODER_SIGN_D != -1)
#error Every CHASSIS_ENCODER_SIGN must be +1 or -1
#endif

#endif
