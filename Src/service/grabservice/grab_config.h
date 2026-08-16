#ifndef _GRAB_CONFIG_H_
#define _GRAB_CONFIG_H_

/* A/C zone motion configuration. Position: m; pitch: rad. */

/* A zone: keep the existing measured values unchanged. */
#define A_TEMP_Z             0.20f
#define A_TEMP_PITCH         0.0f
#define A_RETRY_PITCH        1.0472f
#define A_OBSERVE_X          0.0f
#define A_OBSERVE_Y_ABS      0.24f
#define A_OBSERVE_Z          0.10f
#define A_OBSERVE_PITCH      1.20f
#define A_GRAB_X             0.0f
#define A_GRAB_Y_ABS         0.41f
#define A_GRAB_Z             0.0f
#define A_GRAB_PITCH         0.0f
#define A_LIFT_Z             0.18f
#define A_LIFT_PITCH         0.0f
#define A_PIXEL_THRESH       100
#define A_RELEASE_X          0.20f
#define A_RELEASE_Y          0.0f
#define A_RELEASE_Z          0.20f
#define A_RELEASE_PITCH      1.0472f
#define A_HOME_X             0.25f
#define A_HOME_Y             0.0f
#define A_HOME_Z             0.20f
#define A_HOME_PITCH         0.0f
#define A_GRIP_OPEN_ANGLE    60U
#define A_GRIP_CLOSE_ANGLE   98U

/* C zone: tune these without changing A zone. */
#define C_TEMP_Z             0.20f
#define C_TEMP_PITCH         0.0f
#define C_RETRY_PITCH        1.10f
#define C_OBSERVE_X          0.0f
#define C_OBSERVE_Y_ABS      0.13f
#define C_OBSERVE_Z          0.14f
#define C_OBSERVE_PITCH      1.10f
#define C_GRAB_RADIUS        0.33f
#define C_GRAB_Z             0.0f
#define C_GRAB_PITCH         0.0f
#define C_LIFT_Z             0.18f
#define C_LIFT_PITCH         0.0f
#define C_PIXEL_THRESH       100
#define C_RELEASE_X          0.20f
#define C_RELEASE_Y          0.0f
#define C_RELEASE_Z          0.20f
#define C_RELEASE_PITCH      1.0472f
#define C_HOME_X             0.25f
#define C_HOME_Y             0.0f
#define C_HOME_Z             0.20f
#define C_HOME_PITCH         0.0f
#define C_GRIP_OPEN_ANGLE    60U
#define C_GRIP_CLOSE_ANGLE   95U

#endif
