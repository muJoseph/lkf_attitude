/*
 * platform_types.h
 *
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

#ifndef PLATFORM_TYPES_H_
#define PLATFORM_TYPES_H_

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

// MSVC only publishes M_PI when this is set before math.h.
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif

#include <stdint.h>

// C++ already has bool; some C++ toolchains also lack stdbool.h.
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

//////////////////////////////////////////////////////////////////////////////////////////////
//  TYPES
//////////////////////////////////////////////////////////////////////////////////////////////

// Width aliases used by the drivers. Taken from stdint so the folder
// does not depend on an external HAL header.
typedef uint8_t  uint8;
typedef uint16_t uint16;

// Tilt-angle sign compares use these names.
#ifndef TRUE
#define TRUE    1
#endif
#ifndef FALSE
#define FALSE   0
#endif

// GCC/Clang in strict modes, and MSVC without the define above, omit M_PI.
#ifndef M_PI
#define M_PI    3.14159265358979323846
#endif

// Axis layout for tilt math: accel is indexed as [x, y, z].
#define X_AXIS_IDX                      0
#define Y_AXIS_IDX                      1
#define Z_AXIS_IDX                      2
#define NUM_AXES                        3

// Airframe sign of the accelerometer tilt angles. Pitch is inverted; roll is not.
#define INVERT_ACCEL_PITCH_ANGLE_SIGN    TRUE
#define INVERT_ACCEL_ROLL_ANGLE_SIGN     FALSE

typedef enum
{
    PLATFORM_ERR_NONE             = (uint16)0,
    PLATFORM_ERR_MALLOC_FAILED    = (uint16)1,
    PLATFORM_ERR_NOT_IMPLEMENTED  = (uint16)2,
    PLATFORM_ERR_NOT_SUPPORTED    = (uint16)3,
    PLATFORM_ERR_INV_PARAM        = (uint16)4,
    PLATFORM_ERR_TIMEOUT          = (uint16)5,
    PLATFORM_ERR_FAILURE          = (uint16)0xFF,
}platform_err_t;

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_TYPES_H_ */
