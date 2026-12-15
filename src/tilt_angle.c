/*
 * tilt_angle.c
 *
 *  Created on: Jan 27, 2024
 *  Author: Joe Corteo
 *  Website: https://www.mujoseph.com/
 *  GitHub: https://github.com/mujoseph
 */


//////////////////////////////////////////////////////////////////////////////////////////////
// INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "tilt_angle.h"
#include <math.h>

//////////////////////////////////////////////////////////////////////////////////////////////
// CONSTANTS
//////////////////////////////////////////////////////////////////////////////////////////////

// Smallest positive float, used so a zero accel axis does not divide by zero.
#define FLOAT_MIN_VALUE             1.175494351e-38

//////////////////////////////////////////////////////////////////////////////////////////////
// MACROS
//////////////////////////////////////////////////////////////////////////////////////////////

#ifndef ATAN
#define ATAN(X)             atanf(X)
#endif

#ifndef SQRT
#define SQRT(X)             sqrtf(X)
#endif

#ifndef POW2
#define POW2(X)             (X)*(X)
#endif

#define CLAMP_TO_MIN(X)     ((X)==0 ? FLOAT_MIN_VALUE : (X))

#define RAD_TO_DEG(RAD)     ((float)(RAD))*((float)((180.0f)/M_PI))

//////////////////////////////////////////////////////////////////////////////////////////////
// FUNCTIONS
//////////////////////////////////////////////////////////////////////////////////////////////

void tilt_angle_compute( tilt_angle_in_t *pIn, tilt_angle_out_t *pOut )
{
    // Denominators are the magnitude of the axes the angle is measured against.
    float a_phi_denom = SQRT( POW2(pIn->accel_xyz[X_AXIS_IDX]) + POW2(pIn->accel_xyz[Z_AXIS_IDX]) );
    float a_theta_denom = SQRT( POW2(pIn->accel_xyz[Y_AXIS_IDX]) + POW2(pIn->accel_xyz[Z_AXIS_IDX]) );

    a_phi_denom = CLAMP_TO_MIN(a_phi_denom);
    a_theta_denom = CLAMP_TO_MIN(a_theta_denom);

#if INVERT_ACCEL_PITCH_ANGLE_SIGN==TRUE
    // Pitch sign follows the airframe, so the positive stick direction matches positive pitch.
    pOut->theta_pitch_deg = RAD_TO_DEG(-1.0f*ATAN( pIn->accel_xyz[X_AXIS_IDX]/a_theta_denom ));
#else
    pOut->theta_pitch_deg = RAD_TO_DEG(ATAN( pIn->accel_xyz[X_AXIS_IDX]/a_theta_denom ));
#endif

#if INVERT_ACCEL_ROLL_ANGLE_SIGN==TRUE
    pOut->phi_roll_deg = RAD_TO_DEG(-1.0f*ATAN( pIn->accel_xyz[Y_AXIS_IDX]/a_phi_denom ));
#else
    pOut->phi_roll_deg = RAD_TO_DEG(ATAN( pIn->accel_xyz[Y_AXIS_IDX]/a_phi_denom ));
#endif

}// tilt_angle_compute
