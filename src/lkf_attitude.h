/*
 * lkf_attitude.h
 *
 *  Created on: Mar 8, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

#ifndef LKF_ATTITUDE_H_
#define LKF_ATTITUDE_H_

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "platform_types.h"
#include "lkf_imu_lite.h"
#include "estimate_variance.h"

#ifdef __cplusplus
extern "C" {
#endif

//////////////////////////////////////////////////////////////////////////////////////////////
//  CONSTANTS
//////////////////////////////////////////////////////////////////////////////////////////////

#define LKF_ATTITUDE_DIAGNOSTIC_MODE_ENABLE             

//////////////////////////////////////////////////////////////////////////////////////////////
//  TYPES
//////////////////////////////////////////////////////////////////////////////////////////////

typedef enum
{
    LKF_ATTITUDE_VAR_GX = (uint8)0,     // Gyro X angular velocity, deg/s
    LKF_ATTITUDE_VAR_GY,                // Gyro Y angular velocity, deg/s
    LKF_ATTITUDE_VAR_PHI_ACCEL,         // Accelerometer roll tilt angle, deg
    LKF_ATTITUDE_VAR_THETA_ACCEL,       // Accelerometer pitch tilt angle, deg
    LKF_ATTITUDE_NUM_VAR,

}lkf_attitude_var_id_t;

typedef struct _lkf_attitude_cfg
{
    float       T;          // Sample period, seconds (e.g. 1/ODR).
    bool        accel_gate; // Accelerometer gate

}lkf_attitude_cfg_t;

// One IMU sample: accel in g, gyro x/y in deg/s.
typedef struct _lkf_attitude_sample
{
    float       accel_xyz[NUM_AXES];    // Specific force, g. The tilt ratio cancels the unit.
    float       gx_dps;                 // Gyro x, deg/s
    float       gy_dps;                 // Gyro y, deg/s

}lkf_attitude_sample_t;

// Published after a successful predict and update. Yaw is not a state of this filter.
typedef struct _lkf_attitude_est
{
    float       phi_roll_deg;
    float       theta_pitch_deg;
    float       phi_roll_var_deg2;
    float       theta_pitch_var_deg2;

}lkf_attitude_est_t;


typedef struct _lkf_attitude_diagnostic
{
  float       NIS_roll;               // Normalized Innovation Squared (d2, squared Mahalanobis distance) for roll
  float       NIS_pitch;              // Normalized Innovation Squared (d2, squared Mahalanobis distance) for pitch

}lkf_attitude_diagnostic_t;

typedef struct _lkf_attitude
{
    lkf_attitude_cfg_t          cfg;
    est_var_ctx_t               estVarCtxTbl[LKF_ATTITUDE_NUM_VAR];
    est_var_data_t              currVarianceTbl[LKF_ATTITUDE_NUM_VAR];
    lkf_imu_lite_t              lkf;
    lkf_imu_lite_init_cond_t    initCond;   // Reapplied by reset (default seed angles and uncertainty).
    uint16                      gateRejectCnt[LKF_IMU_LITE_NUM_STATES]; // Consecutive samples the acceleration gate rejected, per angle.
#ifdef LKF_ATTITUDE_DIAGNOSTIC_MODE_ENABLE
    lkf_attitude_diagnostic_t   diag;
#endif // #ifdef LKF_ATTITUDE_DIAGNOSTIC_MODE_ENABLE

}lkf_attitude_t, *LKF_ATTITUDE_CTX;

//////////////////////////////////////////////////////////////////////////////////////////////
//  API
//////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief  Build the roll/pitch attitude filter and its variance estimators.
 *
 * @details Creates the roll/pitch Kalman filter, four variance windows, and
 *          seeds roll and pitch at 0 deg with 15 deg of uncertainty (225 deg^2).
 *          Variance windows: length 32, max deviation 9, clamping off.
 *          Call once before lkf_attitude_step().
 *
 * @param[in,out] ctx   Context to initialize.
 * @param[in]     pCfg  Sample period and gate enable.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise the first failing init call.
 */
extern platform_err_t lkf_attitude_init( LKF_ATTITUDE_CTX ctx, lkf_attitude_cfg_t *pCfg );

/**
 * @brief  Release the heap memory taken by lkf_attitude_init().
 *
 * @details Frees the Kalman filter matrices and the four variance windows, then
 *          zeroes the context. Safe after a failed init and safe to call twice.
 *
 * @param[in,out] ctx  Attitude context.
 *
 * @return PLATFORM_ERR_NONE.
 */
extern platform_err_t lkf_attitude_deInit( LKF_ATTITUDE_CTX ctx );

/**
 * @brief  Reset the attitude filter state without reallocating.
 *
 * @details Clears each variance window and the running variances, resets the
 *          Kalman state, then reloads the initial roll and pitch. The sample
 *          period and model matrices stay as init left them.
 *
 * @param[in,out] ctx  Attitude context.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a reset or seed error.
 */
extern platform_err_t lkf_attitude_reset( LKF_ATTITUDE_CTX ctx );

/**
 * @brief  Run one attitude filter step.
 *
 * @details Order: accelerometer tilt, variance of gyro x/y and both tilt
 *          angles, predict from gyro rate, update from tilt, then read roll
 *          and pitch. A variance stays at its last value until its window of
 *          32 samples fills (0 until the first full window).
 *
 * @param[in,out] ctx      Attitude context.
 * @param[in]     pSample  Accel, g, and gyro x/y, deg/s.
 * @param[out]    pEst     Roll and pitch. Written only when the step succeeds.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise the OR of the filter errors.
 *         pEst is left unchanged on failure.
 */
extern platform_err_t lkf_attitude_step( LKF_ATTITUDE_CTX ctx, lkf_attitude_sample_t *pSample, lkf_attitude_est_t *pEst );

/**
 * @brief  Get the diagnostic handle for the attitude filter.
 *
 * @param[in] ctx  Attitude context.
 *
 * @return The diagnostic handle.
 */
extern lkf_attitude_diagnostic_t* lkf_attitude_get_diagnostic_handle( LKF_ATTITUDE_CTX ctx );

#ifdef __cplusplus
}
#endif

#endif /* LKF_ATTITUDE_H_ */
