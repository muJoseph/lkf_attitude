/*
 * lkf_imu_lite.h
 *
 *  Created on: Mar 13, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

#ifndef LKF_IMU_LITE_H_
#define LKF_IMU_LITE_H_

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "platform_types.h"
#include "lkf.h"

#ifdef __cplusplus
extern "C" {
#endif

//////////////////////////////////////////////////////////////////////////////////////////////
//  TYPES
//////////////////////////////////////////////////////////////////////////////////////////////

typedef lkf_data_t lkf_imu_lite_data_t;

typedef enum
{
    LKF_IMU_LITE_MEAS_GX = (uint8)0,    // Gyro x-axis, deg/s
    LKF_IMU_LITE_MEAS_GY,               // Gyro y-axis, deg/s
    LKF_IMU_LITE_NUM_MEAS,

}lkf_imu_lite_meas_id_t;

typedef enum
{
    LKF_IMU_LITE_STATE_PHI_ROLL = (uint8)0,   // Roll, deg
    LKF_IMU_LITE_STATE_THETA_PITCH,           // Pitch, deg
    LKF_IMU_LITE_NUM_STATES,

}lkf_imu_lite_state_id_t;

typedef struct _lkf_imu_lite_init_cond
{
    lkf_imu_lite_data_t    phi0;        // Initial roll, deg
    lkf_imu_lite_data_t    theta0;      // Initial pitch, deg
    lkf_imu_lite_data_t    phi_var;     // Initial roll variance, deg^2
    lkf_imu_lite_data_t    theta_var;   // Initial pitch variance, deg^2

}lkf_imu_lite_init_cond_t;

typedef struct _lkf_imu_lite_predict_in
{
    lkf_imu_lite_data_t    g_dps[LKF_IMU_LITE_NUM_MEAS];   // Gyro x and y, deg/s
    lkf_imu_lite_data_t    g_var[LKF_IMU_LITE_NUM_MEAS];   // Gyro variance, (deg/s)^2

}lkf_imu_lite_predict_in_t;

typedef struct _lkf_imu_lite_update_in
{
    lkf_imu_lite_data_t    phi_accel;         // Roll from accelerometer tilt, deg
    lkf_imu_lite_data_t    theta_accel;       // Pitch from accelerometer tilt, deg
    lkf_imu_lite_data_t    phi_accel_var;     // Roll measurement variance, deg^2
    lkf_imu_lite_data_t    theta_accel_var;   // Pitch measurement variance, deg^2

}lkf_imu_lite_update_in_t;

typedef struct _lkf_imu_lite_state_est
{
    lkf_state_estimate_t   stateEst[LKF_IMU_LITE_NUM_STATES];

}lkf_imu_lite_state_est_t;

typedef struct _lkf_imu_lite_cfg
{
    lkf_imu_lite_data_t    T;            // Sample period, seconds

}lkf_imu_lite_cfg_t;

typedef struct _lkf_imu_lite_rt
{
    lkf_imu_lite_data_t    T_squared;    // T^2, cached so Q stays in deg^2

}lkf_imu_lite_rt_t;

typedef struct _lkf_imu_lite
{
    lkf_imu_lite_cfg_t     cfg;
    lkf_imu_lite_rt_t      rt;
    lkf_t                  lkf;

}lkf_imu_lite_t, *LKF_IMU_LITE_CTX;

//////////////////////////////////////////////////////////////////////////////////////////////
//  API
//////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief  Build the roll/pitch filter and its gyro-integration model.
 *
 * @details State is [roll, pitch] in degrees. F = I, G = T*I, and H = I.
 *          Gyro rate is the input. Accelerometer tilt observes both angles.
 *          T^2 is cached for the process-noise scaling in predict.
 *
 * @param[in,out] ctx   Context to initialize.
 * @param[in]     pCfg  Sample period, seconds. Copied into the context.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error from lkf_initCtx()
 *         or a model-matrix load.
 */
extern platform_err_t lkf_imu_lite_initCtx( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_cfg_t *pCfg );

/**
 * @brief  Zero the attitude state and covariance.
 *
 * @details F, G, H, the sample period, and the cached T^2 are kept.
 *
 * @param[in,out] ctx  Filter context.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
extern platform_err_t lkf_imu_lite_reset( LKF_IMU_LITE_CTX ctx );

/**
 * @brief  Seed roll and pitch, with diagonal covariance.
 *
 * @details Off-diagonal covariance is zero. Call after init and before the
 *          first predict.
 *
 * @param[in,out] ctx        Filter context.
 * @param[in]     pInitCond  Initial angles and their variances.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
extern platform_err_t lkf_imu_lite_setInitConditions( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_init_cond_t *pInitCond );

/**
 * @brief  Integrate gyro x and y into roll and pitch.
 *
 * @details Q_k = T^2 * diag(var_gx, var_gy). The T^2 scale converts gyro
 *          variance from (deg/s)^2 into state variance, deg^2. Call once
 *          per sample period.
 *
 * @param[in,out] ctx  Filter context.
 * @param[in]     pIn  Gyro rates, deg/s, and their variances, (deg/s)^2.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a predict error.
 */
extern platform_err_t lkf_imu_lite_predict( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_predict_in_t *pIn );

/**
 * @brief  Correct roll and pitch with accelerometer tilt.
 *
 * @details R_k is diagonal. The two tilt measurements are treated as
 *          uncorrelated.
 *
 * @param[in,out] ctx  Filter context.
 * @param[in]     pIn  Tilt angles, degrees, and their variances, deg^2.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise an update error.
 */
extern platform_err_t lkf_imu_lite_update( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_update_in_t *pIn );

/**
 * @brief  Read the current roll and pitch estimates.
 *
 * @param[in]  ctx        Filter context.
 * @param[out] pStateEst  stateEst[LKF_IMU_LITE_STATE_PHI_ROLL] and
 *                        stateEst[LKF_IMU_LITE_STATE_THETA_PITCH].
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a read error. On failure,
 *         entries after the failing state are left unchanged.
 */
extern platform_err_t lkf_imu_lite_getCurrentStateEstimate( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_state_est_t *pStateEst );

#ifdef __cplusplus
}
#endif

#endif // #ifndef LKF_IMU_LITE_H_
