/*
 * lkf_imu_lite.c
 *
 *  Created on: Mar 13, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "lkf_imu_lite.h"
#include <string.h>

//////////////////////////////////////////////////////////////////////////////////////////////
//  CONSTANTS
//////////////////////////////////////////////////////////////////////////////////////////////

#define LKF_IMU_LITE_NUM_IN          2      // Gyro x, gyro y
#define LKF_IMU_LITE_NUM_OUT         2      // Roll and pitch from accelerometer tilt

//////////////////////////////////////////////////////////////////////////////////////////////
//  MACROS
//////////////////////////////////////////////////////////////////////////////////////////////

#define POW2(X)                      (X)*(X)

//////////////////////////////////////////////////////////////////////////////////////////////
//  FUNCTIONS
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
platform_err_t lkf_imu_lite_initCtx( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_cfg_t *pCfg )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    memset( ctx, 0, sizeof(lkf_imu_lite_t) );
    ctx->cfg = *pCfg;

    // Assigned by name, not with designated initializers: some C++ compilers
    // take those in declaration order, which swaps the sizes.
    lkf_cfg_t lkf_cfg;
    lkf_cfg.numInputs  = LKF_IMU_LITE_NUM_IN;
    lkf_cfg.numOutputs = LKF_IMU_LITE_NUM_OUT;
    lkf_cfg.numStates  = LKF_IMU_LITE_NUM_STATES;

    err |= lkf_initCtx( &ctx->lkf, &lkf_cfg );

    if( err == PLATFORM_ERR_NONE )
    {
        // F: the angle is held between samples. Rate enters through G.
        lkf_data_t F[LKF_IMU_LITE_NUM_STATES][LKF_IMU_LITE_NUM_STATES] =
        {
            { (lkf_data_t)1.0f, (lkf_data_t)0.0f },
            { (lkf_data_t)0.0f, (lkf_data_t)1.0f },
        };

        err |= lkf_set_F( &ctx->lkf, (lkf_data_t *)F, LKF_IMU_LITE_NUM_STATES, LKF_IMU_LITE_NUM_STATES );

        // G: integrate deg/s across the sample period.
        // Filled element by element: some C++ compilers scramble nested-brace
        // arrays that hold runtime values (G came out as [T,T,0,0]).
        lkf_data_t G[LKF_IMU_LITE_NUM_STATES][LKF_IMU_LITE_NUM_IN];
        G[0][0] = (lkf_data_t)ctx->cfg.T;   G[0][1] = (lkf_data_t)0.0f;
        G[1][0] = (lkf_data_t)0.0f;         G[1][1] = (lkf_data_t)ctx->cfg.T;

        err |= lkf_set_G( &ctx->lkf, (lkf_data_t *)G, LKF_IMU_LITE_NUM_STATES, LKF_IMU_LITE_NUM_IN );

        // H: accelerometer tilt observes roll and pitch directly.
        lkf_data_t H[LKF_IMU_LITE_NUM_OUT][LKF_IMU_LITE_NUM_STATES] =
        {
            { (lkf_data_t)1.0f, (lkf_data_t)0.0f },
            { (lkf_data_t)0.0f, (lkf_data_t)1.0f },
        };

        err |= lkf_set_H( &ctx->lkf, (lkf_data_t *)H, LKF_IMU_LITE_NUM_OUT, LKF_IMU_LITE_NUM_STATES );

        // Cached so each predict scales gyro variance into deg^2 without recomputing T^2.
        ctx->rt.T_squared = POW2(ctx->cfg.T);
    }

    return err;

}// lkf_imu_lite_initCtx

/**
 * @brief  Zero the attitude state and covariance.
 *
 * @details F, G, H, the sample period, and the cached T^2 are kept.
 *
 * @param[in,out] ctx  Filter context.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
platform_err_t lkf_imu_lite_reset( LKF_IMU_LITE_CTX ctx )
{
    return lkf_reset( &ctx->lkf );

}// lkf_imu_lite_reset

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
platform_err_t lkf_imu_lite_setInitConditions( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_init_cond_t *pInitCond )
{
    // Element-wise fill; see the note in lkf_imu_lite_initCtx() about nested-brace arrays.
    lkf_data_t x_km1[LKF_IMU_LITE_NUM_STATES][1];
    x_km1[0][0] = (lkf_data_t)pInitCond->phi0;
    x_km1[1][0] = (lkf_data_t)pInitCond->theta0;

    lkf_data_t P_km1[LKF_IMU_LITE_NUM_STATES][LKF_IMU_LITE_NUM_STATES];
    P_km1[0][0] = (lkf_data_t)pInitCond->phi_var;   P_km1[0][1] = (lkf_data_t)0.0f;
    P_km1[1][0] = (lkf_data_t)0.0f;                 P_km1[1][1] = (lkf_data_t)pInitCond->theta_var;

    lkf_init_cond_t initCond;
    initCond.x_km1.pDat = (lkf_data_t *)x_km1;
    initCond.x_km1.r    = LKF_IMU_LITE_NUM_STATES;
    initCond.x_km1.c    = 1;
    initCond.P_km1.pDat = (lkf_data_t *)P_km1;
    initCond.P_km1.r    = LKF_IMU_LITE_NUM_STATES;
    initCond.P_km1.c    = LKF_IMU_LITE_NUM_STATES;

    return lkf_setInitConditions( &ctx->lkf, &initCond );

}// lkf_imu_lite_setInitConditions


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
platform_err_t lkf_imu_lite_predict( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_predict_in_t *pIn )
{
    // Element-wise fill; see the note in lkf_imu_lite_initCtx() about nested-brace arrays.
    lkf_data_t u_k[LKF_IMU_LITE_NUM_IN][1];
    u_k[0][0] = (lkf_data_t)pIn->g_dps[LKF_IMU_LITE_MEAS_GX];
    u_k[1][0] = (lkf_data_t)pIn->g_dps[LKF_IMU_LITE_MEAS_GY];

    // T^2 * sigma^2 puts Q in deg^2, matching the angle state.
    lkf_data_t Q_k[LKF_IMU_LITE_NUM_STATES][LKF_IMU_LITE_NUM_STATES];
    Q_k[0][0] = (lkf_data_t)ctx->rt.T_squared * pIn->g_var[LKF_IMU_LITE_MEAS_GX];   Q_k[0][1] = (lkf_data_t)0.0f;
    Q_k[1][0] = (lkf_data_t)0.0f;                                                   Q_k[1][1] = (lkf_data_t)ctx->rt.T_squared * pIn->g_var[LKF_IMU_LITE_MEAS_GY];

    lkf_predict_in_t predictIn;
    predictIn.u_k.pDat = (lkf_data_t *)u_k;
    predictIn.u_k.r    = LKF_IMU_LITE_NUM_IN;
    predictIn.u_k.c    = 1;
    predictIn.Q_k.pDat = (lkf_data_t *)Q_k;
    predictIn.Q_k.r    = LKF_IMU_LITE_NUM_STATES;
    predictIn.Q_k.c    = LKF_IMU_LITE_NUM_STATES;

    return lkf_predict( &ctx->lkf, &predictIn );

}// lkf_imu_lite_predict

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
platform_err_t lkf_imu_lite_update( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_update_in_t *pIn )
{
    // Element-wise fill; see the note in lkf_imu_lite_initCtx() about nested-brace arrays.
    lkf_data_t z_k[LKF_IMU_LITE_NUM_OUT][1];
    z_k[0][0] = (lkf_data_t)pIn->phi_accel;
    z_k[1][0] = (lkf_data_t)pIn->theta_accel;

    lkf_data_t R_k[LKF_IMU_LITE_NUM_OUT][LKF_IMU_LITE_NUM_OUT];
    R_k[0][0] = (lkf_data_t)pIn->phi_accel_var;   R_k[0][1] = (lkf_data_t)0.0f;
    R_k[1][0] = (lkf_data_t)0.0f;                 R_k[1][1] = (lkf_data_t)pIn->theta_accel_var;

    lkf_update_in_t updateIn;
    updateIn.z_k.pDat = (lkf_data_t *)z_k;
    updateIn.z_k.r    = LKF_IMU_LITE_NUM_OUT;
    updateIn.z_k.c    = 1;
    updateIn.R_k.pDat = (lkf_data_t *)R_k;
    updateIn.R_k.r    = LKF_IMU_LITE_NUM_OUT;
    updateIn.R_k.c    = LKF_IMU_LITE_NUM_OUT;

    return lkf_update( &ctx->lkf, &updateIn );

}// lkf_imu_lite_update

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
platform_err_t lkf_imu_lite_getCurrentStateEstimate( LKF_IMU_LITE_CTX ctx, lkf_imu_lite_state_est_t *pStateEst )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    for( int i = 0; i < LKF_IMU_LITE_NUM_STATES; i++ )
    {
        err = lkf_getCurrentStateEstimate( &ctx->lkf, i, (lkf_state_estimate_t *)(pStateEst->stateEst + i) );
        if( err != PLATFORM_ERR_NONE )
        {
            return err;
        }
    }

    return err;

}// lkf_imu_lite_getCurrentStateEstimate
