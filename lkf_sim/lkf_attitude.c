/*
 * lkf_attitude.c
 *
 *  Created on: Mar 8, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "lkf_attitude.h"
#include "tilt_angle.h"
#include <string.h>
#include <stdlib.h>

//////////////////////////////////////////////////////////////////////////////////////////////
//  CONSTANTS
//////////////////////////////////////////////////////////////////////////////////////////////

// Default seed angles and uncertainty applied at init and reset.
#define LKF_ATTITUDE_INIT_PHI_DEG               0.0f
#define LKF_ATTITUDE_INIT_THETA_DEG             0.0f
#define LKF_ATTITUDE_INIT_ANGLE_UNCERT_DEG      15.0f

// Variance estimator. Clamping is off; a window of 9x was unstable at the IMU rate.
#define LKF_ATTITUDE_VAR_WINDOW_LEN             32
#define LKF_ATTITUDE_VAR_MAX_DEV                9.0f
#define LKF_ATTITUDE_VAR_CLAMP_EN               false

//////////////////////////////////////////////////////////////////////////////////////////////
//  MACROS
//////////////////////////////////////////////////////////////////////////////////////////////

#ifndef POW2
#define POW2(X)                                 ((X)*(X))
#endif

//////////////////////////////////////////////////////////////////////////////////////////////
//  LOCAL
//////////////////////////////////////////////////////////////////////////////////////////////

// Reload the default seed angles and uncertainty on every reset.
static void load_default_init_cond( lkf_imu_lite_init_cond_t *pInitCond )
{
    pInitCond->phi0      = LKF_ATTITUDE_INIT_PHI_DEG;
    pInitCond->theta0    = LKF_ATTITUDE_INIT_THETA_DEG;
    pInitCond->phi_var   = POW2(LKF_ATTITUDE_INIT_ANGLE_UNCERT_DEG);
    pInitCond->theta_var = POW2(LKF_ATTITUDE_INIT_ANGLE_UNCERT_DEG);

}// load_default_init_cond

//////////////////////////////////////////////////////////////////////////////////////////////
//  API
//////////////////////////////////////////////////////////////////////////////////////////////

platform_err_t lkf_attitude_init( LKF_ATTITUDE_CTX ctx, lkf_attitude_cfg_t *pCfg )
{
    platform_err_t err = PLATFORM_ERR_NONE;
    memset( ctx, 0, sizeof(lkf_attitude_t) );
    ctx->cfg = *pCfg;

    // Init the low level Kalman filter
    lkf_imu_lite_cfg_t lkfCfg;
    lkfCfg.T = pCfg->T;
    if( (err = lkf_imu_lite_initCtx( &ctx->lkf, &lkfCfg )) != PLATFORM_ERR_NONE )
    {
        return err;
    }

    // One window each for gyro x, gyro y, accel roll, and accel pitch.
    est_var_cfg_t estVarCfg;
    estVarCfg.windowLen   = LKF_ATTITUDE_VAR_WINDOW_LEN;
    estVarCfg.var_max_dev = LKF_ATTITUDE_VAR_MAX_DEV;
    estVarCfg.clampEnable = LKF_ATTITUDE_VAR_CLAMP_EN;

    for( uint8 i = 0; i < LKF_ATTITUDE_NUM_VAR; i++ )
    {
        if( (err = estimate_variance_init( &ctx->estVarCtxTbl[i], &estVarCfg )) != PLATFORM_ERR_NONE )
            return err;
    }

    load_default_init_cond( &ctx->initCond );

    return lkf_imu_lite_setInitConditions( &ctx->lkf, &ctx->initCond );

}// lkf_attitude_init

platform_err_t lkf_attitude_deInit( LKF_ATTITUDE_CTX ctx )
{
    // The lkf and variance drivers have no destroy call of their own, so their
    // heap buffers are released here.
    // Matrix destroy is a no-op on an unallocated (NULL) matrix, so this is also
    // safe after a partially failed init, since init zeroes the context first.
    for( uint8 i = 0; i < LKF_NUM_MATRICES; i++ )
        la_tb_lite_destroyMatrix( &ctx->lkf.lkf.rt.m[i] );

    // free(NULL) is harmless, so windows that were never allocated need no check.
    for( uint8 i = 0; i < LKF_ATTITUDE_NUM_VAR; i++ )
        free( ctx->estVarCtxTbl[i].pWindow );

    // Zeroing leaves no dangling pointers, so a repeated deInit cannot double free.
    memset( ctx, 0, sizeof(lkf_attitude_t) );

    return PLATFORM_ERR_NONE;

}// lkf_attitude_deInit

platform_err_t lkf_attitude_reset( LKF_ATTITUDE_CTX ctx )
{
    for( uint8 i = 0; i < LKF_ATTITUDE_NUM_VAR; i++ )
    {
        estimate_variance_reset( &ctx->estVarCtxTbl[i] );
        ctx->currVarianceTbl[i] = 0;
    }

    // A fresh start must not inherit a rejection streak from before the reset.
    memset( ctx->gateRejectCnt, 0, sizeof(ctx->gateRejectCnt) );

#ifdef LKF_ATTITUDE_DIAGNOSTIC_MODE_ENABLE
    // Clear held NIS so a reset does not leave a pre-reset d^2 until the next step.
    memset( &ctx->diag, 0, sizeof(ctx->diag) );
#endif

    platform_err_t err = lkf_imu_lite_reset( &ctx->lkf );

    // Model matrices stay. Only the state is put back to the default seed.
    err |= lkf_imu_lite_setInitConditions( &ctx->lkf, &ctx->initCond );

    return err;

}// lkf_attitude_reset

// Acceleration gate tuning. The gate rejects accelerometer tilt that disagrees with the
// gyro prediction, e.g. a lateral gust that adds acceleration without tilting the drone.

// Floor on the innovation variance S = P + R. R is 0 until the first variance window fills,
// so this keeps d^2 finite instead of dividing by zero.
#define GATE_ACCEL_EPSILON          1e-6f

// Largest d^2 accepted per axis. d^2 is chi-square distributed (1 degree of freedom) when the
// model is right: 6.63 rejects 1% of good samples, 10.83 rejects 0.1%. The higher value is used
// because R comes from only LKF_ATTITUDE_VAR_WINDOW_LEN samples and can be underestimated, which inflates d^2.
#define GATE_ACCEL_D2_THRESH        10.83f

// R handed to a rejected axis, deg^2. Huge, so the Kalman gain is ~0 and the axis is not corrected.
#define GATE_ACCEL_REJECT_VAR       1.0e6f

// Longest an axis may stay rejected, sec. Past this the filter is assumed to be the wrong one
// (bad start, gyro drift), so the accelerometer is let back in. Must outlast a real gust.
#define GATE_ACCEL_MAX_REJECT_SEC   2.0f

// Max reject counter value
#define MAX_REJECT_CNT              (uint16)0xFFFF

// Apply the d^2 verdict to one axis, in place. Returns true if the accelerometer was let through.
static bool gate_apply_axis( float d2, float prior, uint16 *pRejectCnt, float T,
                             lkf_imu_lite_data_t *pMeas, lkf_imu_lite_data_t *pMeasVar )
{
    // Counting samples and scaling by T keeps the lockout limit in seconds at any sample rate.
    bool lockedOut = ( (float)(*pRejectCnt) * T ) >= GATE_ACCEL_MAX_REJECT_SEC;

    if( (d2 > GATE_ACCEL_D2_THRESH) && !lockedOut )
    {
        // Make the update a no-op for this axis, as if the accelerometer were absent:
        // z = prior gives zero innovation, so the angle does not move, and a huge R gives
        // ~zero gain, so P is not shrunk as if good information had arrived.
        *pMeas    = (lkf_imu_lite_data_t)prior;
        *pMeasVar = (lkf_imu_lite_data_t)GATE_ACCEL_REJECT_VAR;

        // Increment the rejection counter, prevent overflow
        if( *pRejectCnt < MAX_REJECT_CNT )
        {
            (*pRejectCnt)++;
        }

        return false;
    }

    // Accepted, or the lockout expired. Either way the streak is over.
    *pRejectCnt = 0;

    return true;

}// gate_apply_axis

/**
 * @brief  Decide, per axis, whether the accelerometer tilt may correct the filter.
 *
 * @details Call after lkf_imu_lite_predict() and before lkf_imu_lite_update(), so the state
 *          read here is the gyro-predicted prior. A rejected axis in pUpdateIn is neutralized
 *          (measurement set to the prior, R set huge) so the update leaves that axis alone.
 *
 * @param[in,out] ctx        Attitude context. Holds the per-axis rejection counters.
 * @param[in,out] pUpdateIn  Tilt measurements and their variances, modified for rejected axes.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise the state read error. pUpdateIn is
 *         unchanged on error.
 */
platform_err_t lkf_attitude_gate_acceleration( LKF_ATTITUDE_CTX ctx, 
    lkf_imu_lite_update_in_t *pUpdateIn )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    lkf_imu_lite_state_est_t stateEst;
    err = lkf_imu_lite_getCurrentStateEstimate( &ctx->lkf, &stateEst );
    if( err != PLATFORM_ERR_NONE )
    {
        return err;
    }

    // z: the accelerometer tilt that is about to be fed to the update step.
    tilt_angle_data_t current_phi_roll = pUpdateIn->phi_accel;
    tilt_angle_data_t current_theta_pitch = pUpdateIn->theta_accel;
    
    // Prior x and P are what the gyro integration predicted. P already includes the gyro
    // process noise Q, so it grows between accelerometer corrections.
    // Get prior state estimate and variance for roll
    lkf_data_t prior_phi_roll= stateEst.stateEst[LKF_IMU_LITE_STATE_PHI_ROLL].x;
    // Prior P for roll
    lkf_data_t prior_phi_roll_var = stateEst.stateEst[LKF_IMU_LITE_STATE_PHI_ROLL].x_var;
    
    // Get prior state estimate and variance for pitch
    lkf_data_t prior_theta_pitch = stateEst.stateEst[LKF_IMU_LITE_STATE_THETA_PITCH].x;
    // Prior P for pitch
    lkf_data_t prior_theta_pitch_var = stateEst.stateEst[LKF_IMU_LITE_STATE_THETA_PITCH].x_var;

    // R is the measurement noise the update step will use for each tilt angle. The gate uses
    // the same value so its notion of "surprising" matches the filter's own trust in z.
    // Prior R for roll
    est_var_data_t phi_accel_var = pUpdateIn->phi_accel_var;
    // Prior R for pitch
    est_var_data_t theta_accel_var = pUpdateIn->theta_accel_var;
    

    // Innovation y = z - H*x_prior (H = I): how much the accelerometer disagrees with the gyro.
    tilt_angle_data_t y_roll = current_phi_roll - prior_phi_roll;
    
    // d^2 is the normalized innovation squared: Measures how far the accelerometer tilt is
    // from what the filter already expected, scaled by how uncertain that expectation is.
    // The denominator is the innovation variance S = P + R (H = I). Scaling by S makes the
    // same 10 deg error acceptable at start-up (P large) but an outlier once converged.
    tilt_angle_data_t d2_roll = POW2(y_roll) / (prior_phi_roll_var + phi_accel_var + GATE_ACCEL_EPSILON);

    // Same test for pitch. Each axis is gated on its own because a gust can hit one axis only.
    tilt_angle_data_t y_pitch = current_theta_pitch - prior_theta_pitch;
    tilt_angle_data_t d2_pitch = POW2(y_pitch) / (prior_theta_pitch_var + theta_accel_var + GATE_ACCEL_EPSILON);

#ifdef LKF_ATTITUDE_DIAGNOSTIC_MODE_ENABLE
    ctx->diag.NIS_roll = d2_roll;
    ctx->diag.NIS_pitch = d2_pitch;
#endif // #ifdef LKF_ATTITUDE_DIAGNOSTIC_MODE_ENABLE

    // Sample period converts the rejection counters into seconds.
    const float T = (float)ctx->lkf.cfg.T;

    // Apply the reject/accept verdict only when the gate is enabled. NIS is still
    // computed above so diagnostics work with the gate off.
    if( ctx->cfg.accel_gate )
    {
        // A rejected axis is rewritten inside pUpdateIn, so the update step that
        // follows needs no knowledge of the gate and the other axis is still corrected.
        gate_apply_axis( d2_roll, prior_phi_roll,
                         &ctx->gateRejectCnt[LKF_IMU_LITE_STATE_PHI_ROLL], T,
                         &pUpdateIn->phi_accel, &pUpdateIn->phi_accel_var );

        gate_apply_axis( d2_pitch, prior_theta_pitch,
                         &ctx->gateRejectCnt[LKF_IMU_LITE_STATE_THETA_PITCH], T,
                         &pUpdateIn->theta_accel, &pUpdateIn->theta_accel_var );
    }

    return err;
}// lkf_attitude_gate_acceleration

platform_err_t lkf_attitude_step( LKF_ATTITUDE_CTX ctx, lkf_attitude_sample_t *pSample, lkf_attitude_est_t *pEst )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    // Prep input struct for tilt angle computation
    tilt_angle_in_t tiltIn;
    tiltIn.accel_xyz[X_AXIS_IDX] = pSample->accel_xyz[X_AXIS_IDX];
    tiltIn.accel_xyz[Y_AXIS_IDX] = pSample->accel_xyz[Y_AXIS_IDX];
    tiltIn.accel_xyz[Z_AXIS_IDX] = pSample->accel_xyz[Z_AXIS_IDX];

    // Compute the tilt angles from the accelerometer data samples (XYZ)
    tilt_angle_out_t tiltOut;
    tilt_angle_compute( &tiltIn, &tiltOut );

    // Four series for the variance windows: gyro x/y, then accel roll/pitch tilt.
    est_var_data_t dataIn[LKF_ATTITUDE_NUM_VAR] =
    {
        pSample->gx_dps,            // LKF_ATTITUDE_VAR_GX
        pSample->gy_dps,            // LKF_ATTITUDE_VAR_GY
        tiltOut.phi_roll_deg,       // LKF_ATTITUDE_VAR_PHI_ACCEL
        tiltOut.theta_pitch_deg,    // LKF_ATTITUDE_VAR_THETA_ACCEL
    };

    for( uint8 i = 0; i < LKF_ATTITUDE_NUM_VAR; i++ )
    {
        // Accumulate the measurement samples and compute the variance
        // across the window. The variance will be 0 until the window is full.
        if( estimate_variance_accum_sample( &ctx->estVarCtxTbl[i], dataIn[i] ) )
        {
            ctx->currVarianceTbl[i] = estimate_variance_get( &ctx->estVarCtxTbl[i] );
        }
            
    }

    // Prepare the input data for the prediction step of the LKF filter
    lkf_imu_lite_predict_in_t predictIn;
    predictIn.g_dps[LKF_IMU_LITE_MEAS_GX] = pSample->gx_dps;
    predictIn.g_dps[LKF_IMU_LITE_MEAS_GY] = pSample->gy_dps;
    predictIn.g_var[LKF_IMU_LITE_MEAS_GX] = ctx->currVarianceTbl[LKF_ATTITUDE_VAR_GX];
    predictIn.g_var[LKF_IMU_LITE_MEAS_GY] = ctx->currVarianceTbl[LKF_ATTITUDE_VAR_GY];

    // Run the prediction step of the LKF filter
    // The LKF prediction step operates on the X and Y angular velocity measurements of the gyroscope
    // The gyroscope measurement variance are used to update the covariance matrix, P 
    err |= lkf_imu_lite_predict( &ctx->lkf, &predictIn );

    lkf_imu_lite_update_in_t updateIn;
    updateIn.phi_accel       = tiltOut.phi_roll_deg;
    updateIn.theta_accel     = tiltOut.theta_pitch_deg;
    updateIn.phi_accel_var   = ctx->currVarianceTbl[LKF_ATTITUDE_VAR_PHI_ACCEL];
    updateIn.theta_accel_var = ctx->currVarianceTbl[LKF_ATTITUDE_VAR_THETA_ACCEL];

    // After predict so the prior is the gyro-integrated estimate, and before update so a
    // rejected axis never reaches the filter. Always call: NIS is logged even when the
    // gate is off; rejection only runs when cfg.accel_gate is true.
    err |= lkf_attitude_gate_acceleration( ctx, &updateIn );


    // Run the update/correction step of the LKF
    err |= lkf_imu_lite_update( &ctx->lkf, &updateIn );

    // Get the current state estimate of the LKF 
    lkf_imu_lite_state_est_t stateEst;
    err |= lkf_imu_lite_getCurrentStateEstimate( &ctx->lkf, &stateEst );

    // Output the LKF attitude estimations and their associated variances/uncertainties
    if( (err == PLATFORM_ERR_NONE) && (pEst != NULL) )
    {
        pEst->phi_roll_deg        = stateEst.stateEst[LKF_IMU_LITE_STATE_PHI_ROLL].x;
        pEst->theta_pitch_deg     = stateEst.stateEst[LKF_IMU_LITE_STATE_THETA_PITCH].x;
        pEst->phi_roll_var_deg2   = stateEst.stateEst[LKF_IMU_LITE_STATE_PHI_ROLL].x_var;
        pEst->theta_pitch_var_deg2 = stateEst.stateEst[LKF_IMU_LITE_STATE_THETA_PITCH].x_var;
    }

    return err;

}// lkf_attitude_step

lkf_attitude_diagnostic_t* lkf_attitude_get_diagnostic_handle( LKF_ATTITUDE_CTX ctx )
{
#ifdef LKF_ATTITUDE_DIAGNOSTIC_MODE_ENABLE
    return &ctx->diag;
#else
    return NULL;
#endif // #ifdef LKF_ATTITUDE_DIAGNOSTIC_MODE_ENABLE

}// lkf_attitude_get_diagnostic_handle
