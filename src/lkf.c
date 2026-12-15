/*
 * lkf.c
 *
 *  Created on: Mar 11, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "lkf.h"
#include <string.h>
#include "platform_types.h"

//////////////////////////////////////////////////////////////////////////////////////////////
//  LOCAL FUNCTIONS
//////////////////////////////////////////////////////////////////////////////////////////////

static platform_err_t initMatrices( LKF_CTX ctx );
static int compute_heap_footprint( LKF_CTX ctx );

static inline platform_err_t update_u_k_Q_k( LKF_CTX ctx, lkf_predict_in_t *pIn );
static inline platform_err_t compute_x_k( LKF_CTX ctx );
static inline platform_err_t compute_P_k( LKF_CTX ctx );

static inline platform_err_t update_z_k_R_k( LKF_CTX ctx, lkf_update_in_t *pIn );
static inline platform_err_t computeUpdatedStateEstimate( LKF_CTX ctx );
static inline platform_err_t computeUpdatedStateEstimateUncertainty( LKF_CTX ctx );

//////////////////////////////////////////////////////////////////////////////////////////////
//  MACROS
//////////////////////////////////////////////////////////////////////////////////////////////

// Every step indexes the same matrix table. A bad id returns NULL instead of walking off it.
#define GET_MAT(ID) \
    ( ((ID) < LKF_NUM_MATRICES) ? (la_tb_lite_mat_t *)(ctx->rt.m + (ID)) : NULL )

// A bad dimension id would write off the table. Halt rather than continue corrupt.
#define LKF_TRAP() \
    do { while( 1 ) {} } while( 0 )

//////////////////////////////////////////////////////////////////////////////////////////////
//  FUNCTIONS
//////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief  Allocate the filter matrices and copy the configuration.
 *
 * @details Zeroes @p ctx, copies @p pCfg, then sizes every matrix from
 *          numStates, numInputs, and numOutputs. F, G, and H stay zero
 *          until their setters run. The identity matrices used by the
 *          covariance update are filled here.
 *
 * @param[in,out] ctx   Context to initialize.
 * @param[in]     pCfg  Configuration to copy. Later edits to the caller's
 *                      struct do not affect the context.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise the matrix-allocation error.
 */
platform_err_t lkf_initCtx( LKF_CTX ctx, lkf_cfg_t *pCfg )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    memset( ctx, 0, sizeof(lkf_t) );
    ctx->cfg = *pCfg;

    err |= initMatrices( ctx );

    return err;

}// lkf_initCtx

/**
 * @brief  Seed the previous state and covariance.
 *
 * @details Copies x_(k-1) and P_(k-1) so the first predict has a prior.
 *          Dimensions are n x 1 and n x n.
 *
 * @param[in,out] ctx        Filter context.
 * @param[in]     pInitCond  Initial state and covariance.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix-load error.
 */
platform_err_t lkf_setInitConditions( LKF_CTX ctx, lkf_init_cond_t *pInitCond )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    err |= lkf_set_x_km1( ctx, pInitCond->x_km1.pDat, pInitCond->x_km1.r, pInitCond->x_km1.c );
    err |= lkf_set_P_km1( ctx, pInitCond->P_km1.pDat, pInitCond->P_km1.r, pInitCond->P_km1.c );

    return err;

}// lkf_setInitConditions

/**
 * @brief  Zero the current and previous state and covariance.
 *
 * @details Clears x_k, x_(k-1), P_k, and P_(k-1). F, G, H, and the copied
 *          configuration are kept.
 *
 * @param[in,out] ctx  Filter context.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix-reset error.
 */
platform_err_t lkf_reset( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    err |= la_tb_lite_resetMatrix( GET_MAT(LKF_X_K) );
    err |= la_tb_lite_resetMatrix( GET_MAT(LKF_X_KM1) );
    err |= la_tb_lite_resetMatrix( GET_MAT(LKF_P_K) );
    err |= la_tb_lite_resetMatrix( GET_MAT(LKF_P_KM1) );

    return err;

}// lkf_reset

/**
 * @brief  Replace the state transition and refresh F'.
 *
 * @details F' is rebuilt because the covariance predict is F*P*F'.
 *
 * @param[in,out] ctx    Filter context.
 * @param[in]     pData  Row-major F, n x n.
 * @param[in]     r      Rows.
 * @param[in]     c      Columns.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
platform_err_t lkf_set_F( LKF_CTX ctx, lkf_data_t *pData, int r, int c )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( (err = la_tb_lite_setMatrixData( GET_MAT(LKF_F), pData, r, c )) == PLATFORM_ERR_NONE )
    {
        err = la_tb_lite_create_tran( GET_MAT(LKF_F), GET_MAT(LKF_FT) );
    }

    return err;

}// lkf_set_F

/**
 * @brief  Replace the input matrix G.
 *
 * @details G is only applied as G*u_k, so no transpose is stored.
 *
 * @param[in,out] ctx    Filter context.
 * @param[in]     pData  Row-major G, n x r.
 * @param[in]     r      Rows.
 * @param[in]     c      Columns.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
platform_err_t lkf_set_G( LKF_CTX ctx, lkf_data_t *pData, int r, int c )
{
    return la_tb_lite_setMatrixData( GET_MAT(LKF_G), pData, r, c );

}// lkf_set_G

/**
 * @brief  Replace the observation matrix and refresh H'.
 *
 * @details H' is rebuilt because the gain and innovation covariance use it.
 *
 * @param[in,out] ctx    Filter context.
 * @param[in]     pData  Row-major H, m x n.
 * @param[in]     r      Rows.
 * @param[in]     c      Columns.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
platform_err_t lkf_set_H( LKF_CTX ctx, lkf_data_t *pData, int r, int c )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( (err = la_tb_lite_setMatrixData( GET_MAT(LKF_H), pData, r, c )) == PLATFORM_ERR_NONE )
    {
        err = la_tb_lite_create_tran( GET_MAT(LKF_H), GET_MAT(LKF_HT) );
    }

    return err;

}// lkf_set_H

/**
 * @brief  Replace the previous state vector x_(k-1).
 *
 * @param[in,out] ctx    Filter context.
 * @param[in]     pData  Row-major state, n x 1.
 * @param[in]     r      Rows.
 * @param[in]     c      Columns.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
platform_err_t lkf_set_x_km1( LKF_CTX ctx, lkf_data_t *pData, int r, int c )
{
    return la_tb_lite_setMatrixData( GET_MAT(LKF_X_KM1), pData, r, c );

}// lkf_set_x_km1

/**
 * @brief  Replace the previous covariance P_(k-1).
 *
 * @param[in,out] ctx    Filter context.
 * @param[in]     pData  Row-major covariance, n x n.
 * @param[in]     r      Rows.
 * @param[in]     c      Columns.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
platform_err_t lkf_set_P_km1( LKF_CTX ctx, lkf_data_t *pData, int r, int c )
{
    return la_tb_lite_setMatrixData( GET_MAT(LKF_P_KM1), pData, r, c );

}// lkf_set_P_km1

/**
 * @brief  Propagate the state and covariance through the process model.
 *
 * @details Computes x_k = F*x_(k-1) + G*u_k and P_k = F*P_(k-1)*F' + Q_k,
 *          then copies both into the previous-step slots so the next predict
 *          starts from this result. Call once per sample period, before update.
 *
 * @param[in,out] ctx  Filter context.
 * @param[in]     pIn  Process input u_k and process-noise covariance Q_k.
 *
 * @return PLATFORM_ERR_NONE on success. Returns before the predict if u_k or
 *         Q_k fails to load.
 */
platform_err_t lkf_predict( LKF_CTX ctx, lkf_predict_in_t *pIn )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    err |= update_u_k_Q_k( ctx, pIn );

    // A bad u_k or Q_k would size the products wrong. Leave the prior alone.
    if( err != PLATFORM_ERR_NONE )
    {
        return err;
    }

    err |= compute_x_k( ctx );
    err |= compute_P_k( ctx );

    if( err == PLATFORM_ERR_NONE )
    {
        // Predicted state is the prior for the next predict.
        err |= la_tb_lite_copyMatrix( GET_MAT(LKF_X_KM1), GET_MAT(LKF_X_K) );
        err |= la_tb_lite_copyMatrix( GET_MAT(LKF_P_KM1), GET_MAT(LKF_P_K) );
    }

    return err;

}// lkf_predict

/**
 * @brief  Correct the predicted state with a measurement.
 *
 * @details y_k = z_k - H*x_k, S_k = H*P_k*H' + R_k, K_k = P_k*H'*inv(S_k),
 *          x_k+ = x_k + K_k*y_k, and P_k+ = (I - K_k*H)*P_k. On success the
 *          corrected state and covariance replace the current and previous
 *          copies.
 *
 * @param[in,out] ctx  Filter context.
 * @param[in]     pIn  Measurement z_k and measurement-noise covariance R_k.
 *
 * @return PLATFORM_ERR_NONE on success. Returns before the update if z_k or
 *         R_k fails to load.
 */
platform_err_t lkf_update( LKF_CTX ctx, lkf_update_in_t *pIn )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    err |= update_z_k_R_k( ctx, pIn );

    if( err != PLATFORM_ERR_NONE )
    {
        return err;
    }

    err |= computeUpdatedStateEstimate( ctx );
    err |= computeUpdatedStateEstimateUncertainty( ctx );

    if( err == PLATFORM_ERR_NONE )
    {
        // Corrected estimate becomes the current state and the next prior.
        err |= la_tb_lite_copyMatrix( GET_MAT(LKF_X_K), GET_MAT(LKF_X_K_PLUS) );
        err |= la_tb_lite_copyMatrix( GET_MAT(LKF_P_K), GET_MAT(LKF_P_K_PLUS) );
        err |= la_tb_lite_copyMatrix( GET_MAT(LKF_X_KM1), GET_MAT(LKF_X_K) );
        err |= la_tb_lite_copyMatrix( GET_MAT(LKF_P_KM1), GET_MAT(LKF_P_K) );
    }

    return err;

}// lkf_update

/**
 * @brief  Read one state and its variance from the current estimate.
 *
 * @details x is x_k[stateId]. x_var is P_k[stateId][stateId].
 *
 * @param[in]  ctx        Filter context.
 * @param[in]  stateId    Row of the state vector. Must be < numStates.
 * @param[out] pStateEst  Estimate and variance for that state.
 *
 * @return PLATFORM_ERR_NONE on success, PLATFORM_ERR_INV_PARAM when stateId
 *         is out of range.
 */
platform_err_t lkf_getCurrentStateEstimate( LKF_CTX ctx, int stateId, lkf_state_estimate_t *pStateEst )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( stateId < ctx->cfg.numStates )
    {
        err |= la_tb_lite_getElement( GET_MAT(LKF_X_K), stateId, 0, &pStateEst->x );
        err |= la_tb_lite_getElement( GET_MAT(LKF_P_K), stateId, stateId, &pStateEst->x_var );
    }
    else
    {
        err = PLATFORM_ERR_INV_PARAM;
    }

    return err;

}// lkf_getCurrentStateEstimate

/**
 * @brief  Copy the input matrix G.
 *
 * @param[in]  ctx     Filter context.
 * @param[out] pGData  Destination, n x numInputs, row-major.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
platform_err_t lkf_getControlGainMatrix( LKF_CTX ctx, la_tb_lite_data_t *pGData )
{
    return la_tb_lite_getMatrixData( GET_MAT(LKF_G), pGData, ctx->cfg.numStates, ctx->cfg.numInputs );

}// lkf_getControlGainMatrix

/**
 * @brief  Copy the Kalman gain K_k from the last update.
 *
 * @param[in]  ctx     Filter context.
 * @param[out] pKData  Destination, n x numOutputs, row-major.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
platform_err_t lkf_getKalmanGainMatrix( LKF_CTX ctx, la_tb_lite_data_t *pKData )
{
    return la_tb_lite_getMatrixData( GET_MAT(LKF_K_K), pKData, ctx->cfg.numStates, ctx->cfg.numOutputs );

}// lkf_getKalmanGainMatrix

/**
 * @brief  Copy the innovation covariance S_k from the last update.
 *
 * @param[in]  ctx     Filter context.
 * @param[out] pSData  Destination, numOutputs x numOutputs, row-major.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
platform_err_t lkf_getInnovationCovarianceMatrix( LKF_CTX ctx, la_tb_lite_data_t *pSData )
{
    return la_tb_lite_getMatrixData( GET_MAT(LKF_S_K), pSData, ctx->cfg.numOutputs, ctx->cfg.numOutputs );

}// lkf_getInnovationCovarianceMatrix

/**
 * @brief  Report the static and heap footprint of a context.
 *
 * @details staticFp is sizeof(lkf_t). heapFp sums the allocated matrix
 *          storage. totalFp is their sum. Valid after a successful init.
 *
 * @param[in]  ctx     Filter context.
 * @param[out] pStats  Footprint, in bytes.
 */
void lkf_getMemStats( LKF_CTX ctx, lkf_memStats_t *pStats )
{
    memset( pStats, 0, sizeof(lkf_memStats_t) );

    pStats->staticFp = sizeof(lkf_t);
    pStats->heapFp = compute_heap_footprint( ctx );
    pStats->totalFp = pStats->staticFp + pStats->heapFp;

}// lkf_getMemStats

//////////////////////////////////////////////////////////////////////////////////////////////
//  STATIC FUNCTIONS
//////////////////////////////////////////////////////////////////////////////////////////////

static inline platform_err_t lkf_set_u_k( LKF_CTX ctx, lkf_data_t *pData, int r, int c )
{
    return la_tb_lite_setMatrixData( GET_MAT(LKF_U_K), pData, r, c );

}// lkf_set_u_k

static inline platform_err_t lkf_set_Q_k( LKF_CTX ctx, lkf_data_t *pData, int r, int c )
{
    return la_tb_lite_setMatrixData( GET_MAT(LKF_Q_K), pData, r, c );

}// lkf_set_Q_k

// u_k and Q_k are per-step inputs. F and G stay at the values loaded by the setters.
static inline platform_err_t update_u_k_Q_k( LKF_CTX ctx, lkf_predict_in_t *pIn )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    err |= lkf_set_u_k( ctx, pIn->u_k.pDat, pIn->u_k.r, pIn->u_k.c );
    err |= lkf_set_Q_k( ctx, pIn->Q_k.pDat, pIn->Q_k.r, pIn->Q_k.c );

    return err;

}// update_u_k_Q_k

// x_k = F*x_(k-1) + G*u_k
static inline platform_err_t compute_x_k( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_F),
                                   GET_MAT(LKF_X_KM1),
                                   GET_MAT(LKF_F_X_KM1),
                                   false )) == PLATFORM_ERR_NONE )
    {
        if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_G),
                                       GET_MAT(LKF_U_K),
                                       GET_MAT(LKF_G_U_K),
                                       false )) == PLATFORM_ERR_NONE )
        {
            err = la_tb_lite_mat_add( GET_MAT(LKF_F_X_KM1),
                                      GET_MAT(LKF_G_U_K),
                                      GET_MAT(LKF_X_K) );
        }
    }

    return err;

}// compute_x_k

// P_k = F*P_(k-1)*F' + Q_k
static inline platform_err_t compute_P_k( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_F),
                                   GET_MAT(LKF_P_KM1),
                                   GET_MAT(LKF_F_P_KM1),
                                   false )) == PLATFORM_ERR_NONE )
    {
        if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_F_P_KM1),
                                       GET_MAT(LKF_FT),
                                       GET_MAT(LKF_F_P_KM1_FT),
                                       false )) == PLATFORM_ERR_NONE )
        {
            err = la_tb_lite_mat_add( GET_MAT(LKF_F_P_KM1_FT),
                                      GET_MAT(LKF_Q_K),
                                      GET_MAT(LKF_P_K) );
        }
    }

    return err;

}// compute_P_k

static inline platform_err_t lkf_set_z_k( LKF_CTX ctx, lkf_data_t *pData, int r, int c )
{
    return la_tb_lite_setMatrixData( GET_MAT(LKF_Z_K), pData, r, c );

}// lkf_set_z_k

static inline platform_err_t lkf_set_R_k( LKF_CTX ctx, lkf_data_t *pData, int r, int c )
{
    return la_tb_lite_setMatrixData( GET_MAT(LKF_R_K), pData, r, c );

}// lkf_set_R_k

static inline platform_err_t update_z_k_R_k( LKF_CTX ctx, lkf_update_in_t *pIn )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    err |= lkf_set_z_k( ctx, pIn->z_k.pDat, pIn->z_k.r, pIn->z_k.c );
    err |= lkf_set_R_k( ctx, pIn->R_k.pDat, pIn->R_k.r, pIn->R_k.c );

    return err;

}// update_z_k_R_k

// y_k = z_k - H*x_k
static inline platform_err_t compute_y_k( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_H),
                                   GET_MAT(LKF_X_K),
                                   GET_MAT(LKF_H_X_K),
                                   false )) == PLATFORM_ERR_NONE )
    {
        err = la_tb_lite_mat_sub( GET_MAT(LKF_Z_K),
                                  GET_MAT(LKF_H_X_K),
                                  GET_MAT(LKF_Y_K) );
    }

    return err;

}// compute_y_k

// S_k = H*P_k*H' + R_k
static inline platform_err_t compute_S_k( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_H),
                                   GET_MAT(LKF_P_K),
                                   GET_MAT(LKF_H_P_K),
                                   false )) == PLATFORM_ERR_NONE )
    {
        if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_H_P_K),
                                       GET_MAT(LKF_HT),
                                       GET_MAT(LKF_H_P_K_HT),
                                       false )) == PLATFORM_ERR_NONE )
        {
            err = la_tb_lite_mat_add( GET_MAT(LKF_H_P_K_HT),
                                      GET_MAT(LKF_R_K),
                                      GET_MAT(LKF_S_K) );
        }
    }

    return err;

}// compute_S_k

// Invert S_k with the augmented identity already allocated at init.
static inline platform_err_t compute_S_k_inverse( LKF_CTX ctx )
{
    la_tb_lite_inv_rref_arg_t arg;

    memcpy( &arg.I, GET_MAT(LKF_I_S_K), sizeof(la_tb_lite_mat_t) );
    memcpy( &arg.A_aug, GET_MAT(LKF_S_K_AUG), sizeof(la_tb_lite_mat_t) );

    return la_tb_lite_create_inv( GET_MAT(LKF_S_K), GET_MAT(LKF_S_K_INV), &arg );

}// compute_S_k_inverse

// K_k = P_k*H'*S_k^-1
static inline platform_err_t compute_Kk( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_P_K),
                                   GET_MAT(LKF_HT),
                                   GET_MAT(LKF_P_K_HT),
                                   false )) == PLATFORM_ERR_NONE )
    {
        if( (err = compute_S_k_inverse( ctx )) == PLATFORM_ERR_NONE )
        {
            err = la_tb_lite_mat_mul( GET_MAT(LKF_P_K_HT),
                                      GET_MAT(LKF_S_K_INV),
                                      GET_MAT(LKF_K_K),
                                      false );
        }
    }

    return err;

}// compute_Kk

// x_k+ = x_k + K_k*y_k
static inline platform_err_t compute_x_k_plus( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_K_K),
                                   GET_MAT(LKF_Y_K),
                                   GET_MAT(LKF_K_K_Y_K),
                                   false )) == PLATFORM_ERR_NONE )
    {
        err = la_tb_lite_mat_add( GET_MAT(LKF_X_K),
                                  GET_MAT(LKF_K_K_Y_K),
                                  GET_MAT(LKF_X_K_PLUS) );
    }

    return err;

}// compute_x_k_plus

static inline platform_err_t computeUpdatedStateEstimate( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    // Gain depends on the innovation covariance, which depends on y_k's H*x_k path.
    if( (err = compute_y_k( ctx )) == PLATFORM_ERR_NONE )
    {
        if( (err = compute_S_k( ctx )) == PLATFORM_ERR_NONE )
        {
            if( (err = compute_Kk( ctx )) == PLATFORM_ERR_NONE )
            {
                err = compute_x_k_plus( ctx );
            }
        }
    }

    return err;

}// computeUpdatedStateEstimate

// P_k+ = (I - K_k*H)*P_k
static inline platform_err_t computeUpdatedStateEstimateUncertainty( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    if( (err = la_tb_lite_mat_mul( GET_MAT(LKF_K_K),
                                   GET_MAT(LKF_H),
                                   GET_MAT(LKF_K_K_H),
                                   false )) == PLATFORM_ERR_NONE )
    {
        if( (err = la_tb_lite_mat_sub( GET_MAT(LKF_I),
                                       GET_MAT(LKF_K_K_H),
                                       GET_MAT(LKF_I_SUB_K_K_H) )) == PLATFORM_ERR_NONE )
        {
            err = la_tb_lite_mat_mul( GET_MAT(LKF_I_SUB_K_K_H),
                                      GET_MAT(LKF_P_K),
                                      GET_MAT(LKF_P_K_PLUS),
                                      false );
        }
    }

    return err;

}// computeUpdatedStateEstimateUncertainty

typedef struct _lkf_mat_dimensions
{
    la_tb_lite_mat_size_t   dim[LKF_NUM_MATRICES];

}lkf_mat_dimensions_t;

#define SET_MAT_DIM(ID, R, C) \
    do { \
        if( (ID) < LKF_NUM_MATRICES ) \
        { \
            pDims->dim[(ID)].r = (R); \
            pDims->dim[(ID)].c = (C); \
        } \
        else \
        { \
            LKF_TRAP(); \
        } \
    } while( 0 )

#define GET_MAT_D_R(ID)     ( ((ID) < LKF_NUM_MATRICES) ? pDims->dim[(ID)].r : 0 )
#define GET_MAT_D_C(ID)     ( ((ID) < LKF_NUM_MATRICES) ? pDims->dim[(ID)].c : 0 )

// P = F1*F2, so rows come from F1 and columns come from F2.
#define SET_PRODUCT_MAT_DIM(ID_P, ID_F1, ID_F2) \
    do { \
        if( (ID_P) < LKF_NUM_MATRICES ) \
        { \
            pDims->dim[(ID_P)].r = GET_MAT_D_R(ID_F1); \
            pDims->dim[(ID_P)].c = GET_MAT_D_C(ID_F2); \
        } \
        else \
        { \
            LKF_TRAP(); \
        } \
    } while( 0 )

#define SET_TRANSPOSE_MAT_DIM(ID_T, ID) \
    do { \
        if( (ID_T) < LKF_NUM_MATRICES ) \
        { \
            pDims->dim[(ID_T)].r = GET_MAT_D_C(ID); \
            pDims->dim[(ID_T)].c = GET_MAT_D_R(ID); \
        } \
        else \
        { \
            LKF_TRAP(); \
        } \
    } while( 0 )

// Size every matrix from n, m, and r so the heap tracks the configuration.
static platform_err_t computeMatrixDims( LKF_CTX ctx, lkf_mat_dimensions_t *pDims )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    memset( pDims, 0, sizeof(lkf_mat_dimensions_t) );

    la_tb_lite_mat_dim_t n = ctx->cfg.numStates;    // States
    la_tb_lite_mat_dim_t m = ctx->cfg.numOutputs;   // Measurements
    la_tb_lite_mat_dim_t r = ctx->cfg.numInputs;    // Inputs

    SET_MAT_DIM( LKF_X_K, n, 1 );
    SET_MAT_DIM( LKF_X_KM1, n, 1 );
    SET_MAT_DIM( LKF_X_K_PLUS, n, 1 );

    SET_MAT_DIM( LKF_F, n, n );
    SET_TRANSPOSE_MAT_DIM( LKF_FT, LKF_F );

    SET_MAT_DIM( LKF_U_K, r, 1 );
    SET_MAT_DIM( LKF_G, n, r );
    SET_PRODUCT_MAT_DIM( LKF_G_U_K, LKF_G, LKF_U_K );

    SET_MAT_DIM( LKF_P_K, n, n );
    SET_MAT_DIM( LKF_P_K_PLUS, n, n );
    SET_MAT_DIM( LKF_P_KM1, n, n );
    SET_MAT_DIM( LKF_Q_K, n, n );

    SET_MAT_DIM( LKF_H, m, n );
    SET_TRANSPOSE_MAT_DIM( LKF_HT, LKF_H );
    SET_MAT_DIM( LKF_R_K, m, m );
    SET_MAT_DIM( LKF_Z_K, m, 1 );
    SET_MAT_DIM( LKF_K_K, n, m );
    SET_MAT_DIM( LKF_Y_K, m, 1 );
    SET_PRODUCT_MAT_DIM( LKF_K_K_Y_K, LKF_K_K, LKF_Y_K );

    SET_MAT_DIM( LKF_S_K, m, m );
    SET_MAT_DIM( LKF_I_S_K, m, m );
    // Augmented matrix is [S | I], so the column count doubles.
    SET_MAT_DIM( LKF_S_K_AUG, m, m << 1 );
    SET_MAT_DIM( LKF_S_K_INV, m, m );

    SET_PRODUCT_MAT_DIM( LKF_F_X_KM1, LKF_F, LKF_X_KM1 );
    SET_PRODUCT_MAT_DIM( LKF_H_X_K, LKF_H, LKF_X_K );
    SET_PRODUCT_MAT_DIM( LKF_H_P_K, LKF_H, LKF_P_K );
    SET_PRODUCT_MAT_DIM( LKF_K_K_H, LKF_K_K, LKF_H );
    SET_PRODUCT_MAT_DIM( LKF_I, LKF_K_K, LKF_H );
    SET_PRODUCT_MAT_DIM( LKF_I_SUB_K_K_H, LKF_K_K, LKF_H );
    SET_PRODUCT_MAT_DIM( LKF_P_K_HT, LKF_P_K, LKF_HT );
    SET_PRODUCT_MAT_DIM( LKF_F_P_KM1, LKF_F, LKF_P_KM1 );
    SET_PRODUCT_MAT_DIM( LKF_F_P_KM1_FT, LKF_F, LKF_FT );
    SET_PRODUCT_MAT_DIM( LKF_H_P_K_HT, LKF_H, LKF_HT );

    return err;

}// computeMatrixDims

static platform_err_t initMatrices( LKF_CTX ctx )
{
    platform_err_t err = PLATFORM_ERR_NONE;
    lkf_mat_dimensions_t d;

    err |= computeMatrixDims( ctx, &d );

    if( err != PLATFORM_ERR_NONE )
    {
        return err;
    }

    err |= la_tb_lite_createMatrixGroup( ctx->rt.m, d.dim, LKF_NUM_MATRICES, true );

    if( err == PLATFORM_ERR_NONE )
    {
        // Both identities are constant for a given configuration. Build them once.
        la_tb_lite_mat_t *pI = GET_MAT(LKF_I);
        err |= la_tb_lite_createEye( pI, pI->r, pI->c );

        la_tb_lite_mat_t *pI_S_K = GET_MAT(LKF_I_S_K);
        err |= la_tb_lite_createEye( pI_S_K, pI_S_K->r, pI_S_K->c );
    }

    return err;

}// initMatrices

static int compute_heap_footprint( LKF_CTX ctx )
{
    int fp = 0;

    for( int i = 0; i < LKF_NUM_MATRICES; i++ )
    {
        fp += la_tb_lite_getSize( &ctx->rt.m[i] );
    }

    return fp;

}// compute_heap_footprint
