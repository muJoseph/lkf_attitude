/*
 * lkf.h
 *
 *  Created on: Mar 11, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

#ifndef LKF_H_
#define LKF_H_

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "la_tb_lite.h"
#include "platform_types.h"

#ifdef __cplusplus
extern "C" {
#endif

//////////////////////////////////////////////////////////////////////////////////////////////
//  TYPES
//////////////////////////////////////////////////////////////////////////////////////////////

typedef float lkf_data_t;

typedef struct _lkf_memStats
{
    int staticFp;       // sizeof(lkf_t), bytes
    int heapFp;         // Sum of allocated matrix storage, bytes
    int totalFp;        // staticFp + heapFp

}lkf_memStats_t;

typedef struct _lkf_state_estimate_t
{
    lkf_data_t      x;          // State estimate
    lkf_data_t      x_var;      // Diagonal variance of that estimate

}lkf_state_estimate_t;

typedef struct _lkf_inputOutput_mat
{
    lkf_data_t      *pDat;      // Row-major matrix data
    int             r;          // Rows
    int             c;          // Columns

}lkf_inputOutput_mat_t;

typedef struct _lkf_init_cond
{
    lkf_inputOutput_mat_t     x_km1;    // Previous state, x_(k-1), n x 1
    lkf_inputOutput_mat_t     P_km1;    // Previous covariance, P_(k-1), n x n

}lkf_init_cond_t;

typedef struct _lkf_predict_in
{
    lkf_inputOutput_mat_t   u_k;        // Process input, u_k
    lkf_inputOutput_mat_t   Q_k;        // Process-noise covariance, Q_k

}lkf_predict_in_t;

typedef struct _lkf_update_in
{
    lkf_inputOutput_mat_t   z_k;        // Measurement, z_k
    lkf_inputOutput_mat_t   R_k;        // Measurement-noise covariance, R_k

}lkf_update_in_t;

typedef struct _lkf_cfg
{
    uint8          numStates;           // Rows of the state vector
    uint8          numInputs;           // Rows of the process input
    uint8          numOutputs;          // Rows of the measurement

}lkf_cfg_t;

// Storage order of lkf_runtime_t.m. LKF_NUM_MATRICES is the count.
typedef enum
{
    LKF_X_K = (int)0,        // Current state estimate, x_k
    LKF_X_KM1,               // Previous state estimate, x_(k-1)
    LKF_F,                   // State transition, F
    LKF_FT,                  // F'
    LKF_F_X_KM1,             // F*x_(k-1)
    LKF_U_K,                 // Process input, u_k
    LKF_G,                   // Input matrix, G
    LKF_G_U_K,               // G*u_k
    LKF_P_K,                 // Current covariance, P_k
    LKF_P_K_HT,              // P_k*H'
    LKF_P_KM1,               // Previous covariance, P_(k-1)
    LKF_F_P_KM1,             // F*P_(k-1)
    LKF_F_P_KM1_FT,          // F*P_(k-1)*F'
    LKF_Q_K,                 // Process-noise covariance, Q_k
    LKF_Y_K,                 // Innovation, y_k
    LKF_K_K_Y_K,             // K_k*y_k
    LKF_X_K_PLUS,            // Corrected state, x_k+
    LKF_P_K_PLUS,            // Corrected covariance, P_k+
    LKF_Z_K,                 // Measurement, z_k
    LKF_H,                   // Observation matrix, H
    LKF_HT,                  // H'
    LKF_H_X_K,               // H*x_k
    LKF_S_K,                 // Innovation covariance, S_k
    LKF_I_S_K,               // Identity the size of S_k, used to invert S_k
    LKF_S_K_AUG,             // [S_k | I], workspace for the inverse
    LKF_S_K_INV,             // S_k^-1
    LKF_H_P_K,               // H*P_k
    LKF_H_P_K_HT,            // H*P_k*H'
    LKF_R_K,                 // Measurement-noise covariance, R_k
    LKF_K_K,                 // Kalman gain, K_k
    LKF_K_K_H,               // K_k*H
    LKF_I,                   // Identity the size of K_k*H
    LKF_I_SUB_K_K_H,         // I - K_k*H
    LKF_NUM_MATRICES,

}lkf_mat_id_t;

typedef struct _lkf_runtime
{
    la_tb_lite_mat_t          m[LKF_NUM_MATRICES];

}lkf_runtime_t;

typedef struct _lkf
{
    lkf_cfg_t        cfg;
    lkf_runtime_t    rt;

}lkf_t, *LKF_CTX;

//////////////////////////////////////////////////////////////////////////////////////////////
//  API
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
extern platform_err_t lkf_initCtx( LKF_CTX ctx, lkf_cfg_t *pCfg );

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
extern platform_err_t lkf_setInitConditions( LKF_CTX ctx, lkf_init_cond_t *pInitCond );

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
extern platform_err_t lkf_reset( LKF_CTX ctx );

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
extern platform_err_t lkf_set_F( LKF_CTX ctx, lkf_data_t *pData, int r, int c );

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
extern platform_err_t lkf_set_G( LKF_CTX ctx, lkf_data_t *pData, int r, int c );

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
extern platform_err_t lkf_set_H( LKF_CTX ctx, lkf_data_t *pData, int r, int c );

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
extern platform_err_t lkf_set_x_km1( LKF_CTX ctx, lkf_data_t *pData, int r, int c );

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
extern platform_err_t lkf_set_P_km1( LKF_CTX ctx, lkf_data_t *pData, int r, int c );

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
extern platform_err_t lkf_predict( LKF_CTX ctx, lkf_predict_in_t *pIn );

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
extern platform_err_t lkf_update( LKF_CTX ctx, lkf_update_in_t *pIn );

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
extern platform_err_t lkf_getCurrentStateEstimate( LKF_CTX ctx, int stateId, lkf_state_estimate_t *pStateEst );

/**
 * @brief  Copy the input matrix G.
 *
 * @param[in]  ctx     Filter context.
 * @param[out] pGData  Destination, n x numInputs, row-major.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
extern platform_err_t lkf_getControlGainMatrix( LKF_CTX ctx, la_tb_lite_data_t *pGData );

/**
 * @brief  Copy the Kalman gain K_k from the last update.
 *
 * @param[in]  ctx     Filter context.
 * @param[out] pKData  Destination, n x numOutputs, row-major.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
extern platform_err_t lkf_getKalmanGainMatrix( LKF_CTX ctx, la_tb_lite_data_t *pKData );

/**
 * @brief  Copy the innovation covariance S_k from the last update.
 *
 * @param[in]  ctx     Filter context.
 * @param[out] pSData  Destination, numOutputs x numOutputs, row-major.
 *
 * @return PLATFORM_ERR_NONE on success, otherwise a matrix error.
 */
extern platform_err_t lkf_getInnovationCovarianceMatrix( LKF_CTX ctx, la_tb_lite_data_t *pSData );

/**
 * @brief  Report the static and heap footprint of a context.
 *
 * @details staticFp is sizeof(lkf_t). heapFp sums the allocated matrix
 *          storage. totalFp is their sum. Valid after a successful init.
 *
 * @param[in]  ctx     Filter context.
 * @param[out] pStats  Footprint, in bytes.
 */
extern void lkf_getMemStats( LKF_CTX ctx, lkf_memStats_t *pStats );

#ifdef __cplusplus
}
#endif

#endif // #ifndef LKF_H_
