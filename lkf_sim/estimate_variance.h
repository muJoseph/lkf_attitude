/*
 * estimate_variance.h
 *
 *  Created on: Feb 2, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

#ifndef ESTIMATE_VARIANCE_H_
#define ESTIMATE_VARIANCE_H_

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "platform_types.h"

#ifdef __cplusplus
extern "C" {
#endif

//////////////////////////////////////////////////////////////////////////////////////////////
//  TYPES
//////////////////////////////////////////////////////////////////////////////////////////////

typedef float est_var_data_t;

typedef struct _est_var_cfg
{
    int                     windowLen;
    est_var_data_t          var_max_dev;    // In units of the current variance. 9 means 3-sigma.
    bool                    clampEnable;    // When true, a sample outside var_max_dev is rejected.

}est_var_cfg_t;

typedef struct _est_var_ctx
{
    est_var_cfg_t           cfg;
    est_var_data_t         *pWindow;
    int                     windowIdx;
    est_var_data_t          variance;
    bool                    clamped;        // True when the last window was rejected by var_max_dev.

}est_var_ctx_t, *EST_VAR_CTX;

//////////////////////////////////////////////////////////////////////////////////////////////
//  API
//////////////////////////////////////////////////////////////////////////////////////////////

extern platform_err_t estimate_variance_init( EST_VAR_CTX ctx, est_var_cfg_t *pCfg );
extern bool estimate_variance_accum_sample( EST_VAR_CTX ctx, est_var_data_t data );
extern est_var_data_t estimate_variance_get( EST_VAR_CTX ctx );
extern void estimate_variance_reset( EST_VAR_CTX ctx );
extern bool estimate_variance_isClamped( EST_VAR_CTX ctx );

#ifdef __cplusplus
}
#endif

#endif /* ESTIMATE_VARIANCE_H_ */
