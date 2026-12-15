/*
 * estimate_variance.c
 *
 *  Created on: Feb 2, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "estimate_variance.h"
#include "autocovariance.h"
#include <stdlib.h>
#include <string.h>

//////////////////////////////////////////////////////////////////////////////////////////////
//  MACROS
//////////////////////////////////////////////////////////////////////////////////////////////

// C heap. Caller owns the window (lkf_attitude_deInit frees it).
#define EST_VAR_MALLOC(N)        malloc(N)

//////////////////////////////////////////////////////////////////////////////////////////////
//  FUNCTIONS
//////////////////////////////////////////////////////////////////////////////////////////////

platform_err_t estimate_variance_init( EST_VAR_CTX ctx, est_var_cfg_t *pCfg )
{
    platform_err_t err = PLATFORM_ERR_NONE;
    memset( ctx, 0, sizeof(est_var_ctx_t) );
    ctx->cfg = *pCfg;

    ctx->pWindow = (est_var_data_t *)EST_VAR_MALLOC( ctx->cfg.windowLen * sizeof(est_var_data_t) );

    if( ctx->pWindow )
    {
        memset( ctx->pWindow, 0, ctx->cfg.windowLen * sizeof(est_var_data_t) );
    }
    else
        err = PLATFORM_ERR_MALLOC_FAILED;

    return err;

}// estimate_variance_init

static inline bool compute_variance( EST_VAR_CTX ctx )
{
    // Lag 0 autocovariance is the variance of the window.
    autcov_in_t autcov_in;
    autcov_in.lag   = 0;
    autcov_in.len   = ctx->cfg.windowLen;
    autcov_in.pData = ctx->pWindow;

    autcov_out_t autcov_out;
    autocovariance( &autcov_in, &autcov_out );

    if( ctx->cfg.clampEnable )
    {
        // Accept the new variance only while it stays inside the configured multiple
        // of the current one. The first window (variance still 0) is always accepted.
        est_var_data_t maxDev = ctx->variance * ctx->cfg.var_max_dev;
        if( (autcov_out.auto_cov <= maxDev) || ctx->variance == 0 )
        {
            ctx->variance = autcov_out.auto_cov;
            ctx->clamped = false;
        }
        else
            ctx->clamped = true;
    }
    else
        ctx->variance = autcov_out.auto_cov;

    return true;

}// compute_variance

bool estimate_variance_accum_sample( EST_VAR_CTX ctx, est_var_data_t data )
{
    bool varianceRdy = false;

    if( ctx->windowIdx < ctx->cfg.windowLen )
    {
        ctx->pWindow[ctx->windowIdx++] = data;

        // A full window replaces the variance, then the window starts over.
        if( ctx->windowIdx == ctx->cfg.windowLen )
        {
            varianceRdy = compute_variance( ctx );
            ctx->windowIdx = 0;
        }
    }

    return varianceRdy;

}// estimate_variance_accum_sample

void estimate_variance_reset( EST_VAR_CTX ctx )
{
    ctx->windowIdx = 0;
    ctx->variance = 0;

}// estimate_variance_reset

bool estimate_variance_isClamped( EST_VAR_CTX ctx )
{
    return ctx->clamped;

}// estimate_variance_isClamped

est_var_data_t estimate_variance_get( EST_VAR_CTX ctx )
{
    return ctx->variance;

}// estimate_variance_get
