/*
 * autocovariance.c
 *
 *  Created on: Feb 2, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "autocovariance.h"

//////////////////////////////////////////////////////////////////////////////////////////////
//  CONSTANTS
//////////////////////////////////////////////////////////////////////////////////////////////

// If defined, the accumulator is divided by the sample count on every iteration.
// That avoids overflow on long windows at the cost of an extra divide.
// Left undefined so the division happens once after the sum (fewer divides per call).
//#define AUTOCOV_DIVIDE_ON_ACCUM_EN

//////////////////////////////////////////////////////////////////////////////////////////////
//  FUNCTIONS
//////////////////////////////////////////////////////////////////////////////////////////////

static inline autocov_data_t compute_mean( autcov_in_t *pIn )
{
    autocov_data_t mean = 0;

    for( int i = 0; i < pIn->len; i++ )
    {
#ifdef AUTOCOV_DIVIDE_ON_ACCUM_EN
        // Divide each step so a long window cannot overflow the accumulator.
        mean += pIn->pData[i] / ((autocov_data_t)pIn->len);
#else
        mean += pIn->pData[i];
#endif
    }

#ifndef AUTOCOV_DIVIDE_ON_ACCUM_EN
    mean = mean / ((autocov_data_t)pIn->len);
#endif

    return mean;

}// compute_mean

void autocovariance( autcov_in_t *pIn, autcov_out_t *pOut )
{
    pOut->mean = compute_mean( pIn );
    pOut->auto_cov = 0;

    // Lag 0 is the variance the IMU filter uses for Q and R.
    for( int i = 0; i < (pIn->len - pIn->lag); i++ )
    {
        pOut->auto_cov += ( (pIn->pData[i] - pOut->mean) * (pIn->pData[i + pIn->lag] - pOut->mean) );
    }

    pOut->auto_cov = pOut->auto_cov / ((autocov_data_t)(pIn->len - pIn->lag));

}// autocovariance
