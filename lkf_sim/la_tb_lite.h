/*
 * la_tb_lite.h
 *
 *  Created on: Mar 8, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

#ifndef LA_TB_LITE_H_
#define LA_TB_LITE_H_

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

typedef float la_tb_lite_data_t;

typedef uint8 la_tb_lite_mat_dim_t;

typedef struct _la_tb_lite_mat_size
{
    la_tb_lite_mat_dim_t    r;      // Number of rows
    la_tb_lite_mat_dim_t    c;      // Number of columns

}la_tb_lite_mat_size_t;

typedef struct _la_tb_lite_mat
{
    la_tb_lite_data_t      *p;      // Pointer to matrix data
    int                     r;      // Number of rows
    int                     c;      // Number of columns

}la_tb_lite_mat_t;

typedef struct _la_tb_lite_extract_sm_arg
{
    int     r_start;    // Start row index
    int     n_r;        // Number of rows
    int     c_start;    // Start column index
    int     n_c;        // Number of columns

}la_tb_lite_extract_sm_arg_t;

typedef struct _la_tb_lite_inv_rref_arg
{
    la_tb_lite_mat_t    I;
    la_tb_lite_mat_t    A_aug;

}la_tb_lite_inv_rref_arg_t;

//////////////////////////////////////////////////////////////////////////////////////////////
//  API
//////////////////////////////////////////////////////////////////////////////////////////////

extern platform_err_t la_tb_lite_createMatrix( la_tb_lite_mat_t *pMat, int row, int column );
extern platform_err_t la_tb_lite_createMatrixGroup( la_tb_lite_mat_t *pM, la_tb_lite_mat_size_t *pMDims, int num_m, bool initZero );
extern platform_err_t la_tb_lite_createMatrix_alt( la_tb_lite_mat_t *pMat, int row, int column, la_tb_lite_data_t val );
extern platform_err_t la_tb_lite_setMatrixData( la_tb_lite_mat_t *pMat, la_tb_lite_data_t *pData, int r, int c );
extern platform_err_t la_tb_lite_getMatrixData( la_tb_lite_mat_t *pMat, la_tb_lite_data_t *pData, int r, int c );
extern platform_err_t la_tb_lite_createProductMatrix( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pB, la_tb_lite_mat_t *pC );
extern platform_err_t la_tb_lite_copyMatrix( la_tb_lite_mat_t *pDst, la_tb_lite_mat_t *pSrc );
extern platform_err_t la_tb_lite_createCopy( la_tb_lite_mat_t *pSrc, la_tb_lite_mat_t *pCpy );

extern platform_err_t la_tb_lite_create_horizontalConcatMatrix( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pB, la_tb_lite_mat_t *pAB );

extern void la_tb_lite_destroyMatrix( la_tb_lite_mat_t *pMatrix );

extern int la_tb_lite_getSize( la_tb_lite_mat_t *pMat );

extern platform_err_t la_tb_lite_getElement( la_tb_lite_mat_t *pMat, int r_i, int c_i, la_tb_lite_data_t *pData );
extern platform_err_t la_tb_lite_setElement( la_tb_lite_mat_t *pMat, int r_i, int c_i, la_tb_lite_data_t data );
extern platform_err_t la_tb_lite_setAllElements( la_tb_lite_mat_t *pMat, la_tb_lite_data_t data );
extern platform_err_t la_tb_lite_resetMatrix( la_tb_lite_mat_t *pMat );

// Variable-size operations
extern platform_err_t la_tb_lite_mat_mul( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pB, la_tb_lite_mat_t *pC, bool elementWise );
extern platform_err_t la_tb_lite_mat_add( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pB, la_tb_lite_mat_t *pC );
extern platform_err_t la_tb_lite_mat_sub( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pB, la_tb_lite_mat_t *pC );

// Scale matrix A by a scalar. Size of A is row x column.
extern platform_err_t la_tb_lite_scale( la_tb_lite_mat_t *pA, la_tb_lite_data_t scaler );
extern platform_err_t la_tb_lite_create_tran( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pAtran );
extern platform_err_t la_tb_lite_createEye( la_tb_lite_mat_t *pI, int r, int c );
extern platform_err_t la_tb_lite_create_inv( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pAInv, void *pArg );

extern platform_err_t la_tb_lite_extractSubMatrix( la_tb_lite_mat_t *pA, la_tb_lite_extract_sm_arg_t *pArg, la_tb_lite_mat_t *pAsub );

// Determinant of A
extern platform_err_t la_tb_lite_det( la_tb_lite_mat_t *pA, la_tb_lite_data_t *pDet );

// Reduced row echelon form
extern platform_err_t la_tb_lite_rref( la_tb_lite_mat_t *pMat );

// Invert a 2x2 matrix
extern platform_err_t la_tb_lite_create_inv_2x2( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pAInv );

extern platform_err_t la_tb_lite_printMatrix( la_tb_lite_mat_t *pMat );
extern platform_err_t la_tb_lite_test( void );
extern platform_err_t la_tb_lite_test2( void );

#ifdef __cplusplus
}
#endif

#endif // #ifndef LA_TB_LITE_H_
