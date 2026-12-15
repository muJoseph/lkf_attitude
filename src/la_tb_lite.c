/*
 * la_tb_lite.c
 *
 *  Created on: Mar 8, 2024
 *      Author: Joe Corteo
 *      Website: https://www.mujoseph.com/
 *      GitHub: https://github.com/mujoseph
 */

//////////////////////////////////////////////////////////////////////////////////////////////
//  INCLUDE
//////////////////////////////////////////////////////////////////////////////////////////////

#include "la_tb_lite.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

//////////////////////////////////////////////////////////////////////////////////////////////
//  MACROS
//////////////////////////////////////////////////////////////////////////////////////////////

// Standard C heap for matrix storage.
#define LA_TB_LITE_MALLOC(N)         malloc(N)
#define LA_TB_LITE_FREE(PTR)         free(PTR)


// Returns true if matrix is square
#define LA_TB_LITE_IS_MAT_SQUARE(M)   (M->r == M->c)

// Gets an element out of Matrix M at row R and column C
#define LA_TB_LITE_GET_ELEMENT(M,R,C)              (la_tb_lite_data_t)M->p[(M->c*R) + C]

// Sets element in matrix M at row R and column C with DATA
#define LA_TB_LITE_SET_ELEMENT(M,R,C,DATA)              M->p[(M->c*R) + C]=(DATA)

#define LA_TB_LITE_GET_ELEMENT_PTR(M,R,C)          (la_tb_lite_data_t *)(M->p + ((M->c*R) + C))

#define LA_TB_LITE_IS_DIMS_EQUAL(A,B)              (bool)(B->r == A->r && B->c == A->c)

#define LA_TB_LITE_GET_NUM_BYTES(M)             M->p ? M->r*M->c*sizeof(la_tb_lite_data_t) : 0


// Apply scaler to matrix
#define LA_TB_LITE_SCALE_MAT(M,S)           for (int i = 0; i < M->r*M->c; i++)\
                                            {\
                                                *(M->p + i) = *(M->p + i) * (S);\
                                            }

// Compute 2x2 Determinant
#define LA_TB_LITE_COMPUTE_2X2_DET(M)   (*(M->p + 0)) * (*(M->p + 3)) - (*(M->p + 1)) * (*(M->p + 2))


// Compute 3x3 Determinant
#define LA_TB_LITE_COMPUTE_3X3_DET(M)       (*(M->p + 0)) * (*(M->p + 4)) * (*(M->p + 8))\
                                            + (*(M->p + 1)) * (*(M->p + 5)) * (*(M->p + 6))\
                                            + (*(M->p + 2)) * (*(M->p + 3)) * (*(M->p + 7))\
                                            - (*(M->p + 6)) * (*(M->p + 4)) * (*(M->p + 2))\
                                            - (*(M->p + 7)) * (*(M->p + 5)) * (*(M->p + 0))\
                                            - (*(M->p + 8)) * (*(M->p + 3)) * (*(M->p + 1))


// Resets matrix to all zeros
#define LA_TB_LITE_RESET_MAT(M)                 memset((M)->p, 0, (M)->r * (M)->c * sizeof(la_tb_lite_data_t))

//////////////////////////////////////////////////////////////////////////////////////////////
/// FUNCTIONS
//////////////////////////////////////////////////////////////////////////////////////////////

platform_err_t la_tb_lite_createMatrix(la_tb_lite_mat_t *pMat, int row, int column )
{
    // If matrix has already been allocated, abort
    if( pMat->p != NULL  )
        return PLATFORM_ERR_INV_PARAM;

    // Cast keeps this file valid when compiled as C++ (malloc returns void*).
    pMat->p = (la_tb_lite_data_t *)LA_TB_LITE_MALLOC(row*column*sizeof(la_tb_lite_data_t));

    if( pMat->p )
    {
        pMat->r = row;
        pMat->c = column;
        return PLATFORM_ERR_NONE;
    }
    else
        return PLATFORM_ERR_MALLOC_FAILED;

}// la_tb_lite_createMatrix


// Create group of matrices
platform_err_t la_tb_lite_createMatrixGroup(la_tb_lite_mat_t *pM, la_tb_lite_mat_size_t *pMDims, int num_m, bool initZero )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    for( int i = 0; i < num_m; i++ )
    {
        // Abort on failure
        if( (err = la_tb_lite_createMatrix( (la_tb_lite_mat_t *)(pM + i), pMDims[i].r, pMDims[i].c ) ) == PLATFORM_ERR_NONE )
        {
            if( initZero )
            {
                LA_TB_LITE_RESET_MAT( (la_tb_lite_mat_t *)(pM + i) );
            }
        }
        else
            return err;
    }

    return err;

}// la_tb_lite_createMatrixGroup

// Creates a matrix and then initializes all elements to val
platform_err_t la_tb_lite_createMatrix_alt(la_tb_lite_mat_t *pMat, int row, int column, la_tb_lite_data_t val )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;
    if( (err = la_tb_lite_createMatrix( pMat, row, column ) ) == PLATFORM_ERR_NONE )
    {
        // Set all elements of matrix to value
        for( int i = 0; i < pMat->r*pMat->c; i++ )
        {
            pMat->p[i] = val;
        }
    }

    return err;

}// la_tb_lite_createMatrix_alt

platform_err_t la_tb_lite_setMatrixData(la_tb_lite_mat_t *pMat, la_tb_lite_data_t* pData, int r, int c )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pMat->p && pMat->r == r && pMat->c == c)
    {
        memcpy(pMat->p, pData, LA_TB_LITE_GET_NUM_BYTES(pMat));
        return PLATFORM_ERR_NONE;
    }


    return err;
}// la_tb_lite_setMatrixData

platform_err_t la_tb_lite_getMatrixData(la_tb_lite_mat_t *pMat, la_tb_lite_data_t* pData, int r, int c )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pMat->p && pMat->r == r && pMat->c == c)
    {
        memcpy(pData, pMat->p, LA_TB_LITE_GET_NUM_BYTES(pMat));
        return PLATFORM_ERR_NONE;
    }

    return err;
}// la_tb_lite_getMatrixData


void la_tb_lite_destroyMatrix(la_tb_lite_mat_t *pMatrix )
{
    if( pMatrix->p )
    {
        LA_TB_LITE_FREE(pMatrix->p);
        memset(pMatrix,0,sizeof(la_tb_lite_mat_t));
    }

}// la_tb_lite_destroyMatrix


// Creates a matrix C that will hold the product of A*B
platform_err_t la_tb_lite_createProductMatrix( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pB, la_tb_lite_mat_t *pC )
{
    return la_tb_lite_createMatrix(pC, pA->r, pB->c );

}// la_tb_lite_createProductMatrix


//  Add C = A+B with A size row_a x column_a and B have the size row_a x column_b and C have the size row_a x column_a
// NOTES: Creates pC matrix if it does not exist
platform_err_t la_tb_lite_mat_add(la_tb_lite_mat_t* pA, la_tb_lite_mat_t* pB, la_tb_lite_mat_t* pC)
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    // Check input parameters
    if( pA->p &&
        pB->p &&
        (pA->r == pB->r) )
    {

        // Check if C matrix exists, if not create
        if( pC->p == NULL )
        {
            err = la_tb_lite_createMatrix(pC, pA->r, pA->c );
        }
        // C matrix exists, check dimensions
        else
        {
            if( (pC->r == pA->r) && (pC->c == pA->c) )
                err = PLATFORM_ERR_NONE;
        }

        // Perform addition
        // This uses the formula C=A+B
        if( err == PLATFORM_ERR_NONE )
        {

            // Check which one should be the column counter
            int columnMatrix = pA->c; // Initial select
            if(pB->c > pA->c) // But if....
                columnMatrix = pB->c;

            // Get matrix pointers
            la_tb_lite_data_t* A = pA->p;
            la_tb_lite_data_t* B = pB->p;
            la_tb_lite_data_t* C = pC->p;

            // Add all values
            for (int i = 0; i < pA->r; i++)
            {
                for (int j = 0; j < columnMatrix; j++)
                {

                    if (pB->c == 1 && pA->c > 1)
                        *(C++) = *(A++) + *(B + i); // Matrix + Vector
                    else if (pB->c > 1 && pA->c == 1)
                        *(C++) = *(A + i) + *(B++); // Vector + Matrix
                    else
                        *(C++) = *(A++) + *(B++); // Matrix + Matrix or Vector + Vector

                }
            }

        }
    }

    return err;
} // la_tb_lite_mat_add

// Sub C = A-B with A size row_a x column_a and B have the size row_a x column_b and C have the size row_a x column_a
// NOTE: If pC is NULL, matrix will be created internally and thus must be destroyed by user
platform_err_t la_tb_lite_mat_sub( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pB, la_tb_lite_mat_t *pC )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    // Check input parameters
    if( pA->p &&
        pB->p &&
        (pA->r == pB->r) )
    {

        // Check if C matrix exists, if not create
        if( pC->p == NULL )
        {
            err = la_tb_lite_createMatrix(pC, pA->r, pA->c );
        }
        // C matrix exists, check dimensions
        else
        {
            if( (pC->r == pA->r) && (pC->c == pA->c) )
                err = PLATFORM_ERR_NONE;
        }

        // Perform subtraction
        //This uses the formula C=A-B
        if( err == PLATFORM_ERR_NONE )
        {

               // Get matrix pointers
               la_tb_lite_data_t* A = pA->p;
               la_tb_lite_data_t* B = pB->p;
               la_tb_lite_data_t* C = pC->p;

               // Check which one should be the column counter
               int columnMatrix = pA->c; // Initial select
               if(pB->c > pA->c) // But if....
                   columnMatrix = pB->c;

               // Add all values
               for (int i = 0; i < pA->r; i++)
               {
                   for (int j = 0; j < columnMatrix; j++)
                   {

                       if (pB->c == 1 && pA->c > 1)
                           *(C++) = *(A++) - *(B + i); // Matrix - Vector
                       else if (pB->c > 1 && pA->c == 1)
                           *(C++) = *(A + i) - *(B++); // Vector - Matrix
                       else
                           *(C++) = *(A++) - *(B++); // Matrix - Matrix or Vector - Vector

                   }
               }
        }

    }

    return err;
}// la_tb_lite_mat_sub


// NOTES: Creates pC matrix if it does not exist
platform_err_t la_tb_lite_mat_mul(la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pB, la_tb_lite_mat_t *pC, bool elementWise )
{

    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    // Ensure input matrices are valid, abort otherwise
    if( pA->p == NULL || pB->p == NULL )
        return err;


    // Output mat not allocated, create
    if( pC->p == NULL )
    {
        err = la_tb_lite_createProductMatrix( pA, pB, pC );
    }
    // Check dimensions
    else
    {
        // Ensure that C matrix has same number of rows as A matrix AND...
         // ...same number of columns as B matrix
         if( (pC->r == pA->r) && (pC->c == pB->c) )
             err = PLATFORM_ERR_NONE;
    }


    // Abort on error
    if( err != PLATFORM_ERR_NONE )
        return err;

    /*
     * C = A*B if elementWise = false
     * C = A.*B if elementWise = true
     */

    // Data matrix
    la_tb_lite_data_t* data_a = pA->p;
    la_tb_lite_data_t* data_b = pB->p;
    la_tb_lite_data_t* data_c = pC->p;

    // https://en.wikipedia.org/wiki/Hadamard_product_(matrices)
    if ( elementWise )
    {

        // Dot multiply all values
        if (pB->c > 1)
        {
            // If matrix b is a matrix
            for (int i = 0; i < pA->r; i++)
            {
                for (int j = 0; j < pA->c; j++)
                {
                    // Do element wise multiplication. In MATLAB it is A.*A
                    *(data_c++) = *(data_a++) * *(data_b++);
                }
            }
        }
        else
        {
            // If matrix b is a vector
            for (int i = 0; i < pA->r; i++)
            {
                for (int j = 0; j < pA->c; j++)
                {
                    // Do element wise mutiplication. In MATLAB it is A.*b
                    *(data_c++) = *(data_a++) * *(data_b + i);
                }
            }
        }

    }
    else
    {
        // Do regular mutiplication. In MATLAB it is A*A
        // Let's take our a matrix
        for (int i = 0; i < pA->r; i++)
        {

            // Then we go through every column of b
            for (int j = 0; j < pB->c; j++)
            {
                data_a = &pA->p[i * pA->c];
                data_b = &pB->p[j];

                *data_c = 0; // Reset
                // And we multiply rows from a with columns of b
                for (int k = 0; k < pA->c; k++)
                {
                    *data_c += *data_a * *data_b;
                    data_a++;
                    data_b += pB->c;
                }
                data_c++;
            }
        }
    }


    return err;
} // la_tb_lite_mat_mul

platform_err_t la_tb_lite_getElement( la_tb_lite_mat_t *pMat, int r_i, int c_i, la_tb_lite_data_t *pData )
{
    if( pMat->p && r_i < pMat->r && c_i < pMat->c)
    {
        //*pElement = pMat->pMatrix[(pMat->c*r_i) + c_i];
        *pData = LA_TB_LITE_GET_ELEMENT(pMat,r_i,c_i);

        return PLATFORM_ERR_NONE;
    }
    else
        return PLATFORM_ERR_INV_PARAM;
}// la_tb_getElement



platform_err_t la_tb_lite_setElement( la_tb_lite_mat_t *pMat, int r_i, int c_i, la_tb_lite_data_t data )
{
    if( pMat->p && r_i < pMat->r && c_i < pMat->c)
    {
        LA_TB_LITE_SET_ELEMENT(pMat,r_i,c_i,data);
        return PLATFORM_ERR_NONE;
    }
    else
        return PLATFORM_ERR_INV_PARAM;

}// la_tb_lite_setElement

// Set all elements in matrix to a specific value
platform_err_t la_tb_lite_setAllElements( la_tb_lite_mat_t *pMat, la_tb_lite_data_t data )
{
    if( pMat->p )
    {
        for( int r_idx = 0; r_idx < pMat->r; r_idx++ )
        {
            for( int c_idx = 0; c_idx < pMat->c; c_idx++ )
            {
                LA_TB_LITE_SET_ELEMENT(pMat,r_idx,c_idx,data);
            }
        }

        return PLATFORM_ERR_NONE;
    }
    else
        return PLATFORM_ERR_FAILURE;

}// la_tb_lite_setAllElements

// Resets all matrix elements to zero
platform_err_t la_tb_lite_resetMatrix( la_tb_lite_mat_t *pMat )
{
    if( pMat->p )
    {
        LA_TB_LITE_RESET_MAT( pMat );
        return PLATFORM_ERR_NONE;
    }
    else
        return PLATFORM_ERR_FAILURE;

}// la_tb_lite_resetMatrix

// Returns the size of the matrix in bytes
int la_tb_lite_getSize( la_tb_lite_mat_t *pMat )
{
    return LA_TB_LITE_GET_NUM_BYTES(pMat);
}// la_tb_lite_getSize

platform_err_t la_tb_lite_copyMatrix(la_tb_lite_mat_t *pDst, la_tb_lite_mat_t *pSrc )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pDst->p && pSrc->p )
    {
        // Ensure matrices are the same dimension
        if( LA_TB_LITE_IS_DIMS_EQUAL(pDst, pSrc) )
        {
            memcpy(pDst->p, pSrc->p, LA_TB_LITE_GET_NUM_BYTES(pDst) );
            err = PLATFORM_ERR_NONE;
        }
    }

    return err;

}// la_tb_lite_copyMatrix

// Creates copy of matrix
platform_err_t la_tb_lite_createCopy(la_tb_lite_mat_t *pSrc, la_tb_lite_mat_t *pCpy )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pCpy->p == NULL )
    {
        if( (err = la_tb_lite_createMatrix(pCpy, pSrc->r, pSrc->c ) ) == PLATFORM_ERR_NONE )
        {
            err = la_tb_lite_copyMatrix(pCpy, pSrc );
        }
    }

    return err;

}// la_tb_lite_createCopy

/*
 * Create a identity matrix with size row x column
 */


// Sets matrix to identity matrix
// Note: if pI doesn't exist one will be allocated
platform_err_t la_tb_lite_createEye(la_tb_lite_mat_t* pI, int r, int c)
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pI->p == NULL )
    {
        err = la_tb_lite_createMatrix(pI, r, c );
    }
    else
        err = PLATFORM_ERR_NONE;

    if( err == PLATFORM_ERR_NONE )
    {
        LA_TB_LITE_RESET_MAT(pI);

        la_tb_lite_data_t *p = pI->p;

        for (int i = 0; i < pI->r; i++)
        {
            *p = (la_tb_lite_data_t)1.0;
            p += pI->r + 1;
        }
    }

    return err;

}// la_tb_lite_createEye



// Sets a row of the matrix at once, note that pData must be of length pMat->c (columns)
platform_err_t la_tb_lite_set_row(la_tb_lite_mat_t *pMat, int r_i, la_tb_lite_data_t *pData)
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pMat->p && r_i < pMat->r )
    {
        la_tb_lite_data_t *pRowStart = LA_TB_LITE_GET_ELEMENT_PTR(pMat,r_i,0);

        for( int ix=0; ix < pMat->c; ix++ )
        {
            pRowStart[ix] = pData[ix];
        }

        err = PLATFORM_ERR_NONE;
    }


    return err;

}// la_tb_lite_set_row

platform_err_t la_tb_lite_normalizeRow( la_tb_lite_mat_t *pMat, int r_i, int lead )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pMat->p && r_i < pMat->r )
    {
        la_tb_lite_data_t *drow = LA_TB_LITE_GET_ELEMENT_PTR(pMat, r_i, 0 );  // m->mtx[rix];
        la_tb_lite_data_t lv = drow[lead];

        for ( int ix = 0; ix < pMat->c; ix++ )
        {
            drow[ix] /= lv;
        }

        err = PLATFORM_ERR_NONE;
    }

    return err;
} // la_tb_lite_normalizeRow


platform_err_t la_tb_lite_swapRows( la_tb_lite_mat_t *pMat, int rix1, int rix2)
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pMat->p &&
       rix1 < pMat->r &&
       rix2 < pMat->r &&
       rix1 != rix2)
    {
        la_tb_lite_data_t *r1, *r2, temp;

        r1 = LA_TB_LITE_GET_ELEMENT_PTR(pMat, rix1, 0 ); // m->mtx[rix1];
        r2 = LA_TB_LITE_GET_ELEMENT_PTR(pMat, rix2, 0 ); // m->mtx[rix2];

        for (int ix = 0; ix < pMat->c; ix++) //   for (int ix=0; ix < m->dim_x; ix++)
        {
            temp = r1[ix];
            r1[ix]=r2[ix];
            r2[ix]=temp;
        }

        err = PLATFORM_ERR_NONE;
    }

    return err;

}

platform_err_t la_tb_lite_mulAndAddRows(la_tb_lite_mat_t *pMat, int ixrdest, int ixrsrc, la_tb_lite_data_t mplr )
{

    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pMat->p &&
        ixrdest < pMat->r &&
        ixrsrc < pMat->r )
    {
        la_tb_lite_data_t *drow = LA_TB_LITE_GET_ELEMENT_PTR(pMat, ixrdest, 0 );   //  drow = m->mtx[ixrdest];
        la_tb_lite_data_t *srow = LA_TB_LITE_GET_ELEMENT_PTR(pMat, ixrsrc, 0 );   //  srow = m->mtx[ixrsrc];

        for ( int ix=0; ix < pMat->c; ix++) //   for ( int ix=0; ix < m->dim_x; ix++)
        {
            drow[ix] += mplr * srow[ix];
        }

        err = PLATFORM_ERR_NONE;
    }

    return err;

} // la_tb_lite_mulAndAddRows


// https://rosettacode.org/wiki/Reduced_row_echelon_form#C
platform_err_t la_tb_lite_rref( la_tb_lite_mat_t *pMat )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    int lead;
    int rix, iix;
    la_tb_lite_data_t lv;
    int rowCount = pMat->r;

    lead = 0;
    for (rix = 0; rix < rowCount; rix++)
    {
        if (lead >= pMat->c)    // (lead >= m->dim_x)
            return PLATFORM_ERR_NONE;

        iix = rix;

        while ( 0 == LA_TB_LITE_GET_ELEMENT(pMat, iix, lead) )  //while ( 0 == MtxGet(m, iix,lead) )
        {
            iix++;
            if (iix == rowCount)
            {
                iix = rix;
                lead++;

                if (lead == pMat->c)   // if (lead == m->dim_x)
                    return PLATFORM_ERR_NONE;
            }
        }
        la_tb_lite_swapRows(pMat, iix, rix );
        if( (err = la_tb_lite_normalizeRow(pMat, rix, lead )) == PLATFORM_ERR_NONE )
        {
            for (iix=0; iix<rowCount; iix++)
            {
                if ( iix != rix )
                {
                    lv = LA_TB_LITE_GET_ELEMENT(pMat, iix, lead );

                    la_tb_lite_mulAndAddRows(pMat,iix, rix, -lv);
                }
            }
            lead++;
        }

    }

    return err;
} // la_tb_lite_rref


// Horizontally Concatenates two matrices together
// AB = [A | B], A and B must have equal row lengths. AB will have r_a rows and c_a + c_b columns
platform_err_t la_tb_lite_create_horizontalConcatMatrix( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pB, la_tb_lite_mat_t *pAB )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pA->p && pB->p && pA->r == pB->r )
    {
        if( pAB->p == NULL )
        {
            err = la_tb_lite_createMatrix(pAB, pA->r, pA->c + pB->c );
        }
        // Check dimensions
        else
        {
            if( pAB->r == pA->r && pAB->c == pA->c + pB->c )
            {
                err = PLATFORM_ERR_NONE;
            }
        }
    }

    // Perform concatenation
    if( err == PLATFORM_ERR_NONE )
    {
        for( int i_c = 0; i_c < pAB->c; i_c++ )
        {
            for( int i_r = 0; i_r < pAB->r; i_r++ )
            {
                // Copy A into AB
                if( i_c < pA->c )
                {
                    *(pAB->p + ((pAB->c*i_r) + i_c)) = LA_TB_LITE_GET_ELEMENT( pA, i_r, i_c );
                }
                // Copy B into AB
                else
                {
                    *(pAB->p + ((pAB->c*i_r) + i_c)) = LA_TB_LITE_GET_ELEMENT( pB, i_r, i_c - pA->c );
                }
            }
        }
    }


    return err;

}// la_tb_lite_create_horizontalConcatMatrix




platform_err_t la_tb_lite_extractSubMatrix( la_tb_lite_mat_t *pA, la_tb_lite_extract_sm_arg_t *pArg, la_tb_lite_mat_t *pAsub )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    // If requested sub matrix has elements outside of bounds of original matrix, abort
    if( ((pArg->c_start + pArg->n_c - 1) >= pA->c) ||
        ((pArg->r_start + pArg->n_r - 1) >= pA->r) )
    {
        return err;
    }


    if( pAsub->p == NULL )
    {
        err = la_tb_lite_createMatrix(pAsub, pArg->n_r, pArg->n_c );
    }
    else
    {
        // Check dimensions
        if( pAsub->r == pArg->n_r && pAsub->c == pArg->n_c )
            err = PLATFORM_ERR_NONE;
    }


    // Perform extraction
    if( err == PLATFORM_ERR_NONE )
    {

        // Sub matrix row and column indices
        int i_rs = 0;
        int i_cs = 0;

        for( int i_c = pArg->c_start; i_c < pArg->c_start + pArg->n_c; i_c++ )
        {
            for( int i_r = pArg->r_start; i_r < pArg->r_start + pArg->n_r; i_r++ )
            {

                // Extract column
                *(pAsub->p + ((pAsub->c*i_rs) + i_cs)) = LA_TB_LITE_GET_ELEMENT( pA, i_r, i_c );
                i_rs++; // Increment row index of sub matrix
            }

            i_cs++;     // Increment sub matrix column index
            i_rs = 0;   // Rest row index of sub matrix
        }
    }

    return err;

}// la_tb_lite_extractSubMatrix

// Compute inverse of matrix using reduced row method
static platform_err_t la_tb_compute_inv_rref( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pAInv, la_tb_lite_inv_rref_arg_t *pArg  )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    la_tb_lite_mat_t I = {0};
    la_tb_lite_mat_t A_aug = {0};

    if( pArg )
    {
        memcpy(&I, &pArg->I, sizeof(la_tb_lite_mat_t));
        memcpy(&A_aug, &pArg->A_aug, sizeof(la_tb_lite_mat_t));
        err = PLATFORM_ERR_NONE;
    }
    // User did not provide I matrix, create
    else
    {
        err = la_tb_lite_createEye(&I, pA->r, pA->c);
    }

    if( err == PLATFORM_ERR_NONE )
    {
        if( (err = la_tb_lite_create_horizontalConcatMatrix( pA, &I, &A_aug )) == PLATFORM_ERR_NONE )
        {
            if( (err = la_tb_lite_rref( &A_aug) ) == PLATFORM_ERR_NONE )
            {

                la_tb_lite_extract_sm_arg_t arg;
                arg.r_start = 0;
                arg.c_start = pA->c;
                arg.n_r     = pA->r;
                arg.n_c     = pA->c;
                err |= la_tb_lite_extractSubMatrix( &A_aug, &arg, pAInv );
            }

            if( pArg == NULL )
                la_tb_lite_destroyMatrix( &A_aug );
        }

        if( pArg == NULL )
            la_tb_lite_destroyMatrix( &I );
    }

    return err;

}// la_tb_compute_inv_rref

#define LA_TB_LITE_INV_METHOD_MCA       1
#define LA_TB_LITE_INV_METHOD_RREF      2
#define LA_TB_LITE_INV_METHOD           LA_TB_LITE_INV_METHOD_RREF

platform_err_t la_tb_lite_create_inv( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pAInv, void *pArg )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    la_tb_lite_data_t det = 0;

    // Check determinant to ensure that matrix is invertible
    if( (err = la_tb_lite_det(pA, &det)) == PLATFORM_ERR_NONE )
    {
        // Ensure that determinate is non-zero
        if( det != 0 )
        {
            // Create matrix if neccessary
            if( pAInv->p == NULL )
            {
                err = la_tb_lite_createMatrix(pAInv, pA->r, pA->c );
            }
            else
            {
                // Check dimensions
                if( LA_TB_LITE_IS_DIMS_EQUAL(pA,pAInv) )
                    err = PLATFORM_ERR_NONE;
            }

            // Compute inverse
            if( err == PLATFORM_ERR_NONE )
            {
#if LA_TB_LITE_INV_METHOD == LA_TB_LITE_INV_METHOD_RREF
                err = la_tb_compute_inv_rref( pA, pAInv, (la_tb_lite_inv_rref_arg_t *)pArg  );
#elif LA_TB_LITE_INV_METHOD == LA_TB_LITE_INV_METHOD_MCA
#endif // LA_TB_LITE_INV_METHOD_MCA
            }
        }
    }

    return err;


}// la_tb_lite_create_inv

// Invert 2x2 matrix
platform_err_t la_tb_lite_create_inv_2x2( la_tb_lite_mat_t *pA, la_tb_lite_mat_t *pAInv )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    // Ensure that matrix a square 2x2
    if( pA->r == 2 && pA->c == 2 )
    {
        // Compute determinant
        la_tb_lite_data_t det = LA_TB_LITE_COMPUTE_2X2_DET(pA); // compute_det_2x2( pA );

        // Ensure non-zero determinant, mat is non-singular, and therefore
        // full rank and invertible
        if( det != 0 )
        {
            // Creates an output matrix
            if( (err = la_tb_lite_createCopy(pA, pAInv )) == PLATFORM_ERR_NONE )
            {
                // 1. - Swap diagonals

                // Store element at R0 C0 in temp
                la_tb_lite_data_t temp = LA_TB_LITE_GET_ELEMENT(pAInv,0,0);

                // Get ptr to element at R0 C0
                la_tb_lite_data_t *p00 = LA_TB_LITE_GET_ELEMENT_PTR(pAInv,0,0);
                la_tb_lite_data_t *p11 = LA_TB_LITE_GET_ELEMENT_PTR(pAInv,1,1);

                // Copy element at R1 C1 into R0 C0
                *p00 = LA_TB_LITE_GET_ELEMENT(pAInv,1,1);
                // Copy R0 C0 into R1 C1
                *p11 = temp;

                // 2. - Invert off-diagonals
                LA_TB_LITE_SET_ELEMENT(pAInv,0,1, LA_TB_LITE_GET_ELEMENT(pAInv,0,1)*-1.0f );
                LA_TB_LITE_SET_ELEMENT(pAInv,1,0, LA_TB_LITE_GET_ELEMENT(pAInv,1,0)*-1.0f );

                // 3. - Divide by determinant
                LA_TB_LITE_SCALE_MAT(pAInv, 1.0f/det );

            }

        }
    }

    return err;

} // la_tb_lite_create_inv_2x2

// Take the transpose of a matrix A, with the dimension row x column. The result will be A' with the dimension column x row
// Note: If pAtran matrix does not exist, it will be allocated
platform_err_t la_tb_lite_create_tran( la_tb_lite_mat_t* pA, la_tb_lite_mat_t *pAtran )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pA->p )
    {

        if( pAtran->p == NULL )
        {
            err = la_tb_lite_createMatrix(pAtran, pA->c, pA->r );
        }
        else
        {
            // Check dimensions
            if( pAtran->r == pA->c && pAtran->c == pA->r )
                err = PLATFORM_ERR_NONE;
        }

        if( err == PLATFORM_ERR_NONE )
        {
            //double B[row*column];
            la_tb_lite_data_t* transpose;
            la_tb_lite_data_t* ptr_A = pA->p;

            for (int i = 0; i < pA->r; i++)
            {
                transpose = &pAtran->p[i];
                for (int j = 0; j < pA->c; j++)
                {
                    *transpose = *ptr_A;
                    ptr_A++;
                    transpose += pA->r;
                }
            }
        }
    }

    return err;

} // la_tb_lite_create_tran


// Same as MATLAB command eps
#define LA_TB_LITE_POW_2f2204_NEG16     (la_tb_lite_data_t)0.000002865f // 2.2204^-16

// Find the determiant of a square matrix A with size row x row
platform_err_t la_tb_lite_det(la_tb_lite_mat_t *pA, la_tb_lite_data_t *pDet)
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    // If not square, abourt
    if( !LA_TB_LITE_IS_MAT_SQUARE(pA) )
        return err;

    if (pA->r == 1)
    {
        // 1x1 "matrix" - Just return the value
        *pDet = pA->p[0];
        err = PLATFORM_ERR_NONE;
    }
    else if (pA->r == 2)
    {
        // 2x2 matrix - Easy
        *pDet = LA_TB_LITE_COMPUTE_2X2_DET(pA);
        err = PLATFORM_ERR_NONE;
        //return *(A + 0) * *(A + 3) - *(A + 1) * *(A + 2);

    }
    else if (pA->r == 3)
    {


        // Don't change this! It works fine for 3x3 - Took me long time to write this
        *pDet = LA_TB_LITE_COMPUTE_3X3_DET(pA);


        // BEGIN LEGACY
        /*
        la_tb_lite_mat_t *M;
        *pDet = (*(M->p + 0)) * (*(M->p + 4)) * (*(M->p + 8))
                + (*(M->p + 1)) * (*(M->p + 5)) * (*(M->p + 6))
                + (*(M->p + 2)) * (*(M->p + 3)) * (*(M->p + 7)) -

        (*(M->p + 6)) * (*(M->p + 4)) * (*(M->p + 2))
                - (*(M->p + 7)) * (*(M->p + 5)) * (*(M->p + 0))
                - (*(M->p + 8)) * (*(M->p + 3)) * (*(M->p + 1));
                */
        // END LEGACY

        err = PLATFORM_ERR_NONE;

    }
    else
    {

        la_tb_lite_data_t mat[pA->r][pA->r];
        la_tb_lite_data_t ratio;
        *pDet = 1; // Initial det value

        // We need to create the matrix into an array matrix, like a normal matrix again
        for (int i = 0; i < pA->r; i++)
        {
            for (int j = 0; j < pA->r; j++)
            {
                mat[i][j] = *((pA->p + i * pA->r) + j);
            }
        }

        // Gauss Elimination Easy and fast algorithm to find the determinant of a nxn matrix
        for (int i = 0; i < pA->r; i++)
        {
            for (int j = 0; j < pA->r; j++)
            {
                if (j > i)
                {
                    // We cannot divide with zero
                    if (mat[i][i] == 0)
                    {
                        // Set to a really small value instead
                        mat[i][i] = LA_TB_LITE_POW_2f2204_NEG16;    // powf(2.2204, -16); // Same as MATLAB command eps
                    }
                    ratio = mat[j][i] / mat[i][i];
                    for (int k = 0; k < pA->r; k++)
                    {
                        mat[j][k] -= ratio * mat[i][k];
                    }
                }
            }
        }

        // Find det
        for (int i = 0; i < pA->r; i++)
        {
            *pDet *= mat[i][i];
        }

        err = PLATFORM_ERR_NONE;
    }

    return err;
} // la_tb_lite_det

// Scale a matrix A with a scalar value. Size of matrix A is row x column
platform_err_t la_tb_lite_scale( la_tb_lite_mat_t *pA, la_tb_lite_data_t scaler )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pA->p )
    {
        LA_TB_LITE_SCALE_MAT(pA, scaler);

        /*
        for (int i = 0; i < pA->r*pA->c; i++)
        {
            *(pA->p + i) = *(pA->p + i) * scaler;
        };
        */

        err = PLATFORM_ERR_NONE;
    }

    return err;
} // la_tb_lite_scale

platform_err_t la_tb_lite_printMatrix( la_tb_lite_mat_t *pMat )
{
    platform_err_t err = PLATFORM_ERR_INV_PARAM;

    if( pMat->p )
    {
        la_tb_lite_data_t *pElem = pMat->p;

        printf("\n");

        for(int i = 0; i < pMat->r; i++)
        {
            for(int j = 0; j < pMat->c; j++)
            {
                printf("%0.6f, ", *(pElem++) );
            }

            printf("\n");
        }

        printf("\n");
        err = PLATFORM_ERR_NONE;
    }

    return err;

}// la_tb_lite_printMatrix

// Debug test
platform_err_t la_tb_lite_test( void  )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    la_tb_lite_mat_t A = {0};
    la_tb_lite_mat_t Ainv = {0};

    err |= la_tb_lite_createMatrix(&A, 2, 2 );

    err |= la_tb_lite_setElement( &A, 0, 0, -1.0689f );
    err |= la_tb_lite_setElement( &A, 0, 1, -2.9443f );
    err |= la_tb_lite_setElement( &A, 1, 0, -0.8095f );
    err |= la_tb_lite_setElement( &A, 1, 1, 1.4384f );

    err |= la_tb_lite_create_inv_2x2( &A, &Ainv );

    la_tb_lite_printMatrix( &A );
    la_tb_lite_printMatrix( &Ainv );

    err |= la_tb_lite_rref( &A );

    la_tb_lite_printMatrix( &A );   // Print reduced row echelon form

    la_tb_lite_destroyMatrix( &A );
    la_tb_lite_destroyMatrix( &Ainv );

    return err;

}// la_tb_lite_test

platform_err_t la_tb_lite_test2( void  )
{
    platform_err_t err = PLATFORM_ERR_NONE;

    la_tb_lite_mat_t A = {0};
    la_tb_lite_mat_t A_aug = {0};
    la_tb_lite_mat_t I = {0};
    la_tb_lite_mat_t Ainv= {0};

    err |= la_tb_lite_createMatrix(&A, 3, 3 );

    la_tb_lite_data_t A_data[3][3] =
    {
         { 1,2,3 },
         { 1,3,4 },
         { 1,2,5 },
    };

    err |= la_tb_lite_setMatrixData(&A, ( la_tb_lite_data_t *)A_data, 3, 3 );

    err |= la_tb_lite_create_inv( &A, &Ainv, NULL );
    la_tb_lite_printMatrix( &A );
    la_tb_lite_printMatrix( &Ainv );

    {
        la_tb_lite_inv_rref_arg_t arg = {0};
        err |= la_tb_lite_createEye(&arg.I, A.r, A.c);
        err |= la_tb_lite_createMatrix(&arg.A_aug, A.r, A.c << 1 );
        err |= la_tb_lite_create_inv( &A, &Ainv, &arg );

        la_tb_lite_printMatrix( &A );
        la_tb_lite_printMatrix( &Ainv );

        la_tb_lite_destroyMatrix( &arg.I );
        la_tb_lite_destroyMatrix( &arg.A_aug );
    }


    la_tb_lite_destroyMatrix( &A );
    la_tb_lite_destroyMatrix( &Ainv );

    return err;

}// la_tb_lite_test2

//////////////////////////////////////////////////////////////////////////////////////////////
/// STATIC FUNCTIONS
//////////////////////////////////////////////////////////////////////////////////////////////

// Computes determinant of 2x2 matrix
static inline la_tb_lite_data_t compute_det_2x2( la_tb_lite_mat_t *pMat )
{
    la_tb_lite_data_t det = 0;
    if( pMat->r == 2 && pMat->c == 2 )
    {
        // det ( [a b; c d] ) = ad - bc
        det = LA_TB_LITE_GET_ELEMENT(pMat,0,0)*LA_TB_LITE_GET_ELEMENT(pMat,1,1)
                - LA_TB_LITE_GET_ELEMENT(pMat,0,1)*LA_TB_LITE_GET_ELEMENT(pMat,1,0);
    }

    return det;

}// compute_det_2x2

