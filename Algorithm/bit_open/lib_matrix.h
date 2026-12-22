/*
\ \     __  ___     __      _       __ __     __
 \ \   /  |/  /__ _/ /_____(_)_ __ / // /_ __/ /
 / /  / /|_/ / _ `/ __/ __/ /\ \ // _  / // / _ \
/ /  /_/  /_/\_,_/\__/_/ /_//_\_\/_//_/\_,_/_.__/
* [INFORMATION]
    MATRIX_HUB
    AUTHOR: Xiping.Yu
    E-MAIL:Amoiensis@outlook.com
    GITHUB: https://github.com/Amoiensis/Matrix_hub
    DATE: 2020.02.12-2023.08.21
    VERSION: 1.5.2
    CASE: Matrix Operation (C)
    DETAILS: The code_file for Matrix_Hub.
* [LICENSE]
    Copyright (c) 2020-2022 Xiping.Yu
    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
    You may obtain a copy of the License at
        http://www.apache.org/licenses/LICENSE-2.0
    Unless required by applicable law or agreed to in writing, software
    distributed under the License is distributed on an "AS IS" BASIS,
    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
    See the License for the specific language governing permissions and
    limitations under the License.
*/

#ifndef __LIB_MATRIX_H
#define __LIB_MATRIX_H

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <limits.h>
#include <string.h>
#include "lib_matrix_state.h"


typedef struct _Matrix {
    /*Store Matrix
	存储矩阵*/
    int row;
    int column;
    MATRIX_TYPE *data;
} Matrix;

typedef struct _Elementary_Transformation {
    /*Store the Operation of Elementary_Transformation
	存储初等变化的运算过程*/
    int minuend_line;
    int subtractor_line;
    TRANS_TYPE scale;
    struct _Elementary_Transformation *forward_E_trans;
    struct _Elementary_Transformation *next_E_trans;
} Etrans_struct;

typedef struct _Upper_triangular_transformation {
    /*Store the result of Upper_triangular_transformation
	存储上三角化的运算过程*/
    Matrix *trans_matrix;
    Matrix *Uptri_matrix;
} Uptri_struct;

typedef struct _Lower_triangular_transformation {
    /*Store the result of Upper_triangular_transformation
	存储下三角化的运算结果*/
    Matrix *trans_matrix;
    Matrix *Lowtri_matrix;
} Lowtri_struct;

typedef struct _Diagonalization_transformation {
    /*Store the result of Upper_triangular_transformation
	存储对角化化的运算结果*/
    Matrix *trans_leftmatrix;
    Matrix *Diatri_matrix;
    Matrix *trans_rightmatrix;
} Dia_struct;

typedef struct _matrix_inverse_struct {
    /*Store the result of matrix_inverse
	存储求逆运算的中间结果，提高算法效率*/
    Matrix *_matrix;
    struct _Elementary_Transformation *_Etrans_head;
} M_inv_struct;

typedef struct _matrix_eigen_struct_single {
    /*Store the result of matrix_eigen
	存储求最大特征值运算的结果*/
    Matrix *eigen_matrix;
    double eigen_value;
} M_eigen_struct;


int Matrix_gen(Matrix * _mat, int row, int column, MATRIX_TYPE *data);

int Matrix_copy(Matrix *_mat_copy, Matrix *_mat_sourse);

int M_mul(Matrix *_mat_result, Matrix *_mat_left, Matrix *_mat_right);

int M_add(Matrix *_mat_result, Matrix *_mat_subed, Matrix *_mat_minus);

int M_sub(Matrix *_mat_result, Matrix *_mat_subed, Matrix *_mat_minus);

int M_print(Matrix *_mat);

int M_I(Matrix *I_mat);

int M_E_trans(Matrix *_mat, Etrans_struct *_Etrans_, int line_setting);

int Etrans_2_Matrix(Matrix *_mat_result, Etrans_struct *_Etrans_, int order, int line_setting);

int Etrans_4_Inverse(Matrix *_mat_result, Etrans_struct *_Etrans_, int line_setting);

int M_Uptri_(Uptri_struct *Uptri, Matrix *_mat_source);

int M_Uptri_4inv(M_inv_struct * _Uptri, Matrix *_mat_source);

int M_Lowtri_(Lowtri_struct *Lowtri, Matrix *_mat_source);

int M_Lowtri_4inv(M_inv_struct * _Lowtri, Matrix *_mat_source);

int M_Dia_Inv(Matrix *_mat_result, Matrix *_mat_source);

int M_Diatri_(Dia_struct *Dia, Matrix *_mat_source);

int M_Inverse(Matrix *_mat_result, Matrix *_mat);

int M_Swap(Matrix *_mat, int _line_1, int _line_2, int line_setting);

int M_Cut(Matrix *_mat_result, Matrix *_mat_source, int row_head, int row_tail, int column_head, int column_tail);

int M_T(Matrix *_mat_result, Matrix *_mat_source);

int M_free(Matrix *_mat);

MATRIX_TYPE M_tr(Matrix *_mat);

MATRIX_TYPE M_det(Matrix *_mat);

int M_matFull(Matrix *_mat_result, Matrix *_mat, int row_up, int column_left, Matrix *_mat_full);

MATRIX_TYPE M_norm(Matrix *_mat, int Setting);

int M_abs(Matrix *_mat_result, Matrix *_mat_origin);

int M_numul(Matrix *_mat_result, Matrix *_mat, MATRIX_TYPE _num);

int M_Zeros(Matrix *_mat, int row, int column);

int M_Ones(Matrix *_mat, int row, int column);

int M_find(Matrix *_mat_result, Matrix *_mat, MATRIX_TYPE value);

int M_sum(Matrix *_mat_result, Matrix *_mat);

int Min_position(MATRIX_TYPE *data, int size);

int M_min(Matrix *_mat_result, Matrix *_mat);

int M_max(Matrix *_mat_result, Matrix *_mat);

int M_minax_val(Matrix *_mat_result, Matrix *_mat, Matrix *_mat_position);

int M_logic_equal(Matrix *_mat_result, Matrix *_mat, MATRIX_TYPE value);

int M_logic(Matrix *_mat_result, Matrix *_mat_left, Matrix *_mat_right, int Operation);

int M_pmuldiv(Matrix *_mat_result, Matrix *_mat_left, Matrix *_mat_right, int operation);

int M_setval(Matrix *_mat_ini, Matrix *_mat_val, Matrix *_mat_order, int model);

int M_numul_m(Matrix *_mat_result, Matrix *_mat, Matrix *_mat_multi);

int M_eigen_max(M_eigen_struct *eigen_result, Matrix *_mat);

int help(char *file_name);

int M_rank(Matrix *_mat);

int Etrans_free(Etrans_struct *_Etrans_);

int Hilbert(Matrix *_mat_result, int order);

double M_cond(Matrix *_mat, int Setting);

int M_eigen (Matrix *_eigenvalues, Matrix *_eigenvectors, Matrix *_mat);

int M_eigen_val(Matrix *_M_eigen_val, Matrix *_mat);

int M_SVD(Matrix **_mat_list_SVD, Matrix *_mat);

int M_pinv(Matrix *_mat_pinv, Matrix *_mat, int _model_);

int M_Sample(Matrix* _mat_result, Matrix* _mat_source, Matrix* _mat_sample, int mode);

void progress_bar(int count, int total);

#endif
