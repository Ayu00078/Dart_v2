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

#include "lib_matrix.h"

int M_Sample(Matrix* _mat_result, Matrix* _mat_source, Matrix* _mat_sample, int mode){
    /* Sample some row/col from Matrix.
     * 从矩阵中抽取/采样特定的行/列.*/
    int row, col, row_num, col_num, index_from;
    if (mode == _COLUMN_){
        row_num = _mat_source->row;
        col_num = _mat_sample->column;
        for(row=0;row<row_num;row++){
            for(col=0;col<col_num;col++){
                index_from = (int)_mat_sample->data[col];
                _mat_result->data[row*col_num + col] = _mat_source->data[row*(_mat_source->column) + index_from];
            }
        }
    }else{
        row_num = _mat_sample->row;
        col_num = _mat_source->column;
        for(row=0;row<row_num;row++){
            index_from = (int)_mat_sample->data[row];
            for(col=0;col<col_num;col++){
                _mat_result->data[row*col_num + col] = _mat_source->data[index_from*(_mat_source->column) + col];
            }
        }
    }
    return 0;
}

double M_cond(Matrix *_mat, int Setting){
    /* Conditon Value of the Matrix.
     * 矩阵条件数 */
    int i,j;
    double matrix_cond = 0;
    if (_mat->column == _mat->row){
        if((Setting == 1) || (Setting == 2) || (Setting == INF) || (Setting == FRO)){
            Matrix _mat_inv;
            MATRIX_TYPE* inv_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->column * sizeof(MATRIX_TYPE));
            _mat_inv.row = _mat->row;
            _mat_inv.column = _mat->column;
            _mat_inv.data = inv_data;
            
            M_Inverse(&_mat_inv, _mat);
            matrix_cond = M_norm(_mat,Setting) * M_norm(&_mat_inv,Setting);
            free(inv_data);
        }else{
            printf(M_cond_025);
            system("pause");
        }
    }else{
        printf(M_cond_024);
        system("pause");
    }
    return matrix_cond;
}

int Hilbert(Matrix *_mat_result, int order){
    /* Generate Hilbert Matrix.
     * 生成希尔伯特矩阵*/
    int i, j;
    for (i = 0; i < order; i++) {
        for (j = 0; j < order; j++){
            if (i>j){ // [注意] 对称赋值: 减少运算; 保持矩阵对角对称;
                _mat_result->data[i*order+j] = _mat_result->data[j*order+i];
            }else{
                _mat_result->data[i*order+j] = 1.0/(i+j+1);
            }
        }
    }
    return 0;
}

int Etrans_free(Etrans_struct *_Etrans_){
    /* (In Func: M_rank) Free memory for Elementary Transformation.
     * (函数: M_rank) 释放初等变换内存空间*/
    Etrans_struct *temp_Etrans = _Etrans_;
    while (temp_Etrans != NULL) {
        temp_Etrans = temp_Etrans->forward_E_trans;
        if (temp_Etrans != NULL) {
            free(temp_Etrans->next_E_trans);
        }
    }
    return 0;
}

int M_rank(Matrix *_mat){
    /* Rank of the Matrix
     * 矩阵的秩 */
    (_DETAILED_>=2)?printf(">>rank(Matrix_%p)=\n... => transform...\n", _mat):0;
    
    M_inv_struct uptri_struct;
    Matrix uptri_mat;
    MATRIX_TYPE* uptri_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->column * sizeof(MATRIX_TYPE));
    uptri_mat.row = _mat->row;
    uptri_mat.column = _mat->column;
    uptri_mat.data = uptri_data;
    uptri_struct._matrix = &uptri_mat;
    
    M_Uptri_4inv(&uptri_struct, _mat);
    MATRIX_TYPE *_mat_uptri = uptri_struct._matrix->data;
    (_DETAILED_>=2)?M_print(uptri_struct._matrix):0;
    
    int rank = 0;
    int i, j, row = _mat->row, column = _mat->column;
    for (i=0;i<row;i++){
        for (j=0;j<column;j++){
            if (_mat_uptri[i*column + j] != 0){
                rank ++;
                break;
            }
        }
    }
    
    free(uptri_data);
    Etrans_free(uptri_struct._Etrans_head);
    (_DETAILED_>=2)?printf("... => transform end.\n"):0;
    return rank;
}

int help(char *file_name) {
    /* Help.
     * 可以调用如, help("help")，查看help函数的使用方法和内容*/
    printf(">>HELP(");
    printf("%s", file_name);
    printf(")\n");
    char temp_route[_MAX_HELP_LENGTH_] = "../help/";
    char temp_txt[5] = ".txt";
    strcat(temp_route, file_name);
    strcat(temp_route, temp_txt);
    FILE *fp;
    char ch;
    fp = fopen(temp_route, "r");
    if (fp == NULL) {
        printf("%s", temp_route);
        printf(" can not open!\n");
    } else {
        fscanf(fp, "%c", &ch);
        while (!feof(fp)) {
            putchar(ch);
            fscanf(fp, "%c", &ch);
        }
        fclose(fp);
    }
    printf("\n");
    return 0;
}

int Matrix_gen(Matrix * _mat, int row, int column, MATRIX_TYPE *data) {
    /* Generate a new Matrix(struct).
     * 导入_生成矩阵*/
    _mat->row = row;
    _mat->column = column;
    _mat->data = data;
    return 0;
}

int Matrix_copy(Matrix *_mat_copy, Matrix *_mat_sourse) {
    /* Copy to a new Matrix.
     * 复制矩阵*/
    _mat_copy->column = _mat_sourse->column;
    _mat_copy->row = _mat_sourse->row;
    memcpy(_mat_copy->data, _mat_sourse->data, _mat_sourse->column * _mat_sourse->row * sizeof(MATRIX_TYPE));
    return 0;
}

int M_add(Matrix *_mat_result, Matrix *_mat_subed, Matrix *_mat_minus) {
    /* Addition/ Subtraction between Matrix-s.
     * 矩阵减法 */
    if ((_mat_subed->column == _mat_minus->column) && (_mat_subed->row == _mat_minus->row)) {
        int size = (_mat_subed->row) * (_mat_subed->column), i;
        for (i = 0; i < size; i++) {
            _mat_result->data[i] = (_mat_subed->data[i]) + (_mat_minus->data[i]);
        }
    } else {
        printf(M_add_sub_003);
        return -1;
    }
    return 0;
}

int M_sub(Matrix *_mat_result, Matrix *_mat_subed, Matrix *_mat_minus) {
    /* Addition/ Subtraction between Matrix-s.
     * 矩阵减法 */
    if ((_mat_subed->column == _mat_minus->column) && (_mat_subed->row == _mat_minus->row)) {
        int size = (_mat_subed->row) * (_mat_subed->column), i;
        for (i = 0; i < size; i++) {
            _mat_result->data[i] = (_mat_subed->data[i]) - (_mat_minus->data[i]);
        }
    } else {
        printf(M_add_sub_003);
        return -1;
    }
    return 0;
}

int M_mul(Matrix *_mat_result, Matrix *_mat_left, Matrix *_mat_right) {
    /* Matrix multiplication.
     * _mat_result = _mat_left*_mat_right
     * 矩阵乘法 */
    (_DETAILED_>=3)?printf(">>Matrix_%p * Matrix_%p =\n", _mat_left, _mat_right):0;
    
    /*Determine_Matrix_Dimensions*/
    if ((_mat_left->column != _mat_right->row)|
        (_mat_result->row != _mat_left->row)|
        (_mat_result->column != _mat_right->column)) {
        printf(M_mul_001);
        return -1;
    }
    
    int row = _mat_left->row;
    int mid = _mat_left->column;
    int column = _mat_right->column;
    int i, j, k;
    MATRIX_TYPE *_data = _mat_result->data;
    MATRIX_TYPE temp = 0;
    
    /*Ergodic*/
    for (i = 0; i < row; i++) {
        for (j = 0; j < column; j++) {
            /*Caculate Element*/
            temp = 0;
            for (k = 0; k < mid; k++) {
                temp += (_mat_left->data[i * mid + k]) * (_mat_right->data[k * column + j]);
            }
            _data[i * column + j] = temp;
        }
    }
    
    (_DETAILED_>=3)?printf("\tMatrix_%p\n", _mat_result):0;
    return 0;
}

int M_print(Matrix *_mat) {
    /* Matrix Print, Display.
     * 打印矩阵 */
    printf(">>Matrix_%p:\n", _mat);
    int i, j;
    for (i = 0; i < _mat->row; i++) {
        for (j = 0; j < _mat->column; j++) {
            printf(PRECISION, _mat->data[i * (_mat->column) + j]);
        }
        printf("\n");
    }
    return 0;
}

int M_I(Matrix *I_mat) {
    /* Generate a identity Matrix.
     * 生成单位矩阵 */
    if(I_mat->column != I_mat->row){
        printf("generate I Matrix error, column and row not equal");
        return -1;
    }
    int order = I_mat->column;
    int size = order * order, i;
    MATRIX_TYPE *data = I_mat->data;
    for (i = 0; i < size; i++) {
        data[i] = 0;
    }
    for (i = 0; i < order; i++) {
        data[i * (order + 1)] = 1;
    }
    return 0;
}

int M_E_trans(Matrix *_mat, Etrans_struct *_Etrans_, int line_setting) {
    /* Matrix elementary transformation.
     * line_setting in [_ROW_, _COLUMN_]
     * 对矩阵进行初等变换
     * line_setting: 设置是行初等变换还是列初等变换*/
    int line_num, i;
    if (line_setting == _ROW_) {
        /*行初等变换*/
        line_num = _mat->column;
        if (_Etrans_->scale) {
            for (i = 0; i < line_num; i++) {
                _mat->data[(_Etrans_->minuend_line - 1) * (_mat->column) + i] -=
                        (_Etrans_->scale) * (_mat->data[(_Etrans_->subtractor_line - 1) * (_mat->column) + i]);
            }
        } else {
            if ((_Etrans_->minuend_line < 0) && (_Etrans_->subtractor_line < 0)) {/*交换*/
                M_Swap(_mat, -(_Etrans_->minuend_line), -(_Etrans_->subtractor_line), line_setting);
            }
        }
    } else {
        /*列初等变换*/
        line_num = _mat->row;
        if (_Etrans_->scale) {
            for (i = 0; i < line_num; i++) {
                _mat->data[(_Etrans_->minuend_line - 1) + (_mat->column) * i] -=
                        (_Etrans_->scale) * (_mat->data[(_Etrans_->subtractor_line - 1) + (_mat->column) * i]);
            }
        } else {
            if ((_Etrans_->minuend_line < 0) && (_Etrans_->subtractor_line < 0)) {/*交换*/
                M_Swap(_mat, -(_Etrans_->minuend_line), -(_Etrans_->subtractor_line), line_setting);
            }
        }
    }
    return 0;
}

int Etrans_4_Inverse(Matrix *_mat_result, Etrans_struct *_Etrans_, int line_setting) {
    /* Inverse Matrix of elementary transformations.
     * 将基本变换 转换为 矩阵 */
    Etrans_struct *temp_Etrans = _Etrans_, *temp_Etrans_pre = _Etrans_;
    int temp_num = 0;
    
    while (temp_Etrans != NULL) {
        temp_num = temp_Etrans->minuend_line;
        temp_Etrans->minuend_line = temp_Etrans->subtractor_line;
        temp_Etrans->subtractor_line = temp_num;
        M_E_trans(_mat_result, temp_Etrans, line_setting);
        temp_Etrans = temp_Etrans->forward_E_trans;
        // free(temp_Etrans_pre);
        temp_Etrans_pre = temp_Etrans;
    }
    return 0;
}

int Etrans_2_Matrix(Matrix *_mat_result, Etrans_struct *_Etrans_, int order, int line_setting) {
    /* Transforms the elementary transformation into Matrix.
     * 基本变换转矩阵 */
    Etrans_struct *temp_Etrans = _Etrans_;
    M_I(_mat_result);
    
    if (_Etrans_ != NULL) {
        while ((temp_Etrans->next_E_trans) != NULL) {
            temp_Etrans = temp_Etrans->next_E_trans;
        }
        do {
            temp_Etrans->scale = (-1) * temp_Etrans->scale;
            M_E_trans(_mat_result, temp_Etrans, line_setting);
            temp_Etrans->scale = (-1) * temp_Etrans->scale;
            temp_Etrans = temp_Etrans->forward_E_trans;
            if (temp_Etrans != NULL) {
                free(temp_Etrans->next_E_trans);
            }
        } while (temp_Etrans != NULL);
    }
    return 0;
}

int M_Uptri_(Uptri_struct *Uptri, Matrix *_mat_source) {
    /* Upper-Triangulation transformation on the Matrix.
     * 上三角化*/
    Matrix *_mat = Uptri->Uptri_matrix;
    Matrix_copy(_mat, _mat_source);
    int i, j, k, flag;
    Etrans_struct *_Etrans_temp_last = NULL;
    Etrans_struct *_Etrans_temp_head = NULL;

    /*初等变换*/
    for (i = 0; i < _mat->column; i++) {
        for (j = i + 1; j < _mat->row; j++) {
            flag = 0;
            Etrans_struct *_Etrans_temp = (Etrans_struct *) malloc(sizeof(Etrans_struct));
            _Etrans_temp->minuend_line = j + 1;
            _Etrans_temp->subtractor_line = i + 1;
            if ((_mat->data[(_mat->column) * i + i]) != 0) {
                _Etrans_temp->scale = (_mat->data[(_mat->column) * j + i]) / (_mat->data[(_mat->column) * i + i]);
            } else {
                _Etrans_temp->scale = 0;
                for (k = i + 1; k < _mat->row; k++) {
                    flag = 1;//无可替代行
                    if ((_mat->data[(_mat->column) * k + i]) != 0) {
                        _Etrans_temp->minuend_line = -(i + 1);
                        _Etrans_temp->subtractor_line = -(k + 1);
                        flag = 2;//表示能够替换行
                        break;
                    }
                }
                if (flag == 1) {
                    break;
                }
            }
            _Etrans_temp->forward_E_trans = NULL;
            _Etrans_temp->next_E_trans = NULL;
            if (_Etrans_temp_head == NULL) {
                _Etrans_temp_head = _Etrans_temp;
                _Etrans_temp->forward_E_trans = NULL;
            } else {
                _Etrans_temp->forward_E_trans = _Etrans_temp_last;
            }
            if ((i + 1) == _mat->column) {
                _Etrans_temp->next_E_trans = NULL;
            } else {
                if (_Etrans_temp_last != NULL) {
                    _Etrans_temp_last->next_E_trans = _Etrans_temp;
                }
            }
            M_E_trans(_mat, _Etrans_temp, _ROW_);
            _Etrans_temp_last = _Etrans_temp;

            if (flag == 2) {
                i = i - 1;
                break;
            }
        }
    }
    
    Matrix *trans_mat = Uptri->trans_matrix;
    Etrans_2_Matrix(trans_mat, _Etrans_temp_head, _mat->row, _ROW_);
    (_DETAILED_>=1)?printf(">>Uptri(Matrix_%p)=\n", _mat_source):0;
    (_DETAILED_>=1)?printf("\tMatrix_%p * Matrix_%p\n", trans_mat, _mat):0;
    
    // Free Etrans memory
    Etrans_free(_Etrans_temp_head);
    return 0;
}

int M_Uptri_4inv(M_inv_struct * _Uptri, Matrix *_mat_source) {
    /* For inverse, upper-triangulation transformation on the Matrix.
     * 上三角化, 求逆使用*/
    Matrix *_mat = _Uptri->_matrix;
    Matrix_copy(_mat, _mat_source);
    int i, j, k, flag;
    Etrans_struct *_Etrans_temp_last = NULL;
    Etrans_struct *_Etrans_temp_head = NULL;
    Etrans_struct *_Etrans_temp_head_store = NULL;
    
    /*初等变换*/
    for (i = 0; i < _mat->column; i++) {
        for (j = i + 1; j < _mat->row; j++) {
            flag = 0;
            Etrans_struct *_Etrans_temp = (Etrans_struct *) malloc(sizeof(Etrans_struct));
            _Etrans_temp->minuend_line = j + 1;
            _Etrans_temp->subtractor_line = i + 1;
            if ((_mat->data[(_mat->column) * i + i]) != 0) {
                _Etrans_temp->scale = (_mat->data[(_mat->column) * j + i]) / (_mat->data[(_mat->column) * i + i]);
            } else {
                _Etrans_temp->scale = 0;
                for (k = i + 1; k < _mat->row; k++) {
                    flag = 1;//无可替代行
                    if ((_mat->data[(_mat->column) * k + i]) != 0) {
                        _Etrans_temp->minuend_line = -(i + 1);
                        _Etrans_temp->subtractor_line = -(k + 1);
                        flag = 2;//表示能够替换行
                        break;
                    }
                }
                if (flag == 1) {
                    break;
                }
            }
            _Etrans_temp->forward_E_trans = NULL;
            _Etrans_temp->next_E_trans = NULL;
            if (_Etrans_temp_head == NULL) {
                _Etrans_temp_head = _Etrans_temp;
                _Etrans_temp->forward_E_trans = NULL;
                _Etrans_temp_head_store = _Etrans_temp_head;
            } else {
                _Etrans_temp->forward_E_trans = _Etrans_temp_last;
            }
            if ((i + 1) == _mat->column) {
                _Etrans_temp->next_E_trans = NULL;
            } else {
                if (_Etrans_temp_last != NULL) {
                    _Etrans_temp_last->next_E_trans = _Etrans_temp;
                }
            }
            M_E_trans(_mat, _Etrans_temp, _ROW_);
            _Etrans_temp_last = _Etrans_temp;
            if (flag == 2) {
                i = i - 1;
                break;
            }
        }
    }
    _Uptri->_Etrans_head = _Etrans_temp_last;
    return 0;
}

int M_Lowtri_(Lowtri_struct *Lowtri, Matrix *_mat_source) {
    /* Lower-Triangulation transformation on the Matrix.
     * 下三角化*/
    Matrix *_mat = Lowtri->Lowtri_matrix;
    Matrix_copy(_mat, _mat_source);
    int i, j, k, flag;
    Etrans_struct *_Etrans_temp_last = NULL;
    Etrans_struct *_Etrans_temp_head = NULL;
    
    for (i = 0; i < _mat->row; i++) {
        for (j = i + 1; j < _mat->column; j++) {
            flag = 0;
            Etrans_struct *_Etrans_temp = (Etrans_struct *) malloc(sizeof(Etrans_struct));
            _Etrans_temp->minuend_line = j + 1;
            _Etrans_temp->subtractor_line = i + 1;
            if ((_mat->data[(_mat->column) * i + i]) != 0) {
                _Etrans_temp->scale = (_mat->data[(_mat->column) * i + j]) / (_mat->data[(_mat->column) * i + i]);;
            } else {
                _Etrans_temp->scale = 0;
                for (k = i + 1; k < _mat->row; k++) {
                    flag = 1;//无可替代行
                    if ((_mat->data[(_mat->column) * k + i]) != 0) {
                        _Etrans_temp->minuend_line = -(i + 1);
                        _Etrans_temp->subtractor_line = -(k + 1);
                        flag = 2;//表示能够替换行
                        break;
                    }
                }
                if (flag == 1) {
                    break;
                }
            }
            _Etrans_temp->forward_E_trans = NULL;
            _Etrans_temp->next_E_trans = NULL;
            if (_Etrans_temp_head == NULL) {
                _Etrans_temp_head = _Etrans_temp;
                _Etrans_temp->forward_E_trans = NULL;
            } else {
                _Etrans_temp->forward_E_trans = _Etrans_temp_last;
            }
            if ((i + 1) == _mat->column) {
                _Etrans_temp->next_E_trans = NULL;
            } else {
                if (_Etrans_temp_last != NULL) {
                    _Etrans_temp_last->next_E_trans = _Etrans_temp;
                }
            }
            M_E_trans(_mat, _Etrans_temp, _COLUMN_);
            _Etrans_temp_last = _Etrans_temp;
            if (flag == 2) {
                i = i - 1;
                break;
            }
        }
    }
    
    Matrix *trans_mat = Lowtri->trans_matrix;
    Etrans_2_Matrix(trans_mat, _Etrans_temp_head, _mat->row, _COLUMN_);
    
    (_DETAILED_>=1)?printf(">>Lowtri(Matrix_%p)=\n", _mat_source):0;
    (_DETAILED_>=1)?printf("\tMatrix_%p * Matrix_%p\n", _mat, trans_mat):0;
    
    // Free Etrans memory
    Etrans_free(_Etrans_temp_head);
    return 0;
}

int M_Lowtri_4inv(M_inv_struct * _Lowtri, Matrix *_mat_source) {
    /* For inverse , lower-triangulation transformation on the Matrix.
     * 下三角化_求逆使用*/
    Matrix *_mat = _Lowtri->_matrix;
    Matrix_copy(_mat, _mat_source);
    int i, j, k, flag;
    Etrans_struct *_Etrans_temp_last = NULL;
    Etrans_struct *_Etrans_temp_head = NULL;
    
    for (i = 0; i < _mat->row; i++) {
        for (j = i + 1; j < _mat->column; j++) {
            flag = 0;
            Etrans_struct *_Etrans_temp = (Etrans_struct *) malloc(sizeof(Etrans_struct));
            _Etrans_temp->minuend_line = j + 1;
            _Etrans_temp->subtractor_line = i + 1;
            if ((_mat->data[(_mat->column) * i + i]) != 0) {
                _Etrans_temp->scale = (_mat->data[(_mat->column) * i + j]) / (_mat->data[(_mat->column) * i + i]);;
            } else {
                _Etrans_temp->scale = 0;
                for (k = i + 1; k < _mat->row; k++) {
                    flag = 1;//无可替代行
                    if ((_mat->data[(_mat->column) * k + i]) != 0) {
                        _Etrans_temp->minuend_line = -(i + 1);
                        _Etrans_temp->subtractor_line = -(k + 1);
                        flag = 2;//表示能够替换行
                        break;
                    }
                }
                if (flag == 1) {
                    break;
                }
            }
            _Etrans_temp->forward_E_trans = NULL;
            _Etrans_temp->next_E_trans = NULL;
            if (_Etrans_temp_head == NULL) {
                _Etrans_temp_head = _Etrans_temp;
                _Etrans_temp->forward_E_trans = NULL;
            } else {
                _Etrans_temp->forward_E_trans = _Etrans_temp_last;
            }
            if ((i + 1) == _mat->column) {
                _Etrans_temp->next_E_trans = NULL;
            } else {
                if (_Etrans_temp_last != NULL) {
                    _Etrans_temp_last->next_E_trans = _Etrans_temp;
                }
            }
            M_E_trans(_mat, _Etrans_temp, _COLUMN_);
            _Etrans_temp_last = _Etrans_temp;
            if (flag == 2) {
                i = i - 1;
                break;
            }
        }
    }
    _Lowtri->_Etrans_head = _Etrans_temp_last;
    return 0;
}

int M_Dia_Inv(Matrix *_mat_result, Matrix *_mat_source) {
    /* The inverse of the diagonal Matrix.
     * 对角矩阵求逆*/
    if (_mat_source->row != _mat_source->column) {
        printf(M_Dia_Inv_002);
        system("pause");
        return -1;
    }
    
    Matrix_copy(_mat_result, _mat_source);
    MATRIX_TYPE *data = _mat_result->data;
    int i, order = _mat_source->column;
    for (i = 0; i < order; i++) {
        MATRIX_TYPE diag = (data)[i * (order + 1)];
        if (!isfinite(diag) || fabsf(diag) <= _APPROXIMATELY_ZERO_) { // 不可逆/数值异常
            printf(M_Dia_Inv_023);
#ifdef _WIN32
            system("pause");
#endif
            return -1;
        }
        (data)[i * (order + 1)] = 1.0f / diag;
    }
    return 0;
}

int M_Diatri_(Dia_struct *_Dia_instance, Matrix *_mat_source) {
    /* Diagonalization.
     * 对角化*/
    // 注意：这里需要调用者预先分配好_Dia_instance中各个矩阵的内存
    Uptri_struct uptri;
    uptri.trans_matrix = _Dia_instance->trans_leftmatrix;
    uptri.Uptri_matrix = _Dia_instance->Diatri_matrix;
    
    M_Uptri_(&uptri, _mat_source);
    
    Lowtri_struct lowtri;
    lowtri.trans_matrix = _Dia_instance->trans_rightmatrix;
    lowtri.Lowtri_matrix = _Dia_instance->Diatri_matrix;
    
    M_Lowtri_(&lowtri, uptri.Uptri_matrix);
    
    (_DETAILED_>=1)?printf(">>Diag(Matrix_%p)=\n", _mat_source):0;
    (_DETAILED_>=1)?printf("\tMatrixdl%p * Matrix_d%p * Matrixr_%p\n", 
                        uptri.trans_matrix, lowtri.Lowtri_matrix, lowtri.trans_matrix):0;
    return 0;
}

int M_Inverse(Matrix *_mat_result, Matrix *_mat) {
    /* Inverse.
     * 矩阵求逆*/
    // 创建临时矩阵
    Matrix uptri_mat, lowtri_mat, dia_mat;
    M_inv_struct uptri_struct, lowtri_struct;
    // printf("Enter M_Inverse");
    // M_print(_mat);
    
    // 分配临时内存
    MATRIX_TYPE* uptri_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->column * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* lowtri_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->column * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* dia_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->column * sizeof(MATRIX_TYPE));
    
    uptri_mat.row = lowtri_mat.row = dia_mat.row = _mat->row;
    uptri_mat.column = lowtri_mat.column = dia_mat.column = _mat->column;
    uptri_mat.data = uptri_data;
    lowtri_mat.data = lowtri_data;
    dia_mat.data = dia_data;
    
    uptri_struct._matrix = &uptri_mat;
    lowtri_struct._matrix = &lowtri_mat;
    
    uptri_struct._Etrans_head = NULL;
    lowtri_struct._Etrans_head = NULL;

    int status = 0;
    status = M_Uptri_4inv(&uptri_struct, _mat);
    if (status != 0) {
        goto cleanup;
    }
    status = M_Lowtri_4inv(&lowtri_struct, uptri_struct._matrix);
    if (status != 0) {
        goto cleanup;
    }
    status = M_Dia_Inv(&dia_mat, lowtri_struct._matrix);
    if (status != 0) {
        goto cleanup;
    }
    
    Matrix_copy(_mat_result, &dia_mat);
    Etrans_4_Inverse(_mat_result, lowtri_struct._Etrans_head, _ROW_);
    Etrans_4_Inverse(_mat_result, uptri_struct._Etrans_head, _COLUMN_);
    
    (_DETAILED_>=2)?printf(">>Inv(Matrix_%p)=\n", _mat):0;
    (_DETAILED_>=2)?printf("\tMatrix_inv_%p\n", _mat_result):0;
    
cleanup:
    // 释放临时内存
    free(uptri_data);
    free(lowtri_data);
    free(dia_data);
    if (uptri_struct._Etrans_head) {
        Etrans_free(uptri_struct._Etrans_head);
    }
    if (lowtri_struct._Etrans_head) {
        Etrans_free(lowtri_struct._Etrans_head);
    }

    return status;
}

int M_Swap(Matrix *_mat, int _line_1, int _line_2, int line_setting) {
    /* Swap row or cloumn of the Matrix.
     * 交换指定行和列*/
    _line_1 = _line_1 - 1;
    _line_2 = _line_2 - 1;
    int i;
    MATRIX_TYPE temp;
    if (line_setting == _ROW_) {
        if ((_line_1 < _mat->row) && (_line_2 < _mat->row)) {
            for (i = 0; i < (_mat->column); i++) {
                temp = _mat->data[_line_1 * (_mat->column) + i];
                _mat->data[_line_1 * (_mat->column) + i] = _mat->data[_line_2 * (_mat->column) + i];
                _mat->data[_line_2 * (_mat->column) + i] = temp;
            }
        } else {
            printf(M_swap_004);
            system("pause");
            return -1;
        }
    } else {
        if ((_line_1 < _mat->column) && (_line_2 < _mat->column)) {
            for (i = 0; i < (_mat->row); i++) {
                temp = _mat->data[_line_1 + (_mat->column) * i];
                _mat->data[_line_1 + (_mat->column) * i] = _mat->data[_line_2 + (_mat->column) * i];
                _mat->data[_line_2 + (_mat->column) * i] = temp;
            }
        } else {
            printf(M_swap_004);
            system("pause");
            return -1;
        }
    }
    return 0;
}

int M_Cut(Matrix *_mat_result, Matrix *_mat_source, int row_head, int row_tail, int column_head, int column_tail) {
    /* Cut out a part-matrix from the Matrix.
     * 切取部分矩阵*/
    if (row_tail < 0) {
        if (row_tail == _END_) {
            row_tail = _mat_source->row;
        } else {
            printf(M_Cut_007);
            system("pause");
            return -1;
        }
    }
    if (row_head < 0) {
        if (row_head == _END_) {
            row_head = _mat_source->row;
        } else {
            printf(M_Cut_007);
            system("pause");
            return -1;
        }
    }
    if (column_tail < 0) {
        if (column_tail == _END_) {
            column_tail = _mat_source->column;
        } else {
            printf(M_Cut_007);
            system("pause");
            return -1;
        }
    }
    if (column_head < 0) {
        if (column_head == _END_) {
            column_head = _mat_source->column;
        } else {
            printf(M_Cut_007);
            system("pause");
            return -1;
        }
    }
    if ((row_tail > _mat_source->row) || (column_tail > _mat_source->column)) {
        printf(M_Cut_005);
        system("pause");
        return -1;
    } else {
        if ((row_head > row_tail) || (column_head > column_tail)) {
            printf(M_Cut_006);
            system("pause");
            return -1;
        } else {
            row_head = row_head - 1;
            column_head = column_head - 1;
            _mat_result->row = row_tail - row_head;
            _mat_result->column = column_tail - column_head;
            int i;
            for (i = 0; i < (row_tail - row_head); i++) {
                memcpy(&(_mat_result->data[i * (_mat_result->column)]),
                       &(_mat_source->data[(i + row_head) * (_mat_source->column) + column_head])
                       , sizeof(MATRIX_TYPE)*(column_tail - column_head));
            }
        }
    }
    return 0;
}

int M_T(Matrix *_mat_result, Matrix *_mat_source) {
    /* Transpose.
     * 转置 */
    _mat_result->column = _mat_source->row;
    _mat_result->row = _mat_source->column;
    int i, j;
    for (i = 0; i < (_mat_result->row); i++) {
        for (j = 0; j < _mat_result->column; j++) {
            _mat_result->data[i * (_mat_result->column) + j] = _mat_source->data[j * (_mat_source->column) + i];
        }
    }
    return 0;
}

int M_free(Matrix *_mat) {
    /* Free the memory of the Matrix.
     * 释放矩阵，释放内存*/
    if (_mat == NULL){
        printf("[WARING] NO SUCH MATRIX!\n");
        return 0;
    }
    free(_mat->data);
    (_DETAILED_>=3)?printf(">>Matrix_%p has been freed.\n", _mat):0;
    free(_mat);
    return 0;
}

MATRIX_TYPE M_tr(Matrix *_mat) {
    /* Trace of Matrix
     * 矩阵的迹*/
    MATRIX_TYPE _tr_mat = 0;
    if (_mat->column == _mat->row) {
        int i;
        for (i = 0; i < _mat->column; i++) {
            _tr_mat += _mat->data[i * (_mat->column + 1)];
        }
    } else {
        printf(M_tr_008);
        system("pause");
    }
    return _tr_mat;
}

MATRIX_TYPE M_det(Matrix *_mat_) {
    /* Determinant.
     * 行列式*/
    MATRIX_TYPE _det_mat = 0;
    if (_mat_->column == _mat_->row) {
        // 创建临时结构体和矩阵
        Uptri_struct uptri;
        Matrix uptri_mat;
        MATRIX_TYPE* uptri_data = (MATRIX_TYPE*)malloc(_mat_->row * _mat_->column * sizeof(MATRIX_TYPE));
        uptri_mat.row = _mat_->row;
        uptri_mat.column = _mat_->column;
        uptri_mat.data = uptri_data;
        uptri.Uptri_matrix = &uptri_mat;
        
        // 创建变换矩阵
        Matrix trans_mat;
        MATRIX_TYPE* trans_data = (MATRIX_TYPE*)malloc(_mat_->row * _mat_->column * sizeof(MATRIX_TYPE));
        trans_mat.row = _mat_->row;
        trans_mat.column = _mat_->column;
        trans_mat.data = trans_data;
        uptri.trans_matrix = &trans_mat;
        
        M_Uptri_(&uptri, _mat_);
        Matrix *_mat = uptri.Uptri_matrix;
        _det_mat = 1;
        int i;
        for (i = 0; i < _mat->column; i++) {
            _det_mat *= _mat->data[i * (_mat->column + 1)];
        }
        
        // 释放临时内存
        free(uptri_data);
        free(trans_data);
    } else {
        printf(M_det_009);
        system("pause");
    }
    return _det_mat;
}

int M_full(Matrix *_mat_result, Matrix *_mat_source, int row_up, int row_down, int column_left, int column_right, MATRIX_TYPE full_data) {
    /* Full the Matrix with data.
     * 填充矩阵*/
    _mat_result->row = (_mat_source->row + row_up + row_down);
    _mat_result->column = (_mat_source->column + column_left + column_right);
    int i, j;
    for (i = 0; i < _mat_result->row; i++) {
        for (j = 0; j < _mat_result->column; j++) {
            if ((i >= row_up) && (i < (row_up + _mat_source->row))) {
                if ((j >= column_left) && (j < (column_left + _mat_source->column))) {
                    _mat_result->data[i * (_mat_result->column) + j] = 
                        _mat_source->data[(_mat_source->column) * (i - row_up) + (j - column_left)];
                } else {
                    _mat_result->data[i * (_mat_result->column) + j] = full_data;
                }
            } else {
                _mat_result->data[i * (_mat_result->column) + j] = full_data;
            }
        }
    }
    (_DETAILED_>=2)?(printf(">>Full<U%d,D%d,L%d,R%d>(Matrix_%p)=\n\tMatrix_%p\n",
                         row_up, row_down, column_left, column_right, _mat_source, _mat_result)):0;
    return 0;
}

MATRIX_TYPE M_norm(Matrix *_mat, int Setting) {
    /* Calculate Matrix's norm-value.
     * Norm (1/ 2/ p/ INF/ FRO).
     * 向量/矩阵范数 Setting in [1/ 2/ p/ INF/ FRO]
     * 1: L1范数
     * 2：L2范数
     * p: p范数
     * INF: 无穷范数
     * FRO: FRO范数 */
    MATRIX_TYPE *data = _mat->data;
    int row = _mat->row;
    int column = _mat->column;
    MATRIX_TYPE Val_norm = 0;
    int i, j;
    
    if (row == _ONE_ || column == _ONE_) {
        /*向量的范数*/
        switch (Setting) {
            case 1: {
                for (i = 0; i < row; i++) {
                    for (j = 0; j < column; j++) {
                        Val_norm += fabs(data[i * column + j]);
                    }
                }
                break;
            }
            case 2: {
                for (i = 0; i < row; i++) {
                    for (j = 0; j < column; j++) {
                        Val_norm += data[i * column + j] * data[i * column + j];
                    }
                }
                Val_norm = pow(Val_norm, 0.5);
                break;
            }
            case INF: {
                Matrix M_temp_0, M_temp_1;
                MATRIX_TYPE* temp0_data = (MATRIX_TYPE*)malloc(row * column * sizeof(MATRIX_TYPE));
                MATRIX_TYPE* temp1_data = (MATRIX_TYPE*)malloc(sizeof(MATRIX_TYPE));
                M_temp_0.row = row; M_temp_0.column = column; M_temp_0.data = temp0_data;
                M_temp_1.row = 1; M_temp_1.column = 1; M_temp_1.data = temp1_data;
                
                M_abs(&M_temp_0, _mat);
                M_max(&M_temp_1, &M_temp_0);
                int temp_num = M_temp_1.data[0];
                Val_norm = M_temp_0.data[temp_num];
                
                free(temp0_data);
                free(temp1_data);
                break;
            }
            default: {
                for (i = 0; i < row; i++) {
                    for (j = 0; j < column; j++) {
                        Val_norm += pow(data[i * column + j], Setting);
                    }
                }
                if (Val_norm < 0) {
                    printf(M_norm_warm_01);
                }
                Val_norm = pow(Val_norm, 1.0 / Setting);
                break;
            }
        }
    } else {
        /*矩阵范数*/
        switch (Setting) {
            case 1: {
                Matrix M_temp_0, M_temp_1, M_temp_2;
                MATRIX_TYPE* temp0_data = (MATRIX_TYPE*)malloc(row * column * sizeof(MATRIX_TYPE));
                MATRIX_TYPE* temp1_data = (MATRIX_TYPE*)malloc(column * sizeof(MATRIX_TYPE));
                MATRIX_TYPE* temp2_data = (MATRIX_TYPE*)malloc(sizeof(MATRIX_TYPE));
                
                M_temp_0.row = row; M_temp_0.column = column; M_temp_0.data = temp0_data;
                M_temp_1.row = 1; M_temp_1.column = column; M_temp_1.data = temp1_data;
                M_temp_2.row = 1; M_temp_2.column = 1; M_temp_2.data = temp2_data;
                
                M_abs(&M_temp_0, _mat);
                M_sum(&M_temp_1, &M_temp_0);
                M_max(&M_temp_2, &M_temp_1);
                int temp_num = M_temp_2.data[0];
                Val_norm = M_temp_1.data[temp_num];
                
                free(temp0_data);
                free(temp1_data);
                free(temp2_data);
                break;
            }
            case 2: {
                Matrix M_temp_0, M_temp_1;
                M_eigen_struct eigen_result;
                
                MATRIX_TYPE* temp0_data = (MATRIX_TYPE*)malloc(column * row * sizeof(MATRIX_TYPE));
                MATRIX_TYPE* temp1_data = (MATRIX_TYPE*)malloc(column * column * sizeof(MATRIX_TYPE));
                MATRIX_TYPE* eigen_data = (MATRIX_TYPE*)malloc(column * sizeof(MATRIX_TYPE));
                
                M_temp_0.row = column; M_temp_0.column = row; M_temp_0.data = temp0_data;
                M_temp_1.row = column; M_temp_1.column = column; M_temp_1.data = temp1_data;
                eigen_result.eigen_matrix = (Matrix*)malloc(sizeof(Matrix));
                eigen_result.eigen_matrix->row = column; 
                eigen_result.eigen_matrix->column = 1;
                eigen_result.eigen_matrix->data = eigen_data;
                
                M_T(&M_temp_0, _mat);
                M_mul(&M_temp_1, &M_temp_0, _mat);
                M_eigen_max(&eigen_result, &M_temp_1);
                Val_norm = eigen_result.eigen_value;
                
                free(temp0_data);
                free(temp1_data);
                free(eigen_data);
                free(eigen_result.eigen_matrix);
                break;
            }
            case INF: {
                Matrix M_temp_0, M_temp_1, M_temp_2, M_temp_;
                MATRIX_TYPE* temp_data = (MATRIX_TYPE*)malloc(column * row * sizeof(MATRIX_TYPE));
                MATRIX_TYPE* temp0_data = (MATRIX_TYPE*)malloc(column * row * sizeof(MATRIX_TYPE));
                MATRIX_TYPE* temp1_data = (MATRIX_TYPE*)malloc(row * sizeof(MATRIX_TYPE));
                MATRIX_TYPE* temp2_data = (MATRIX_TYPE*)malloc(sizeof(MATRIX_TYPE));
                
                M_temp_.row = column; M_temp_.column = row; M_temp_.data = temp_data;
                M_temp_0.row = column; M_temp_0.column = row; M_temp_0.data = temp0_data;
                M_temp_1.row = 1; M_temp_1.column = row; M_temp_1.data = temp1_data;
                M_temp_2.row = 1; M_temp_2.column = 1; M_temp_2.data = temp2_data;
                
                M_T(&M_temp_, _mat);
                M_abs(&M_temp_0, &M_temp_);
                M_sum(&M_temp_1, &M_temp_0);
                M_max(&M_temp_2, &M_temp_1);
                int temp_num = M_temp_2.data[0];
                Val_norm = M_temp_1.data[temp_num];
                
                free(temp_data);
                free(temp0_data);
                free(temp1_data);
                free(temp2_data);
                break;
            }
            case FRO: {
                for (i = 0; i < row; i++) {
                    for (j = 0; j < column; j++) {
                        Val_norm += data[i * column + j] * data[i * column + j];
                    }
                }
                Val_norm = pow(Val_norm, 0.5);
                break;
            }
            default: {
                printf(M_norm_022);
                system("pause");
                break;
            }
        }
    }
    return Val_norm;
}

int M_abs(Matrix *_mat_result, Matrix *_mat_origin) {
    /* Absolute the value of elements in the Matrix.
     * 矩阵所有元素取绝对值*/
    _mat_result->row = _mat_origin->row;
    _mat_result->column = _mat_origin->column;
    int size = _mat_result->row * _mat_result->column;
    int i;
    for (i = 0; i < size; i++) {
        _mat_result->data[i] = fabs(_mat_origin->data[i]);
    }
    return 0;
}

int M_numul(Matrix *_mat_result, Matrix *_mat, MATRIX_TYPE _num) {
    /* Number Multiplication.
     * 矩阵数乘*/
    MATRIX_TYPE *data = _mat->data;
    int Size_mat = (_mat->row) * (_mat->column), i;
    for (i = 0; i < Size_mat; i++) {
        _mat_result->data[i] = data[i] * _num;
    }
    return 0;
}

int M_matFull(Matrix *_mat_result, Matrix *_mat, int row_up, int column_left, Matrix *_mat_full) {
    /* Full the Matrix with another Matrix.
     * 使用矩阵填充矩阵
     * [注] 最左侧，和最上侧，row_up和column_left取值为_HEAD_(1)*/
    MATRIX_TYPE *data = _mat->data;
    row_up--;
    column_left--;
    int row = _mat->row;
    int column = _mat->column;
    int i, j;
    
    if ((row_up + _mat_full->row) > row) {
        printf(M_Mfull_010);
        system("pause");
        return -1;
    }
    if ((column_left + _mat_full->column) > column) {
        printf(M_Mfull_011);
        system("pause");
        return -1;
    }
    
    int full_row = _mat_full->row, full_column = _mat_full->column;
    for (i = 0; i < full_row; i++) {
        memcpy(&(data[(row_up + i) * column + (column_left)]),
               &(_mat_full->data[i * full_column])
        , sizeof(MATRIX_TYPE)*(full_column));
    }
    
    Matrix_copy(_mat_result, _mat);
    return 0;
}

int M_Zeros(Matrix *_mat, int row, int column) {
    /* Generation All-Zeros-Matrix.
     * 生成全零矩阵*/
    _mat->column = column;
    _mat->row = row;
    int size = row * column;
    memset(_mat->data, 0, sizeof(MATRIX_TYPE)*size);
    return 0;
}

int M_Ones(Matrix *_mat, int row, int column) {
    /* Generation All-Ones-Matrix.
     * 生成全一矩阵*/
    _mat->row = row;
    _mat->column = column;
    int size = row * column, i;
    for (i = 0; i < size; i++) {
        _mat->data[i] = 1;
    }
    return 0;
}

int M_find(Matrix *_mat_result, Matrix *_mat, MATRIX_TYPE value) {
    /* Find all the positions with a certain value in the Matrix.
     * 矩阵中寻找特定值位置；有多个相同值，则返回多个位置；*/
    int size_mat = (_mat->row) * (_mat->column);
    int *position = (int *) malloc(sizeof(int) * size_mat);
    int num = 0, temp_column, temp_row, i;
    for (i = 0; i < size_mat; i++) {
        if (_mat->data[i] == value) {
            position[num] = i;
            num = num + 1;
        }
    }
    _mat_result->row = num;
    _mat_result->column = 1;
    for (i = 0; i < num; i++) {
        temp_column = position[i] % (_mat->column);
        temp_row = (position[i] - temp_column) / (_mat->column);
        _mat_result->data[i] = temp_column * (_mat->row) + temp_row;
    }
    free(position);
    return 0;
}

int M_sum(Matrix *_mat_result, Matrix *_mat) {
    /* Matrix Column-Summation / Vector element Sum.
     * 矩阵按列求和/向量元素和*/
    int row = _mat->row, column = _mat->column;
    int i, j, size = row * column;
    if (row == _ONE_ || column == _ONE_) {
        _mat_result->row = 1;
        _mat_result->column = 1;
        _mat_result->data[0] = 0;
        for (i = 0; i < (size); i++) {
            _mat_result->data[0] = _mat_result->data[0] + _mat->data[i];
        }
    } else {
        _mat_result->row = 1;
        _mat_result->column = column;
        for (i = 0; i < (column); i++) {
            _mat_result->data[i] = 0;
            for (j = 0; j < (row); j++) {
                _mat_result->data[i] = _mat_result->data[i] + _mat->data[j * column + i];
            }
        }
    }
    return 0;
}

int Min_position(MATRIX_TYPE *data, int size) {
    /* Find min-position in a MATRIX_TYPE[*]
     * 在MATRIX_TYPE[*]列表中，找到最小值位置（第一个最小值位置）*/
    MATRIX_TYPE Val_min = data[size - 1];
    int min_position = size - 1, i;
    for (i = size - 2; i >= 0; i--) {
        if (data[i] <= Val_min) {
            Val_min = data[i];
            min_position = i;
        }
    }
    return min_position;
}

int M_min(Matrix *_mat_result, Matrix *_mat) {
    /* Minimum-value position for each row in the Matrix / Vector minimum element position.
     * 矩阵按列最小行位置/向量最小元素位置*/
    int row = _mat->row, column = _mat->column;
    int i, j, size = row * column;
    if (row == _ONE_ || column == _ONE_) {
        _mat_result->row = 1;
        _mat_result->column = 1;
        _mat_result->data[0] = Min_position(_mat->data, size);
    } else {
        _mat_result->row = 1;
        _mat_result->column = column;
        MATRIX_TYPE *temp_data = (MATRIX_TYPE *) malloc(sizeof(MATRIX_TYPE) * row);
        for (i = 0; i < (column); i++) {
            for (j = 0; j < (row); j++) {
                temp_data[j] = _mat->data[j * column + i];
            }
            _mat_result->data[i] = Min_position(temp_data, row);
        }
        free(temp_data);
    }
    return 0;
}

int M_max(Matrix *_mat_result, Matrix *_mat) {
    /* Maximum-value position for each row in the Matrix / Vector Maximum element position.
     * 矩阵按列最大行位置/向量最大元素位置*/
    Matrix mat_neg;
    MATRIX_TYPE* neg_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->column * sizeof(MATRIX_TYPE));
    mat_neg.row = _mat->row;
    mat_neg.column = _mat->column;
    mat_neg.data = neg_data;
    
    M_numul(&mat_neg, _mat, -1);
    M_min(_mat_result, &mat_neg);
    
    free(neg_data);
    return 0;
}

int M_minax_val(Matrix *_mat_result, Matrix *_mat, Matrix *_mat_position) {
    /* The value of those given (row) positions for each column in the matrix.
     * 矩阵各列指定行位置的值*/
    _mat_result->row = _mat_position->row;
    _mat_result->column = _mat_position->column;
    int i, temp, size_mat = (_mat_position->row) * (_mat_position->column);
    for (i = 0; i < size_mat; i++) {
        temp = (_mat_position->data[i]);
        _mat_result->data[i] = _mat->data[temp * (_mat->column) + i];
    }
    return 0;
}

int M_logic_equal(Matrix *_mat_result, Matrix *_mat, MATRIX_TYPE value) {
    /* Compare every element / position of the Matrix with certain value.
     * [ More : Return a new Matrix, whose every value is 0/1. ]
     * 矩阵各位置与给定值比较，(返回矩阵,取值0/1) */
    int size_mat = (_mat->row) * (_mat->column), i;
    _mat_result->row = (_mat->row);
    _mat_result->column = (_mat->column);
    for (i = 0; i < size_mat; i++) {
        if (_mat->data[i] == value) {
            _mat_result->data[i] = 1;
        } else {
            _mat_result->data[i] = 0;
        }
    }
    return 0;
}

int M_logic(Matrix *_mat_result, Matrix *_mat_left, Matrix *_mat_right, int Operation) {
    /* Logical operation of corresponding positions of two matrices.
     * 两矩阵对应位置逻辑运算 */
    if (_mat_right) {
        if (_mat_left->row != _mat_right->row) {
            printf(M_logic_012);
            system("pause");
            return -1;
        }
        if (_mat_left->column != _mat_right->column) {
            printf(M_logic_013);
            system("pause");
            return -1;
        }
    }
    int size_mat = (_mat_left->row) * (_mat_left->column), i;
    _mat_result->row = (_mat_left->row);
    _mat_result->column = (_mat_left->column);
    switch (Operation) {
        case _AND_:
            for (i = 0; i < size_mat; i++) {
                if ((_mat_left->data[i] == 0) || (_mat_right->data[i] == 0)) {
                    _mat_result->data[i] = 0;
                } else {
                    _mat_result->data[i] = 1;
                }
            }
            break;
        case _OR_:
            for (i = 0; i < size_mat; i++) {
                if ((_mat_left->data[i] != 0) || (_mat_right->data[i] != 0)) {
                    _mat_result->data[i] = 1;
                } else {
                    _mat_result->data[i] = 0;
                }
            }
            break;
        case _NOT_:
            for (i = 0; i < size_mat; i++) {
                if (_mat_left->data[i] == 0) {
                    _mat_result->data[i] = 1;
                } else {
                    _mat_result->data[i] = 0;
                }
            }
            break;
        default:
            printf(M_logic_014);
            return -1;
    }
    return 0;
}

int M_pmuldiv(Matrix *_mat_result, Matrix *_mat_left, Matrix *_mat_right, int operation) {
    /* Hadamard Product : Multiply / Divide every element in the two Matrix-s.
     * (Point Mul and Div)
     * 哈达码积, 矩阵点乘/点除 */
    if (_mat_left->row != _mat_right->row) {
        printf(M_pmuldiv_015);
        system("pause");
        return -1;
    }
    if (_mat_left->column != _mat_right->column) {
        printf(M_pmuldiv_016);
        system("pause");
        return -1;
    }
    int i, size_mat = (_mat_left->row) * (_mat_left->column);
    _mat_result->row = (_mat_left->row);
    _mat_result->column = (_mat_left->column);
    if (operation == _MUL_) {
        for (i = 0; i < size_mat; i++) {
            _mat_result->data[i] = (_mat_left->data[i]) * (_mat_right->data[i]);
        }
    } else if (operation == _DIV_) {
        for (i = 0; i < size_mat; i++) {
            if (_mat_right->data[i] != 0) {
                _mat_result->data[i] = (_mat_left->data[i]) / (_mat_right->data[i]);
            } else {
                _mat_result->data[i] = _INFINITE_;
            }
        }
    } else {
        printf(M_pmuldiv_017);
        return -1;
    }
    return 0;
}

int M_setval(Matrix *_mat_ini, Matrix *_mat_val, Matrix *_mat_order, int model) {
    /* Setting Values of a Matrix with another Matrix.
     * 使用矩阵传递数据，给矩阵指定位置赋值 */
    int i, temp, size_ini = (_mat_ini->column) * (_mat_ini->row);
    int size_val = (_mat_val->column) * (_mat_val->row);
    int size_order = (_mat_order->column) * (_mat_order->row);
    
    if (model == _ORD4INI_) {
        for (i = 0; i < size_order; i++) {
            if ((_mat_order->data[i]) < size_ini) {
                if (i < size_val) {
                    temp = (_mat_order->data[i]);
                    _mat_ini->data[temp] = _mat_val->data[i];
                } else {
                    printf(M_setval_019);
                    system("pause");
                    return -1;
                }
            } else {
                printf(M_setval_018);
                system("pause");
                return -1;
            }
        }
    } else {
        for (i = 0; i < size_ini; i++) {
            if ((i) < size_order) {
                temp = (_mat_order->data[i]);
                if (temp < size_val) {
                    _mat_ini->data[i] = _mat_val->data[temp];
                } else {
                    printf(M_setval_019);
                    system("pause");
                    return -1;
                }
            } else {
                printf(M_setval_020);
                system("pause");
                return -1;
            }
        }
    }
    return 0;
}

int M_numul_m(Matrix *_mat_result, Matrix *_mat, Matrix *_mat_multi) {
    /* Matrix Number Multiplication (using matrix transfer)
     * _mat_result = _mat_left*_mat_right
     * 矩阵对矩阵，对各行进行数乘 */
    int Size_mat = (_mat->row) * (_mat->column), i, j, temp;
    int row = _mat->row;
    int column = _mat->column;
    MATRIX_TYPE Multi;
    
    Matrix_copy(_mat_result, _mat);
    
    for (i = 0; i < row; i++) {
        Multi = _mat_multi->data[i];
        for (j = 0; j < column; j++) {
            temp = i * column + j;
            _mat_result->data[temp] = _mat_result->data[temp] * Multi;
        }
    }
    return 0;
}

int M_eigen_max(M_eigen_struct *eigen_result, Matrix *_mat) {
    /* The maximum eigenvalue/ eigen-vector of the Matrix.
     * 求解矩阵最大特征值（幂法）
     * Reference: [幂法-算法参考](https://max.book118.com/html/2017/0527/109650252.shtm) */
    if (_mat->column == _mat->row) {
        // 分配临时矩阵内存
        Matrix mat_z, mat_y, mat_z_gap, mat_temp_1, mat_temp_2;
        MATRIX_TYPE* z_data = (MATRIX_TYPE*)malloc(_mat->column * sizeof(MATRIX_TYPE));
        MATRIX_TYPE* y_data = (MATRIX_TYPE*)malloc(_mat->column * sizeof(MATRIX_TYPE));
        MATRIX_TYPE* gap_data = (MATRIX_TYPE*)malloc(_mat->column * sizeof(MATRIX_TYPE));
        MATRIX_TYPE* temp1_data = (MATRIX_TYPE*)malloc(sizeof(MATRIX_TYPE));
        MATRIX_TYPE* temp2_data = (MATRIX_TYPE*)malloc(_mat->column * sizeof(MATRIX_TYPE));
        
        mat_z.row = _mat->column; mat_z.column = 1; mat_z.data = z_data;
        mat_y.row = _mat->column; mat_y.column = 1; mat_y.data = y_data;
        mat_z_gap.row = _mat->column; mat_z_gap.column = 1; mat_z_gap.data = gap_data;
        mat_temp_1.row = 1; mat_temp_1.column = 1; mat_temp_1.data = temp1_data;
        mat_temp_2.row = _mat->column; mat_temp_2.column = 1; mat_temp_2.data = temp2_data;
        
        M_Ones(&mat_z, _mat->column, 1);
        MATRIX_TYPE m_value = 0, mat_z_gap_norm = 1;
        MATRIX_TYPE deta = 1e-7; //精度设置
        int temp_num = 0;

        while (mat_z_gap_norm > deta) {
            M_mul(&mat_y, _mat, &mat_z);
            M_max(&mat_temp_1, &mat_y);
            temp_num = ((mat_temp_1).data[0]);
            m_value = mat_y.data[temp_num];
            Matrix_copy(&mat_temp_2, &mat_z);
            M_numul(&mat_z, &mat_y, 1 / m_value);
            M_sub(&mat_z_gap, &mat_z, &mat_temp_2);
            mat_z_gap_norm = M_norm(&mat_z_gap, 2);
        }
        
        eigen_result->eigen_value = m_value;
        Matrix_copy(eigen_result->eigen_matrix, &mat_z);
        
        // 释放临时内存
        free(z_data);
        free(y_data);
        free(gap_data);
        free(temp1_data);
        free(temp2_data);
        
        return 0;
    }else{
        printf(M_eigen_max_021);
        system("pause");
        return -1;
    }
}

int M_eigen (Matrix *_eigenvalues, Matrix *_eigenvectors, Matrix *_mat){
    /* The eigenvalues and eigen-vectors of the Matrix.
     * 求解矩阵特征值+特征向量（幂法） */
    if (_mat->column == _mat->row) {
        int eigen_count, dim = _mat->column, i, j, k, ik, jk;
        M_eigen_val(_eigenvalues, _mat);
        
        M_Zeros(_eigenvectors, dim, dim);
        MATRIX_TYPE eigen_value_temp, swap_value_temp;
        MATRIX_TYPE coe;
        
        for(eigen_count=0;eigen_count<dim;eigen_count++){
            Matrix _mat_;
            MATRIX_TYPE* mat_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
            _mat_.row = dim; _mat_.column = dim; _mat_.data = mat_data;
            
            Matrix_copy(&_mat_, _mat);
            eigen_value_temp = _eigenvalues->data[eigen_count];
            
            for (i = 0; i < dim; i++){
                _mat_.data[i * dim + i] -= eigen_value_temp;
            }
            
            for (i = 0; i < dim-1; i++){
                coe = _mat_.data[i * dim + i];
                k = i;
                for (j = i + 1; j < dim; j++){
                    if (fabs(_mat_.data[j * dim + i]) > fabs(coe)){
                        coe = _mat_.data[j * dim + i];
                        k = j;
                    }
                }
                if (fabs(coe) < _APPROXIMATELY_ZERO_){
                    continue;
                }
                if (k != i){
                    for (j = 0; j < dim; j++)
                    {
                        swap_value_temp = _mat_.data[i * dim + j];
                        _mat_.data[i * dim + j] = _mat_.data[k * dim + j];
                        _mat_.data[k * dim + j] = swap_value_temp;
                    }
                }

                coe = _mat_.data[i * dim + i];
                for (j = i; j<dim; j++){
                    _mat_.data[i * dim + j] /= coe;
                }
                for (ik = i + 1; ik < dim; ik++){
                    coe = _mat_.data[ik * dim + i];
                    for (jk = i; jk < dim; jk++){
                        _mat_.data[ik * dim + jk] -= coe * _mat_.data[i * dim + jk];
                    }
                }
            }
            
            MATRIX_TYPE sum1 = 1;
            if (abs(_mat_.data[(dim - 1) * dim + (dim - 1)]) > _APPROXIMATELY_ZERO_){
                sum1 = 0;
                _eigenvectors->data[(dim - 1) * dim + eigen_count] = 0.0f;
            }else{
                sum1 = 1;
                _eigenvectors->data[(dim - 1) * dim + eigen_count] = 1;
            }

            _eigenvectors->data[(dim - 1) * dim + eigen_count] = 1;
            for (ik = dim - 2; ik >= 0; ik--){
                MATRIX_TYPE sum2 = 0;
                for (jk = ik + 1; jk < dim; jk++){
                    sum2 += _mat_.data[ik * dim + jk] * _eigenvectors->data[jk * dim + eigen_count];
                }
                if (fabs(_mat_.data[ik * dim + ik]) > _APPROXIMATELY_ZERO_){
                    sum2 = -sum2 / _mat_.data[ik * dim + ik];
                }else{
                    sum2 = 1;
                }
                sum1 += sum2 * sum2;
                _eigenvectors->data[ik * dim + eigen_count] = sum2;
            }
            
            free(mat_data);
            sum1 = sqrt(sum1);
            for (i = 0; i < dim; i++){
                _eigenvectors->data[i * dim + eigen_count] /= sum1;
            }
        }
        return 0;
    }else{
        printf(M_eigen_026);
        system("pause");
        return -1;
    }
}

int householder(Matrix *_H_result, Matrix *_x) {
    /* Householder transformation for the Vector, return Transformating-Matrix: H.
     * Householder变换 */
    Matrix y, w, I, w_T, M_dot;
    MATRIX_TYPE* y_data = (MATRIX_TYPE*)malloc(_x->row * _x->column * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* w_data = (MATRIX_TYPE*)malloc(_x->row * _x->column * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* I_data = (MATRIX_TYPE*)malloc(_x->row * _x->row * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* wT_data = (MATRIX_TYPE*)malloc(_x->column * _x->row * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* dot_data = (MATRIX_TYPE*)malloc(_x->row * _x->row * sizeof(MATRIX_TYPE));
    
    y.row = _x->row; y.column = _x->column; y.data = y_data;
    w.row = _x->row; w.column = _x->column; w.data = w_data;
    I.row = _x->row; I.column = _x->row; I.data = I_data;
    w_T.row = _x->column; w_T.column = _x->row; w_T.data = wT_data;
    M_dot.row = _x->row; M_dot.column = _x->row; M_dot.data = dot_data;
    
    M_Zeros(&y, _x->row, _x->column);
    y.data[0] = M_norm(_x, 2);
    
    if(_x->data[0] > 0){
        M_sub(&w, _x, &y);
        M_numul(&w, &w, 1/M_norm(&w, 2));
    }else if (fabs(_x->data[0]) <= _APPROXIMATELY_ZERO_){
        Matrix_copy(&w, _x);
        M_numul(&w, &w, 1 / M_norm(&w, 2));
    }else{
        M_add(&w, _x, &y);
        M_numul(&w, &w, 1/M_norm(&w, 2));
    }
    
    M_I(&I);
    M_T(&w_T, &w);
    M_mul(&M_dot, &w, &w_T);
    
    // H = I - 2 * w * w_T
    Matrix temp;
    MATRIX_TYPE* temp_data = (MATRIX_TYPE*)malloc(_x->row * _x->row * sizeof(MATRIX_TYPE));
    temp.row = _x->row; temp.column = _x->row; temp.data = temp_data;
    
    M_numul(&temp, &M_dot, 2);
    M_sub(_H_result, &I, &temp);
    
    free(y_data);
    free(w_data);
    free(I_data);
    free(wT_data);
    free(dot_data);
    free(temp_data);
    
    return 0;
}

int M_householder(Matrix *_h_Mat, Matrix *_mat) {
    /* Householder transformation for the Matrix, return Transformated-Matrix: H_Mat.
     * Householder变换, 返回变换矩阵. */
    if (_mat->column == _mat->row) {
        int i,j,k, dim = _mat->column;
        Matrix Ri, temp, Q, Qi, Hi;
        MATRIX_TYPE* Ri_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
        MATRIX_TYPE* temp_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
        MATRIX_TYPE* Q_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
        MATRIX_TYPE* Qi_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
        MATRIX_TYPE* Hi_data = (MATRIX_TYPE*)malloc((dim-1) * (dim-1) * sizeof(MATRIX_TYPE));
        
        Ri.row = dim; Ri.column = dim; Ri.data = Ri_data;
        temp.row = dim; temp.column = dim; temp.data = temp_data;
        Q.row = dim; Q.column = dim; Q.data = Q_data;
        Qi.row = dim; Qi.column = dim; Qi.data = Qi_data;
        Hi.row = dim-1; Hi.column = dim-1; Hi.data = Hi_data;
        
        Matrix_copy(&Ri, _mat);
        
        for(i=1;i<dim;i++){
            Matrix x;
            MATRIX_TYPE* x_data = (MATRIX_TYPE*)malloc((dim-i) * sizeof(MATRIX_TYPE));
            x.row = dim-i; x.column = 1; x.data = x_data;
            
            Matrix x_source;
            x_source.row = dim-i; x_source.column = 1; 
            x_source.data = &Ri.data[i*dim + i];
            
            Matrix_copy(&x, &x_source);
            householder(&Hi, &x);
            
            M_I(&Qi);
            for(j=0;j<dim-i;j++){
                for(k=0;k<dim-i;k++){
                    Qi.data[(j+i)*dim+(k+i)] = Hi.data[j*(dim-i)+k];
                }
            }
            
            if (i == 1){
                Matrix_copy(&Q, &Qi);
            }else{
                Matrix temp2;
                MATRIX_TYPE* temp2_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
                temp2.row = dim; temp2.column = dim; temp2.data = temp2_data;
                
                Matrix_copy(&temp2, &Q);
                M_mul(&Q, &Qi, &temp2);
                free(temp2_data);
            }
            
            Matrix_copy(&temp, &Ri);
            M_mul(&Ri, &Qi, &temp);
            Matrix_copy(&temp, &Ri);
            M_mul(&Ri, &Ri, &Qi);
            
            free(x_data);
        }
        
        Matrix_copy(_h_Mat, &Ri);
        
        free(Ri_data);
        free(temp_data);
        free(Q_data);
        free(Qi_data);
        free(Hi_data);
        
        return 0;
    }else{
        printf(M_householder_027);
        system("pause");
        return -1;
    }
}

int M_QR(Matrix **_M_array_Q_R, Matrix *_mat){
    /* QR Decomposition.
     * 矩阵QR分解. */
    int i, j, k, dim = _mat->row;
    Matrix Q, D, Qi, Hi, x, temp_1, temp_2, Ri;
    
    // 分配所有临时矩阵内存
    MATRIX_TYPE* Q_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* D_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* Qi_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* Hi_data = (MATRIX_TYPE*)malloc((dim-1) * (dim-1) * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* x_data = (MATRIX_TYPE*)malloc((dim-1) * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* temp1_data = (MATRIX_TYPE*)malloc((dim-1) * (dim-1) * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* temp2_data = (MATRIX_TYPE*)malloc((dim-1) * (dim-1) * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* Ri_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    
    Q.row = dim; Q.column = dim; Q.data = Q_data;
    D.row = dim; D.column = dim; D.data = D_data;
    Qi.row = dim; Qi.column = dim; Qi.data = Qi_data;
    Hi.row = dim-1; Hi.column = dim-1; Hi.data = Hi_data;
    x.row = dim-1; x.column = 1; x.data = x_data;
    temp_1.row = dim-1; temp_1.column = dim-1; temp_1.data = temp1_data;
    temp_2.row = dim-1; temp_2.column = dim-1; temp_2.data = temp2_data;
    Ri.row = dim; Ri.column = dim; Ri.data = Ri_data;
    
    Matrix_copy(&Ri, _mat);
    
    for(i=0;i<dim;i++){
        // 注意：这里需要处理边界情况
        if (i < dim-1) {
            Matrix x_source;
            x_source.row = dim-i-1; x_source.column = 1;
            x_source.data = &Ri.data[(i+1)*dim + i];
            
            Matrix_copy(&x, &x_source);
            householder(&Hi, &x);
            
            // 更新Ri
            for(j=0;j<dim-i-1;j++){
                for(k=0;k<dim-i-1;k++){
                    temp_1.data[j*(dim-i-1)+k] = Hi.data[j*(dim-i-1)+k];
                }
            }
            
            // 更新Qi
            M_I(&Qi);
            for(j=0;j<dim-i-1;j++){
                for(k=0;k<dim-i-1;k++){
                    Qi.data[(j+i+1)*dim+(k+i+1)] = Hi.data[j*(dim-i-1)+k];
                }
            }
            
            if (i == 0){
                Matrix_copy(&Q, &Qi);
            }else{
                Matrix temp3;
                MATRIX_TYPE* temp3_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
                temp3.row = dim; temp3.column = dim; temp3.data = temp3_data;
                
                Matrix_copy(&temp3, &Q);
                M_mul(&Q, &Qi, &temp3);
                free(temp3_data);
            }
        }
    }
    
    M_I(&D);
    for(i=0;i<dim;i++){
        D.data[i*dim + i] = (Ri.data[i*dim+i]<0)?-1:1;
    }
    
    // R = D * Ri
    M_mul(_M_array_Q_R[1], &D, &Ri);
    
    // Q = Q^T * D^-1
    Matrix D_inv;
    MATRIX_TYPE* Dinv_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    D_inv.row = dim; D_inv.column = dim; D_inv.data = Dinv_data;
    
    M_Dia_Inv(&D_inv, &D);
    Matrix Q_T;
    MATRIX_TYPE* QT_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    Q_T.row = dim; Q_T.column = dim; Q_T.data = QT_data;
    
    M_T(&Q_T, &Q);
    M_mul(_M_array_Q_R[0], &Q_T, &D_inv);
    
    // 释放所有临时内存
    free(Q_data);
    free(D_data);
    free(Qi_data);
    free(Hi_data);
    free(x_data);
    free(temp1_data);
    free(temp2_data);
    free(Ri_data);
    free(Dinv_data);
    free(QT_data);
    
    return 0;
}

int M_eigen_val(Matrix *_M_eigen_val, Matrix *_mat){
    /* The eigenvalues of the Matrix.
     * 计算矩阵的特征值(方阵). */
    (_DETAILED_>=2)?printf(">>Eigen_Value(Matrix_%p)=\n", _mat):0;
    (_DETAILED_>=2)?printf("...CACULATING...\n#if need help: use \'help(\"M_eigen_val\")\'#\n"):0;
    
    double eps = 1e-5, delta = 1;
    int i, dim=_mat->row, epoch = 0;
    
    Matrix Ak0, Ak, Qk, Rk;
    MATRIX_TYPE* Ak0_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* Ak_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* Qk_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* Rk_data = (MATRIX_TYPE*)malloc(dim * dim * sizeof(MATRIX_TYPE));
    
    Ak0.row = dim; Ak0.column = dim; Ak0.data = Ak0_data;
    Ak.row = dim; Ak.column = dim; Ak.data = Ak_data;
    Qk.row = dim; Qk.column = dim; Qk.data = Qk_data;
    Rk.row = dim; Rk.column = dim; Rk.data = Rk_data;
    
    Matrix_copy(&Ak, _mat);
    
    Matrix** M_array_Q_R = (Matrix **)malloc(sizeof(Matrix *)*2);
    M_array_Q_R[0] = &Qk;
    M_array_Q_R[1] = &Rk;
    
    while((delta > eps)&&(epoch < _MAX_LOOP_NUM_)){
        M_QR(M_array_Q_R, &Ak);
        Matrix_copy(&Ak0, &Ak);
        M_mul(&Ak, &Rk, &Qk);
        delta = 0;
        for(i=0;i<dim;i++){
            delta += fabs(Ak.data[i*dim+i]-Ak0.data[i*dim+i]);
        }
        if (_progress_bar_)
        {
            progress_bar(epoch,_MAX_LOOP_NUM_);
        }
        epoch++;
    }
    
    if(epoch >= _MAX_LOOP_NUM_){
        printf("\n>>ATTENTION: QR Decomposition end with delta = %.3e!(epoch=%d, eps=%.2e)\n", delta,_MAX_LOOP_NUM_,eps);
    }
    
    _M_eigen_val->column = dim;
    _M_eigen_val->row = 1;
    for(i=0;i<dim;i++){
        _M_eigen_val->data[i] = Ak.data[i*dim+i];
    }
    
    free(Ak0_data);
    free(Ak_data);
    free(Qk_data);
    free(Rk_data);
    free(M_array_Q_R);
    
    (_DETAILED_>=2)?printf("...END...\n>>Eigen_Value = (Matrix_%p)\n", _M_eigen_val):0;
    return 0;
}

void progress_bar(int count, int total) {
    /* show a progress_bar, with count/total
     * 展示一个进度条 */
    double num = (int)((1.0*count/total)*50);
    printf("%% %.2f[", num*2);
    for(int i = 0; i < 50; i++){
        (i < num)?printf(">"):printf(" ");
    }
    printf("]\r");
}

int M_SVD(Matrix **_mat_list_SVD, Matrix *_mat){
    /* SVD Decomposition.
     * 计算矩阵的SVD分解. */
    Matrix _mat_T, _mat_T_mat, _mat_mat_T;
    MATRIX_TYPE* matT_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->row * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* matTmat_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->column * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* matmatT_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->row * sizeof(MATRIX_TYPE));
    
    _mat_T.row = _mat->column; _mat_T.column = _mat->row; _mat_T.data = matT_data;
    _mat_T_mat.row = _mat->column; _mat_T_mat.column = _mat->column; _mat_T_mat.data = matTmat_data;
    _mat_mat_T.row = _mat->row; _mat_mat_T.column = _mat->row; _mat_mat_T.data = matmatT_data;
    
    M_T(&_mat_T, _mat);
    M_mul(&_mat_T_mat, &_mat_T, _mat);
    
    // 计算V的特征值和特征向量
    Matrix V_eigenvalues, V_eigenvectors;
    MATRIX_TYPE* V_eval_data = (MATRIX_TYPE*)malloc(_mat->column * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* V_evec_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->column * sizeof(MATRIX_TYPE));
    
    V_eigenvalues.row = 1; V_eigenvalues.column = _mat->column; V_eigenvalues.data = V_eval_data;
    V_eigenvectors.row = _mat->column; V_eigenvectors.column = _mat->column; V_eigenvectors.data = V_evec_data;
    
    M_eigen(&V_eigenvalues, &V_eigenvectors, &_mat_T_mat);
    Matrix_copy(_mat_list_SVD[2], &V_eigenvectors);
    
    // 计算奇异值
    int i, Dia_len = V_eigenvalues.column;
    for (i=0;i<Dia_len;i++){
        _mat_list_SVD[1]->data[i] = sqrt(V_eigenvalues.data[i]);
    }
    _mat_list_SVD[1]->row = 1;
    _mat_list_SVD[1]->column = Dia_len;
    
    // 计算U
    M_mul(&_mat_mat_T, _mat, &_mat_T);
    Matrix U_eigenvalues, U_eigenvectors;
    MATRIX_TYPE* U_eval_data = (MATRIX_TYPE*)malloc(_mat->row * sizeof(MATRIX_TYPE));
    MATRIX_TYPE* U_evec_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->row * sizeof(MATRIX_TYPE));
    
    U_eigenvalues.row = 1; U_eigenvalues.column = _mat->row; U_eigenvalues.data = U_eval_data;
    U_eigenvectors.row = _mat->row; U_eigenvectors.column = _mat->row; U_eigenvectors.data = U_evec_data;
    
    M_eigen(&U_eigenvalues, &U_eigenvectors, &_mat_mat_T);
    Matrix_copy(_mat_list_SVD[0], &U_eigenvectors);
    
    free(matT_data);
    free(matTmat_data);
    free(matmatT_data);
    free(V_eval_data);
    free(V_evec_data);
    free(U_eval_data);
    free(U_evec_data);
    
    return 0;
}

int M_pinv(Matrix *_mat_pinv, Matrix *_mat, int _method_){
    /* left and right inverses / pseudo-inverse of Matrix.
     * Left: M_pinv(mat_A, _INV_L_);
     * Right: M_pinv(mat_A, _INV_R_);
     * pseudo-inverse: M_pinv(mat_A, _method_ in [_INV_L_, _INV_R_, _SVD_]);
     * 求矩阵的 左/右逆、伪逆, 支持方法: 1. 直接求逆([_INV_L_, _INV_R_]); 2. SVD 分解([_SVD_]) */
    Matrix mat_T, mat_mat_T, mat_T_mat, inv_mat_T_mat, inv_mat_mat_T;
    Matrix mat_svd_inv_dia_T, mat_temp_1, mat_temp_2;
    
    switch (_method_) {
        case _INV_L_: {
            MATRIX_TYPE* matT_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->row * sizeof(MATRIX_TYPE));
            MATRIX_TYPE* matTmat_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->column * sizeof(MATRIX_TYPE));
            MATRIX_TYPE* invTmat_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->column * sizeof(MATRIX_TYPE));
            
            mat_T.row = _mat->column; mat_T.column = _mat->row; mat_T.data = matT_data;
            mat_T_mat.row = _mat->column; mat_T_mat.column = _mat->column; mat_T_mat.data = matTmat_data;
            inv_mat_T_mat.row = _mat->column; inv_mat_T_mat.column = _mat->column; inv_mat_T_mat.data = invTmat_data;
            
            M_T(&mat_T, _mat);
            M_mul(&mat_T_mat, &mat_T, _mat);
            M_Inverse(&inv_mat_T_mat, &mat_T_mat);
            M_mul(_mat_pinv, &inv_mat_T_mat, &mat_T);
            
            free(matT_data);
            free(matTmat_data);
            free(invTmat_data);
            break;
        }
        case _INV_R_: {
            MATRIX_TYPE* matT_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->row * sizeof(MATRIX_TYPE));
            MATRIX_TYPE* matmatT_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->row * sizeof(MATRIX_TYPE));
            MATRIX_TYPE* invmatT_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->row * sizeof(MATRIX_TYPE));
            
            mat_T.row = _mat->column; mat_T.column = _mat->row; mat_T.data = matT_data;
            mat_mat_T.row = _mat->row; mat_mat_T.column = _mat->row; mat_mat_T.data = matmatT_data;
            inv_mat_mat_T.row = _mat->row; inv_mat_mat_T.column = _mat->row; inv_mat_mat_T.data = invmatT_data;
            
            M_T(&mat_T, _mat);
            M_mul(&mat_mat_T, _mat, &mat_T);
            M_Inverse(&inv_mat_mat_T, &mat_mat_T);
            M_mul(_mat_pinv, &mat_T, &inv_mat_mat_T);
            
            free(matT_data);
            free(matmatT_data);
            free(invmatT_data);
            break;
        }
        case _SVD_: {
            Matrix** mat_list_SVD = (Matrix **)malloc(sizeof(Matrix *)*3);
            for(int i=0;i<3;i++){
                mat_list_SVD[i] = (Matrix*)malloc(sizeof(Matrix));
            }
            
            MATRIX_TYPE* U_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->row * sizeof(MATRIX_TYPE));
            MATRIX_TYPE* sigma_data = (MATRIX_TYPE*)malloc(_mat->column * sizeof(MATRIX_TYPE));
            MATRIX_TYPE* V_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->column * sizeof(MATRIX_TYPE));
            
            mat_list_SVD[0]->row = _mat->row; mat_list_SVD[0]->column = _mat->row; mat_list_SVD[0]->data = U_data;
            mat_list_SVD[1]->row = 1; mat_list_SVD[1]->column = _mat->column; mat_list_SVD[1]->data = sigma_data;
            mat_list_SVD[2]->row = _mat->column; mat_list_SVD[2]->column = _mat->column; mat_list_SVD[2]->data = V_data;
            
            M_SVD(mat_list_SVD, _mat);
            
            MATRIX_TYPE* inv_dia_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->row * sizeof(MATRIX_TYPE));
            MATRIX_TYPE* temp2_data = (MATRIX_TYPE*)malloc(_mat->column * _mat->row * sizeof(MATRIX_TYPE));
            MATRIX_TYPE* temp1_data = (MATRIX_TYPE*)malloc(_mat->row * _mat->row * sizeof(MATRIX_TYPE));
            
            mat_svd_inv_dia_T.row = _mat->column; mat_svd_inv_dia_T.column = _mat->row; mat_svd_inv_dia_T.data = inv_dia_data;
            mat_temp_2.row = _mat->column; mat_temp_2.column = _mat->row; mat_temp_2.data = temp2_data;
            mat_temp_1.row = _mat->row; mat_temp_1.column = _mat->row; mat_temp_1.data = temp1_data;
            
            M_Zeros(&mat_svd_inv_dia_T, _mat->column, _mat->row);
            for(int i=0;i<_mat->row;i++){
                MATRIX_TYPE val_temp = mat_list_SVD[1]->data[i];
                if (fabs(val_temp) > _APPROXIMATELY_ZERO_){
                    mat_svd_inv_dia_T.data[i*(mat_svd_inv_dia_T.column)+i] = 1/(val_temp);
                }else{
                    mat_svd_inv_dia_T.data[i*(mat_svd_inv_dia_T.column)+i] = 1/(val_temp+_APPROXIMATELY_ZERO_);
                }
            }
            
            M_mul(&mat_temp_2, mat_list_SVD[2], &mat_svd_inv_dia_T);
            M_T(&mat_temp_1, mat_list_SVD[0]);
            M_mul(_mat_pinv, &mat_temp_2, &mat_temp_1);
            
            // 释放内存
            free(U_data);
            free(sigma_data);
            free(V_data);
            free(inv_dia_data);
            free(temp2_data);
            free(temp1_data);
            for(int i=0;i<3;i++){
                free(mat_list_SVD[i]);
            }
            free(mat_list_SVD);
            break;
        }
        default:
            printf(M_pinv_028);
            system("pause");
            return -1;
    }
    return 0;
}
