#include "arm.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "arm_matrix.h"

/**
 * @brief 从 DH 参数计算齐次变换矩阵
 * 
 * @param param 
 * @return TransformMatrix 
 */
TransformMatrix dh_transform(DHParam param) {
    TransformMatrix T = {0};
    float ct = cosf(param.theta);
    float st = sinf(param.theta);
    float ca = cosf(param.alpha);
    float sa = sinf(param.alpha);

    T.m[0][0] = ct;
    T.m[0][1] = -st * ca;
    T.m[0][2] = st * sa;
    T.m[0][3] = param.a * ct;

    T.m[1][0] = st;
    T.m[1][1] = ct * ca;
    T.m[1][2] = -ct * sa;
    T.m[1][3] = param.a * st;

    T.m[2][0] = 0.0f;
    T.m[2][1] = sa;
    T.m[2][2] = ca;
    T.m[2][3] = param.d;

    T.m[3][0] = 0.0f;
    T.m[3][1] = 0.0f;
    T.m[3][2] = 0.0f;
    T.m[3][3] = 1.0f;

    return T;
}

/**
 * @brief 改进型DH参数
 * 
 * @param param 
 * @return TransformMatrix 
 */
TransformMatrix dh_transform_modified(ModefiedDHParam param) {
    TransformMatrix T = {0};
    float ct = cosf(param.theta);
    float st = sinf(param.theta);
    float ca = cosf(param.alpha);
    float sa = sinf(param.alpha);

    // 第一行
    T.m[0][0] = ct;
    T.m[0][1] = -st;           // 修正：不应乘 ca
    T.m[0][2] = 0.0f;          // 修正：应为 0
    T.m[0][3] = param.a;       // 沿 X 轴平移 a

    // 第二行
    T.m[1][0] = st * ca;
    T.m[1][1] = ct * ca;
    T.m[1][2] = -sa;           // 修正：应为 -sinα，而不是 -cosα*sinα
    T.m[1][3] = -sa * param.d;

    // 第三行
    T.m[2][0] = st * sa;
    T.m[2][1] = ct * sa;
    T.m[2][2] = ca;
    T.m[2][3] = ca * param.d;

    // 第四行
    T.m[3][0] = 0.0f;
    T.m[3][1] = 0.0f;
    T.m[3][2] = 0.0f;
    T.m[3][3] = 1.0f;

    return T;
}

/**
 * @brief 构建一个单位矩阵
 * 
 * @return TransformMatrix 
 */
TransformMatrix IdentityMatrix() {
    TransformMatrix I = {0};
    I.m[0][0] = 1.0f;
    I.m[1][1] = 1.0f;
    I.m[2][2] = 1.0f;
    I.m[3][3] = 1.0f;
    return I;
}

/**
 * @brief 构建一个平移变换矩阵
 * 
 * @param x 
 * @param y 
 * @param z 
 */
TransformMatrix TranslationMatrix(float x, float y, float z)
{
    TransformMatrix T = {0};

    T.m[0][0] = 1.0f;
    T.m[0][1] = 0.0f;
    T.m[0][2] = 0.0f;
    T.m[0][3] = x;

    T.m[1][0] = 0.0f;
    T.m[1][1] = 1.0f;
    T.m[1][2] = 0.0f;
    T.m[1][3] = y;

    T.m[2][0] = 0.0f;
    T.m[2][1] = 0.0f;
    T.m[2][2] = 1.0f;
    T.m[2][3] = z;

    T.m[3][0] = 0.0f;
    T.m[3][1] = 0.0f;
    T.m[3][2] = 0.0f;
    T.m[3][3] = 1.0f;

    return T;
}

/**
 * @brief 计算一次旋转变换矩阵，按 ZYX 顺序旋转
 * 
 * @param roll 
 * @param pitch 
 * @param yaw 
 * @return TransformMatrix 
 */
TransformMatrix rotation_transform(float roll, float pitch, float yaw) {
    TransformMatrix R = {0};

    float cr = cosf(roll);
    float sr = sinf(roll);
    float cp = cosf(pitch);
    float sp = sinf(pitch);
    float cy = cosf(yaw);
    float sy = sinf(yaw);

    R.m[0][0] = cy * cp;
    R.m[0][1] = cy * sp * sr - sy * cr;
    R.m[0][2] = cy * sp * cr + sy * sr;
    R.m[0][3] = 0.0f;

    R.m[1][0] = sy * cp;
    R.m[1][1] = sy * sp * sr + cy * cr;
    R.m[1][2] = sy * sp * cr - cy * sr;
    R.m[1][3] = 0.0f;

    R.m[2][0] = -sp;
    R.m[2][1] = cp * sr;
    R.m[2][2] = cp * cr;
    R.m[2][3] = 0.0f;

    R.m[3][0] = 0.0f;
    R.m[3][1] = 0.0f;
    R.m[3][2] = 0.0f;
    R.m[3][3] = 1.0f;

    return R;
}

/**
 * @brief 计算一次绕 Z 轴的旋转变换矩阵
 * 
 * @param yaw 
 * @return TransformMatrix 
 */
TransformMatrix RotationMatrixonlyZ(float yaw) {
    TransformMatrix R = {0};

    float cy = cosf(yaw);
    float sy = sinf(yaw);

    R.m[0][0] = cy;
    R.m[0][1] = -sy;
    R.m[0][2] = 0.0f;
    R.m[0][3] = 0.0f;

    R.m[1][0] = sy;
    R.m[1][1] = cy;
    R.m[1][2] = 0.0f;
    R.m[1][3] = 0.0f;

    R.m[2][0] = 0.0f;
    R.m[2][1] = 0.0f;
    R.m[2][2] = 1.0f;
    R.m[2][3] = 0.0f;

    R.m[3][0] = 0.0f;
    R.m[3][1] = 0.0f;
    R.m[3][2] = 0.0f;
    R.m[3][3] = 1.0f;

    return R;
}

/**
 * @brief 计算一次绕 X 轴的旋转变换矩阵
 * 
 * @param roll 
 * @return TransformMatrix 
 */
TransformMatrix RotationMatrixonlyX(float roll) {
    TransformMatrix R = {0};

    float cr = cosf(roll);
    float sr = sinf(roll);

    R.m[0][0] = 1.0f;
    R.m[0][1] = 0.0f;
    R.m[0][2] = 0.0f;
    R.m[0][3] = 0.0f;

    R.m[1][0] = 0.0f;
    R.m[1][1] = cr;
    R.m[1][2] = -sr;
    R.m[1][3] = 0.0f;

    R.m[2][0] = 0.0f;
    R.m[2][1] = sr;
    R.m[2][2] = cr;
    R.m[2][3] = 0.0f;

    R.m[3][0] = 0.0f;
    R.m[3][1] = 0.0f;
    R.m[3][2] = 0.0f;
    R.m[3][3] = 1.0f;

    return R;
}

/**
 * @brief 计算一次绕 Y 轴的旋转变换矩阵
 * 
 * @param pitch 
 * @return TransformMatrix 
 */
TransformMatrix RotationMatrixonlyY(float pitch) {
    TransformMatrix R = {0};

    float cp = cosf(pitch);
    float sp = sinf(pitch);

    R.m[0][0] = cp;
    R.m[0][1] = 0.0f;
    R.m[0][2] = sp;
    R.m[0][3] = 0.0f;

    R.m[1][0] = 0.0f;
    R.m[1][1] = 1.0f;
    R.m[1][2] = 0.0f;
    R.m[1][3] = 0.0f;

    R.m[2][0] = -sp;
    R.m[2][1] = 0.0f;
    R.m[2][2] = cp;
    R.m[2][3] = 0.0f;

    R.m[3][0] = 0.0f;
    R.m[3][1] = 0.0f;
    R.m[3][2] = 0.0f;
    R.m[3][3] = 1.0f;

    return R;
}



/**
 * @brief 矩阵乘法
 * 
 * @param A 
 * @param B 
 * @return TransformMatrix 
 */
TransformMatrix mat_multiply(const TransformMatrix *A, const TransformMatrix *B) {
    TransformMatrix C = {0};
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            float sum = 0.0f;
            for (int k = 0; k < 4; k++) {
                sum += A->m[i][k] * B->m[k][j];
            }
            C.m[i][j] = sum;
        }
    }
    return C;
}


/**
 * @brief 打印矩阵（调试用）
 * 
 * @param mat 
 */
void print_matrix(const TransformMatrix *mat) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            printf("%f ", mat->m[i][j]);
        }
        printf("\n");
    }
}

/**
 * @brief 转置矩阵
 * 
 * @param mat
 * 
 */
void transpose_matrix(TransformMatrix *mat) {
    for (int i = 0; i < 4; i++) {
        for (int j = i + 1; j < 4; j++) {
            float temp = mat->m[i][j];
            mat->m[i][j] = mat->m[j][i];
            mat->m[j][i] = temp;
        }
    }
}

/**
 * @brief 齐次矩阵求逆
 * 
 * @param T 
 * @return TransformMatrix 
 */
TransformMatrix transform_inverse(TransformMatrix T) {
    TransformMatrix inv;
    float R[3][3];
    float P[3];
    
    // 1. 提取旋转矩阵 R 和平移向量 P
    for(int i=0; i<3; i++) {
        for(int j=0; j<3; j++) {
            R[i][j] = T.m[i][j];
        }
        P[i] = T.m[i][3];
    }
    
    // 2. 计算旋转部分的逆：R^T (转置)
    // 注意：旋转矩阵是正交的，R^T = R^{-1}
    float R_T[3][3];
    for(int i=0; i<3; i++) {
        for(int j=0; j<3; j++) {
            R_T[i][j] = R[j][i];  // 行列互换
        }
    }
    
    // 3. 计算新的平移向量：P_new = - R^T * P
    float P_new[3];
    for(int i=0; i<3; i++) {
        P_new[i] = 0;
        for(int j=0; j<3; j++) {
            P_new[i] -= R_T[i][j] * P[j];  // 直接在累加中加负号
        }
    }
    
    // 4. 组装最终的逆矩阵
    // 左上角填 R^T
    for(int i=0; i<3; i++) {
        for(int j=0; j<3; j++) {
            inv.m[i][j] = R_T[i][j];
        }
    }
    
    // 右上角填 P_new
    for(int i=0; i<3; i++) {
        inv.m[i][3] = P_new[i];
    }
    
    // 左下角填 0
    for(int j=0; j<3; j++) {
        inv.m[3][j] = 0.0f;
    }
    
    // 右下角填 1
    inv.m[3][3] = 1.0f;
    
    return inv;
}

/**
 * @brief 根据 DH 参数和关节变量构建局部变换矩阵
 * 
 * @param dh 
 * @param joint_var 
 * @return TransformMatrix 
 */
TransformMatrix BuildLocalFromDH(DHParam dh, float joint_var) {
    float theta = dh.theta + joint_var;   // 实际关节角
    float ct = cosf(theta), st = sinf(theta);
    float ca = cosf(dh.alpha), sa = sinf(dh.alpha);

    TransformMatrix T = {0};   // 全部清零

    // 标准DH矩阵公式（行主序，m[row][col]）
    // | ct   -st*ca   st*sa   a*ct |
    // | st    ct*ca  -ct*sa   a*st |
    // | 0     sa      ca      d    |
    // | 0     0       0       1    |
    T.m[0][0] = ct;
    T.m[0][1] = -st * ca;
    T.m[0][2] = st * sa;
    T.m[0][3] = dh.a * ct;

    T.m[1][0] = st;
    T.m[1][1] = ct * ca;
    T.m[1][2] = -ct * sa;
    T.m[1][3] = dh.a * st;

    T.m[2][0] = 0.0f;
    T.m[2][1] = sa;
    T.m[2][2] = ca;
    T.m[2][3] = dh.d;

    T.m[3][0] = 0.0f;
    T.m[3][1] = 0.0f;
    T.m[3][2] = 0.0f;
    T.m[3][3] = 1.0f;

    return T;
}

/**
 * @brief 根据实际改进型DH参数生成齐次变换矩阵
 * 
 * @param dh 
 * @param joint_var 
 * @return TransformMatrix 
 */
TransformMatrix BuildLocalFromModifiedDH(ModefiedDHParam dh, float joint_var) {
    float theta = dh.theta + joint_var;   // 实际关节角
    float ct = cosf(theta), st = sinf(theta);
    float ca = cosf(dh.alpha), sa = sinf(dh.alpha);

    TransformMatrix T = {0};   // 全部清零

    // 第一行
    T.m[0][0] = ct;
    T.m[0][1] = -st;
    T.m[0][2] = 0.0f;
    T.m[0][3] = dh.a;          // 沿 X 轴平移 a

    // 第二行
    T.m[1][0] = st * ca;
    T.m[1][1] = ct * ca;
    T.m[1][2] = -sa;
    T.m[1][3] = -sa * dh.d;    // 沿 Z 轴平移 d 后再与 -sinα 相乘

    // 第三行
    T.m[2][0] = st * sa;
    T.m[2][1] = ct * sa;
    T.m[2][2] = ca;
    T.m[2][3] = ca * dh.d;     // 沿 Z 轴平移 d 后再与 cosα 相乘

    // 第四行
    T.m[3][0] = 0.0f;
    T.m[3][1] = 0.0f;
    T.m[3][2] = 0.0f;
    T.m[3][3] = 1.0f;

    return T;
}


/**
 * @brief 矩阵乘法，将结果存储在 C 中
 * 
 * @param A 
 * @param B 
 * @param C 
 */
void mat_multiply_to(const TransformMatrix* A, const TransformMatrix* B, TransformMatrix* C) 
{
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            C->m[i][j] = A->m[i][0]*B->m[0][j] + 
                         A->m[i][1]*B->m[1][j] + 
                         A->m[i][2]*B->m[2][j] + 
                         A->m[i][3]*B->m[3][j];
        }
    }
}
