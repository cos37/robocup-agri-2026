#include "arm.h"
#include <math.h>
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

