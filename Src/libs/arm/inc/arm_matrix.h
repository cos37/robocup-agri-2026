#ifndef _ARM_MATRIX_H__
#define _ARM_MATRIX_H__

typedef struct {

    float a;      // 连杆长度 (沿 x 轴)

    float alpha;  // 连杆扭角 (绕 x 轴)

    float d;      // 连杆偏距 (沿 z 轴)

    float theta;  // 关节角 (绕 z 轴)

} DHParam;

typedef struct {

    float a;      // 连杆长度 (沿 x 轴)

    float alpha;  // 连杆扭角 (绕 x 轴)

    float d;      // 连杆偏距 (沿 z 轴)

    float theta;  // 关节角 (绕 z 轴)

} ModefiedDHParam;


typedef struct {
    float m[4][4];
} TransformMatrix;


TransformMatrix dh_transform(DHParam param);
TransformMatrix dh_transform_modified(ModefiedDHParam param);
TransformMatrix rotation_transform(float roll, float pitch, float yaw);
TransformMatrix RotationMatrixonlyZ(float yaw);
TransformMatrix RotationMatrixonlyX(float roll);
TransformMatrix RotationMatrixonlyY(float pitch);
TransformMatrix mat_multiply(const TransformMatrix *A, const TransformMatrix *B);
void print_matrix(const TransformMatrix *mat);
void transpose_matrix(TransformMatrix *mat);
TransformMatrix IdentityMatrix();
TransformMatrix TranslationMatrix(float x, float y, float z);
TransformMatrix transform_inverse(TransformMatrix T);
void mat_multiply_to(const TransformMatrix* A, const TransformMatrix* B, TransformMatrix* C);
TransformMatrix BuildLocalFromModifiedDH(ModefiedDHParam dh, float joint_var);
TransformMatrix BuildLocalFromDH(DHParam dh, float joint_var);

#endif
