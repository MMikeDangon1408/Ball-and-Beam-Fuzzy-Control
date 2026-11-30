/* FIS: Fuzzy.fis (Car_and_Beam) - Sugeno, AND = prod, giai mo wtaver (trung binh co trong so).
 * bb_table_1 = hang so dau ra cua 25 luat (hang E: NB..PB, cot DE: NB..PB), GIU NGUYEN nhu cu.
 * bb_mf_e / bb_mf_de = 5 tap mo moi dau vao, ghi {a b c d}; trimf [a b c] ghi thanh {a b b c}.
 * Chi ZE la hinh thang.
 * Co BB_FIS_MF -> ball_beam.c tinh suy dien mo truc tiep (fis_infer), khong tra bang luoi nua.
 * Muon quay ve ZE tam giac: ZE = {-0.5, 0, 0, 0.5}. */
#ifndef BEAM_FIS_TABLE_H
#define BEAM_FIS_TABLE_H
#define BB_HAS_FIS 1
#define BB_FIS_MF 1
#define BB_GRID_N 5U
#define BB_FIS_OUTPUTS 1
#define BB_E_LOW (-1.000000000e+00f)
#define BB_E_HIGH (1.000000000e+00f)
#define BB_DE_LOW (-1.000000000e+00f)
#define BB_DE_HIGH (1.000000000e+00f)

/* Tap mo cua E (sai so da chuan hoa) */
static const float bb_mf_e[5][4] = {
    {-1.5000f, -1.5000f, -1.0000f, -0.5000f},   /* NB trapmf [-1.5 -1.5 -1 -0.5] */
    {-1.0000f, -0.5000f, -0.5000f,  0.0000f},   /* NS trimf  [-1 -0.5 0] */
    {-0.5000f, -0.2000f,  0.2000f,  0.5000f},   /* ZE trapmf [-0.5 -0.2 0.2 0.5] */
    { 0.0000f,  0.5000f,  0.5000f,  1.0000f},   /* PS trimf  [0 0.5 1] */
    { 0.5000f,  1.0000f,  1.5000f,  1.5000f},   /* PB trapmf [0.5 1 1.5 1.5] */
};

/* Tap mo cua DE (toc do sai so da chuan hoa) */
static const float bb_mf_de[5][4] = {
    {-1.5000f, -1.5000f, -1.0000f, -0.5000f},   /* NB trapmf [-1.5 -1.5 -1 -0.5] */
    {-1.0000f, -0.5000f, -0.5000f,  0.0000f},   /* NS trimf  [-1 -0.5 0] */
    {-0.5000f, -0.2000f,  0.2000f,  0.5000f},   /* ZE trapmf [-0.5 -0.2 0.2 0.5] */
    { 0.0000f,  0.5000f,  0.5000f,  1.0000f},   /* PS trimf  [0 0.5 1] */
    { 0.5000f,  1.0000f,  1.5000f,  1.5000f},   /* PB trapmf [0.5 1 1.5 1.5] */
};

/* Bang luat: hang so dau ra U cua luat (E_i, DE_j) */
static const float bb_table_1[BB_GRID_N][BB_GRID_N] = {
    {-1.000000000e+00f,-1.000000000e+00f,-5.000000000e-01f,-2.500000000e-01f,0.000000000e+00f},
    {-1.000000000e+00f,-5.000000000e-01f,-2.500000000e-01f,0.000000000e+00f,2.500000000e-01f},
    {-5.000000000e-01f,-2.500000000e-01f,0.000000000e+00f,2.500000000e-01f,5.000000000e-01f},
    {-2.500000000e-01f,0.000000000e+00f,2.500000000e-01f,5.000000000e-01f,1.000000000e+00f},
    {0.000000000e+00f,2.500000000e-01f,5.000000000e-01f,1.000000000e+00f,1.000000000e+00f},
};
#endif
