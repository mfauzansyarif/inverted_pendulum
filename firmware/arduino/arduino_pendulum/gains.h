#pragma once
// Dibuat oleh export_gains.m (04-Dec-2026 20:43:32)
#define GAINS_VALID 1
#define GAINS_TS 0.005000f

const float K_PP[4]  = {-3.33270481e+01f, -7.01710245e+01f, -3.92316559e+01f, -9.12344555e+00f};
const float K_LQR[4] = {-8.74959674e+01f, -2.12440713e+02f, -8.50017824e+01f, -2.69263107e+01f};

const float AD[4][4] = {
    {1.00000000e+00f, -4.24997516e-05f, 4.72543370e-03f, 6.25442942e-07f},
    {0.00000000e+00f, 1.00077254e+00f, 1.28552456e-03f, 4.98862201e-03f},
    {0.00000000e+00f, -1.66704251e-02f, 8.92242567e-01f, 2.30885499e-04f},
    {0.00000000e+00f, 3.07307441e-01f, 5.04243907e-01f, 9.95732875e-01f},
};
const float BD[4] = {1.35629134e-05f, -6.35018155e-05f, 5.32295751e-03f, -2.49084339e-02f};
const float LD[4][2] = {
    {1.74135256e-01f, 1.85497264e-03f},
    {2.47436922e-01f, 3.22825931e-01f},
    {2.03993085e-01f, 8.60595913e-03f},
    {9.44077009e+00f, 5.51898464e+00f},
};

const float P_M = 1.75000000e-01f, P_L = 1.60000000e-01f, P_G = 9.800000f, P_J = 5.97333333e-03f;
const float P_MEFF = 3.20000000e-01f, P_BEQ = 8.30000000e+00f, P_C = 4.50000000e-03f, P_ALPHA = 4.10000000e-01f;

const float SW_KE = 100.000000f, SW_APUMP = 3.000000f, SW_KX = 10.000000f, SW_KV = 5.000000f;  // 5 Des: balik ke nilai awal (versi yang berhasil pertama)
const float SW_AMAX = 6.000000f, SW_TH_SW = 3.49065850e-01f, SW_TH_HYS = 1.74532925e-01f;
