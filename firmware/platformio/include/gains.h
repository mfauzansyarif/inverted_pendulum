#pragma once
// SEMENTARA: dihitung dari parameter asumsi (belum identifikasi lab).
// M = 0.32, m = 0.175, l = 0.16, J = 4/3 m l^2, N = 3.7, r = 6.35 mm,
// Kt = 0.0123, Kb = 0.0137, Ra = 7.9 (katalog DME25B6HPA), Jm = 3.9e-7, b = 0.2, c = 0.0024,
// V_max = 10 V, x_lim = 0.1375 m. Ganti lewat export_gains.m setelah identifikasi.
#define GAINS_VALID 1
#define GAINS_TS 0.005000f

const float K_PP[4]  = {-3.13122517e+01f, -4.80087263e+01f, -2.35022437e+01f, -6.53867423e+00f};
const float K_LQR[4] = {-8.02404713e+01f, -1.74639165e+02f, -6.33729243e+01f, -2.24060188e+01f};

const float AD[4][4] = {
    {1.00000000e+00f, -3.16192821e-05f, 4.81713942e-03f, 2.23236377e-07f},
    {0.00000000e+00f, 1.00072260e+00f, 8.56664563e-04f, 4.99489236e-03f},
    {0.00000000e+00f, -1.24877623e-02f, 9.27763117e-01f, 7.74917911e-05f},
    {0.00000000e+00f, 2.88223389e-01f, 3.38332269e-01f, 9.98204270e-01f},
};
const float BD[4] = {2.22915506e-05f, -1.04431372e-04f, 8.80601017e-03f, -4.12442684e-02f};
const float LD[4][2] = {
    {3.81306017e-01f, 5.26870705e-03f},
    {3.22211522e-01f, 4.76368370e-01f},
    {4.94486098e+00f, 1.67543872e-01f},
    {2.41110685e+01f, 1.18386175e+01f},
};

const float P_M = 1.75000000e-01f, P_L = 1.60000000e-01f, P_G = 9.810000f, P_J = 5.97333333e-03f;
const float P_MEFF = 4.52409945e-01f, P_BEQ = 7.44193437e+00f, P_C = 2.40000000e-03f, P_ALPHA = 9.07206219e-01f;

const float SW_KE = 100.0f, SW_APUMP = 3.0f, SW_KX = 10.0f, SW_KV = 5.0f;
const float SW_AMAX = 6.0f, SW_TH_SW = 3.49065850e-01f, SW_TH_HYS = 1.74532925e-01f;
