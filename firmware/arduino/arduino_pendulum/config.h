#pragma once
// Nilai bertanda (*) diganti dengan hasil pengukuran lab.

// Pin
#define PIN_ENC_TH_A   33
#define PIN_ENC_TH_B   34
#define PIN_ENC_X_A    19
#define PIN_ENC_X_B    35
#define PIN_L298_ENA   25
#define PIN_L298_IN1   26
#define PIN_L298_IN2   27
#define PIN_LED        2      // menyala saat logging, untuk sinkron video

// Sampling
#define TS_MS          5
#define TS             (TS_MS * 1e-3f)

// Encoder (PCNT x4)
#define CPR_TH_X4      4000       // pendulum 1000 ppr x4
#define Q_X            1.66e-5f    // (*) asumsi 2*pi*6.35mm/2400 (600 ppr x4)
#define SIGN_X         (+1)       // (*)
#define SIGN_TH        (+1)       // (*)
#define Q_TH           (2 * PI / CPR_TH_X4)

// Aktuator
#define V_PWM_FULL     10.0f      // (*) V terminal motor saat duty 100%
#define V_MAX          10.0f      // (*) sama dengan V_max di MATLAB
#define U_DZ_POS       0.8f       // (*) V
#define U_DZ_NEG       0.8f       // (*) V
#define U_EPS          0.05f
#define SIGN_U         (+1)       // (*)
#define PWM_FREQ       20000
#define PWM_RES        10
#define PWM_CH         0
#define PWM_MAX        ((1 << PWM_RES) - 1)

// Keselamatan
#define X_LIM          0.1375f    // (*) m, sama dengan x_lim di MATLAB
#define X_STEP_STOP    (0.9f * X_LIM)
#define TH_STOP_DEG    30.0f

#define VEL_LPF_A      1.0f       // 1 = tanpa filter (sama dengan simulasi)
#define RAMP_RATE      0.5f       // V/s
#define BAUD           921600
