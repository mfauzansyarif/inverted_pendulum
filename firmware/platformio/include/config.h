#pragma once
// Nilai bertanda (*) diganti dengan hasil pengukuran lab.

// Pin
#define PIN_ENC_TH_A   18
#define PIN_ENC_TH_B   19
#define PIN_ENC_X_A    33
#define PIN_ENC_X_B    32
#define PIN_L298_ENA   26
#define PIN_L298_IN1   22
#define PIN_L298_IN2   23
#define PIN_LED        2      // menyala saat logging, untuk sinkron video

// Sampling
#define TS_MS          5
#define TS             (TS_MS * 1e-3f)

// Encoder (PCNT x4)
#define CPR_TH_X4      4000       // (*) count/putaran pendulum
#define Q_X            4.269e-5f  // rata-rata 3x geser 10 cm (std 0.05e-5), 4 Des
#define SIGN_X         (-1)       // (*)
#define SIGN_TH        (+1)       // (*)
#define Q_TH           (2 * PI / CPR_TH_X4)

// Aktuator
#define V_PWM_FULL     10.0f      // (*) V terminal motor saat duty 100%
#define V_MAX          10.0f      // (*) sama dengan V_max di MATLAB
#define U_DZ_POS       3.8f       // ~85% rata-rata ramp + (4.49 +- 0.61 V, 4 Des)
#define U_DZ_NEG       3.1f       // ~85% rata-rata ramp - (3.65 +- 0.70 V, 4 Des)
#define U_EPS          0.05f
#define SIGN_U         (+1)       // (*)  // dibalik 5 Des: log T2 u+ -> x turun
#define PWM_FREQ       1000       // L298N lambat, 20 kHz terlalu tinggi
#define PWM_RES        10
#define PWM_CH         0
#define PWM_MAX        ((1 << PWM_RES) - 1)

// Keselamatan
#define X_LIM          0.135f     // 5 Des: sama dengan swing-up sukses pertama. Stopper fisik di -0.1205 / +0.1162 m, jadi batas ini praktis tidak pernah kepicu (stopper yang menahan cart)
#define X_STEP_STOP    (0.9f * X_LIM)
#define X_SOFT         1.0f       // 5 Des: soft limit DINONAKTIFKAN (1 m > rel), perilaku swing-up sama dengan versi awal. Isi 0.09f untuk mengaktifkan
#define SW_TH_RELOCK   1.5708f    // setelah dilepas, boleh ditangkap lagi setelah |theta| > 90 deg (sudah jatuh)
#define TH_STOP_DEG    30.0f

#define VEL_LPF_A      1.0f       // 1 = tanpa filter (sama dengan simulasi)
#define RAMP_RATE      0.5f       // V/s
#define BAUD           921600
