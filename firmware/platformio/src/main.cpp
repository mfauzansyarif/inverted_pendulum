// Inverted pendulum on cart - ESP32 + L298N, Ts = 5 ms
// Skema: 1 = PP, 2 = PP + observer, 3 = LQR
//
// Perintah serial:
//   z         nol: pendulum menggantung diam, cart di tengah rel
//   f         log saja, u = 0
//   v <V>     step tegangan
//   r | r-    ramp tegangan (deadband)
//   1|2|3     stabilisasi
//   s1|s2|s3  swing-up + stabilisasi
//   k <0..1>  skala batas tegangan
//   x         stop
// Baris diawali '#' adalah pesan, bukan data CSV.

#include <Arduino.h>
#include "driver/pcnt.h"
#include "config.h"
#include "gains.h"

static_assert((GAINS_TS - TS) < 1e-6f && (TS - GAINS_TS) < 1e-6f, "Ts gains.h != config.h");

enum Mode { STOP, LOG, STEP, RAMP, STAB, SWING };

volatile Mode  mode = STOP;
volatile int   skema = 0;
volatile float u_param = 0;      // tegangan step atau arah ramp
volatile float v_scale = 1.0f;
volatile bool  req_zero = false, req_start = false;

int32_t cnt_x = 0, cnt_th = 0;
int16_t last_x = 0, last_th = 0;

float wrapAngle(float a)
{
    a = fmodf(a + PI, 2 * PI);
    if (a < 0) a += 2 * PI;
    return a - PI;
}

// Kuadratur x4: dua kanal PCNT pada satu unit
void setupPCNT(pcnt_unit_t unit, int pin_a, int pin_b)
{
    pcnt_config_t c = {};
    c.unit = unit;
    c.counter_h_lim = 32767;
    c.counter_l_lim = -32767;

    c.channel = PCNT_CHANNEL_0;
    c.pulse_gpio_num = pin_a;
    c.ctrl_gpio_num = pin_b;
    c.pos_mode = PCNT_COUNT_DEC;
    c.neg_mode = PCNT_COUNT_INC;
    c.lctrl_mode = PCNT_MODE_REVERSE;
    c.hctrl_mode = PCNT_MODE_KEEP;
    pcnt_unit_config(&c);

    c.channel = PCNT_CHANNEL_1;
    c.pulse_gpio_num = pin_b;
    c.ctrl_gpio_num = pin_a;
    c.pos_mode = PCNT_COUNT_INC;
    c.neg_mode = PCNT_COUNT_DEC;
    pcnt_unit_config(&c);

    pcnt_set_filter_value(unit, 1023);   // ~12.8 us, saring glitch sinyal encoder
    pcnt_filter_enable(unit);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
}

// Akumulasi ke 32 bit; counter 16 bit di-clear sebelum mencapai batas.
// shortcut: count di antara baca dan clear (~1 us) hilang, abaikan kecuali encoder > ~100k count/s
void readUnit(pcnt_unit_t unit, int16_t &last, int32_t &acc)
{
    int16_t raw;
    pcnt_get_counter_value(unit, &raw);
    acc += raw - last;
    last = raw;
    if (abs(raw) > 20000) {
        pcnt_counter_clear(unit);
        last = 0;
    }
}

void motorOut(float u)
{
    u *= SIGN_U;
    int duty = min((int)(fabsf(u) / V_PWM_FULL * PWM_MAX), PWM_MAX);
    digitalWrite(PIN_L298_IN1, u > 0);
    digitalWrite(PIN_L298_IN2, u < 0);
    ledcWrite(PWM_CH, u == 0 ? 0 : duty);
}

float deadbandComp(float u)
{
    if (u > U_EPS)  return u + U_DZ_POS;
    if (u < -U_EPS) return u - U_DZ_NEG;
    return 0;
}

void stopAll(const char *alasan)
{
    mode = STOP;
    motorOut(0);
    digitalWrite(PIN_LED, LOW);
    Serial.printf("# STOP: %s\n", alasan);
}

// Swing-up energi + partial feedback linearization (harus sama dengan Fungsi.swingup_u)
float swingupU(float x, float th, float xd, float thd)
{
    float E   = 0.5f * P_J * thd * thd + P_M * P_G * P_L * (cosf(th) - 1);
    float a   = constrain(SW_KE * E * thd * cosf(th), -SW_APUMP, SW_APUMP);
    if (E < 0 && fabsf(x) > X_SOFT && a * x > 0) a = 0;   // dekat batas: jangan memompa ke arah luar, biar penahan cart menarik ke tengah
    float xdd = constrain(a - SW_KX * x - SW_KV * xd, -SW_AMAX, SW_AMAX);

    float ml = P_M * P_L;
    float Mx = P_MEFF + P_M - ml * ml * cosf(th) * cosf(th) / P_J;
    float Nx = ml * cosf(th) * (P_M * P_G * P_L * sinf(th) - P_C * thd) / P_J
             - ml * sinf(th) * thd * thd + P_BEQ * xd;
    return (Mx * xdd + Nx) / P_ALPHA;
}

// Observer prediksi: xh(k+1) = Ad xh + Bd u + Ld (y - C xh)
void observerUpdate(float xh[4], float x, float th, float u)
{
    float e0 = x - xh[0];
    float e1 = wrapAngle(th - xh[1]);
    float xn[4];
    for (int i = 0; i < 4; i++)
        xn[i] = AD[i][0] * xh[0] + AD[i][1] * xh[1] + AD[i][2] * xh[2] + AD[i][3] * xh[3]
              + BD[i] * u + LD[i][0] * e0 + LD[i][1] * e1;
    memcpy(xh, xn, sizeof(xn));
}

// u = -K s; skema 2 memakai state observer
float stabilize(int sk, const float xh[4], float x, float th, float xd, float thd)
{
    const float *K = (sk == 3) ? K_LQR : K_PP;
    const float s[4] = {x, th, xd, thd};
    const float *v = (sk == 2) ? xh : s;
    return -(K[0] * v[0] + K[1] * v[1] + K[2] * v[2] + K[3] * v[3]);
}

void controlTask(void *)
{
    TickType_t wake = xTaskGetTickCount();
    float x_prev = 0, th_prev = 0, xd = 0, thd = 0;
    float xh[4] = {0};
    int sw_mode = 0;              // 0 swing-up, 1 stabilisasi
    bool sw_lock = false;         // true: habis dilepas karena X_SOFT, tunggu pendulum jatuh dulu sebelum boleh ditangkap lagi
    bool first = true, dz_found = false;
    uint32_t k = 0, n_overrun = 0;
    char buf[160];

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(TS_MS));
        uint32_t t0 = micros();

        readUnit(PCNT_UNIT_0, last_th, cnt_th);
        readUnit(PCNT_UNIT_1, last_x, cnt_x);

        if (req_zero) {
            cnt_x = 0;
            cnt_th = CPR_TH_X4 / 2;   // menggantung = pi
            first = true;
            req_zero = false;
            Serial.println("# nol diset");
        }

        float x      = SIGN_X * cnt_x * Q_X;
        float th_raw = SIGN_TH * cnt_th * Q_TH;
        float th     = wrapAngle(th_raw);

        if (req_start) {
            k = 0; sw_mode = 0; sw_lock = false; first = true; dz_found = false;
            xh[0] = x; xh[1] = th; xh[2] = xh[3] = 0;
            Serial.println("t_ms,skema,mode,x,theta,xdot,thetadot,xh1,xh2,xh3,xh4,u_cmd,u_sat");
            digitalWrite(PIN_LED, HIGH);
            req_start = false;
        }
        if (first) {
            x_prev = x; th_prev = th; xd = thd = 0;
            first = false;
        }

        // backward difference + LPF orde 1 (VEL_LPF_A = 1: tanpa filter)
        xd  += VEL_LPF_A * ((x - x_prev) / TS - xd);
        thd += VEL_LPF_A * (wrapAngle(th - th_prev) / TS - thd);
        x_prev = x; th_prev = th;

        Mode md = mode;
        int sk = skema;
        float vlim = V_MAX * v_scale;
        float u = 0;

        if (md == STOP) {
            motorOut(0);
            continue;
        }

        switch (md) {
        case STEP:
            u = u_param;
            if (fabsf(x) > X_STEP_STOP) { stopAll("step mencapai batas"); continue; }
            break;
        case RAMP:
            u = u_param * RAMP_RATE * k * TS;
            if (!dz_found && fabsf(x) > 5 * Q_X) {
                dz_found = true;
                Serial.printf("# cart bergerak pada u = %.3f V\n", u);
            }
            if (fabsf(x) > X_STEP_STOP || fabsf(u) > vlim) { stopAll("ramp selesai"); continue; }
            break;
        case STAB:
            if (fabsf(th) > TH_STOP_DEG * DEG_TO_RAD) { stopAll("pendulum jatuh"); continue; }
            u = stabilize(sk, xh, x, th, xd, thd);
            break;
        case SWING:
            if (sw_mode == 1 && fabsf(x) > X_SOFT) {          // cart terlalu ke pinggir: lepas pendulum, swing-up lagi
                sw_mode = 0; sw_lock = true;
                Serial.printf("# lepas (x soft limit) t = %.3f s\n", k * TS);
            }
            if (sw_lock && fabsf(th) > SW_TH_RELOCK) sw_lock = false;
            if (sw_mode == 0 && !sw_lock && fabsf(th) < SW_TH_SW && fabsf(x) < X_SOFT) {
                sw_mode = 1;
                xh[0] = x; xh[1] = th; xh[2] = xd; xh[3] = thd;
                Serial.printf("# switch t = %.3f s\n", k * TS);
            } else if (sw_mode == 1 && fabsf(th) > SW_TH_SW + SW_TH_HYS) {
                sw_mode = 0;
                Serial.printf("# kembali swing-up t = %.3f s\n", k * TS);
            }
            u = sw_mode ? stabilize(sk, xh, x, th, xd, thd) : swingupU(x, th_raw, xd, thd);
            break;
        default:
            break;
        }

        if (md != LOG && fabsf(x) > X_LIM) { stopAll("batas rel"); continue; }

        float u_sat = constrain(u, -vlim, vlim);
        motorOut((md == RAMP || md == STEP) ? u_sat :   // uji open-loop: tanpa kompensasi deadband
             constrain(deadbandComp(u_sat), -V_PWM_FULL, V_PWM_FULL));

        bool stab_on = md == STAB || (md == SWING && sw_mode == 1);
        if (sk == 2 && stab_on) observerUpdate(xh, x, th, u_sat);

        int n = snprintf(buf, sizeof(buf),
            "%lu,%d,%d,%.5f,%.5f,%.4f,%.4f,%.5f,%.5f,%.4f,%.4f,%.3f,%.3f\n",
            (unsigned long)(k * TS_MS), (md >= STAB) ? sk : 0, md == SWING ? sw_mode : (int)stab_on,
            x, th, xd, thd, xh[0], xh[1], xh[2], xh[3], u, u_sat);
        Serial.write((const uint8_t *)buf, n);

        if (micros() - t0 > TS_MS * 800 && n_overrun++ % 50 == 0)
            Serial.printf("# komputasi > 80%% Ts (%lu kali)\n", (unsigned long)n_overrun);
        k++;
    }
}

void startMode(Mode m, int s, float up)
{
    if (m >= STAB && !GAINS_VALID) {
        Serial.println("# ditolak: gains.h belum dibuat (export_gains.m)");
        return;
    }
    mode = STOP;
    delay(2 * TS_MS);
    skema = s;
    u_param = up;
    req_start = true;
    mode = m;
}

void setup()
{
    Serial.setTxBufferSize(8192);
    Serial.begin(BAUD);

    pinMode(PIN_L298_IN1, OUTPUT);
    pinMode(PIN_L298_IN2, OUTPUT);
    pinMode(PIN_LED, OUTPUT);
    ledcSetup(PWM_CH, PWM_FREQ, PWM_RES);
    ledcAttachPin(PIN_L298_ENA, PWM_CH);
    motorOut(0);

    setupPCNT(PCNT_UNIT_0, PIN_ENC_TH_A, PIN_ENC_TH_B);
    setupPCNT(PCNT_UNIT_1, PIN_ENC_X_A, PIN_ENC_X_B);

    xTaskCreatePinnedToCore(controlTask, "control", 8192, NULL, 5, NULL, 1);
    Serial.printf("# siap, GAINS_VALID = %d. Ketik z.\n", GAINS_VALID);
}

void loop()
{
    if (!Serial.available()) {
        delay(5);
        return;
    }
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd == "x")                stopAll("pengguna");
    else if (cmd == "z")           { mode = STOP; req_zero = true; }
    else if (cmd == "f")           startMode(LOG, 0, 0);
    else if (cmd.startsWith("v ")) startMode(STEP, 0, constrain(cmd.substring(2).toFloat(), -V_MAX * v_scale, V_MAX * v_scale));
    else if (cmd == "r")           startMode(RAMP, 0, 1);
    else if (cmd == "r-")          startMode(RAMP, 0, -1);
    else if (cmd == "1" || cmd == "2" || cmd == "3")
        startMode(STAB, cmd.toInt(), 0);
    else if (cmd == "s1" || cmd == "s2" || cmd == "s3")
        startMode(SWING, cmd.substring(1).toInt(), 0);
    else if (cmd.startsWith("k ")) {
        float f = cmd.substring(2).toFloat();
        if (f > 0 && f <= 1) v_scale = f;
        Serial.printf("# skala tegangan = %.2f\n", (float)v_scale);
    }
    else if (cmd.length())         Serial.println("# perintah tidak dikenal");
}
