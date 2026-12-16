#include "digital_controller.h"

// Instance Pengendali Global
PID_Digital_t pid_ctrl;
StateSpace_Ctrl_t ss_ctrl;

volatile float g_theta_ref = 1.0f;      // Referensi sudut undak 1.0 rad
volatile uint8_t g_active_mode = 0;     // 0: PID Anti-Windup, 1: State-Space Observer
volatile uint8_t g_adc_resolution = 12; // Pilih 10 (10-bit) atau 12 (12-bit)

// ============================================================================
// ABSTRAKSI PERANGKAT KERAS (HAL / REGISTER LEVEL STUB UNTUK STM32 / ESP32)
// ============================================================================
float HAL_Read_ADC_Position(uint8_t bits) {
    uint16_t raw_adc = 0;
    uint16_t max_counts = (bits == 10) ? 1023U : 4095U;

    // [HARDWARE TARGET]: Baca register data ADC (mis. ADC1->DR pada STM32F4)
    // raw_adc = (uint16_t)(ADC1->DR & max_counts);

    // Konversi nilai digital ADC -> Tegangan (0-5V) -> Sudut (0-2 rad)
    float voltage = ((float)raw_adc / (float)max_counts) * ADC_VREF;
    float theta_rad = (voltage / ADC_VREF) * THETA_MAX_RAD;
    return theta_rad;
}

void HAL_Write_PWM_Voltage(float u_volt) {
    // Batasi tegangan keluaran secara perangkat keras (+-24 V)
    if (u_volt > U_MAX_VOLT) u_volt = U_MAX_VOLT;
    if (u_volt < U_MIN_VOLT) u_volt = U_MIN_VOLT;

    // Pemetaan tegangan (-24V s.d. +24V) ke Duty Cycle PWM (0% s.d. 100%, titik netral 50%)
    float duty_cycle = 0.5f + (u_volt / (2.0f * U_MAX_VOLT));
    uint32_t arr_max = 4199U; // Timer ARR untuk PWM 20 kHz pada clock 84 MHz
    uint32_t ccr_val = (uint32_t)(duty_cycle * (float)arr_max);

    // [HARDWARE TARGET]: Tulis ke register Capture/Compare (mis. TIM1->CCR1)
    // TIM1->CCR1 = ccr_val;
    (void)ccr_val;
}

// ============================================================================
// INISIALISASI & ALGORITMA PENGENDALI (MODUL B & MODUL D)
// ============================================================================
void PID_Init(PID_Digital_t *pid) {
    pid->Kp = 3.20f;
    pid->Ki = 4.50f;
    pid->Kd = 0.42f;
    pid->alpha_d = 0.60f;   // (2 - 10*0.05)/(2 + 10*0.05)
    pid->beta_d  = 3.36f;   // (2 * 0.42 * 10)/(2 + 10*0.05)

    // Koefisien persamaan beda inkremental: du(k) = q0*e(k) + q1*e(k-1) + q2*e(k-2)
    pid->q0 =  6.6725f;
    pid->q1 = -9.8075f;
    pid->q2 =  3.3600f;

    pid->e_k1 = 0.0f;
    pid->e_k2 = 0.0f;
    pid->u_i_prev = 0.0f;
    pid->u_d_prev = 0.0f;
    pid->u_prev = 0.0f;
}

float PID_Update_Clamping(PID_Digital_t *pid, float theta_ref, float theta_meas) {
    float e_k = theta_ref - theta_meas;

    // 1. Komponen Proporsional, Integral (Tustin), dan Derivatif Terfilter (N=10)
    float u_p = pid->Kp * e_k;
    float u_i_cand = pid->u_i_prev + (pid->Ki * TS_SEC * 0.5f) * (e_k + pid->e_k1);
    float u_d = pid->alpha_d * pid->u_d_prev + pid->beta_d * (e_k - pid->e_k1);

    float u_unsat = u_p + u_i_cand + u_d;
    float u_out = u_unsat;

    // 2. Clamping Anti-Windup: Hentikan integrasi jika saturasi & error searah
    if (u_unsat > U_MAX_VOLT) {
        u_out = U_MAX_VOLT;
        if (e_k > 0.0f) {
            u_i_cand = pid->u_i_prev; // Clamp integral
        }
    } else if (u_unsat < U_MIN_VOLT) {
        u_out = U_MIN_VOLT;
        if (e_k < 0.0f) {
            u_i_cand = pid->u_i_prev; // Clamp integral
        }
    }

    // 3. Pembaruan memori state
    pid->e_k2 = pid->e_k1;
    pid->e_k1 = e_k;
    pid->u_i_prev = u_i_cand;
    pid->u_d_prev = u_d;
    pid->u_prev = u_out;

    return u_out;
}

void StateSpace_Init(StateSpace_Ctrl_t *ss) {
    ss->G[0][0] =  0.0f;        ss->G[0][1] = 1.0f;
    ss->G[1][0] = -0.81873075f; ss->G[1][1] = 1.81873075f;

    ss->H[0] = 0.0f;
    ss->H[1] = 1.0f;

    ss->C[0] = 0.02190387f;
    ss->C[1] = 0.02341344f;

    ss->K_x[0] = -1.309000f;
    ss->K_x[1] =  1.668700f;
    ss->K_i    =  9.930000f;

    ss->L[0] = 33.185400f;
    ss->L[1] = 38.051200f;

    ss->x_hat[0] = 0.0f;
    ss->x_hat[1] = 0.0f;
    ss->x_int    = 0.0f;
}

float StateSpace_Update(StateSpace_Ctrl_t *ss, float theta_ref, float theta_meas) {
    float e_k = theta_ref - theta_meas;

    // 1. Hukum Kendali State Feedback + Augmented Integrator
    float u_unsat = -(ss->K_x[0] * ss->x_hat[0] + ss->K_x[1] * ss->x_hat[1])
                    + (ss->K_i * ss->x_int);
    float u_out = u_unsat;

    // 2. Clamping pada Augmented Integrator saat saturasi +-24V
    if (u_unsat > U_MAX_VOLT) {
        u_out = U_MAX_VOLT;
        if (e_k <= 0.0f) ss->x_int += e_k;
    } else if (u_unsat < U_MIN_VOLT) {
        u_out = U_MIN_VOLT;
        if (e_k >= 0.0f) ss->x_int += e_k;
    } else {
        ss->x_int += e_k;
    }

    // 3. Pembaruan Prediction State Observer: x_hat(k+1) = G*x_hat + H*u + L*(y - C*x_hat)
    float y_hat = ss->C[0] * ss->x_hat[0] + ss->C[1] * ss->x_hat[1];
    float innov = theta_meas - y_hat;

    float x0_next = ss->G[0][0] * ss->x_hat[0] + ss->G[0][1] * ss->x_hat[1]
                    + ss->H[0] * u_out + ss->L[0] * innov;
    float x1_next = ss->G[1][0] * ss->x_hat[0] + ss->G[1][1] * ss->x_hat[1]
                    + ss->H[1] * u_out + ss->L[1] * innov;

    ss->x_hat[0] = x0_next;
    ss->x_hat[1] = x1_next;

    return u_out;
}

// ============================================================================
// KONVERSI FIXED-POINT 16-BIT (Q15) UNTUK ANALISIS MODUL E
// ============================================================================
int16_t Float_To_Q15(float val) {
    if (val >= 0.999969f) return 32767;
    if (val <= -1.0f)     return -32768;
    return (int16_t)(val * 32768.0f);
}

float Q15_To_Float(int16_t val) {
    return (float)val / 32768.0f;
}

// ============================================================================
// TIMER INTERRUPT SERVICE ROUTINE (DIBANGKITKAN PRESISI SETIAP Ts = 0.05 s)
// ============================================================================
extern "C" void Timer_ISR_Control_Loop(void) {
    // 1. Akuisisi posisi sudut poros dari ADC (10-bit atau 12-bit)
    float theta_meas = HAL_Read_ADC_Position(g_adc_resolution);

    // 2. Eksekusi algoritma pengendali aktif
    float u_control = 0.0f;
    if (g_active_mode == 0) {
        u_control = PID_Update_Clamping(&pid_ctrl, g_theta_ref, theta_meas);
    } else {
        u_control = StateSpace_Update(&ss_ctrl, g_theta_ref, theta_meas);
    }

    // 3. Keluarkan sinyal tegangan kendali ke aktuator (PWM/DAC)
    HAL_Write_PWM_Voltage(u_control);

    // [HARDWARE TARGET]: Bersihkan flag interrupt timer (mis. TIM2->SR &= ~TIM_SR_UIF)
}
