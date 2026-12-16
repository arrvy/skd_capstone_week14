#ifndef DIGITAL_CONTROLLER_H
#define DIGITAL_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>

// Spesifikasi Perangkat Keras & Pencuplikan
#define TS_SEC              0.05f       // Periode pencuplikan 50 ms (20 Hz)
#define U_MAX_VOLT          24.0f       // Batas saturasi atas driver motor (+24 V)
#define U_MIN_VOLT         -24.0f       // Batas saturasi bawah driver motor (-24 V)
#define ADC_VREF            5.0f        // Tegangan referensi ADC (5.0 V)
#define THETA_MAX_RAD       2.0f        // Rentang sudut maksimum (0 - 2 rad)

// Struktur State Pengendali PID Digital dengan Filter & Clamping Anti-Windup
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float alpha_d;      // Koefisien filter diferensial orde-1 (N = 10)
    float beta_d;
    float q0, q1, q2;   // Koefisien bentuk inkremental
    float e_k1;
    float e_k2;
    float u_i_prev;
    float u_d_prev;
    float u_prev;
} PID_Digital_t;

// Struktur State Feedback + Prediction Observer + Augmented Integrator
typedef struct {
    float G[2][2];
    float H[2];
    float C[2];
    float K_x[2];
    float K_i;
    float L[2];
    float x_hat[2];     // Estimasi state [posisi; kecepatan]
    float x_int;        // Augmented integral state
} StateSpace_Ctrl_t;

// Prototipe Fungsi
void PID_Init(PID_Digital_t *pid);
float PID_Update_Clamping(PID_Digital_t *pid, float theta_ref, float theta_meas);

void StateSpace_Init(StateSpace_Ctrl_t *ss);
float StateSpace_Update(StateSpace_Ctrl_t *ss, float theta_ref, float theta_meas);

int16_t Float_To_Q15(float val);
float Q15_To_Float(int16_t val);

#endif // DIGITAL_CONTROLLER_H
