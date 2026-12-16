# Uji Komparasi & Implementasi Pengendali Digital pada Servomotor Industri (TKE223153)

Repositori ini berisi paket rekayasa lengkap Tugas Besar mata kuliah **Sistem Kendali Digital (TKE223153)** Jurusan Teknik Elektro, Universitas Jenderal Soedirman. Pengembangan mengikuti alur verifikasi **Model-in-the-Loop (MIL)**, **Software-in-the-Loop (SIL)**, dan kesiapan **Hardware/Processor-in-the-Loop (XIL)**[cite: 1, 3].

## Arsitektur Verifikasi (V-Model)
1. **MIL (`mil_simulation/simulasi_komparasi.m`):** Pemodelan kontinu $G(s) = \frac{20}{s(s+4)}$ yang didiskritisasi menggunakan Zero-Order Hold (ZOH) pada $T_s = 0{,}05\text{ s}$[cite: 1]. Menguji tiga algoritma kendali (PID Inkremental + Clamping Anti-Windup, Deadbeat Tanpa Ripple $N=2$, dan State Feedback Pole Placement + Prediction Observer + Augmented Integrator) di bawah saturasi aktuator $\pm 24\text{ V}$, kuantisasi ADC 10-bit vs 12-bit, serta gangguan torsi beban $\tau_L = -4{,}0\text{ V}$ pada $t = 2{,}5\text{ s}$[cite: 1, 2, 3].
2. **SIL (`sil_firmware/`):** Translasi hukum kendali diskrit ke dalam bahasa C/C++ deterministik berbasis *Timer Interrupt Service Routine* (`Timer_ISR_Control_Loop()`) dengan proteksi *clamping anti-windup* dan verifikasi pergeseran pole aritmetika *fixed-point* 16-bit (Q15)[cite: 3].
3. **XIL Readiness:** Pemetaan langsung register ADC 12-bit (0–5 V $\rightarrow$ 0–2 rad) dan register PWM/DAC diferensial ($\pm 24\text{ V}$) untuk mikrokontroler STM32F4 / ESP32[cite: 1, 3].

## Cara Menjalankan
1. **Simulasi & Ekspor Grafik (MIL):** Buka `mil_simulation/simulasi_komparasi.m` di GNU Octave atau MATLAB, lalu jalankan. Skrip akan mencetak seluruh parameter matematis dan menyimpan grafik resolusi tinggi ke `docs_latex/figures/`.
2. **Kompilasi Laporan & Slide:** Buka file `.tex` di folder `docs_latex/` menggunakan TeXstudio (compiler `pdfLaTeX`), jalankan build 2 kali.
