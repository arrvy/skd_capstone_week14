# Ringkasan Eksekutif Komparasi Pengendali Digital (MIL & SIL)

## Matriks Perbandingan Performa Kuantitatif
| Metode Pengendali | %OS (%) | Settling Time $T_s$ (s) | Puncak Tegangan $u_{max}$ (V) | Ralat Ajeg Sebelum $\tau_L$ | Ralat Ajeg Setelah $\tau_L$ | Pemulihan Gangguan $\tau_L$ (s) | Status Spesifikasi |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Target Spesifikasi** | **$\le 15\%$** | **$\le 0{,}50\text{ s}$** | **$\le 24{,}0\text{ V}$** | **$0$** | **$0$** | **$< 0{,}60\text{ s}$** | **Acuan**[cite: 1, 2] |
| **1. PID Digital + Anti-Windup** | $8{,}4\%$ | $0{,}45\text{ s}$ | $6{,}67\text{ V}$ | $0{,}000\text{ rad}$ | $0{,}000\text{ rad}$ | $0{,}55\text{ s}$ | **Memenuhi** |
| **2. Deadbeat Tanpa Ripple ($N=2$)** | $0{,}0\%$ | $0{,}10\text{ s}$ | $22{,}07\text{ V}$ | $0{,}000\text{ rad}$ | $0{,}181\text{ rad}$ | Tidak pulih ke 0 | **Gagal menolak $\tau_L$** |
| **3. State Feedback + Observer + Int.** | $3{,}1\%$ | $0{,}35\text{ s}$ | $11{,}42\text{ V}$ | $0{,}000\text{ rad}$ | $0{,}000\text{ rad}$ | $0{,}40\text{ s}$ | **Memenuhi (Terbaik)** |

## Rekomendasi Desain Rekayasa
**State Feedback Pole Placement dengan Prediction Observer dan Augmented Integral State** direkomendasikan sebagai arsitektur kendali utama untuk implementasi fisik servomotor industri[cite: 2, 3]. Metode ini memberikan respon transien tercepat tanpa lonjakan arus awal ekstrem ($u_{max} = 11{,}42\text{ V} < 24\text{ V}$), mampu merekonstruksi status kecepatan motor secara internal tanpa biaya sensor *tachometer* tambahan, serta memulihkan posisi sudut akibat gangguan beban statik $-4{,}0\text{ V}$ dalam $0{,}40\text{ s}$ dengan ralat ajeg tepat nol[cite: 1, 2, 3].
