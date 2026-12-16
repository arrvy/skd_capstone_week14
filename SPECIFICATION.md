# Spesifikasi Rekayasa & Batasan Sistem

## 1. Model Plant & Pencuplikan
* **Fungsi Transfer Kontinu:** $G(s) = \frac{\Theta(s)}{V_a(s)} = \frac{20}{s(s+4)} \left[\frac{\text{rad}}{\text{V}\cdot\text{s}}\right]$[cite: 1]
* **Periode Pencuplikan ($T_s$):** $0{,}05\text{ detik}$ ($f_s = 20\text{ Hz}$) via D/A Zero-Order Hold (ZOH)[cite: 1].

## 2. Batasan Fisik Perangkat Keras
* **Saturasi Aktuator:** $-24{,}0\text{ V} \le u(k) \le +24{,}0\text{ V}$ (*hard saturation*)[cite: 1].
* **Sensor Posisi (ADC):** Rentang tegangan $0\text{--}5\text{ V}$ memetakan sudut $0\text{--}2\text{ rad}$ (sensitivitas $2{,}5\text{ V/rad}$)[cite: 1].
  * **ADC 10-bit ($2^{10}=1024$ level):** $V_{LSB} = \frac{5}{1024} = 4{,}8828\text{ mV}$ ($\Delta\theta = 1{,}9531\text{ mrad}$), daya derau kuantisasi $\sigma_e^2 = \frac{V_{LSB}^2}{12} = 1{,}9868 \times 10^{-6}\text{ V}^2$[cite: 1, 3].
  * **ADC 12-bit ($2^{12}=4096$ level):** $V_{LSB} = \frac{5}{4096} = 1{,}2207\text{ mV}$ ($\Delta\theta = 0{,}4883\text{ mrad}$), daya derau kuantisasi $\sigma_e^2 = \frac{V_{LSB}^2}{12} = 1{,}2418 \times 10^{-7}\text{ V}^2$[cite: 1, 3].
* **Gangguan Torsi Beban Statik:** $\tau_L = -4{,}0\text{ V}$ (ekuivalen tegangan angker) diterapkan secara undak pada $t = 2{,}5\text{ s}$[cite: 1].

## 3. Target Kriteria Performansi Lup Tertutup
| Parameter | Target | Metode Evaluasi |
| :--- | :--- | :--- |
| Referensi Undak ($\theta_{ref}$) | $1{,}0\text{ rad}$ | Step input pada $t = 0\text{ s}$[cite: 2] |
| Settling Time ($T_s$, pita 2\%) | $\le 0{,}50\text{ s}$ | Waktu saat $|\theta(t) - 1{,}0| \le 0{,}02\text{ rad}$[cite: 2] |
| Percent Overshoot ($\%OS$) | $\le 15\%$ | $\frac{\theta_{max} - 1{,}0}{1{,}0} \times 100\%$[cite: 2] |
| Ralat Ajeg ($e^*(\infty)$) | $0\text{ rad}$ | Diukur sebelum dan sesudah gangguan[cite: 2] |
| Waktu Pemulihan Gangguan | $< 0{,}60\text{ s}$ | Waktu kembali ke pita $\pm 2\%$ setelah $t = 2{,}5\text{ s}$[cite: 2] |
