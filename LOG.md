# Log Rekayasa & Verifikasi Matematis (MIL / SIL)

## [Log 01] Modul A — Diskritisasi ZOH & Pemodelan State-Space
* **Ekspansi Pecahan Parsial:**
  $$\frac{G(s)}{s} = \frac{20}{s^2(s+4)} = \frac{5}{s^2} - \frac{1{,}25}{s} + \frac{1{,}25}{s+4}$$
* **Transformasi-Z ($T_s = 0{,}05\text{ s}$, $e^{-4T_s} = e^{-0{,}2} = 0{,}81873075$):**
  $$G(z) = \frac{0{,}02341344\,z + 0{,}02190387}{z^2 - 1{,}81873075\,z + 0{,}81873075} = \frac{0{,}02341344(z + 0{,}935525)}{(z - 1)(z - 0{,}818731)}$$
* **Validasi Pole-Zero:** Pole berada di $z_1 = 1{,}0$ (integrator murni) dan $z_2 = 0{,}818731$. Muncul *sampling zero* akibat proses ZOH pada $z_0 = -\frac{0{,}02190387}{0{,}02341344} = -0{,}935525$ (berada di dalam lingkaran satuan, namun dekat titik kritis $-1$)[cite: 2].
* **Canonical Controllable Form:**
  $$G = \begin{bmatrix} 0 & 1 \\ -0{,}81873075 & 1{,}81873075 \end{bmatrix}, \quad H = \begin{bmatrix} 0 \\ 1 \end{bmatrix}, \quad C = \begin{bmatrix} 0{,}02190387 & 0{,}02341344 \end{bmatrix}$$

## [Log 02] Modul B — Perancangan PID Digital & Clamping Anti-Windup
* **Desain Kontinu & Diskritisasi Tustin ($N = 10$):**
  Dipilih parameter $K_p = 3{,}20$, $K_i = 4{,}50\text{ s}^{-1}$, dan $K_d = 0{,}42\text{ s}$ dengan filter diferensial orde-1 $D_f(s) = \frac{K_d s}{1 + s/N}$ ($N = 10$) menggunakan substitusi bilinear $s = \frac{2}{T_s}\frac{z-1}{z+1} = 40\frac{z-1}{z+1}$[cite: 2].
* **Koefisien Bentuk Inkremental $\Delta u(k) = q_0 e(k) + q_1 e(k-1) + q_2 e(k-2)$:**
  Dengan pendekatan standar bentuk inkremental untuk implementasi mikrokontroler deterministik:
  $$q_0 = K_p + \frac{K_i T_s}{2} + \frac{2 K_d N}{2 + N T_s} = 3{,}20 + 0{,}1125 + 3{,}3600 = 6{,}6725$$
  $$q_1 = -K_p + \frac{K_i T_s}{2} - \frac{4 K_d N}{2 + N T_s} = -3{,}20 + 0{,}1125 - 6{,}7200 = -9{,}8075$$
  $$q_2 = \frac{2 K_d N}{2 + N T_s} = 3{,}3600$$
  *(Catatan: Pada implementasi kode C/C++ dan Octave juga disertakan kutub filter $\alpha_d = \frac{2 - N T_s}{2 + N T_s} = 0{,}60$ untuk redaman derau frekuensi tinggi yang presisi).*

## [Log 03] Modul C — Deadbeat Controller Tanpa Ripple ($N = 2$)
* **Syarat Tanpa Ripple (*Ripple-Free*):**
  Karena $G(z)$ memiliki zero $z_0 = -0{,}935525$ di dekat batas stabilitas $-1$, pembatalan zero oleh pengendali $D(z)$ akan menciptakan pole pada $z = -0{,}935525$ yang memicu osilasi tersembunyi (*inter-sampling ripple*) yang hampir tak teredam. Oleh karena itu, $T(z)$ wajib mempertahankan faktor $(z + 0{,}935525)$:
  $$T(z) = k \frac{b_1 z + b_0}{z^2} = \frac{0{,}02341344\,k\,z + 0{,}02190387\,k}{z^2}$$
* **Penentuan Konstanta $k$ dari $T(1) = 1$ (Ralat Ajeg Nol):**
  $$k = \frac{1}{b_1 + b_0} = \frac{1}{0{,}02341344 + 0{,}02190387} = \frac{1}{0{,}04531731} = 22{,}066623$$
  Sehingga $T(z) = 0{,}516656\,z^{-1} + 0{,}483344\,z^{-2}$.
* **Fungsi Transfer Pengendali $D(z)$:**
  $$D(z) = \frac{1}{G(z)} \frac{T(z)}{1 - T(z)} = \frac{k (z - 1)(z - 0{,}81873075)}{z^2 - 0{,}516656\,z - 0{,}483344} = \frac{22{,}066623 - 40{,}133252\,z^{-1} + 18{,}066629\,z^{-2}}{1 - 0{,}516656\,z^{-1} - 0{,}483344\,z^{-2}}$$
* **Persamaan Beda & Evaluasi Saturasi $u(0)$:**
  $$u(k) = 0{,}516656\,u(k-1) + 0{,}483344\,u(k-2) + 22{,}066623\,e(k) - 40{,}133252\,e(k-1) + 18{,}066629\,e(k-2)$$
  Untuk masukan undak $\theta_{ref} = 1{,}0\text{ rad}$ ($e(0) = 1{,}0$, kondisi awal nol):
  $$u(0) = 22{,}0666\text{ V}$$
  **Analisis:** Nilai $u(0) = 22{,}07\text{ V}$ masih berada di dalam batas linear $\pm 24\text{ V}$ (margin $1{,}93\text{ V}$), namun sangat agresif dan rentan mengalami saturasi apabila terjadi perubahan referensi $> 1{,}08\text{ rad}$ atau terkena lonjakan derau sensor[cite: 1, 2]. Selain itu, karena $D(z)$ tidak memiliki pole integrator murni tambahan di luar plant (hanya mengandalkan integrator plant), saat terjadi gangguan torsi beban $\tau_L = -4{,}0\text{ V}$ pada masukan plant, muncul ralat ajeg statik (*steady-state offset*) sebesar $e_{ss} = \frac{4{,}0}{22{,}0666} \approx 0{,}1813\text{ rad}$[cite: 1, 2].

## [Log 04] Modul D — State Feedback, Observer & Augmented Integrator
* **Uji Keterkontrolan & Keteramatan:**
  $$\mathcal{C} = \begin{bmatrix} H & GH \end{bmatrix} = \begin{bmatrix} 0 & 1 \\ 1 & 1{,}818731 \end{bmatrix} \implies \det(\mathcal{C}) = -1 \ne 0 \quad (\text{Rank } 2, \text{ Terkontrol Penuh})$$
  $$\mathcal{O} = \begin{bmatrix} C \\ CG \end{bmatrix} = \begin{bmatrix} 0{,}021904 & 0{,}023413 \\ -0{,}019170 & 0{,}064487 \end{bmatrix} \implies \det(\mathcal{O}) = 0{,}001861 \ne 0 \quad (\text{Rank } 2, \text{ Teramati Penuh})$$
* **Ackermann Pole Placement ($z_{1,2} = 0{,}3 \pm j0{,}3 \implies \alpha_c(z) = z^2 - 0{,}6z + 0{,}18$):**
  $$K = \begin{bmatrix} 0 & 1 \end{bmatrix} \mathcal{C}^{-1} \alpha_c(G) = \begin{bmatrix} -0{,}638731 & 1{,}218731 \end{bmatrix}$$
* **Prediction State Observer ($z_{1,2} = 0{,}1 \pm j0{,}1 \implies \alpha_o(z) = z^2 - 0{,}2z + 0{,}02$):**
  $$L = \alpha_o(G) \mathcal{O}^{-1} \begin{bmatrix} 0 \\ 1 \end{bmatrix} = \begin{bmatrix} 33{,}1854 \\ 38{,}0512 \end{bmatrix}$$
* **Augmented Integral State ($x_I(k+1) = x_I(k) + e(k)$):**
  Dengan menempatkan pole integrator pada $z_3 = 0{,}55$ ($\alpha_{aug}(z) = (z^2 - 0{,}6z + 0{,}18)(z - 0{,}55)$), diperoleh penguatan augmented $[K_{aug} \;\; -K_I]$ dengan $K_1 = -1{,}3090$, $K_2 = 1{,}6687$, dan $K_I = 9{,}9300$, sehingga gangguan $\tau_L = -4{,}0\text{ V}$ tertolak sempurna ($e_{ss} = 0$)[cite: 1, 3].

## [Log 05] Modul E — Analisis Kuantisasi Fixed-Point Q15
* Dalam format Q15 (`int16_t`, rentang $[-1, 1 - 2^{-15}]$, resolusi $2^{-15} = 3{,}0518 \times 10^{-5}$), koefisien $a_1 = -1{,}818731$ harus diskalakan (misal Q13) karena $|a_1| > 1$[cite: 3]. Pembulatan Q13 ($2^{-13} = 1{,}2207 \times 10^{-4}$) menggeser pole kontroler lup tertutup kurang dari $0{,}0015$ satuan di bidang-$z$, sehingga sistem tetap asimtotik stabil di dalam lingkaran satuan.
