%% ========================================================================
%  TKE223153 - SISTEM KENDALI DIGITAL (UNIVERSITAS JENDERAL SOEDIRMAN)
%  Skrip Simulasi Komparatif Terpadu (MIL): PID vs Deadbeat vs State-Space
%  Plant: G(s) = 20 / (s(s+4)), Ts = 0.05 s, Saturasi = +-24 V
%% ========================================================================
clear; clc; close all;

% Menentukan path absolut ke folder ../docs_latex/figures relatif terhadap skrip ini
script_dir = fileparts(mfilename('fullpath'));
fig_dir = fullfile(script_dir, '..', 'docs_latex', 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

%% 1. MODUL A: PEMODELAN DISKRIT & ANALISIS SISTEM TERBUKA
Ts = 0.05;
num_s = 20;
den_s = [1 4 0];
G_s = tf(num_s, den_s);

% Diskritisasi ZOH
G_z = c2d(G_s, Ts, 'zoh');
[b_vec, a_vec] = tfdata(G_z, 'v');
b1 = b_vec(2); b0 = b_vec(3);
a1 = a_vec(2); a0 = a_vec(3);

fprintf('=== MODUL A: PEMODELAN DISKRIT ===\n');
fprintf('G(z) = (%.8f z + %.8f) / (z^2 + %.8f z + %.8f)\n', b1, b0, a1, a0);
fprintf('Poles G(z) : %.6f, %.6f\n', roots(a_vec));
fprintf('Zero  G(z) : %.6f (Sampling Zero)\n\n', -b0/b1);

% Controllable Canonical Form
G = [0, 1; -a0, -a1];
H = [0; 1];
C = [b0, b1];

%% 2. MODUL B: PERANCANGAN PID DIGITAL INKREMENTAL + FILTER N + ANTI-WINDUP
Kp = 3.20;
Ki = 4.50;
Kd = 0.42;
N  = 10; % Koefisien filter diferensial orde-1 (N = 8~10)

% Koefisien Tustin untuk bagian Integral & Derivatif terfilter
alpha_d = (2 - N*Ts) / (2 + N*Ts);
beta_d  = (2 * Kd * N) / (2 + N*Ts);

% Koefisien bentuk inkremental standar: du(k) = q0*e(k) + q1*e(k-1) + q2*e(k-2)
q0 = Kp + (Ki*Ts)/2 + beta_d;
q1 = -Kp + (Ki*Ts)/2 - 2*beta_d;
q2 = beta_d;

fprintf('=== MODUL B: PID DIGITAL INKREMENTAL ===\n');
fprintf('Kp = %.2f, Ki = %.2f, Kd = %.2f, N = %d\n', Kp, Ki, Kd, N);
fprintf('q0 = %.6f, q1 = %.6f, q2 = %.6f\n\n', q0, q1, q2);

%% 3. MODUL C: DEADBEAT CONTROLLER TANPA RIPPLE (N = 2)
k_db = 1 / (b1 + b0);
u0_db = k_db * 1.0; % Input undak 1.0 rad

fprintf('=== MODUL C: DEADBEAT TANPA RIPPLE ===\n');
fprintf('Konstanta k = %.6f\n', k_db);
fprintf('Puncak sinyal kendali awal u(0) = %.4f V (Batas: +-24 V)\n\n', u0_db);

%% 4. MODUL D: STATE FEEDBACK, PREDICTION OBSERVER & AUGMENTED INTEGRATOR
% Uji Controllability & Observability
Co = [H, G*H];
Ob = [C; C*G];
fprintf('=== MODUL D: STATE-SPACE & OBSERVER ===\n');
fprintf('Rank Controllability = %d (det = %.4f)\n', rank(Co), det(Co));
fprintf('Rank Observability   = %d (det = %.6f)\n', rank(Ob), det(Ob));

% Pole Placement Kontroler (z = 0.3 +- j0.3) via Formula Ackermann
p_ctrl = [0.3 + 0.3j, 0.3 - 0.3j];
poly_c = poly(p_ctrl);
phi_c  = G^2 + poly_c(2)*G + poly_c(3)*eye(2);
K_sf   = [0, 1] * inv(Co) * phi_c;

% Prediction State Observer (z = 0.1 +- j0.1)
p_obs  = [0.1 + 0.1j, 0.1 - 0.1j];
poly_o = poly(p_obs);
phi_o  = G^2 + poly_o(2)*G + poly_o(3)*eye(2);
L_obs  = phi_o * inv(Ob) * [0; 1];

% Augmented System dengan Integral State: xI(k+1) = xI(k) + (r(k) - y(k))
G_aug = [G, zeros(2,1); -C, 1];
H_aug = [H; 0];
Co_aug = [H_aug, G_aug*H_aug, (G_aug^2)*H_aug];
p_aug = [0.3 + 0.3j, 0.3 - 0.3j, 0.55];
poly_aug = poly(p_aug);
phi_aug = G_aug^3 + poly_aug(2)*(G_aug^2) + poly_aug(3)*G_aug + poly_aug(4)*eye(3);
K_aug = [0, 0, 1] * inv(Co_aug) * phi_aug;
K_x = K_aug(1:2);
K_i = -K_aug(3); % Tanda positif untuk akumulasi error

fprintf('K (Ackermann) = [%.6f, %.6f]\n', K_sf(1), K_sf(2));
fprintf('L (Observer)  = [%.6f; %.6f]\n', L_obs(1), L_obs(2));
fprintf('K_aug (State) = [%.6f, %.6f], K_I = %.6f\n\n', K_x(1), K_x(2), K_i);

%% 5. MODUL E: KUANTISASI ADC (10-BIT VS 12-BIT) & FIXED-POINT Q15
Vref = 5.0;
Vlsb_10 = Vref / (2^10);
Vlsb_12 = Vref / (2^12);
noise_10 = (Vlsb_10^2) / 12;
noise_12 = (Vlsb_12^2) / 12;

fprintf('=== MODUL E: KUANTISASI ADC ===\n');
fprintf('ADC 10-bit: V_LSB = %.4f mV, Var = %.4e V^2\n', Vlsb_10*1e3, noise_10);
fprintf('ADC 12-bit: V_LSB = %.4f mV, Var = %.4e V^2\n\n', Vlsb_12*1e3, noise_12);

%% 6. SIMULASI KOMPARATIF TERTUTUP (t = 0 s.d. 4.0 s, gangguan di t = 2.5 s)
t_end = 4.0;
t = 0:Ts:t_end;
N_steps = length(t);
r_ref = 1.0;
U_MAX = 24.0;
U_MIN = -24.0;

% Fungsi bantu kuantisasi ADC (0-2 rad -> 0-5V)
quantize_adc = @(theta, bits) round(min(max(theta,0),2)/2 * (2^bits - 1)) / (2^bits - 1) * 2;

% --- Simulasi 1: PID Digital + Filter + Clamping Anti-Windup (ADC 12-bit) ---
x_pid = [0; 0];
y_pid = zeros(1, N_steps); u_pid = zeros(1, N_steps);
e_prev = 0; ui_prev = 0; ud_prev = 0;

for k = 1:N_steps
    y_meas = quantize_adc(C * x_pid, 12);
    y_pid(k) = C * x_pid;
    ek = r_ref - y_meas;
    
    up = Kp * ek;
    ui = ui_prev + (Ki*Ts/2)*(ek + e_prev);
    ud = alpha_d * ud_prev + beta_d * (ek - e_prev);
    
    u_unsat = up + ui + ud;
    if u_unsat > U_MAX
        uk = U_MAX;
        if ek > 0, ui = ui_prev; end % Clamping Anti-Windup
    elseif u_unsat < U_MIN
        uk = U_MIN;
        if ek < 0, ui = ui_prev; end
    else
        uk = u_unsat;
    end
    
    u_pid(k) = uk;
    tau_L = -4.0 * (t(k) >= 2.5);
    x_pid = G * x_pid + H * (uk + tau_L);
    e_prev = ek; ui_prev = ui; ud_prev = ud;
end

% --- Simulasi 2: Deadbeat Controller Tanpa Ripple (ADC 12-bit) ---
x_db = [0; 0];
y_db = zeros(1, N_steps); u_db = zeros(1, N_steps);
e1_db = 0; e2_db = 0; u1_db = 0; u2_db = 0;

for k = 1:N_steps
    y_meas = quantize_adc(C * x_db, 12);
    y_db(k) = C * x_db;
    ek = r_ref - y_meas;
    
    u_unsat = (b1+b0)*k_db*u1_db + (1 - (b1+b0)*k_db)*u2_db ...
              + k_db*(ek + a1*e1_db + a0*e2_db);
    uk = min(max(u_unsat, U_MIN), U_MAX);
    
    u_db(k) = uk;
    tau_L = -4.0 * (t(k) >= 2.5);
    x_db = G * x_db + H * (uk + tau_L);
    e2_db = e1_db; e1_db = ek;
    u2_db = u1_db; u1_db = uk;
end

% --- Simulasi 3: State Feedback + Prediction Observer + Integrator (ADC 12-bit) ---
x_sf = [0; 0];
x_hat = [0; 0];
x_int = 0;
y_sf = zeros(1, N_steps); u_sf = zeros(1, N_steps);

for k = 1:N_steps
    y_meas = quantize_adc(C * x_sf, 12);
    y_sf(k) = C * x_sf;
    ek = r_ref - y_meas;
    
    u_unsat = -K_x * x_hat + K_i * x_int;
    if u_unsat > U_MAX
        uk = U_MAX;
        if ek <= 0, x_int = x_int + ek; end
    elseif u_unsat < U_MIN
        uk = U_MIN;
        if ek >= 0, x_int = x_int + ek; end
    else
        uk = u_unsat;
        x_int = x_int + ek;
    end
    
    u_sf(k) = uk;
    tau_L = -4.0 * (t(k) >= 2.5);
    
    % Update Observer & Plant
    y_hat = C * x_hat;
    x_hat = G * x_hat + H * uk + L_obs * (y_meas - y_hat);
    x_sf  = G * x_sf + H * (uk + tau_L);
end

%% 7. HITUNG & CETAK METRIK PERFORMA UNTUK TABEL LAPORAN
idx_25 = find(t >= 2.5, 1);
methods = {'PID + Anti-Windup', 'Deadbeat (N=2)', 'State Feedback + Obs.'};
Y_all = {y_pid, y_db, y_sf};
U_all = {u_pid, u_db, u_sf};

fprintf('=== RINGKASAN METRIK KUANTITATIF (UNTUK TABEL BAB V) ===\n');
fprintf('%-24s | %8s | %8s | %9s | %10s | %10s\n', ...
        'Metode', '%OS (%)', 'Ts (s)', 'u_max (V)', 'ess_post', 'Pulih (s)');
fprintf('%s\n', repmat('-', 1, 82));

for m = 1:3
    ym = Y_all{m};
    um = U_all{m};
    
    % Sebelum gangguan (t < 2.5 s)
    y_pre = ym(1:idx_25-1);
    t_pre = t(1:idx_25-1);
    os_pct = max(0, (max(y_pre) - r_ref)/r_ref * 100);
    unsettled_pre = find(abs(y_pre - r_ref) > 0.02*r_ref);
    if isempty(unsettled_pre)
        ts_val = 0;
    else
        ts_val = t_pre(min(unsettled_pre(end)+1, length(t_pre)));
    end
    
    % Sesudah gangguan (t >= 2.5 s)
    y_post = ym(idx_25:end);
    t_post = t(idx_25:end) - 2.5;
    ess_post = abs(r_ref - y_post(end));
    unsettled_post = find(abs(y_post - r_ref) > 0.02*r_ref);
    if isempty(unsettled_post)
        t_rec = 0;
    elseif unsettled_post(end) == length(y_post)
        t_rec = NaN; % Tidak pulih dalam 1.5 s
    else
        t_rec = t_post(unsettled_post(end)+1);
    end
    
    fprintf('%-24s | %7.2f%% | %7.2fs | %8.2fV | %9.4fr | %9.2fs\n', ...
            methods{m}, os_pct, ts_val, max(abs(um)), ess_post, t_rec);
end
fprintf('\n');

%% 8. GENERATE & EKSPOR GRAFIK UNTUK LAPORAN LATEX
% Gambar 2: Peta Pole-Zero G(z) (Manual Unit Circle agar tidak terpotong)
fig1 = figure('Visible', 'off');
[p_gz, z_gz] = pzmap(G_z);
theta_uc = linspace(0, 2*pi, 360);
plot(cos(theta_uc), sin(theta_uc), 'k--', 'LineWidth', 1.1); hold on;
plot(real(p_gz), imag(p_gz), 'bx', 'MarkerSize', 10, 'LineWidth', 2.2);
plot(real(z_gz), imag(z_gz), 'ro', 'MarkerSize', 10, 'LineWidth', 2.2);
xline(0, 'Color', [0.7 0.7 0.7]);
yline(0, 'Color', [0.7 0.7 0.7]);
grid on; axis equal;
xlim([-1.3 1.3]); ylim([-1.3 1.3]);
xlabel('Real Axis'); ylabel('Imaginary Axis');
title('Peta Pole-Zero Sistem Terbuka G(z) (Ts = 0.05 s)');
legend('Lingkaran Satuan', 'Pole G(z)', 'Sampling Zero G(z)', 'Location', 'Northwest');
print(fig1, fullfile(fig_dir, 'fig2_pzmap.png'), '-dpng', '-r300');


% Gambar 3: Perbandingan Respon Posisi Sudut theta(t)
fig2 = figure('Visible', 'off');
plot(t, ones(size(t)), 'k--', 'LineWidth', 1.2); hold on;
plot(t, y_pid, 'b-', 'LineWidth', 1.8);
plot(t, y_db, 'r-.', 'LineWidth', 1.8);
plot(t, y_sf, 'g-', 'LineWidth', 2.0);
xline(2.5, 'm:', 'Gangguan \tau_L = -4 V', 'LineWidth', 1.2);
grid on; xlabel('Waktu t (detik)'); ylabel('Posisi Sudut \theta(t) [rad]');
title('Komparasi Respon Undak & Penolakan Gangguan Beban');
legend('Referensi (1.0 rad)', 'PID Inkremental + Anti-Windup', ...
       'Deadbeat Tanpa Ripple (N=2)', 'State Feedback + Observer + Int.', ...
       'Location', 'Southeast');
ylim([0 1.35]);
print(fig2, fullfile(fig_dir, 'fig3_respon_theta.png'), '-dpng', '-r300');

% Gambar 4: Perbandingan Sinyal Kendali Tegangan u(t)
fig3 = figure('Visible', 'off');
plot(t, u_pid, 'b-', 'LineWidth', 1.6); hold on;
plot(t, u_db, 'r-.', 'LineWidth', 1.6);
plot(t, u_sf, 'g-', 'LineWidth', 1.8);
yline(24, 'k--', '+24 V (Saturasi)');
yline(-24, 'k--', '-24 V (Saturasi)');
xline(2.5, 'm:', 'LineWidth', 1.2);
grid on; xlabel('Waktu t (detik)'); ylabel('Tegangan Kendali u(t) [Volt]');
title('Komparasi Sinyal Kendali & Batas Saturasi Aktuator (\pm 24 V)');
legend('PID Digital', 'Deadbeat (N=2)', 'State Feedback + Observer', 'Location', 'Northeast');
ylim([-28 28]);
print(fig3, fullfile(fig_dir, 'fig4_sinyal_u.png'), '-dpng', '-r300');

fprintf('Simulasi selesai! Grafik berhasil disimpan di:\n%s\n', fig_dir);
