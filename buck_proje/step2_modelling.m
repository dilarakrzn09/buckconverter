% step2_modelling.m - Adim 2: Modelleme
% Anahtarli (ON/OFF) buck modeli ile ortalama modeli karsilastirir,
% ripple ve CCM kontrolu yapar.
clear; clc; close all;
params;

%% 1) Ripple ve CCM kontrolu
IL0 = Vout/R;                          % ortalama induktor akimi [A]
dIL = (Vin - Vout)*D/(L*fsw);          % induktor akim ripple'i (tepeden tepeye) [A]
dVC = dIL/(8*C*fsw);                   % cikis gerilimi ripple'i (tepeden tepeye) [V]

fprintf('D = %.4f\n', D);
fprintf('IL0 = %.3f A, dIL = %.3f A (%.1f %% of IL0)\n', IL0, dIL, 100*dIL/IL0);
fprintf('dVC = %.2f mV\n', dVC*1e3);
if IL0 > dIL/2
    disp('CCM saglaniyor (iL sifira dusmuyor).');
else
    disp('UYARI: DCM, model gecersiz.');
end

%% 2) Durum denklemleri: x = [iL; vC]
f_on  = @(t,x) [ (Vin - x(2))/L ;  (x(1) - x(2)/R)/C ];   % anahtar kapali
f_off = @(t,x) [ (   - x(2))/L ;  (x(1) - x(2)/R)/C ];    % anahtar acik
f_avg = @(t,x) [ (D*Vin - x(2))/L ; (x(1) - x(2)/R)/C ];  % ortalama model

%% 3) Anahtarli model simulasyonu (her periyotta once ON sonra OFF)
Nper = 600;                            % periyot sayisi (6 ms)
opts = odeset('RelTol',1e-6,'AbsTol',1e-9);
x = [0; 0];                            % baslangic: iL = 0, vC = 0
t0 = 0;
ts = []; xs = [];
for k = 1:Nper
    [t1,x1] = ode45(f_on,  [t0, t0 + D*T], x, opts);
    x = x1(end,:)';  t0 = t0 + D*T;
    [t2,x2] = ode45(f_off, [t0, t0 + (1-D)*T], x, opts);
    x = x2(end,:)';  t0 = t0 + (1-D)*T;
    ts = [ts; t1; t2];  xs = [xs; x1; x2];
end

%% 4) Ortalama model simulasyonu
[ta, xa] = ode45(f_avg, [0 Nper*T], [0; 0], opts);

%% 5) Grafikler
figure;
subplot(2,1,1);
plot(ts*1e3, xs(:,2), 'LineWidth', 0.8); hold on;
plot(ta*1e3, xa(:,2), 'r--', 'LineWidth', 1.5);
grid on; ylabel('v_C [V]');
legend('Switched model','Averaged model');
title('Output voltage');

subplot(2,1,2);
plot(ts*1e3, xs(:,1), 'LineWidth', 0.8); hold on;
plot(ta*1e3, xa(:,1), 'r--', 'LineWidth', 1.5);
grid on; xlabel('Time [ms]'); ylabel('i_L [A]');
title('Inductor current');

% Last 3 switching periods to see the steady-state ripple
figure;
idx = ts > (Nper-3)*T;
plot(ts(idx)*1e6, xs(idx,1), 'LineWidth', 1.2);
grid on; xlabel('Time [\mus]'); ylabel('i_L [A]');
title('Steady-state inductor current (last 3 switching periods)');

%% 6) Sayisal kontrol
fprintf('Anahtarli model son deger: vC = %.3f V, iL = %.3f A\n', xs(end,2), xs(end,1));
fprintf('Ortalama model son deger : vC = %.3f V, iL = %.3f A\n', xa(end,2), xa(end,1));
exportgraphics(figure(1), 'fig2_switched_vs_averaged.png', 'Resolution', 300);
exportgraphics(figure(2), 'fig3_ripple.png', 'Resolution', 300);