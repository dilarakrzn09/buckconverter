% step5_pole_placement.m - Adim 5: Durum geri besleme + integral aksiyon
clear; clc; close all;
params;

% Adim 3 modeli: x = [iL; vC], u = d, y = vC
A  = [0 -1/L; 1/C -1/(R*C)];
B  = [Vin/L; 0];
Cm = [0 1];

%% 1) Integral aksiyonlu genisletilmis sistem: xa = [iL; vC; z], z' = r - y
Aa = [A, zeros(2,1); -Cm, 0];
Ba = [B; 0];
Br = [0; 0; 1];          % referans girisi r (V)
Bd = [D/L; 0; 0];        % Vin bozucusu: d*Vin teriminde Vin sapmasi -> D*dVin/L
fprintf('rank ctrb(Aa,Ba) = %d (n = 3)\n', rank(ctrb(Aa,Ba)));
fprintf('det([A B; -C 0]) = %.3g (sifirdan farkli olmali)\n', det([A B; -Cm 0]));

%% 2) Zaman-domain isterlerinden kutuplar
ts_des = 1e-3;                       % yerlesme suresi (%2) [s]
zeta   = 0.7;                        % sonum orani (~%5 asim)
sigma  = 4/ts_des;                   % ts = 4/sigma
wn     = sigma/zeta;
wd     = wn*sqrt(1 - zeta^2);
poles  = [-sigma + 1j*wd, -sigma - 1j*wd, -5*sigma];   % 3. kutup 5 kat hizli

%% 3) Kazanc: u = -Kx*x + Ki*z
K  = place(Aa, Ba, poles);
Kx = K(1:2);
Ki = -K(3);
fprintf('Kx = [%.4f  %.4f],  Ki = %.2f\n', Kx(1), Kx(2), Ki);

Acl = Aa - Ba*K;
fprintf('Kapali cevrim ozdegerleri:\n'); disp(eig(Acl));

%% 4) Dogrusal simulasyon: t=0'da +1 V referans, t=3 ms'de Vin'de -1 V bozucu
t   = linspace(0, 6e-3, 6001)';
r   = ones(size(t));                 % referans sapmasi: +1 V (5 V -> 6 V)
dVin = -1*(t >= 3e-3);               % bozucu: Vin 12 V -> 11 V
sysCL = ss(Acl, [Br Bd], [0 1 0], [0 0]);
[y, ~, x] = lsim(sysCL, [r dVin], t);
dd = -(K*x')';                       % duty sapmasi
duty = D + dd;

pre  = t < 3e-3;
OS   = (max(y(pre)) - 1)*100;
idx  = find(abs(y(pre) - 1) > 0.02, 1, 'last');
tsett = t(idx);
fprintf('Asim = %.2f %%, yerlesme (%%2) = %.3f ms\n', OS, tsett*1e3);
fprintf('Duty araligi: %.3f ... %.3f (0-1 arasinda olmali)\n', min(duty), max(duty));

%% 5) Grafikler
figure;
subplot(2,1,1);
plot(t*1e3, Vout + y, 'LineWidth', 1.5); hold on;
yline(Vout + 1, 'r--');
grid on; ylabel('v_C [V]');
legend('Output voltage','Reference');
title('Output voltage: reference step and V_{in} disturbance');
subplot(2,1,2);
plot(t*1e3, duty, 'LineWidth', 1.5); grid on;
xlabel('Time [ms]'); ylabel('d'); title('Duty cycle');
save('step5_gains.mat', 'Kx', 'Ki', 'K', 'Aa', 'Ba', 'poles');
exportgraphics(gcf, 'fig5_pole_placement.png', 'Resolution', 300);