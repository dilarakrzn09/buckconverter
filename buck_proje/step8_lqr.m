% step8_lqr.m - Adim 8: LQR tasarimi ve kutup yerlestirme ile karsilastirma
% Iki kontrolcu de AYNI gozlemci ile (girisler: duty sapmasi ve olculen vC) calisir.
% Once step5_pole_placement.m ve step6_observer.m calistirilmis olmali.
clear; clc; close all;
params;
load('step5_gains.mat');            % K (kutup yerlestirme), Aa, Ba
load('step6_observer.mat');         % Lo
Kpp = K;

A  = [0 -1/L; 1/C -1/(R*C)];
B  = [Vin/L; 0];
Cm = [0 1];

%% 1) Q ve R secimi (Bryson kurali: Q_ii = 1/x_max^2, R = 1/u_max^2)
iL_max = 0.3;      % tolere edilen iL sapmasi [A]
vC_max = 0.25;     % tolere edilen vC sapmasi [V]
z_max  = 5e-5;     % tolere edilen hata integrali [V*s]  (ayar parametresi)
u_max  = 0.1;      % tolere edilen duty sapmasi
Q  = diag([1/iL_max^2, 1/vC_max^2, 1/z_max^2]);
Rw = 1/u_max^2;

%% 2) Riccati denklemini coz
[Klqr, P, E] = lqr(Aa, Ba, Q, Rw);
fprintf('Klqr = [%.4f  %.4f  %.1f]\n', Klqr);
fprintf('LQR kapali cevrim kutuplari:\n'); disp(E);
fprintf('Kutup yerlestirme kazanci Kpp = [%.4f  %.4f  %.1f]\n', Kpp);
fprintf('Kontrol: sqrt(q_z/R) = %.1f,  -Klqr(3) = %.1f\n', sqrt(Q(3,3)/Rw), -Klqr(3));

%% 3) Her iki tasarimi gozlemci ile ayni senaryoda simule et
% Senaryo: +1 V referans, t = 3 ms'de Vin'de -1 V bozucu
t    = linspace(0, 6e-3, 6001)';
r    = ones(size(t));
dVin = -1*(t >= 3e-3);
xh0  = [0; 0];                       % gozlemci baslangic tahmini
gains = {Kpp, Klqr};
names = {'Pole placement', 'LQR'};
figure;
for k = 1:2
    [y, duty] = simCL(gains{k}, Lo, A, B, Cm, D, L, t, r, dVin, xh0);
    pre  = t < 3e-3;
    OS   = (max(y(pre)) - 1)*100;
    idx  = find(abs(y(pre) - 1) > 0.02, 1, 'last');
    dip  = min(y(~pre)) - 1;         % bozucu aninda vC sapmasi (referansa gore)
    fprintf('%s: asim %.2f %%, yerlesme %.3f ms, bozucuda sapma %.3f V, duty %.3f ... %.3f\n', ...
            names{k}, OS, t(idx)*1e3, dip, min(duty), max(duty));

    subplot(2,1,1); plot(t*1e3, Vout + y, 'LineWidth', 1.5); hold on;
    subplot(2,1,2); plot(t*1e3, duty, 'LineWidth', 1.5); hold on;
end
subplot(2,1,1); grid on; ylabel('v_C [V]'); legend(names); title('Closed loop with observer: reference step and V_{in} disturbance');
subplot(2,1,2); grid on; ylabel('d'); xlabel('Time [ms]');
%% 4) Q'nun etkisi: z_max degistir (tam durum geri besleme ile)
Br = [0; 0; 1];
fprintf('\nz_max etkisi:\n');
for zm = [1e-4 5e-5 3e-5]
    Qz = diag([1/iL_max^2, 1/vC_max^2, 1/zm^2]);
    [Kz,~,~] = lqr(Aa, Ba, Qz, Rw);
    sysz = ss(Aa - Ba*Kz, Br, [0 1 0], 0);
    yz = step(sysz, t);
    idz = find(abs(yz - 1) > 0.02, 1, 'last');
    fprintf('z_max = %.0e : Ki = %.0f, yerlesme = %.3f ms\n', zm, -Kz(3), t(idz)*1e3);
end

save('step8_lqr.mat', 'Klqr', 'Q', 'Rw');

%% Yerel fonksiyon: gozlemcili kapali cevrim simulasyonu
function [y, duty, x, xhat] = simCL(Kc, Lo, A, B, Cm, D, L, t, r, dVin, xh0)
    Kx = Kc(1:2);  Ki = -Kc(3);
    % durumlar: [x(2); xhat(2); z]; girisler: [r; dVin]
    % gozlemci girisleri: duty sapmasi u ve olculen y (dVin gozlemciye bilinmez)
    Af = [ A,      -B*Kx,              B*Ki;
           Lo*Cm,   A - B*Kx - Lo*Cm,  B*Ki;
          -Cm,      zeros(1,2),        0   ];
    Bf = [0 D/L; 0 0; 0 0; 0 0; 1 0];
    sys = ss(Af, Bf, eye(5), zeros(5,2));
    s    = lsim(sys, [r dVin], t, [0; 0; xh0; 0]);
    x    = s(:,1:2);
    xhat = s(:,3:4);
    y    = x(:,2);
    duty = D + (-(Kx*xhat')' + Ki*s(:,5));
end
save('step8_lqr.mat', 'Klqr', 'Q', 'Rw');
exportgraphics(gcf, 'fig7_lqr_comparison.png', 'Resolution', 300);
