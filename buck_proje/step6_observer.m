% step6_observer.m - Adim 6: Tam mertebeden gozlemci + durum geri besleme
% Gozlemci GIRISLERI: duty sapmasi u = d - D  ve olculen cikis sapmasi y = vC - Vout
% Once step5_pole_placement.m calistirilmis olmali (step5_gains.mat gerekir).
clear; clc; close all;
params;
load('step5_gains.mat');            % Kx, Ki, K, Aa, Ba

A  = [0 -1/L; 1/C -1/(R*C)];
B  = [Vin/L; 0];
Cm = [0 1];                         % sadece vC olculuyor

%% 1) Gozlemci kutuplari: kontrolcu kutuplarindan ~4 kat hizli
zeta_o  = 0.7;
sigma_o = 16000;                    % kontrolcu sigma = 4000 -> 4 kat
wo      = sigma_o/zeta_o;
wdo     = wo*sqrt(1 - zeta_o^2);
obs_poles = [-sigma_o + 1j*wdo, -sigma_o - 1j*wdo];

%% 2) Gozlemci kazanci (dualite): A - Lo*C kutuplari
Lo = place(A', Cm', obs_poles)';
fprintf('Lo = [%.1f; %.1f]\n', Lo(1), Lo(2));
fprintf('eig(A - Lo*C):\n'); disp(eig(A - Lo*Cm));

%% 3) Gozlemci, girisleri [duty sapmasi u ; olculen y] olan state-space sistem
% xhat' = A*xhat + B*u + Lo*(y - Cm*xhat) = (A - Lo*Cm)*xhat + [B Lo]*[u; y]
Ao = A - Lo*Cm;
Bo = [B, Lo];                       % 1. kolon: duty (u), 2. kolon: olcum (y)
Co = eye(2);                        % cikis: xhat = [iL_hat; vC_hat]
Do = zeros(2,2);
gozlemci = ss(Ao, Bo, Co, Do);      % Simulink State-Space blogunda ayni matrisler

%% 4) Kapali cevrim: durumlar s = [x(2); xhat(2); z]
% Plant    : x'    = A*x + B*u
% Gozlemci : xhat' = A*xhat + B*u + Lo*(y - Cm*xhat)
% Integral : z'    = r - y
% Kontrol  : u = -Kx*xhat + Ki*z   (duty sapmasi, d = D + u)
Af = [ A,      -B*Kx,              B*Ki;
       Lo*Cm,   A - B*Kx - Lo*Cm,  B*Ki;
      -Cm,      zeros(1,2),        0   ];
Bf = [0; 0; 0; 0; 1];
fprintf('Birlesik sistem ozdegerleri:\n'); disp(eig(Af));

%% 5) Simulasyon: +1 V referans, iki baslangic durumu
t   = linspace(0, 6e-3, 6001)';
r   = ones(size(t));
sys = ss(Af, Bf, eye(5), zeros(5,1));
I0  = Vout/R;

cases = {[0;0], [-1;0]};            % xhat(0): no estimation error / i_L estimate off by 1 A
names = {'No estimation error', 'Initial i_L estimate off by 1 A'};
figure;
for k = 1:2
    s    = lsim(sys, r, t, [0; 0; cases{k}; 0]);
    x    = s(:,1:2);
    xhat = s(:,3:4);
    z    = s(:,5);
    y    = x(:,2);
    duty = D + (-(Kx*xhat')' + Ki*z);
    fprintf('%s: overshoot %.2f %%, duty %.3f ... %.3f\n', names{k}, (max(y)-1)*100, min(duty), max(duty));

    subplot(3,2,k);   plot(t*1e3, Vout + y, 'LineWidth', 1.5); grid on;
    title(names{k}); ylabel('v_C [V]');
    subplot(3,2,k+2); plot(t*1e3, I0 + x(:,1), 'LineWidth', 1.5); hold on;
                      plot(t*1e3, I0 + xhat(:,1), '--', 'LineWidth', 1.5); grid on;
    ylabel('i_L [A]'); legend('Actual','Estimate');
    subplot(3,2,k+4); plot(t*1e3, duty, 'LineWidth', 1.5); grid on;
    xlabel('Time [ms]'); ylabel('d');
end

save('step6_observer.mat', 'Lo', 'obs_poles', 'Ao', 'Bo', 'Co', 'Do');
exportgraphics(gcf, 'fig6_observer.png', 'Resolution', 300);