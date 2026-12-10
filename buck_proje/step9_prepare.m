% step9_prepare.m - Adim 9: Simulink dogrulamasi icin hazirlik ve karsilastirma
% 1) Calistir: workspace'e tum degiskenler yuklenir (Simulink bloklari bunlari kullanir).
% 2) buck_verify.slx modelini kur ve ayni klasore kaydet.
% 3) Tekrar calistir: model varsa iki kontrolcu otomatik simule edilip cizilir.
% Onceden calismis olmali: step5, step6, step8 (mat dosyalari).
clear; clc; close all;
params;
load('step5_gains.mat');            % Kx, Ki (kutup yerlestirme)
load('step6_observer.mat');         % Lo
load('step8_lqr.mat');              % Klqr

A  = [0 -1/L; 1/C -1/(R*C)];
B  = [Vin/L; 0];
Cm = [0 1];

%% Gozlemci (Simulink State-Space blogu)
% Girisler (sirayla): [u ; y] = [d_sat - D ; vC - Vout]
%   d_sat : doyum blogundan cikan, PWM'e giden gercek duty
% Cikis: xhat = [iL_hat; vC_hat] (sapma degiskenleri)
Ao = A - Lo*Cm;
Bo = [B, Lo];
Co = eye(2);
Do = zeros(2,2);

%% Senaryo
Tsim   = 8e-3;
t_ref  = 2e-3;   Vref0 = Vout;  Vref1 = Vout + 1;     % referans: 5 V -> 6 V
t_dist = 5e-3;   Vin0  = Vin;   Vin1  = Vin - 1;      % bozucu: 12 V -> 11 V

%% Parazitikler (once ideale yakin degerlerle dene, sonra gercekci deger ver)
Rds_on = 10e-3;    % anahtar iletim direnci [Ohm]
Vf     = 0.5;      % diyot iletim gerilimi [V]
RL     = 20e-3;    % induktor seri direnci [Ohm]
ESR    = 10e-3;    % kondansator ESR [Ohm]

%% Kontrolcu secimi: 1 = kutup yerlestirme, 2 = LQR
names = {'Pole placement', 'LQR'};
mdl = 'buck_verify';
if exist([mdl '.slx'], 'file')
    figure;
    for ctrl = 1:2
        if ctrl == 1, Kx_c = Kx;          Ki_c = Ki;
        else,         Kx_c = Klqr(1:2);   Ki_c = -Klqr(3);
        end
        simOut = sim(mdl, 'StopTime', num2str(Tsim));
        vC = simOut.vC_log;  iL = simOut.iL_log;  dd = simOut.d_log;

        subplot(3,1,1); plot(vC.Time*1e3, vC.Data, 'LineWidth', 1); hold on;
        subplot(3,1,2); plot(iL.Time*1e3, iL.Data, 'LineWidth', 1); hold on;
        subplot(3,1,3); plot(dd.Time*1e3, dd.Data, 'LineWidth', 1); hold on;
    end
    subplot(3,1,1); grid on; ylabel('v_C [V]'); legend(names); title('Simulink (switched model) verification');
subplot(3,1,2); grid on; ylabel('i_L [A]');
subplot(3,1,3); grid on; ylabel('d'); xlabel('Time [ms]');
else
    Kx_c = Kx;  Ki_c = Ki;          % varsayilan: kutup yerlestirme
    fprintf('Degiskenler hazir. buck_verify.slx henuz yok, modeli kurup tekrar calistir.\n');
end