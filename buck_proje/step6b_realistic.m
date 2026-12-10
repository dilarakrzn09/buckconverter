% step6b_realistic.m - Realistic conditions: parameter mismatch, measurement noise, duty disturbance
% Run step5, step6 and step8 first.
clear; clc; close all;
params;
load('step5_gains.mat');            % Kx, Ki (pole placement)
load('step6_observer.mat');         % Lo
load('step8_lqr.mat');              % Klqr
rng(1);                             % repeatable noise

A  = [0 -1/L; 1/C -1/(R*C)];
B  = [Vin/L; 0];
Cm = [0 1];

%% True plant differs from the nominal model used in the design
Lp = 1.2*L;  Cp = 0.8*C;  Rp = 1.2*R;
Ap = [0 -1/Lp; 1/Cp -1/(Rp*Cp)];
Bp = [Vin/Lp; 0];

%% Disturbances and noise (sampled every 10 us, held constant in between)
sigma_n = 0.01;                     % measurement noise [V rms]
sigma_d = 0.005;                    % duty disturbance (rms)
dt = 1e-6;  t = (0:dt:6e-3)';
Ts = 10e-6;
idx = floor(t/Ts) + 1;
nk  = sigma_n*randn(max(idx),1);  n  = nk(idx);
dk  = sigma_d*randn(max(idx),1);  dd = dk(idx);
r   = ones(size(t));                % +1 V reference step (5 V -> 6 V)

gains = {K, Klqr};                  % K from step5_gains.mat is the 1x3 pole-placement gain
names = {'Pole placement', 'LQR'};
figure;
for k = 1:2
    Kc = gains{k};
    Kxc = Kc(1:2);  Kic = -Kc(3);
    % states: [x(2); xhat(2); z], inputs: [r; dd; n]
    Af = [ Ap,      -Bp*Kxc,              Bp*Kic;
           Lo*Cm,    A - B*Kxc - Lo*Cm,   B*Kic;
          -Cm,       zeros(1,2),          0    ];
    Bf = zeros(5,3);
    Bf(1:2,2) = Bp;                 % duty disturbance acts on the plant only
    Bf(3:4,3) = Lo;                 % measurement noise enters the observer
    Bf(5,1)   = 1;                  % reference
    Bf(5,3)   = -1;                 % noise also enters the error integrator
    fprintf('%s: max real part of eig = %.0f\n', names{k}, max(real(eig(Af))));

    sys  = ss(Af, Bf, eye(5), zeros(5,3));
    s    = lsim(sys, [r dd n], t, zeros(5,1), 'zoh');
    x    = s(:,1:2);  xhat = s(:,3:4);  z = s(:,5);
    vC   = Vout + x(:,2);
    duty = D + (-(Kxc*xhat')' + Kic*z) + dd;

    OS   = (max(x(t<2e-3,2)) - 1)*100;
    last = t > 5e-3;
    fprintf('  overshoot %.2f %%, final vC mean %.3f V (std %.1f mV), duty %.3f ... %.3f\n', ...
            OS, mean(vC(last)) , std(vC(last))*1e3, min(duty), max(duty));

    subplot(2,1,1); plot(t*1e3, vC , 'LineWidth', 1); hold on;
    subplot(2,1,2); plot(t*1e3, duty, 'LineWidth', 1); hold on;
end
subplot(2,1,1); yline(Vout + 1, 'k--'); grid on; ylabel('v_C [V]');
legend([names {'Reference'}]); title('With parameter mismatch, measurement noise and duty disturbance');
subplot(2,1,2); grid on; ylabel('d'); xlabel('Time [ms]');
exportgraphics(gcf, 'fig_realistic.png', 'Resolution', 300);