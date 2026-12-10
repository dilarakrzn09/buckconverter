% step4_ctrb_obsv.m - Adim 4: Kontrol edilebilirlik ve gozlenebilirlik
clear; clc;
params;

% Adim 3: dogrusal model, x = [iL; vC], u = d (duty), y = vC
A  = [0 -1/L; 1/C -1/(R*C)];
B  = [Vin/L; 0];
Cv = [0 1];     % sensor: cikis gerilimi vC
Ci = [1 0];     % sensor: induktor akimi iL (karsilastirma icin)
Dm = 0;

%% Kontrol edilebilirlik (aktuator: duty cycle d)
Co = ctrb(A,B);
fprintf('ctrb(A,B) =\n'); disp(Co);
fprintf('rank = %d (n = %d), det = %.3g\n', rank(Co), size(A,1), det(Co));

%% Gozlenebilirlik
Ob_v = obsv(A,Cv);
Ob_i = obsv(A,Ci);
fprintf('\nSensor vC icin obsv =\n'); disp(Ob_v);
fprintf('rank = %d, det = %.3g\n', rank(Ob_v), det(Ob_v));
fprintf('\nSensor iL icin obsv =\n'); disp(Ob_i);
fprintf('rank = %d, det = %.3g\n', rank(Ob_i), det(Ob_i));