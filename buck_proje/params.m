% params.m - Buck converter parametreleri (tum adimlarda ortak kullanilir)
Vin  = 12;        % Giris gerilimi [V]
Vout = 5;         % Hedef cikis gerilimi [V]
R    = 5;         % Yuk direnci [Ohm]
fsw  = 100e3;     % Anahtarlama frekansi [Hz]
L    = 100e-6;    % Induktor [H]
C    = 100e-6;    % Kondansator [F]

T = 1/fsw;        % Anahtarlama periyodu [s]
D = Vout/Vin;     % Nominal duty cycle (ideal buck: Vout = D*Vin)