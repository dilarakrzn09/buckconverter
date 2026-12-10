% step9_metrics.m - Metrics for the Simulink verification
% (pole placement vs LQR). Run after step9_prepare has worked once.
if ~exist('Klqr','var') || ~exist('Tsim','var')
    step9_prepare;
end
mdl   = 'buck_verify';
names = {'Pole placement','LQR'};
tt    = (0:1e-6:Tsim)';                 % uniform 1 us grid

labels = {'Initial dip below 5 V [V]', ...
          'Reference step overshoot [%]', ...
          'Reference step settling time (2%) [ms]', ...
          'Steady-state vC before disturbance [V]', ...
          'Vin disturbance dip [V]', ...
          'Disturbance recovery time [ms]', ...
          'Final vC mean [V]', ...
          'Duty min', 'Duty max', ...
          'Duty at 5 V', 'Duty at 6 V', 'Duty after Vin drop', ...
          'iL peak [A]', 'iL ripple p-p [A]', 'vC ripple p-p [mV]'};
vals = zeros(numel(labels), 2);

for ctrl = 1:2
    if ctrl == 1, Kx_c = Kx;        Ki_c = Ki;
    else,         Kx_c = Klqr(1:2); Ki_c = -Klqr(3);
    end
    simOut = sim(mdl, 'StopTime', num2str(Tsim));
    vC = regrid(simOut.vC_log, tt);
    iL = regrid(simOut.iL_log, tt);
    dd = regrid(simOut.d_log,  tt);
    vs = movmean(vC, 10);               % average over one switching period

    % initial dip
    idip = Vref0 - min(vs(tt < 1e-3));

    % reference step (t_ref -> t_dist)
    w  = find(tt >= t_ref & tt < t_dist);
    OS = (max(vs(w)) - Vref1) / (Vref1 - Vref0) * 100;
    k  = find(abs(vs(w) - Vref1) > 0.02*(Vref1 - Vref0), 1, 'last');
    if isempty(k), tset = 0; else, tset = (tt(w(k)) - t_ref)*1e3; end
    vpre = mean(vC(tt >= t_dist - 0.5e-3 & tt < t_dist));

    % Vin disturbance
    wd   = find(tt >= t_dist);
    dip  = vpre - min(vs(wd));
    vfin = mean(vC(tt >= Tsim - 0.5e-3));
    k2   = find(abs(vs(wd) - vfin) > 0.02, 1, 'last');
    if isempty(k2), trec = 0; else, trec = (tt(wd(k2)) - t_dist)*1e3; end

    % duty
    d5 = mean(dd(tt >= t_ref - 0.5e-3 & tt < t_ref));
    d6 = mean(dd(tt >= t_dist - 0.5e-3 & tt < t_dist));
    dF = mean(dd(tt >= Tsim - 0.5e-3));

    % ripple in the last 0.5 ms
    lw = tt >= Tsim - 0.5e-3;
    iLr = max(iL(lw)) - min(iL(lw));
    vCr = (max(vC(lw)) - min(vC(lw)))*1e3;

    vals(:,ctrl) = [idip; OS; tset; vpre; dip; trec; vfin; ...
                    min(dd); max(dd); d5; d6; dF; max(iL); iLr; vCr];
end

fprintf('\n%-42s %16s %16s\n', 'Metric', names{1}, names{2});
for k = 1:numel(labels)
    fprintf('%-42s %16.4f %16.4f\n', labels{k}, vals(k,1), vals(k,2));
end
save('step9_results.mat', 'vals', 'labels', 'names');

function y = regrid(ts, tt)
    [tu, iu] = unique(ts.Time);
    d = squeeze(ts.Data);
    y = interp1(tu, d(iu), tt, 'linear', 'extrap');
end