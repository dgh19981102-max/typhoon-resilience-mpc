function M = resilienceMetrics(out, net, cfg)
% RESILIENCEMETRICS  Resilience metrics
%   Phi-Lambda-E-Pi metrics of the resilience trapezoid (Panteli et al., 2017) plus energy-not-supplied indices
%     Phi     degradation rate during the event      (%/h)
%     Lambda  maximum performance drop                (%)
%     E       duration of the degraded state          (h)
%     Pi      recovery rate                           (%/h)
%     R_area  normalised area under the resilience curve (closer to 1 is better)
r = out.rec; t = r.t; dt = cfg.dt;
perf = r.servedP / net.Ptot * 100;                 % load supply curve (%)
[pmin, kmin] = min(perf);
k0 = find(perf < 99.9, 1);                          % start of degradation
if isempty(k0)
    k0 = 1; kmin = 1;
end
lowIdx = find(perf <= pmin + 1);                    % degraded plateau (1% tolerance)
kEndLow = lowIdx(end);
kRec = find(perf >= 99.9 & (1:numel(perf)) > kEndLow, 1);   % full recovery
if isempty(kRec), kRec = numel(perf); end

M.Phi    = (100 - pmin) / max(t(kmin) - t(k0), dt);
M.Lambda = 100 - pmin;
M.Epsilon = t(kEndLow) - t(kmin);
M.Pi     = (100 - pmin) / max(t(kRec) - t(kEndLow), dt);
M.Rarea  = trapz(t, perf) / (100*(t(end) - t(1)));
M.ENS    = sum(net.Ptot - r.servedP) * dt;                  % kWh
M.ENSw   = sum(net.WPtot - r.servedW) * dt;                 % weighted
lv1 = net.level == 1;
M.ENS1   = sum((1 - r.lvl1) * sum(net.Pd(lv1))) * dt;       % level-1 energy not supplied
M.tFull  = t(kRec);
M.minSupply = pmin;
FL = out.FL;
rep = [FL.tRepaired] - [FL.tFail];
M.meanRepair = mean(rep(isfinite(rep)));
M.nFault = numel(FL);
M.nUnrepaired = sum(~[FL.repaired]);
% Mean outage duration of level-1 loads (h)
M.outage1 = mean(sum(r.x(lv1,:) < 0.99, 2) * dt);
end
