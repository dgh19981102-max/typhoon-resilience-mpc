function [faults, info] = generateFaultScenario(net, cfg, dp0)
% GENERATEFAULTSCENARIO  Fragility-based time-sequential Monte Carlo fault sampling + k-medoids reduction
%
%   1) wind at every line midpoint at every step -> 3 s gust
%   2) tower:      p_tow = 1 - (1 - Phi(ln(v/m_t)/b_t))^nTower
%      conductor:  p_con = 1 - (1 - Phi(ln(v/m_c)/b_c))^len
%      sampled with 'running maximum gust + fixed random threshold' so failure times are monotone and reproducible
%   3) k-medoids clustering of the N samples by (failed lines x affected weighted load) distance;
%      the medoid of a major cluster whose fault count is closest to the mean becomes the representative scenario
%
%   Output faults: [lineID, failTime(h), type]  type: 1 = conductor, 2 = tower, 3 = both
%   (same format as the v1 scenario matrices)

nb   = net.nBranch;
tAx  = 0:cfg.dt:cfg.T;
nt   = numel(tAx);
N    = cfg.mc.nSamples;
fr   = cfg.fragility;

% gust speed at every line and step
Vg = zeros(nb, nt);
for k = 1:nt
    Vg(:,k) = fr.gust * typhoonWind(cfg.typhoon, dp0, net.mid, tAx(k));
end
Vmax = cummax(Vg, 2);                               % running maximum gust

Phi = @(z) 0.5*erfc(-z/sqrt(2));
pT = 1 - (1 - Phi(log(Vmax/fr.tower.median)/fr.tower.beta)).^repmat(net.nTower,1,nt);
pC = 1 - (1 - Phi(log(Vmax/fr.cond.median )/fr.cond.beta )).^repmat(net.len,1,nt);

samples = cell(N,1);
feat    = zeros(N, nb);
impact  = zeros(nb,1);
for b = 1:nb
    impact(b) = sum(net.w(net.downstream{b}) .* net.Pd(net.downstream{b})) + 1;
end
for s = 1:N
    uT = rand(nb,1); uC = rand(nb,1);
    F = [];
    for b = 1:nb
        kt = find(pT(b,:) >= uT(b), 1);
        kc = find(pC(b,:) >= uC(b), 1);
        if isempty(kt) && isempty(kc), continue; end
        if isempty(kt), kt = inf; end
        if isempty(kc), kc = inf; end
        k0 = min(kt, kc);
        if kt == kc,     typ = 3;
        elseif kt < kc,  typ = 2;
        else,            typ = 1;
        end
        F(end+1,:) = [b, tAx(k0), typ]; %#ok<AGROW>
    end
    samples{s} = F;
    if ~isempty(F), feat(s, F(:,1)) = 1; end
end

% ---- k-medoids scenario reduction (weighted Hamming distance) ----
W  = feat .* repmat(sqrt(impact'), N, 1);
D  = zeros(N);
for i = 1:N
    D(i,:) = sum(abs(W - repmat(W(i,:), N, 1)), 2)';
end
K  = min(cfg.mc.nClusters, N);
[lab, med] = kmedoids_simple(D, K);
cnt = accumarray(lab(:), 1, [K 1]);
% among clusters with at least half the average probability, pick the medoid closest to the mean fault count
medSize = cellfun(@(x) size(x,1), samples(med));
cand = find(cnt >= N/K/2);
[~, j] = min(abs(medSize(cand) - mean(sum(feat,2))));
kBest = cand(j);
faults = samples{med(kBest)};
if ~isempty(faults)
    faults = sortrows(faults, 2);
end

info.nFaultMean  = mean(sum(feat,2));
info.nFaultStd   = std(sum(feat,2));
info.clusterProb = cnt / N;
info.medoidSize  = cellfun(@(x) size(x,1), samples(med));
info.pLine       = mean(feat,1)';          % Monte Carlo failure probability per line
info.Vmax        = max(Vg,[],2) / fr.gust; % peak mean wind experienced by each line
end

function [lab, med] = kmedoids_simple(D, K)
% Simple PAM-style k-medoids (no Statistics Toolbox needed)
N = size(D,1);
% k-means++ style initialisation
med = zeros(1,K); med(1) = randi(N);
for k = 2:K
    dmin = min(D(:, med(1:k-1)), [], 2);
    p = dmin.^2; if sum(p) == 0, p = ones(N,1); end
    c = cumsum(p)/sum(p);
    med(k) = find(c >= rand, 1);
end
for it = 1:50
    [~, lab] = min(D(:, med), [], 2);
    changed = false;
    for k = 1:K
        mem = find(lab == k);
        if isempty(mem), continue; end
        [~, j] = min(sum(D(mem, mem), 2));
        if med(k) ~= mem(j), med(k) = mem(j); changed = true; end
    end
    if ~changed, break; end
end
[~, lab] = min(D(:, med), [], 2);
end
