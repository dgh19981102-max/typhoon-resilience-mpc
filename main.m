%% Typhoon-resilient distribution grid restoration v2.0
%  Multi-resource repair (UAV + live-line robot + crane crew) coordinated by rolling-horizon MPC
%
%  Run:  execute `main` from this folder
%  Requires MATLAB R2020b+ with Optimization Toolbox (intlinprog), or GNU Octave 8+ (built-in GLPK)
clear; clc; close all;
addpath(genpath(fileparts(mfilename('fullpath'))));

cfg = defaultConfig();
rng(cfg.seed);

%% 1. Test system
switch cfg.caseName
    case 'ieee69', net = case_ieee69();
    case 'ieee33', net = case_ieee33();
    otherwise, error('Unknown case %s', cfg.caseName);
end
net = prepareNetwork(net, cfg);
fprintf('Test system: %s, %d buses, %d branches (%d tie lines), total load %.1f kW\n', ...
    net.name, net.nNode, net.nBranch, sum(net.isTie), net.Ptot);

%% 2. Typhoon fault scenarios (Monte Carlo + scenario reduction)
scen = cfg.scenarios;
for s = 1:numel(scen)
    [scen(s).faults, scen(s).info] = generateFaultScenario(net, cfg, scen(s).dp0);
    F = scen(s).faults;
    fprintf('%s: expected faults %.1f+/-%.1f, representative scenario %d faults (conductor %d / tower %d / both %d)\n', ...
        scen(s).name, scen(s).info.nFaultMean, scen(s).info.nFaultStd, size(F,1), ...
        sum(F(:,3)==1), sum(F(:,3)==2), sum(F(:,3)==3));
end

%% 3. Simulate all strategies
nS = numel(scen); nJ = numel(cfg.strategies);
res = cell(nS, nJ);
for s = 1:nS
    for j = 1:nJ
        fprintf('\n>> Scenario %d | %s ... ', s, cfg.strategyNames{j});
        tic;
        res{s,j} = simulateScenario(net, cfg, scen(s).faults, scen(s).dp0, cfg.strategies{j});
        fprintf('done (%.1f s, %d solves, %d fallbacks to single-step)', toc, ...
            res{s,j}.rec.nSolve, res{s,j}.rec.solverFail);
    end
end
fprintf('\n');

%% 4. Resilience metrics
fprintf('\n%-4s %-28s %9s %10s %9s %8s %8s %8s %8s\n', 'Sc.', 'Strategy', ...
    'ENS kWh', 'ENS wtd', 'ENS L1', 'MinSup%', 'Full h', 'R_area', 'Repair h');
T = [];
for s = 1:nS
    for j = 1:nJ
        M = resilienceMetrics(res{s,j}, net, cfg);
        res{s,j}.metrics = M;
        fprintf('%-4d %-28s %9.0f %10.0f %9.0f %8.1f %8.1f %8.3f %8.1f\n', s, ...
            cfg.strategyNames{j}, M.ENS, M.ENSw, M.ENS1, M.minSupply, M.tFull, M.Rarea, M.meanRepair);
        T = [T; s, j, M.ENS, M.ENSw, M.ENS1, M.minSupply, M.tFull, M.Rarea, M.meanRepair, ...
             M.Phi, M.Lambda, M.Epsilon, M.Pi]; %#ok<AGROW>
    end
end

%% 5. Save and plot
outDir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end
save(fullfile(outDir, 'results_v2.mat'), 'res', 'scen', 'net', 'cfg', 'T');
hdr = 'scenario,strategy,ENS_kWh,ENS_weighted,ENS_level1_kWh,min_supply_pct,t_full_h,R_area,mean_repair_h,Phi,Lambda,Epsilon,Pi';
fid = fopen(fullfile(outDir, 'metrics.csv'), 'w'); fprintf(fid, '%s\n', hdr); fclose(fid);
dlmwrite(fullfile(outDir, 'metrics.csv'), T, '-append', 'precision', '%.4f');
plotResults(res, net, cfg, scen, outDir);
fprintf('\nResults and figures saved to %s\n', outDir);
