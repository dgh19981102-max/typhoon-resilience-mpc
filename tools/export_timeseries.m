% EXPORT_TIMESERIES  Export results of `main` to CSV for tools/make_figures.py
%   From the repository root:  main; export_timeseries
S = load(fullfile('results', 'results_v2.mat'));
res = S.res; cfg = S.cfg;
net = feval(['case_' cfg.caseName]); net = prepareNetwork(net, cfg);
od = fullfile('results', 'timeseries'); if ~exist(od, 'dir'), mkdir(od); end
for s = 1:size(res,1)
    for j = 1:size(res,2)
        r = res{s,j}.rec;
        M = [r.t' r.servedP'/net.Ptot*100 r.lvl1'*100 r.servedW'/net.WPtot*100 r.nOut' r.messSoc'*100 r.essSoc'*100];
        dlmwrite(fullfile(od, sprintf('ts_s%d_%d.csv', s, j)), M, 'precision', '%.4f');
        dlmwrite(fullfile(od, sprintf('faults_s%d.csv', s)), res{s,j}.faults);
        if j == size(res,2)
            R = res{s,j}.R; L = [];
            for i = 1:numel(R), L = [L; repmat(i, size(R(i).log,1), 1) R(i).log]; end %#ok<AGROW>
            dlmwrite(fullfile(od, sprintf('gantt_s%d.csv', s)), L, 'precision', '%.3f');
            fid = fopen(fullfile(od, sprintf('rnames_s%d.txt', s)), 'w');
            for i = 1:numel(R), fprintf(fid, '%s-%d\n', R(i).type, i); end
            fclose(fid);
        end
    end
end
t = 0:0.25:cfg.T; W = zeros(numel(t), numel(cfg.scenarios));
for s = 1:numel(cfg.scenarios)
    for k = 1:numel(t)
        W(k,s) = mean(typhoonWind(cfg.typhoon, cfg.scenarios(s).dp0, net.mid, t(k)));
    end
end
dlmwrite(fullfile(od, 'wind.csv'), [t' W], 'precision', '%.3f');
fprintf('CSV files written to %s\n', od);
