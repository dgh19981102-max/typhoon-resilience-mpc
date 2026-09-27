function plotResults(res, net, cfg, scen, outDir)
% PLOTRESULTS  Quick result figures (MATLAB / Octave compatible)
%   res{s,j} : simulation output for scenario s, strategy j
if nargin < 5, outDir = 'results'; end
if ~exist(outDir, 'dir'), mkdir(outDir); end
nS = size(res,1); nJ = size(res,2);
col = [0.55 0.55 0.55; 0.20 0.45 0.80; 0.85 0.25 0.20];
sty = {'--', '-.', '-'};
lab = {'S1 Conventional crews', 'S2 Multi-resource + heuristic', 'S3 Multi-resource + MPC'};

%% Fig. 1  Typhoon track, wind exposure and faults
fig = figure('Visible', 'off', 'Position', [100 100 1100 480]);
for s = 1:nS
    subplot(1, nS, s); hold on;
    Vmax = zeros(net.nBranch,1);
    for tt = 0:1:cfg.T
        Vmax = max(Vmax, typhoonWind(cfg.typhoon, scen(s).dp0, net.mid, tt));
    end
    cm = jet(64); vr = [min(Vmax) max(Vmax)];
    for b = 1:net.nBranch
        p = net.xy(net.branch(b,1:2),:);
        ci = 1 + round(63*(Vmax(b)-vr(1))/max(diff(vr),1e-6));
        if net.isTie(b)
            plot(p(:,1), p(:,2), ':', 'Color', cm(ci,:), 'LineWidth', 1.2);
        else
            plot(p(:,1), p(:,2), '-', 'Color', cm(ci,:), 'LineWidth', 2);
        end
    end
    F = res{s,1}.faults;
    for i = 1:size(F,1)
        m = net.mid(F(i,1),:);
        if F(i,3) == 1, mk = 'kx'; else, mk = 'ks'; end
        plot(m(1), m(2), mk, 'MarkerSize', 8, 'LineWidth', 1.5);
    end
    lv1 = find(net.level == 1);
    plot(net.xy(lv1,1), net.xy(lv1,2), 'r^', 'MarkerFaceColor', 'r', 'MarkerSize', 6);
    plot(net.xy(net.depotNodes,1), net.xy(net.depotNodes,2), 'gp', 'MarkerFaceColor', 'g', 'MarkerSize', 12);
    tr = zeros(0,2);
    for tt = -2:0.5:14
        [~, st] = typhoonWind(cfg.typhoon, scen(s).dp0, [0 0], tt); tr(end+1,:) = st.center; %#ok<AGROW>
    end
    plot(tr(:,1), tr(:,2), 'm-', 'LineWidth', 2);
    axis equal; grid on; box on;
    xlim([min(net.xy(:,1))-15, max(net.xy(:,1))+15]);
    ylim([min(net.xy(:,2))-15, max(net.xy(:,2))+15]);
    title(sprintf('Scenario %d: %d faults (x conductor, \\square tower)', s, size(F,1)));
    xlabel('x (km)'); ylabel('y (km)');
    colormap(jet); caxis(vr); cb = colorbar; ylabel(cb, 'Max wind (m/s)');
end
print(fig, fullfile(outDir, 'fig1_typhoon_faults.png'), '-dpng', '-r150'); close(fig);

%% Fig. 2  Resilience curves
fig = figure('Visible', 'off', 'Position', [100 100 1100 650]);
for s = 1:nS
    subplot(2, nS, s); hold on;
    for j = 1:nJ
        r = res{s,j}.rec;
        plot(r.t, r.servedP/net.Ptot*100, sty{j}, 'Color', col(j,:), 'LineWidth', 2);
    end
    grid on; box on; ylim([0 105]); xlim([0 cfg.T]);
    xlabel('Time (h)'); ylabel('Total load supply (%)');
    title(sprintf('Scenario %d - resilience curve', s));
    if s == 1, legend(lab, 'Location', 'southeast'); end
    subplot(2, nS, nS + s); hold on;
    for j = 1:nJ
        r = res{s,j}.rec;
        plot(r.t, r.lvl1*100, sty{j}, 'Color', col(j,:), 'LineWidth', 2);
    end
    grid on; box on; ylim([0 105]); xlim([0 cfg.T]);
    xlabel('Time (h)'); ylabel('Critical (level-1) load supply (%)');
    title(sprintf('Scenario %d - critical load', s));
end
print(fig, fullfile(outDir, 'fig2_resilience_curves.png'), '-dpng', '-r150'); close(fig);

%% Fig. 3  Resource Gantt chart (S3, most severe scenario)
out = res{nS, nJ}; R = out.R;
fig = figure('Visible', 'off', 'Position', [100 100 1100 420]); hold on;
cc = [1 1 1; 0.30 0.60 0.95; 0.20 0.70 0.30; 0.95 0.70 0.20; 0.70 0.70 0.70; 0.75 0.55 0.90];
for i = 1:numel(R)
    L = R(i).log;
    for q = 1:size(L,1)
        c = L(q,2);
        if c == 0, continue; end
        rectangle('Position', [L(q,1), i-0.35, cfg.dt, 0.7], 'FaceColor', cc(c+1,:), 'EdgeColor', 'none');
    end
end
set(gca, 'YTick', 1:numel(R), 'YTickLabel', arrayfun(@(x) sprintf('%s-%d', x.type, x.id), R, 'UniformOutput', false));
xlim([0 cfg.T]); ylim([0.3 numel(R)+0.7]); grid on; box on;
xlabel('Time (h)');
title('S3 resource schedule (blue travel, green work, orange wind-wait, grey rest, purple return)');
print(fig, fullfile(outDir, 'fig3_resource_gantt.png'), '-dpng', '-r150'); close(fig);

%% Fig. 4  MESS and ESS
fig = figure('Visible', 'off', 'Position', [100 100 1100 420]);
r = out.rec;
subplot(1,2,1); hold on;
for m = 1:size(r.messSoc,1)
    plot(r.t, r.messSoc(m,:)*100, 'LineWidth', 2);
end
for k = 1:size(r.essSoc,1)
    plot(r.t, r.essSoc(k,:)*100, '--', 'LineWidth', 1.2);
end
grid on; box on; xlabel('Time (h)'); ylabel('SOC (%)'); title('S3: MESS (solid) / ESS (dashed) SOC');
subplot(1,2,2); hold on;
for m = 1:size(r.messNode,1)
    nd = r.messNode(m,:); nd(nd == 0) = NaN;
    stairs(r.t, nd, 'LineWidth', 2);
end
grid on; box on; xlabel('Time (h)'); ylabel('Parked node (gap = in transit)');
title('S3: MESS time-space trajectory');
print(fig, fullfile(outDir, 'fig4_mess.png'), '-dpng', '-r150'); close(fig);

%% Fig. 5  Metric comparison
names = {'ENSw', 'ENS1', 'tFull', 'Rarea'};
ttl = {'Weighted ENS', 'Critical-load ENS (kWh)', 'Full restoration time (h)', 'Resilience index'};
fig = figure('Visible', 'off', 'Position', [100 100 1100 380]);
for q = 1:numel(names)
    subplot(1, numel(names), q);
    V = zeros(nS, nJ);
    for s = 1:nS
        for j = 1:nJ
            M = resilienceMetrics(res{s,j}, net, cfg);
            V(s,j) = M.(names{q});
        end
    end
    hb = bar(V);
    for j = 1:nJ, set(hb(j), 'FaceColor', col(j,:)); end
    set(gca, 'XTickLabel', {'Sc.1', 'Sc.2'}); grid on; title(ttl{q});
    if q == 1, legend({'S1','S2','S3'}, 'Location', 'northwest'); end
end
print(fig, fullfile(outDir, 'fig5_metrics.png'), '-dpng', '-r150'); close(fig);
end
