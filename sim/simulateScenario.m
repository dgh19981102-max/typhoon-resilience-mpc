function out = simulateScenario(net, cfg, faults, dp0, strategy)
% SIMULATESCENARIO  Time-sequential restoration for one fault scenario and one strategy
%   Each time step:
%     1) new faults occur (at their failure times)
%     2) advance resource states (travel / wind hold / work / rest); finished repairs return lines to service
%     3) dispatch idle resources (rules or rolling optimisation)
%     4) optimise network operation (S3: H-step MPC + time-space-network MESS; S1/S2: single step + rule-based MESS)
%     5) apply the first-step decisions and record

dt = cfg.dt; tAx = 0:dt:cfg.T; nt = numel(tAx);
n = net.nNode; nb = net.nBranch; nES = numel(net.ess);
isMPC = strcmp(strategy, 'S3');
H = 1; if isMPC, H = cfg.mpc.horizon; end

windFun = @(xy, tt) typhoonWind(cfg.typhoon, dp0, xy, tt);
dgAll = dgAvailable(net, cfg, dp0, 0:dt:(cfg.T + (cfg.mpc.horizon+1)*dt));

% ---- fault list ----
FL = struct('line',{},'tFail',{},'type',{},'occurred',{},'detected',{},'repaired',{}, ...
            'assigned',{},'uavAssigned',{},'tDetect',{},'tStart',{},'tRepaired',{});
for i = 1:size(faults,1)
    FL(i).line = faults(i,1); FL(i).tFail = faults(i,2); FL(i).type = faults(i,3);
    FL(i).occurred = false; FL(i).detected = false; FL(i).repaired = false;
    FL(i).assigned = 0; FL(i).uavAssigned = 0;
    FL(i).tDetect = NaN; FL(i).tStart = NaN; FL(i).tRepaired = NaN;
end

[R, mess] = initResources(net, strategy);
nM = numel(mess);
cand = unique([net.depotNodes(:); find(net.level == 1)])';
essSoc = [net.ess.soc0]';
prevA = double(~net.isTie);
xServed = ones(n,1);
messPlast = zeros(nM,1);

% ---- records ----
rec.t = tAx; rec.servedP = zeros(1,nt); rec.servedW = zeros(1,nt);
rec.lvl1 = zeros(1,nt); rec.nOut = zeros(1,nt); rec.solveTime = zeros(1,nt);
rec.messNode = zeros(nM,nt); rec.messSoc = zeros(nM,nt); rec.messP = zeros(nM,nt);
rec.essSoc = zeros(nES,nt); rec.tieClosed = zeros(1,nt); rec.x = zeros(n,nt);
rec.lineOut = false(nb,nt); rec.solverFail = 0; rec.fallback = 0; rec.nSolve = 0;
lvl1 = net.level == 1;

for k = 1:nt
    t = tAx(k);
    % 1) faults occur
    for f = 1:numel(FL)
        if ~FL(f).occurred && FL(f).tFail <= t + 1e-9, FL(f).occurred = true; end
    end
    % 2) advance resources (previous step -> now)
    if k > 1
        [R, FL] = advanceResources(R, FL, net, cfg, t - dt, windFun);
    end
    Vc = windFun(mean(net.xy,1), t);
    rf = 1; if Vc > 15, rf = max(0.5, 1 - (Vc - 15)/20); end     % road speed factor (fallen trees, flooding)
    % 3) dispatch
    [R, FL] = dispatchResources(R, FL, net, cfg, t, strategy, xServed, windFun, rf);

    % lines currently out of service
    act = find([FL.occurred] & ~[FL.repaired]);
    lineOutNow = false(nb,1); lineOutNow([FL(act).line]) = true;
    rec.lineOut(:,k) = lineOutNow;
    rec.nOut(k) = numel(act);

    % MESS transfer steps between candidates (road conditions included)
    K = numel(cand); tau = ones(K);
    for i = 1:K
        for j = 1:K
            if i ~= j
                tt = net.roadDist(cand(i), cand(j)) / (mess(1).speed*rf);
                tau(i,j) = ceil((tt + 0.25)/dt) + 1;     % includes 15 min connection time
            end
        end
    end

    if isempty(act) && all([mess.node] > 0) && k > 1 && all(xServed > 0.999)
        % no faults: normal operation, no optimisation needed
        sol = struct('ok', true, 'a', double(~net.isTie), 'x', ones(n,1), ...
                     'essSoc', essSoc, 'messSoc', [mess.soc]', 'messP', zeros(nM,1), ...
                     'messMove', zeros(nM,1), 'info', struct('time', 0));
    else
        % rule-based MESS dispatch (S1/S2)
        if ~isMPC
            mess = heuristicMESS(mess, net, xServed, cand, tau, messPlast);
        end
        % 4) build MPC state
        st = struct();
        st.lineAvail = true(nb, H);
        for f = act
            b = FL(f).line;
            st.lineAvail(b,:) = false;
            if isMPC && FL(f).assigned > 0
                r = FL(f).assigned;
                eta = t + max(R(r).tTravel,0)*strcmp(R(r).status,'travel') + max(R(r).tWork,0);
                for h = 2:H     % step 1 is the actual state; expected repair times apply to future steps only
                    if eta <= t + (h-1)*dt + 1e-9, st.lineAvail(b,h) = true; end
                end
            end
        end
        st.dgAvail = dgAll(:, k:k+H-1);
        st.essSoc = essSoc; st.prevA = prevA;
        st.mess = rmfield(mess, {'id','speed'});
        st.cand = cand; st.tau = tau; st.allowMove = isMPC;
        sol = networkMPC(net, cfg, st, H);
        rec.nSolve = rec.nSolve + 1;
        if ~sol.ok && H > 1
            % multi-step model not solved within the time limit: fall back to single step (still optimal switching)
            rec.solverFail = rec.solverFail + 1;
            st1 = st; st1.lineAvail = st.lineAvail(:,1); st1.dgAvail = st.dgAvail(:,1);
            sol = networkMPC(net, cfg, st1, 1);
            sol.messMove = zeros(nM,1);
        end
        if ~sol.ok
            rec.fallback = rec.fallback + 1;
            sol = fallbackOperation(net, st, essSoc, mess);
        end
    end
    rec.solveTime(k) = sol.info.time;

    % 5) apply first-step decisions
    xServed = sol.x; prevA = sol.a; essSoc = sol.essSoc(:);
    messPlast = sol.messP(:);
    for m = 1:nM
        mess(m).soc = sol.messSoc(m);
        if mess(m).node == 0                         % in transit
            if mess(m).arrStep <= 1
                mess(m).node = mess(m).arrNode; mess(m).arrNode = 0; mess(m).arrStep = 0;
            else
                mess(m).arrStep = mess(m).arrStep - 1;
            end
        elseif sol.messMove(m) > 0                    % MPC decided to depart
            k1 = find(cand == mess(m).node); k2 = find(cand == sol.messMove(m));
            mess(m).arrNode = sol.messMove(m); mess(m).arrStep = tau(k1,k2) - 1;
            mess(m).node = 0;
        end
        rec.messNode(m,k) = mess(m).node; rec.messSoc(m,k) = mess(m).soc;
        rec.messP(m,k) = sol.messP(m);
    end
    rec.essSoc(:,k) = essSoc;
    rec.x(:,k) = xServed;
    rec.servedP(k) = sum(xServed .* net.Pd);
    rec.servedW(k) = sum(xServed .* net.Pd .* net.w);
    rec.lvl1(k) = sum(xServed(lvl1) .* net.Pd(lvl1)) / sum(net.Pd(lvl1));
    rec.tieClosed(k) = sum(sol.a(net.isTie) > 0.5);
end

out.strategy = strategy; out.rec = rec; out.FL = FL; out.R = R; out.faults = faults;
end

function mess = heuristicMESS(mess, net, xServed, cand, tau, messPlast)
% v1-style priority rule: MESS goes to the nearest de-energised level-1 bus; returns to depot when SOC is low
targets = [mess.arrNode]; targets = targets(targets > 0);
lv1 = cand(net.level(cand) == 1); lv1 = lv1(:)';
for m = 1:numel(mess)
    if mess(m).node == 0, continue; end
    k1 = find(cand == mess(m).node);
    here = mess(m).node;
    if mess(m).soc < 0.25
        if xServed(here) > 0.5 && messPlast(m) <= 1, continue; end   % already charging at an energised bus
        dst = net.depotNodes;
    else
        if net.level(here) == 1 && messPlast(m) > 1, continue; end  % currently supporting a level-1 load
        occupied = [mess([mess.node] > 0).node];
        dst = lv1(xServed(lv1)' < 0.5 & ~ismember(lv1, [targets occupied]));
    end
    if isempty(dst), continue; end
    [~, j] = min(arrayfun(@(d) tau(k1, cand == d), dst));
    if dst(j) == here, continue; end
    k2 = find(cand == dst(j));
    mess(m).arrNode = dst(j); mess(m).arrStep = tau(k1,k2); mess(m).node = 0;
    targets(end+1) = dst(j); %#ok<AGROW>
end
end
