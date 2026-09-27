function [R, FL] = dispatchResources(R, FL, net, cfg, t, strategy, xServed, windFun, roadFactor)
% DISPATCHRESOURCES  Dispatch multi-type repair resources
%
%   S1/S2 (rules)    : idle resources go to the nearest open fault
%   S3    (proposed) : rolling-horizon task-assignment MILP
%       max  sum_{r,f} c_rf * u_rf
%       s.t. sum_f u_rf <= 1 (one new task per resource), sum_r u_rf <= 1 (one resource per fault)
%       c_rf = v_f * max(0, Tw - T_rf) - 0.1*travel_rf
%       T_rf = travel + wait for wind to drop below the work limit (typhoon forecast) + work time
%       v_f  = weighted load downstream of the fault still unserved (changes with reconfiguration / MESS support)
%   Only idle resources are committed each step; everything else is re-planned next step.

active = find([FL.occurred] & ~[FL.repaired]);
if isempty(active), return; end
v = faultValue(FL, net, xServed);
Tw = cfg.mpc.repairLookahead;

%% ---------- UAV inspection ----------
uav = find(strcmp({R.type}, 'UAV') & strcmp({R.status}, 'idle'));
for r = uav
    if windFun(net.xy(R(r).node,:), t) > R(r).windLimit, continue; end
    cand = active(~[FL(active).detected] & [FL(active).uavAssigned] == 0);
    best = 0; bestScore = -inf;
    for f = cand
        if windFun(net.mid(FL(f).line,:), t) > R(r).windLimit, continue; end
        [ok, tt, tw] = taskTime(R(r), FL(f), net, 1);
        if ~ok, continue; end
        if strcmp(strategy, 'S3')
            score = (v(f) + 1) / (tt + tw);           % value per hour
        else
            score = -tt;                              % nearest first
        end
        if score > bestScore, bestScore = score; best = f; end
    end
    if best > 0
        [~, tt, tw] = taskTime(R(r), FL(best), net, 1);
        R(r) = assign(R(r), best, tt, tw);
        FL(best).uavAssigned = r;
    end
end

%% ---------- Ground resources (robots / crews) ----------
gr = find(~strcmp({R.type}, 'UAV') & strcmp({R.status}, 'idle'));
cand = active([FL(active).assigned] == 0);
if isempty(gr) || isempty(cand), return; end

nr = numel(gr); nf = numel(cand);
okM = false(nr, nf); tT = zeros(nr, nf); tW = zeros(nr, nf); C = zeros(nr, nf);
for i = 1:nr
    for j = 1:nf
        [ok, tt, tw] = taskTime(R(gr(i)), FL(cand(j)), net, roadFactor);
        if ~ok, continue; end
        okM(i,j) = true; tT(i,j) = tt; tW(i,j) = tw;
        if strcmp(strategy, 'S3')
            wait = windWait(windFun, net.mid(FL(cand(j)).line,:), t + tt, R(gr(i)).windLimit, Tw);
            T = tt + wait + tw;
            C(i,j) = (v(cand(j)) + 1) * max(0, Tw - T) - 0.1*tt;
        end
    end
end

if strcmp(strategy, 'S3')
    % ---- task-assignment MILP ----
    [I, J] = find(okM & C > 0);
    if isempty(I), return; end
    nvar = numel(I);
    c = -C(sub2ind([nr nf], I, J));
    A = [sparse(I, 1:nvar, 1, nr, nvar); sparse(J, 1:nvar, 1, nf, nvar)];
    b = ones(nr + nf, 1);
    [u, ~, ok] = solveMILP(c, A, b, zeros(0,nvar), zeros(0,1), zeros(nvar,1), ones(nvar,1), 1:nvar, 5);
    if ~ok, return; end
    sel = find(u > 0.5)';
    for q = sel
        i = I(q); j = J(q);
        R(gr(i)) = assign(R(gr(i)), cand(j), tT(i,j), tW(i,j));
        FL(cand(j)).assigned = gr(i);
    end
else
    % ---- nearest fault first ----
    taken = false(1, nf);
    for i = 1:nr
        d = tT(i,:); d(~okM(i,:) | taken) = inf;
        [dm, j] = min(d);
        if isfinite(dm)
            R(gr(i)) = assign(R(gr(i)), cand(j), tT(i,j), tW(i,j));
            FL(cand(j)).assigned = gr(i); taken(j) = true;
        end
    end
end
end

function res = assign(res, f, tt, tw)
res.status = 'travel'; res.fault = f; res.tTravel = tt; res.tWork = tw;
end

function w = windWait(windFun, xy, t0, limit, Tw)
% Wait time on site until forecast wind drops below the work limit
w = 0;
while w < Tw && windFun(xy, t0 + w) > limit
    w = w + 0.5;
end
end
