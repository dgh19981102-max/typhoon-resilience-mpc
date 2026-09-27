function [x, fval, ok, info] = solveMILP(c, A, b, Aeq, beq, lb, ub, intIdx, tlim)
% SOLVEMILP  Unified MILP solver interface
%   MATLAB : intlinprog (Optimization Toolbox);
%            swap in Gurobi/CPLEX here (e.g. via YALMIP) for faster solves
%   Octave : glpk (built-in)
%   min c'x  s.t.  A x <= b,  Aeq x = beq,  lb <= x <= ub,  x(intIdx) integer

if nargin < 9 || isempty(tlim), tlim = 30; end
isOctave = exist('OCTAVE_VERSION', 'builtin') ~= 0;
info = struct('solver', '', 'time', 0);
t0 = tic;
if ~isOctave && exist('intlinprog', 'file') == 2
    info.solver = 'intlinprog';
    opts = optimoptions('intlinprog', 'Display', 'off', 'MaxTime', tlim, ...
                        'RelativeGapTolerance', 1e-3);
    [x, fval, flag] = intlinprog(c, intIdx, A, b, Aeq, beq, lb, ub, opts);
    ok = flag > 0 || (flag == 2 && ~isempty(x));
else
    info.solver = 'glpk';
    n = numel(c);
    ctype = [repmat('U', size(A,1), 1); repmat('S', size(Aeq,1), 1)];
    vtype = repmat('C', n, 1); vtype(intIdx) = 'I';
    param.msglev = 0;
    param.tmlim  = round(tlim*1000);
    [x, fval, errnum, extra] = glpk(c(:), [A; Aeq], [b; beq], lb(:), ub(:), ctype, vtype, 1, param);
    % errnum: 0 = ok, 9 = time limit;  extra.status: 5 = optimal, 2 = feasible
    info.status = extra.status; info.errnum = errnum;
    ok = any(errnum == [0 9 14]) && any(extra.status == [2 5]) && ~isempty(x) && all(isfinite(x));
    if ok
        ok = all(A*x <= b + 1e-4) && all(abs(Aeq*x - beq) <= 1e-4);
    end
end
info.time = toc(t0);
if ~ok, x = []; fval = inf; end
end
