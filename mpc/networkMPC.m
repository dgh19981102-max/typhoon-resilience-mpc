function sol = networkMPC(net, cfg, st, H)
% NETWORKMPC  Rolling-horizon (MPC) distribution-grid restoration as a mixed-integer linear program
%
%   Jointly optimises over the prediction horizon h = 1..H:
%     - network reconfiguration (status a_b,h of every line / tie switch) with radiality and islanding
%     - load pickup (x_i,h), weighted by load priority level
%     - DG output and fixed ESS charge/discharge
%     - mobile storage (MESS) routing and charge/discharge on a time-space network
%   Power flow uses LinDistFlow. Only the first step is executed; the problem is re-solved next step.
%
%   Radiality / islanding (single-commodity fictitious flow):
%     every energised bus consumes one unit of fictitious flow; only source buses
%     (substation / grid-forming ESS / MESS) may inject it.  sum(a) = sum(e) - sum(s)  =>  each
%     energised component is a tree rooted at exactly one source: radial operation with DER microgrids.
%
%   Fields of st:
%     lineAvail (nb x H)  line available at each step (0 while faulted; uses expected repair completion)
%     dgAvail   (nDG x H) available DG output (kW) from wind / irradiance forecast
%     essSoc    (nESS x 1)
%     prevA     (nb x 1)  switch status at the previous step
%     mess(m): node (parked bus or 0 in transit), arrNode, arrStep, soc, P, E
%     cand      candidate MESS parking buses (K x 1)
%     tau       (K x K) MESS transfer time between candidates in steps (diagonal = 1)
%     allowMove whether the MPC may route MESS (false for rule-based baselines)

n  = net.nNode; nb = net.nBranch; dt = cfg.dt;
f  = net.branch(:,1); t = net.branch(:,2);
rr = net.branch(:,3); xx = net.branch(:,4);
nDG = numel(net.dg); nES = numel(net.ess); nM = numel(st.mess);
K = numel(st.cand); cand = st.cand(:)';
Vmin2 = cfg.mpc.Vmin^2; Vmax2 = cfg.mpc.Vmax^2; Mv = 0.3;
root = net.root; Nf = n;

essNode = [net.ess.node]; dgNode = [net.dg.node];
srcCand = unique([root, essNode, cand]);
nS = numel(srcCand);
srcPos = zeros(n,1); srcPos(srcCand) = 1:nS;

%% ---------------- Variable indices ----------------
nv = 0;
A   = nv + reshape(1:nb*H, nb, H); nv = nv + nb*H;   % switch status (bin)
E   = nv + reshape(1:n*H,  n,  H); nv = nv + n*H;    % bus energised (bin)
S   = nv + reshape(1:nS*H, nS, H); nv = nv + nS*H;   % source active (bin)
F   = nv + reshape(1:nb*H, nb, H); nv = nv + nb*H;   % fictitious flow
G   = nv + reshape(1:nS*H, nS, H); nv = nv + nS*H;   % fictitious flow injection
P   = nv + reshape(1:nb*H, nb, H); nv = nv + nb*H;   % active power flow (kW)
Q   = nv + reshape(1:nb*H, nb, H); nv = nv + nb*H;   % reactive power flow (kvar)
U   = nv + reshape(1:n*H,  n,  H); nv = nv + n*H;    % squared voltage (pu)
X   = nv + reshape(1:n*H,  n,  H); nv = nv + n*H;    % load pickup fraction
PG  = nv + (1:H);  nv = nv + H;                      % substation injection
QG  = nv + (1:H);  nv = nv + H;
PDG = nv + reshape(1:nDG*H, nDG, H); nv = nv + nDG*H;
QDG = nv + reshape(1:nDG*H, nDG, H); nv = nv + nDG*H;
ECH = nv + reshape(1:nES*H, nES, H); nv = nv + nES*H;
EDC = nv + reshape(1:nES*H, nES, H); nv = nv + nES*H;
ESOC= nv + reshape(1:nES*H, nES, H); nv = nv + nES*H;
EQ  = nv + reshape(1:nES*H, nES, H); nv = nv + nES*H;
SW  = nv + reshape(1:nb*H, nb, H); nv = nv + nb*H;   % switching operation
Y   = nv + reshape(1:nM*K*H, nM, K, H); nv = nv + nM*K*H;       % MESS parked (bin)
MC  = nv + reshape(1:nM*K*H, nM, K, H); nv = nv + nM*K*H;       % MESS charging
MD  = nv + reshape(1:nM*K*H, nM, K, H); nv = nv + nM*K*H;       % MESS discharging
MQ  = nv + reshape(1:nM*K*H, nM, K, H); nv = nv + nM*K*H;       % MESS reactive power
MSOC= nv + reshape(1:nM*H, nM, H); nv = nv + nM*H;
W   = nv + reshape(1:nM*K*K*H, nM, K, K, H); nv = nv + nM*K*K*H; % time-space network arcs (h = 0..H-1)

lb = zeros(nv,1); ub = inf(nv,1); cc = zeros(nv,1); isInt = false(nv,1);
isInt([A(:);E(:);S(:);Y(:);W(:)]) = true;
ub([A(:);E(:);S(:);Y(:);W(:)]) = 1;
lb(F(:)) = -Nf; ub(F(:)) = Nf; ub(G(:)) = Nf;
for h = 1:H
    lb(P(:,h)) = -net.Smax; ub(P(:,h)) = net.Smax;
    lb(Q(:,h)) = -net.Smax; ub(Q(:,h)) = net.Smax;
    ub(A(:,h)) = double(st.lineAvail(:,h));
end
lb(U(:)) = Vmin2; ub(U(:)) = Vmax2;
ub(X(:)) = 1;
ub(PG) = 6000; lb(QG) = -4000; ub(QG) = 4000;
for g = 1:nDG
    ub(PDG(g,:)) = max(st.dgAvail(g,:), 0);
    lb(QDG(g,:)) = -0.3*net.dg(g).cap; ub(QDG(g,:)) = 0.3*net.dg(g).cap;
end
for k = 1:nES
    ub(ECH(k,:)) = net.ess(k).Pmax; ub(EDC(k,:)) = net.ess(k).Pmax;
    lb(ESOC(k,:)) = 0.1; ub(ESOC(k,:)) = 0.95;
    lb(EQ(k,:)) = -0.5*net.ess(k).Pmax; ub(EQ(k,:)) = 0.5*net.ess(k).Pmax;
end
for m = 1:nM
    ub(MC(m,:,:)) = st.mess(m).P; ub(MD(m,:,:)) = st.mess(m).P;
    lb(MQ(m,:,:)) = -0.5*st.mess(m).P; ub(MQ(m,:,:)) = 0.5*st.mess(m).P;
    lb(MSOC(m,:)) = 0.1; ub(MSOC(m,:)) = 0.95;
end
ub(SW(:)) = 1;
% Substation: always energised and always a source
lb(E(root,:)) = 1; lb(S(srcPos(root),:)) = 1;
lb(U(root,:)) = 1; ub(U(root,:)) = 1;

% Arcs arriving after H simply leave the horizon; when routing is not allowed, only 'stay' arcs remain
for m = 1:nM
    for k1 = 1:K
        for k2 = 1:K
            if k1 ~= k2 && ~st.allowMove
                ub(W(m,k1,k2,:)) = 0;
            end
        end
    end
end

%% ---------------- Constraints ----------------
cap = 60000;
RC = cell(cap,1); RV = cell(cap,1); RB = zeros(cap,1); RT = zeros(cap,1); r = 0;
% RT: 1 = '<=', 0 = '='

for h = 1:H
    % ---- Topology: a closed switch must connect two energised buses ----
    for b = 1:nb
        r=r+1; RC{r}=[A(b,h) E(f(b),h)]; RV{r}=[1 -1]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[A(b,h) E(t(b),h)]; RV{r}=[1 -1]; RB(r)=0; RT(r)=1;
        % fictitious flow only on closed branches
        r=r+1; RC{r}=[F(b,h) A(b,h)]; RV{r}=[1 -Nf]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[F(b,h) A(b,h)]; RV{r}=[-1 -Nf]; RB(r)=0; RT(r)=1;
        % power flow only on closed branches
        r=r+1; RC{r}=[P(b,h) A(b,h)]; RV{r}=[1 -net.Smax(b)]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[P(b,h) A(b,h)]; RV{r}=[-1 -net.Smax(b)]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[Q(b,h) A(b,h)]; RV{r}=[1 -net.Smax(b)]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[Q(b,h) A(b,h)]; RV{r}=[-1 -net.Smax(b)]; RB(r)=0; RT(r)=1;
        % LinDistFlow voltage drop (big-M relaxation)
        cz = net.kz;
        r=r+1; RC{r}=[U(t(b),h) U(f(b),h) P(b,h) Q(b,h) A(b,h)];
               RV{r}=[1 -1 cz*rr(b) cz*xx(b) Mv]; RB(r)=Mv; RT(r)=1;
        r=r+1; RC{r}=[U(t(b),h) U(f(b),h) P(b,h) Q(b,h) A(b,h)];
               RV{r}=[-1 1 -cz*rr(b) -cz*xx(b) Mv]; RB(r)=Mv; RT(r)=1;
        % switching operation count
        if h == 1
            r=r+1; RC{r}=[A(b,h) SW(b,h)]; RV{r}=[1 -1]; RB(r)=st.prevA(b); RT(r)=1;
            r=r+1; RC{r}=[A(b,h) SW(b,h)]; RV{r}=[-1 -1]; RB(r)=-st.prevA(b); RT(r)=1;
        else
            r=r+1; RC{r}=[A(b,h) A(b,h-1) SW(b,h)]; RV{r}=[1 -1 -1]; RB(r)=0; RT(r)=1;
            r=r+1; RC{r}=[A(b,h) A(b,h-1) SW(b,h)]; RV{r}=[-1 1 -1]; RB(r)=0; RT(r)=1;
        end
    end
    % radiality (forest) constraint
    r=r+1; RC{r}=[A(:,h)' E(:,h)' S(:,h)']; RV{r}=[ones(1,nb) -ones(1,n) ones(1,nS)];
    RB(r)=0; RT(r)=0;

    % source activation conditions
    for j = 1:nS
        i = srcCand(j);
        r=r+1; RC{r}=[S(j,h) E(i,h)]; RV{r}=[1 -1]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[G(j,h) S(j,h)]; RV{r}=[1 -Nf]; RB(r)=0; RT(r)=1;
        if i ~= root
            hasESS = any(essNode == i);
            kc = find(cand == i);
            cols = S(j,h); vals = 1; rhs = double(hasESS);
            if ~isempty(kc)
                cols = [cols, reshape(Y(:,kc,h),1,[])]; vals = [vals, -ones(1,nM)];
            end
            r=r+1; RC{r}=cols; RV{r}=vals; RB(r)=rhs; RT(r)=1;
            % grid-forming source bus voltage fixed at 1.0 pu
            r=r+1; RC{r}=[U(i,h) S(j,h)]; RV{r}=[1 Mv]; RB(r)=1+Mv; RT(r)=1;
            r=r+1; RC{r}=[U(i,h) S(j,h)]; RV{r}=[-1 Mv]; RB(r)=-1+Mv; RT(r)=1;
        end
    end

    % ---- Bus balance (fictitious flow / active / reactive) ----
    for i = 1:n
        inB = find(t == i)'; outB = find(f == i)';
        % fictitious flow
        cols = [F(inB,h)' F(outB,h)' E(i,h)]; vals = [ones(1,numel(inB)) -ones(1,numel(outB)) -1];
        if srcPos(i) > 0, cols = [cols G(srcPos(i),h)]; vals = [vals 1]; end
        r=r+1; RC{r}=cols; RV{r}=vals; RB(r)=0; RT(r)=0;
        % active power
        cols = [P(inB,h)' P(outB,h)' X(i,h)]; vals = [ones(1,numel(inB)) -ones(1,numel(outB)) -net.Pd(i)];
        colsQ = [Q(inB,h)' Q(outB,h)' X(i,h)]; valsQ = [ones(1,numel(inB)) -ones(1,numel(outB)) -net.Qd(i)];
        if i == root
            cols = [cols PG(h)]; vals = [vals 1]; colsQ = [colsQ QG(h)]; valsQ = [valsQ 1];
        end
        g = find(dgNode == i);
        for gg = g, cols=[cols PDG(gg,h)]; vals=[vals 1]; colsQ=[colsQ QDG(gg,h)]; valsQ=[valsQ 1]; end
        k = find(essNode == i);
        for kk = k
            cols=[cols EDC(kk,h) ECH(kk,h)]; vals=[vals 1 -1]; colsQ=[colsQ EQ(kk,h)]; valsQ=[valsQ 1];
        end
        kc = find(cand == i);
        if ~isempty(kc)
            cols  = [cols reshape(MD(:,kc,h),1,[]) reshape(MC(:,kc,h),1,[])];
            vals  = [vals ones(1,nM) -ones(1,nM)];
            colsQ = [colsQ reshape(MQ(:,kc,h),1,[])]; valsQ = [valsQ ones(1,nM)];
        end
        r=r+1; RC{r}=cols;  RV{r}=vals;  RB(r)=0; RT(r)=0;
        r=r+1; RC{r}=colsQ; RV{r}=valsQ; RB(r)=0; RT(r)=0;
        % load can only be picked up at energised buses
        r=r+1; RC{r}=[X(i,h) E(i,h)]; RV{r}=[1 -1]; RB(r)=0; RT(r)=1;
    end

    % ---- DG / ESS coupled to bus energisation ----
    for gg = 1:nDG
        i = dgNode(gg);
        r=r+1; RC{r}=[PDG(gg,h) E(i,h)]; RV{r}=[1 -net.dg(gg).cap]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[QDG(gg,h) E(i,h)]; RV{r}=[1 -0.3*net.dg(gg).cap]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[QDG(gg,h) E(i,h)]; RV{r}=[-1 -0.3*net.dg(gg).cap]; RB(r)=0; RT(r)=1;
    end
    for kk = 1:nES
        i = essNode(kk); Pm = net.ess(kk).Pmax; Ek = net.ess(kk).E;
        r=r+1; RC{r}=[ECH(kk,h) E(i,h)]; RV{r}=[1 -Pm]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[EDC(kk,h) E(i,h)]; RV{r}=[1 -Pm]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[EQ(kk,h) E(i,h)]; RV{r}=[1 -0.5*Pm]; RB(r)=0; RT(r)=1;
        r=r+1; RC{r}=[EQ(kk,h) E(i,h)]; RV{r}=[-1 -0.5*Pm]; RB(r)=0; RT(r)=1;
        % SOC dynamics
        eta = 0.95;
        if h == 1
            r=r+1; RC{r}=[ESOC(kk,h) ECH(kk,h) EDC(kk,h)];
            RV{r}=[1 -eta*dt/Ek dt/(eta*Ek)]; RB(r)=st.essSoc(kk); RT(r)=0;
        else
            r=r+1; RC{r}=[ESOC(kk,h) ESOC(kk,h-1) ECH(kk,h) EDC(kk,h)];
            RV{r}=[1 -1 -eta*dt/Ek dt/(eta*Ek)]; RB(r)=0; RT(r)=0;
        end
    end

    % ---- MESS power and SOC ----
    for m = 1:nM
        Pm = st.mess(m).P; Em = st.mess(m).E; eta = 0.95;
        for kc = 1:K
            r=r+1; RC{r}=[MC(m,kc,h) Y(m,kc,h)]; RV{r}=[1 -Pm]; RB(r)=0; RT(r)=1;
            r=r+1; RC{r}=[MD(m,kc,h) Y(m,kc,h)]; RV{r}=[1 -Pm]; RB(r)=0; RT(r)=1;
            r=r+1; RC{r}=[MQ(m,kc,h) Y(m,kc,h)]; RV{r}=[1 -0.5*Pm]; RB(r)=0; RT(r)=1;
            r=r+1; RC{r}=[MQ(m,kc,h) Y(m,kc,h)]; RV{r}=[-1 -0.5*Pm]; RB(r)=0; RT(r)=1;
        end
        cols = [MSOC(m,h) reshape(MC(m,:,h),1,[]) reshape(MD(m,:,h),1,[])];
        vals = [1 -eta*dt/Em*ones(1,K) dt/(eta*Em)*ones(1,K)];
        if h == 1
            rhs = st.mess(m).soc;
        else
            cols = [cols MSOC(m,h-1)]; vals = [vals -1]; rhs = 0;
        end
        r=r+1; RC{r}=cols; RV{r}=vals; RB(r)=rhs; RT(r)=0;
    end
end

% ---- Time-space network (TSN) flow conservation ----
for m = 1:nM
    y0 = zeros(1,K);
    if st.mess(m).node > 0
        y0(cand == st.mess(m).node) = 1;
    end
    for h0 = 0:H-1
        for k1 = 1:K
            % departures = current parking state
            cols = reshape(W(m,k1,:,h0+1),1,[]); vals = ones(1,K);
            if h0 == 0
                rhs = y0(k1);
            else
                cols = [cols Y(m,k1,h0)]; vals = [vals -1]; rhs = 0;
            end
            r=r+1; RC{r}=cols; RV{r}=vals; RB(r)=rhs; RT(r)=0;
        end
    end
    for h = 1:H
        for k2 = 1:K
            cols = Y(m,k2,h); vals = 1; rhs = 0;
            for k1 = 1:K
                h0 = h - st.tau(k1,k2);
                if h0 >= 0
                    cols = [cols W(m,k1,k2,h0+1)]; vals = [vals -1]; %#ok<AGROW>
                end
            end
            if st.mess(m).node == 0 && st.mess(m).arrStep == h && cand(k2) == st.mess(m).arrNode
                rhs = 1;
            end
            r=r+1; RC{r}=cols; RV{r}=vals; RB(r)=rhs; RT(r)=0;
        end
    end
end

%% ---------------- Objective ----------------
for h = 1:H
    cc(X(:,h)) = -net.w .* net.Pd * dt;
    cc(SW(:,h)) = cfg.mpc.switchCost;
    cc(ECH(:,h)) = 0.02; cc(EDC(:,h)) = 0.02;
    cc(MC(:,:,h)) = 0.02; cc(MD(:,:,h)) = 0.02;
end
for m = 1:nM
    for k1 = 1:K
        for k2 = 1:K
            if k1 ~= k2, cc(W(m,k1,k2,:)) = cfg.mpc.travelCost; end
        end
    end
    cc(MSOC(m,H)) = cc(MSOC(m,H)) - cfg.socValue * st.mess(m).E;
end
for kk = 1:nES
    cc(ESOC(kk,H)) = cc(ESOC(kk,H)) - cfg.socValue * net.ess(kk).E;
end

%% ---------------- Assemble and solve ----------------
RC = RC(1:r); RV = RV(1:r); RB = RB(1:r); RT = RT(1:r);
len = cellfun(@numel, RC);
Ii = repelem((1:r)', len);
Jj = [RC{:}]'; Vv = [RV{:}]';
Aall = sparse(Ii, Jj, Vv, r, nv);
isLe = RT == 1;
Ain = Aall(isLe,:); bin = RB(isLe);
Aeq = Aall(~isLe,:); beq = RB(~isLe);

[z, fval, ok, info] = solveMILP(cc, Ain, bin, Aeq, beq, lb, ub, find(isInt), cfg.mpc.timeLimit);

sol.ok = ok; sol.info = info; sol.nVar = nv; sol.nInt = nnz(isInt); sol.nCon = r;
if ~ok, return; end
sol.obj   = fval;
sol.a     = round(z(A(:,1)));
sol.e     = round(z(E(:,1)));
sol.x     = min(max(z(X(:,1)),0),1) .* sol.e;
sol.U     = z(U(:,1));
sol.pg    = z(PG(1));
sol.pdg   = z(PDG(:,1));
sol.essP  = z(EDC(:,1)) - z(ECH(:,1));
sol.essSoc= z(ESOC(:,1));
sol.messSoc = z(MSOC(:,1));
sol.messP = zeros(nM,1); sol.messNode = zeros(nM,1);
for m = 1:nM
    yk = squeeze(z(Y(m,:,1)));
    sol.messP(m) = sum(z(MD(m,:,1))) - sum(z(MC(m,:,1)));
    if any(yk > 0.5), sol.messNode(m) = cand(find(yk > 0.5, 1)); end
end
% MESS departure decisions in the first step
sol.messMove = zeros(nM,1);
for m = 1:nM
    if st.mess(m).node > 0
        k1 = find(cand == st.mess(m).node);
        wk = squeeze(z(W(m,k1,:,1)));
        [~, k2] = max(wk);
        if k2 ~= k1, sol.messMove(m) = cand(k2); end
    end
end
% Planned trajectory (for visualisation)
sol.planY = zeros(nM, H);
for m = 1:nM
    for h = 1:H
        yk = squeeze(z(Y(m,:,h)));
        if any(yk > 0.5), sol.planY(m,h) = cand(find(yk > 0.5,1)); end
    end
end
end
