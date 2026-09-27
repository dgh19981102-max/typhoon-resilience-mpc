function net = prepareNetwork(net, cfg)
% PREPARENETWORK  Pre-processing: line lengths, tower counts, road distances, load weights, downstream sets

n = net.nNode; nb = net.nBranch;
f = net.branch(:,1); t = net.branch(:,2);

% Geometric line length (km) and number of towers
net.len = sqrt(sum((net.xy(f,:) - net.xy(t,:)).^2, 2));
net.len = max(net.len, 0.3);
net.nTower = max(1, ceil(net.len / cfg.fragility.tower.span));
net.mid = (net.xy(f,:) + net.xy(t,:)) / 2;           % line midpoint (approximate fault location)

% Load weights
net.w = cfg.loadWeight(net.level)';
net.w = net.w(:);
net.Ptot = sum(net.Pd);
net.WPtot = sum(net.w .* net.Pd);

% Voltage-drop coefficient: U_j = U_i - kz*(r*P + x*Q)  (U = squared voltage in pu, P/Q in kW/kvar)
Zb = net.baseKV^2 / 1;            % Sbase = 1 MVA
net.kz = 2 / (Zb * 1000);

% Road distance matrix between buses (Manhattan x detour factor), for resource / MESS travel
D = zeros(n);
for i = 1:n
    D(i,:) = (abs(net.xy(:,1) - net.xy(i,1)) + abs(net.xy(:,2) - net.xy(i,2)))' * 1.15;
end
net.roadDist = D;

% Downstream bus sets in the base radial tree (tie lines open), for fault impact estimates
br = net.branch(~net.isTie,1:2); idxRad = find(~net.isTie);
adj = cell(n,1);
for k = 1:size(br,1)
    adj{br(k,1)}(end+1) = br(k,2); adj{br(k,2)}(end+1) = br(k,1);
end
parent = zeros(n,1); order = net.root; vis = false(n,1); vis(net.root) = true; h = 1;
while h <= numel(order)
    u = order(h); h = h + 1;
    for v = adj{u}
        if ~vis(v), vis(v) = true; parent(v) = u; order(end+1) = v; end %#ok<AGROW>
    end
end
net.parent = parent;
net.downstream = cell(nb,1);
for k = 1:numel(idxRad)
    b = idxRad(k);
    c = t(b); if parent(c) ~= f(b), c = f(b); end   % child bus
    net.downstream{b} = subtreeNodes(c, parent, order);
end
for b = find(net.isTie)'
    net.downstream{b} = [];
end

% Adjacency lists (all branches)
net.nodeBranches = cell(n,1);
for b = 1:nb
    net.nodeBranches{f(b)}(end+1) = b;
    net.nodeBranches{t(b)}(end+1) = b;
end
end

function s = subtreeNodes(c, parent, order)
inSub = false(numel(parent),1); inSub(c) = true;
for k = 1:numel(order)
    v = order(k);
    if parent(v) > 0 && inSub(parent(v)), inSub(v) = true; end
end
s = find(inSub)';
end
