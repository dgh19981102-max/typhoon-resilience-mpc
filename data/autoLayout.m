function xy = autoLayout(net, segLen)
% AUTOLAYOUT  Generate geographic bus coordinates (km) from the radial topology
%   The child with the largest subtree continues in the parent's direction (trunk);
%   other laterals branch perpendicular, alternating sides, with length scaled by
%   subtree size to reduce overlap. Used only for road distances and wind exposure.

n  = net.nNode;
br = net.branch(~net.isTie, 1:2);
adj = cell(n,1);
for k = 1:size(br,1)
    adj{br(k,1)}(end+1) = br(k,2);
    adj{br(k,2)}(end+1) = br(k,1);
end

% BFS for parent/child relations
parent = zeros(n,1); order = net.root; visited = false(n,1); visited(net.root) = true;
head = 1;
while head <= numel(order)
    u = order(head); head = head + 1;
    for v = adj{u}
        if ~visited(v)
            visited(v) = true; parent(v) = u; order(end+1) = v; %#ok<AGROW>
        end
    end
end
% Subtree sizes
sz = ones(n,1);
for k = numel(order):-1:2
    v = order(k); sz(parent(v)) = sz(parent(v)) + sz(v);
end

xy  = zeros(n,2);
dir = zeros(n,2); dir(net.root,:) = [1 0];
side = ones(n,1);
for k = 1:numel(order)
    u = order(k);
    ch = [];
    for v = adj{u}
        if parent(v) == u, ch(end+1) = v; end %#ok<AGROW>
    end
    if isempty(ch), continue; end
    [~, ix] = sort(sz(ch), 'descend'); ch = ch(ix);
    for j = 1:numel(ch)
        v = ch(j);
        if j == 1
            d = dir(u,:); L = segLen;
        else
            d = side(u) * [-dir(u,2), dir(u,1)];   % perpendicular, alternating sides
            side(u) = -side(u);
            L = segLen * (1 + 0.5*log(1 + sz(v)));
        end
        dir(v,:) = d;
        xy(v,:)  = xy(u,:) + L*d;
    end
end
end
