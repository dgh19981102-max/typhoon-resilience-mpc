function sol = fallbackOperation(net, st, essSoc, mess)
% FALLBACKOPERATION  Safe operating point if the optimisation fails:
%   all tie lines open, supply only buses still connected to the substation (conservative, feasible)
n = net.nNode; nb = net.nBranch;
av = st.lineAvail(:,1) & ~net.isTie;
f = net.branch(:,1); t = net.branch(:,2);
reach = false(n,1); reach(net.root) = true; changed = true;
while changed
    changed = false;
    for b = find(av)'
        if reach(f(b)) ~= reach(t(b))
            reach(f(b)) = true; reach(t(b)) = true; changed = true;
        end
    end
end
sol.ok = true;
sol.a = double(av & reach(f) & reach(t));
sol.x = double(reach);
sol.essSoc = essSoc;
sol.messSoc = [mess.soc]';
sol.messP = zeros(numel(mess),1);
sol.messMove = zeros(numel(mess),1);
sol.info = struct('time', 0);
end
