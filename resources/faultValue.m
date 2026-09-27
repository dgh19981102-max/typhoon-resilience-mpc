function v = faultValue(FL, net, xServed)
% FAULTVALUE  Repair value of each fault: weighted load downstream that is currently unserved (kW)
%   Plus 5% of the total downstream weighted load, since tie-line / microgrid transfer is only
%   temporary; this ensures faults in transferred areas are eventually repaired too.
v = zeros(1, numel(FL));
for f = 1:numel(FL)
    if ~FL(f).occurred || FL(f).repaired, continue; end
    ds = net.downstream{FL(f).line};
    if isempty(ds)          % tie-line fault: low impact
        v(f) = 1; continue;
    end
    wl = net.w(ds) .* net.Pd(ds);
    v(f) = sum(wl .* (1 - xServed(ds))) + 0.05*sum(wl);
end
end
