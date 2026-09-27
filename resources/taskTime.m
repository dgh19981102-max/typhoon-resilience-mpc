function [ok, tTravel, tWork] = taskTime(res, flt, net, roadFactor)
% TASKTIME  Travel time / work time (h) for resource res on fault flt
%   ok = false means this resource type cannot handle the fault (compatibility constraint)
%
%   Work-time model (h):
%                 conductor(1)  tower(2)  both(3)   notes
%     CREW         2.0          5.0       6.5       + line length / 6 km/h foot patrol if not located
%     ROBOT        0.8          -         -         only conductor faults confirmed by a UAV
%     UAV          -            -         -         0.1 + line length / 15 km/h (incl. battery swaps)
%   CREW efficiency drops 15% after more than 8 h on shift (fatigue)

if nargin < 4, roadFactor = 1; end
ok = true; tWork = 0;
b = flt.line;
dist = net.roadDist(res.node, net.branch(b,1));
switch res.type
    case 'UAV'
        if flt.detected, ok = false; end
        tTravel = dist*0.8 / res.speed;              % straight-line flight, unaffected by roads
        tWork   = 0.1 + net.len(b)/15;
        if 2*tTravel + tWork > 0.75                    % 45 min endurance, then battery swap
            tWork = tWork + 0.25*ceil((2*tTravel + tWork)/0.75 - 1);
        end
    case 'ROBOT'
        if ~(flt.detected && flt.type == 1), ok = false; end
        tTravel = dist / (res.speed*roadFactor);
        tWork   = 0.8;
    case 'CREW'
        tTravel = dist / (res.speed*roadFactor);
        switch flt.type
            case 1, tWork = 2.0;
            case 2, tWork = 5.0;
            otherwise, tWork = 6.5;
        end
        if ~flt.detected
            tWork = tWork + net.len(b)/6;             % foot patrol to locate the fault
        end
        if res.workHours > 8
            tWork = tWork*1.15;
        end
end
end
