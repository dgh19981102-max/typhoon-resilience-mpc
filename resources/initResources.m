function [R, mess] = initResources(net, strategy)
% INITRESOURCES  Initialise multi-type emergency repair resources and mobile storage
%
%   Resource types (replacing the v1 'regular crews + mobile crew'):
%     UAV   inspection drone  - locates faults and identifies type; cannot fly above 12 m/s
%     ROBOT live-line robot   - conductor faults only, no de-energising or earthing, fast;
%                               live-line work rules forbid work above Beaufort 5 (10.7 m/s)
%     CREW  crane truck + crew - conductor, tower and combined faults;
%                               no work at height above Beaufort 6 (13.8 m/s); fatigue and rest
%
%   S1 (conventional) has 3 CREWs, matching v1 (2 regular crews + 1 mobile crew);
%   S2/S3 keep the same 3 crews and add 2 UAVs + 2 live-line robots,
%   isolating the benefit of new equipment and of coordinated optimisation.

dep = net.depotNodes;
R = struct('id',{},'type',{},'depot',{},'node',{},'speed',{},'windLimit',{}, ...
           'status',{},'fault',{},'tTravel',{},'tWork',{},'workHours',{}, ...
           'restLeft',{},'busyUntil',{},'log',{});

switch strategy
    case 'S1'
        R = add(R, 'CREW', dep(1), 40, 13.8);
        R = add(R, 'CREW', dep(2), 40, 13.8);
        R = add(R, 'CREW', dep(1), 40, 13.8);
    otherwise
        R = add(R, 'UAV',   dep(1), 50, 12.0);
        R = add(R, 'UAV',   dep(2), 50, 12.0);
        R = add(R, 'ROBOT', dep(1), 45, 10.7);
        R = add(R, 'ROBOT', dep(2), 45, 10.7);
        R = add(R, 'CREW',  dep(1), 40, 13.8);
        R = add(R, 'CREW',  dep(2), 40, 13.8);
        R = add(R, 'CREW',  dep(1), 40, 13.8);
end

% Mobile energy storage (MESS): grid-forming, can supply an island
mess = struct('id', {1, 2}, 'node', {dep(1), dep(2)}, 'arrNode', {0, 0}, ...
              'arrStep', {0, 0}, 'soc', {0.9, 0.9}, 'P', {800, 800}, 'E', {2400, 2400}, ...
              'speed', {40, 40});
end

function R = add(R, type, depot, speed, wl)
k = numel(R) + 1;
R(k).id = k; R(k).type = type; R(k).depot = depot; R(k).node = depot;
R(k).speed = speed; R(k).windLimit = wl; R(k).status = 'idle';
R(k).fault = 0; R(k).tTravel = 0; R(k).tWork = 0; R(k).workHours = 0;
R(k).restLeft = 0; R(k).busyUntil = 0; R(k).log = zeros(0,4);
end
