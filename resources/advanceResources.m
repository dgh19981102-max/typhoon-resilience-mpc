function [R, FL, events] = advanceResources(R, FL, net, cfg, t, windFun)
% ADVANCERESOURCES  Advance every resource by one time step
%   States: idle / travel / work / return / rest
%   Work progresses only while the wind at the fault is within the resource's work limit (else hold)
%   log rows: [time, state code, faulted line, wind-hold flag]
%   State codes: 0 idle, 1 travel, 2 work, 3 wind hold, 4 rest, 5 return
dt = cfg.dt; events = [];
for r = 1:numel(R)
    code = 0; ln = 0; waiting = 0;
    f = R(r).fault;
    if f > 0, ln = FL(f).line; end
    switch R(r).status
        case 'rest'
            code = 4;
            R(r).restLeft = R(r).restLeft - dt;
            if R(r).restLeft <= 1e-9
                R(r).status = 'idle'; R(r).workHours = 0;
            end
        case 'travel'
            code = 1;
            % driving/flight safety: hold in place if wind at destination exceeds the limit (ground 20 m/s, UAV its own limit)
            lim = 20; if strcmp(R(r).type, 'UAV'), lim = R(r).windLimit; end
            if windFun(net.mid(FL(f).line,:), t) > lim
                R(r).log(end+1,:) = [t, 3, ln, 1];
                continue;
            end
            R(r).tTravel = R(r).tTravel - dt;
            R(r).workHours = R(r).workHours + dt;
            if R(r).tTravel <= 1e-9
                R(r).status = 'work';
                R(r).node = net.branch(FL(f).line, 1);
                if isnan(FL(f).tStart), FL(f).tStart = t + dt; end
            end
        case 'work'
            vw = windFun(net.mid(FL(f).line,:), t);
            if vw > R(r).windLimit
                code = 3; waiting = 1;           % wind above limit: stop work and hold
            else
                code = 2;
                R(r).tWork = R(r).tWork - dt;
                R(r).workHours = R(r).workHours + dt;
            end
            if R(r).tWork <= 1e-9
                if strcmp(R(r).type, 'UAV')
                    FL(f).detected = true; FL(f).tDetect = t + dt;
                    FL(f).uavAssigned = 0;
                    R(r).status = 'return';
                    R(r).tTravel = net.roadDist(R(r).node, R(r).depot)*0.8/R(r).speed;
                    R(r).node = R(r).depot;
                else
                    FL(f).detected = true; FL(f).repaired = true; FL(f).tRepaired = t + dt;
                    events(end+1) = f; %#ok<AGROW>
                    R(r).status = 'idle';
                    if strcmp(R(r).type, 'CREW') && R(r).workHours >= 12
                        R(r).status = 'rest'; R(r).restLeft = 4;   % 12 h on shift -> 4 h rest
                    end
                end
                R(r).fault = 0;
            end
        case 'return'
            code = 5;
            R(r).tTravel = R(r).tTravel - dt;
            if R(r).tTravel <= 1e-9, R(r).status = 'idle'; end
    end
    R(r).log(end+1,:) = [t, code, ln, waiting];
end
end
