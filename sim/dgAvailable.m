function Pav = dgAvailable(net, cfg, dp0, tvec)
% DGAVAILABLE  Forecast of available DG output under the typhoon (kW)
%   PV : clear-sky irradiance (sinusoid 06:00-18:00) x cloud factor (down to 25% within 3*Rmax of the eye)
%   WT : standard power curve (cut-in 3 / rated 12 / cut-out 25 m/s), wind scaled to 80 m hub height
%   Simulation t = 0 corresponds to 06:00 local time
nDG = numel(net.dg); Pav = zeros(nDG, numel(tvec));
xy = net.xy([net.dg.node], :);
for k = 1:numel(tvec)
    t = tvec(k);
    [V, st] = typhoonWind(cfg.typhoon, dp0, xy, t);
    tod = mod(6 + t, 24);
    irr = max(0, sin(pi*(tod - 6)/12));
    for g = 1:nDG
        cap = net.dg(g).cap;
        if strcmp(net.dg(g).type, 'PV')
            dcen = norm(xy(g,:) - st.center);
            cloud = 0.25 + 0.55*min(1, max(0, (dcen - 3*st.Rmax)/(3*st.Rmax)));
            Pav(g,k) = cap * irr * cloud;
        else
            vh = V(g) * (80/cfg.typhoon.zLine)^cfg.typhoon.alphaZ;
            if vh < 3 || vh > 25
                Pav(g,k) = 0;
            elseif vh >= 12
                Pav(g,k) = cap;
            else
                Pav(g,k) = cap * (vh^3 - 27) / (12^3 - 27);
            end
        end
    end
end
end
