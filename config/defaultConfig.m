function cfg = defaultConfig()
% DEFAULTCONFIG  Global simulation parameters
%   Typhoon distribution-grid restoration framework v2.0:
%   multi-resource repair coordination + rolling-horizon MPC.
%   Units: power kW, energy kWh, distance km, time h, wind speed m/s

cfg = struct();
cfg.seed      = 8;
cfg.caseName  = 'ieee69';      % 'ieee69' | 'ieee33'

%% Time
cfg.dt   = 0.5;                % simulation step (h)
cfg.T    = 36;                 % simulation horizon (h)

%% Typhoon (Holland parametric wind field + Vickery landfall decay)
cfg.typhoon.lat        = 22.0;           % latitude (deg), for Coriolis term and Rmax relation
cfg.typhoon.landfallXY = [10, -60];      % landfall point (km, same frame as the grid)
cfg.typhoon.heading    = 60;             % track heading (deg, east = 0, counter-clockwise)
cfg.typhoon.speed      = 25;             % translation speed (km/h)
cfg.typhoon.tLand      = 5;              % landfall time (h)
cfg.typhoon.decay      = 0.08;           % post-landfall pressure-deficit decay rate (1/h)
cfg.typhoon.rho        = 1.15;           % air density (kg/m3)
cfg.typhoon.surfaceFactor = 0.78;        % gradient wind -> 10 m surface wind reduction
cfg.typhoon.zLine      = 15;             % mean conductor height (m)
cfg.typhoon.alphaZ     = 0.16;           % wind-profile power-law exponent
% Two storm intensities (central pressure deficit at landfall, Pa)
cfg.scenarios(1).name = 'Scenario 1: moderate typhoon';
cfg.scenarios(1).dp0  = 4400;
cfg.scenarios(2).name = 'Scenario 2: severe typhoon (many tower failures)';
cfg.scenarios(2).dp0  = 5000;

%% Component fragility (lognormal fragility curves)
cfg.fragility.tower.median = 62;   % median failure gust of a single tower (m/s, 3 s gust)
cfg.fragility.tower.beta   = 0.12;
cfg.fragility.tower.span   = 0.25; % span length (km); one tower per span
cfg.fragility.cond.median  = 72;   % median conductor failure gust incl. trees/debris, per km
cfg.fragility.cond.beta    = 0.35;
cfg.fragility.gust         = 1.35; % gust factor (10 min mean -> 3 s gust)

%% Monte Carlo sampling and scenario reduction
cfg.mc.nSamples   = 300;           % samples per storm intensity
cfg.mc.nClusters  = 5;             % number of k-medoids clusters

%% Load priority weights
cfg.loadWeight = [10, 3, 1];       % weight per kWh not supplied: level 1 / 2 / 3 loads
cfg.socValue   = 1.5;              % value of stored energy at the end of the MPC horizon (weight/kWh)

%% MPC
cfg.mpc.horizon      = 4;          % prediction steps (4 x 0.5 h = 2 h)
cfg.mpc.switchCost   = 0.5;        % cost per switching operation
cfg.mpc.travelCost   = 2.0;        % cost per MESS trip
cfg.mpc.timeLimit    = 10;         % time limit per solve (s); intlinprog/Gurobi usually < 1 s
cfg.mpc.Vmin = 0.90; cfg.mpc.Vmax = 1.05;
cfg.mpc.repairLookahead = 8;       % look-ahead window for repair dispatch (h)

%% Strategies compared
%  S1: conventional   - repair crews only, nearest-first dispatch, rule-based MESS, single-step network optimisation
%  S2: multi-resource - UAVs + live-line robots + crews, nearest-first, rule-based MESS, single-step optimisation
%  S3: proposed       - rolling-horizon resource assignment + time-space-network MESS + multi-step MPC
cfg.strategies = {'S1', 'S2', 'S3'};
cfg.strategyNames = {'S1 Conventional crews', 'S2 Multi-resource, rules', 'S3 Multi-resource + MPC'};
end
