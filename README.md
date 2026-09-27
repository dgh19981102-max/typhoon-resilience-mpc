# Typhoon-Resilient Distribution Grid: Multi-Resource Repair Coordinated by MPC

English | [中文](README_zh.md)

![MATLAB](https://img.shields.io/badge/MATLAB-R2020b%2B-0076A8)
![Octave](https://img.shields.io/badge/GNU%20Octave-8%2B-blue)
![License](https://img.shields.io/badge/license-MIT-green)

A MATLAB framework for restoring a distribution feeder during and after a typhoon. It models the storm physically, generates line faults from fragility curves, and compares a conventional crew-only response with a coordinated response in which **drones, live-line robots and repair crews** are dispatched and **mobile storage, DG and network switching** are scheduled by a **rolling-horizon mixed-integer MPC**.

**Case study page:** https://dgh19981102-max.github.io/typhoon-resilience-mpc/

![Overview](docs/figures/fig_overview.png)

## Highlights

| Severe typhoon, IEEE 69-bus, 17 faults | Conventional crews | Multi-resource + MPC | Change |
|---|---|---|---|
| Weighted energy not supplied | 52,611 | 23,144 | **−56%** |
| Critical-load energy not supplied | 2,779 kWh | 747 kWh | **−73%** |
| Mean critical-load outage | 2.8 h | 0.9 h | **−67%** |
| Faults cleared within 36 h | 10 / 17 | 17 / 17 | |

## Method

**Hazard.** Holland (1980) gradient wind profile with Vickery empirical relations for `Rmax` and `B`, Coriolis term, forward-motion asymmetry, exponential post-landfall decay and a power-law height profile.

**Faults.** Lognormal fragility curves for towers (per span) and conductors (per km). Time-sequential Monte Carlo with fixed random thresholds against the running maximum gust yields consistent failure times and types (conductor / tower / both). k-medoids reduction selects a representative scenario for each storm intensity.

**Repair resources.**

| Resource | Role | Work wind limit | Work time |
|---|---|---|---|
| Inspection UAV | Locate fault, identify type | 12 m/s | 0.1 h + length / 15 km/h, battery swaps |
| Live-line robot | Conductor faults only, no de-energising | 10.7 m/s | 0.8 h |
| Crane crew | Conductor, tower and combined faults | 13.8 m/s | 2.0 / 5.0 / 6.5 h (+ foot patrol if unlocated) |

Ground vehicles hold when wind exceeds 20 m/s, travel slows under storm conditions, and crews rest 4 h after 12 h on shift.

**Rolling-horizon MILP.** Each 0.5 h step solves a 4-step (2 h) problem and executes the first step:

- switch status of every line and tie line, node energisation, grid-forming source activation
- radial operation and microgrid islanding via single-commodity flow: `Σa = Σe − Σs`
- LinDistFlow power flow with big-M voltage constraints
- DG output from the typhoon forecast (PV cloud cover, wind-turbine cut-out)
- fixed ESS and **mobile storage on a time-space network** with storm-dependent travel times
- future line availability from expected repair completion times
- objective: weighted unserved energy + switching and travel costs − terminal stored-energy value

Repair assignment is optimised in the same rolling manner: each resource–fault pair is scored by the critical load the fault keeps dark and the time it takes to restore, including forecast wind holds.

## Strategies compared

| | Resources | Repair dispatch | Mobile storage | Network |
|---|---|---|---|---|
| S1 Conventional | 3 crews (as in the original v1 project) | nearest first | priority rules | single-step optimisation |
| S2 Multi-resource | 3 crews + 2 UAVs + 2 robots | nearest first | priority rules | single-step optimisation |
| S3 Proposed | same as S2 | rolling MILP assignment | time-space network | 4-step MPC |

![Operations](docs/figures/fig_operations.png)

## Quick start

```matlab
% MATLAB R2020b+ with Optimization Toolbox (intlinprog)
cd typhoon-resilience-mpc
main
```

GNU Octave 8+ also works and falls back to the built-in GLPK solver (slower; a 36 h MPC run takes several minutes).

Settings live in `config/defaultConfig.m`:

- `cfg.caseName = 'ieee33'` switches to the 33-bus system
- `cfg.scenarios(k).dp0` sets storm intensity (central pressure deficit, Pa)
- `cfg.mpc.horizon` sets the prediction horizon
- `mpc/solveMILP.m` is the single place to plug in Gurobi or CPLEX

To regenerate the publication figures:

```matlab
main; export_timeseries          % in MATLAB / Octave
```
```bash
python tools/make_figures.py     # writes docs/figures/*.png
```

## Repository layout

```
├── main.m                  entry point
├── config/                 all parameters
├── data/                   IEEE 69 / 33-bus data, automatic layout
├── typhoon/                wind field, fragility, scenario generation
├── resources/              resource models, task times, dispatch, state updates
├── mpc/                    network MPC model, solver interface
├── sim/                    simulation loop, DG forecast, fallback operation
├── eval/                   resilience metrics, quick plots
├── utils/                  network preprocessing
├── tools/                  CSV export and publication figures
├── results/                metrics.csv and exported time series
└── docs/                   case study page and figures
```

## Limitations

- The typhoon track is treated as a perfect forecast; ensemble tracks would enable stochastic or robust MPC.
- The MPC does not anticipate new faults; line failure probabilities could drive preventive dispatch.
- GLPK hits its time limit on some steps, and the controller then drops to a single-step solve. Commercial solvers avoid this.
- Crews and robots do not yet work jointly on the same combined fault.

## References

1. Holland G J. An analytic model of the wind and pressure profiles in hurricanes. *Monthly Weather Review*, 1980.
2. Vickery P J, et al. Simulation of hurricane risk in the U.S. using empirical track model. *Journal of Structural Engineering*, 2000.
3. Vickery P J, Wadhera D. Statistical models of Holland pressure profile parameter and radius to maximum winds of hurricanes. *Journal of Applied Meteorology and Climatology*, 2008.
4. Baran M E, Wu F F. Network reconfiguration in distribution systems for loss reduction and load balancing. *IEEE Transactions on Power Delivery*, 1989.
5. Panteli M, et al. Metrics and quantification of operational and infrastructure resilience in power systems. *IEEE Transactions on Power Systems*, 2017.
6. Lei S, et al. Routing and scheduling of mobile power sources for distribution system resilience enhancement. *IEEE Transactions on Smart Grid*, 2019.

## License

MIT, see [LICENSE](LICENSE).
