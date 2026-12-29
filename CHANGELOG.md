<!--
SPDX-FileCopyrightText: 2025 Uwe Fechner, Bart van de Lint
SPDX-License-Identifier: MIT
-->
### Unreleased
#### Changed
- the tests and the examples in `examples_3d` need KiteViewers 0.8, which shows the heading and the course from -180° to 180°; the default manifests are updated
#### Fixed
- `examples_3d/show_kite.jl` failed, because it used the keyword `ned`, which KiteViewers 0.7 removed

### KiteModels v0.15.0 2026-12-29
#### Changed
- BREAKING: the angles follow the conventions of KiteUtils 0.15. The simulated flights do not change, only the numbers that describe them:

  | Quantity | Before | Now |
  |---|---|---|
  | `calc_heading`, `calc_course`; `heading`, `course` and `heading_rate` of `SysState` and of every log written from now on | positive to the left, seen from the ground station; relative to the wind frame | zero towards zenith, positive to the right, independent of the wind direction |
  | `headings`, `heading_rates` in `settings.yaml` | positive to the left | positive to the right |
  | `calc_heading(s; upwind_dir_, neg_azimuth)`, `calc_course(s, neg_azimuth)` | accepted | removed, an old call is an error |

  What to do:
  - change the sign of `headings` and `heading_rates` in your own `settings.yaml`, if they are not zero; there is no error message if you forget it
  - remove `upwind_dir_` and `neg_azimuth` from the calls of `calc_heading` and `calc_course`
  - change the sign where you pass a heading or a course to your own controller, or compare it with an old log; `load_log` does not convert old logs

  A positive steering input still turns the kite to the left, which is now a negative heading rate. The parking controller of `examples_3d` uses the new convention, so the `NDI_GAIN` it logs and plots is negative.
- BREAKING: `calc_azimuth_east` is positive anti-clockwise when seen from above, as `azimuth_east` of KiteUtils 0.14: a kite due north is at +90° instead of -90°.
- BREAKING: `save_state` writes `elevations`, `azimuths`, `headings`, `courses` and `AoAs`, one entry per wing, instead of the scalars `elevation`, `azimuth`, `heading`, `course` and `AoA`, following `SysState` of KiteUtils 0.14.1. `load_state` also reads the older files.
- KiteUtils 0.15, KiteGeometry 0.8.4, KitePodModels 0.4.4, WinchModels 0.3.15 and AtmosphericModels 0.3.15 or newer are required
#### Fixed
- `bin/install` updates only the General registry and no longer fails if another registry in the Julia depot, e.g. a private one, cannot be reached; if the update of General fails, it prints a warning and continues with the local copy
- The function `plot_force_speed` in `examples/calc_spectrum.jl` and `examples/plot_pitch_stability.jl` failed, because it used the old field name `force` instead of `winch_force`

### KiteModels v0.14.0 2026-12-27
#### Added
- Support for Julia 1.14, including the optimized build, the juliaup channel `1.14+opt`: a default manifest
  for Julia 1.14, which both channels share, and a CI job. `bin/install -i` and
  `bin/update_default_manifests` find a version that is only installed as `<version>+opt`
- `system_definition(s)` builds a KiteGeometry `SystemDefinition` of a KPS3 or KPS4 model: its points, the springs it integrates as segments, the tether and the winch. Each segment names a `linear` material that holds its density and Young's modulus. KPS4's kite springs are named `bridle_i` where they end at the KCU and `strut_i` where they join two kite points.
- `save_log(logger, system_definition(s), name)` stores that definition in the log, and `KiteGeometry.definition(load_log(name))` reads it back.
- KiteGeometry is re-exported.
#### Changed
- Julia 1.13 or newer is required; Julia 1.12 is no longer supported, because MakieControlPlotsClient needs 1.13
- The scripts in `examples` use MakieControlPlotsClient, which plots in a separate process, so that Makie is
  not loaded in the process of the simulation. This process needs its own environment, once per Julia
  version; `bin/install` and `KiteModels.install_examples()` create it. The scripts in `examples_3d` still use
  MakieControlPlots, because KiteViewers loads Makie anyway
- BREAKING: a script that does `using KiteModels` together with `using GLMakie` or `using GeometryBasics` now finds `Point` ambiguous, and writes `Point3f` or `KiteGeometry.Point` instead. The same holds for `Winch` together with `using KiteControllers` or `using WinchControllers`; write `KiteControllers.Winch` or `KiteGeometry.Winch`.
- BREAKING: KPS3 and KPS4 read the positions and velocities of the particles from the state of the integrator. After `next_step!`, `s.pos`, `s.vel`, `s.vel_kite` and every getter built on them (`pos_kite`, `calc_elevation`, `tether_length`, `unstretched_length`, `reel_out_speed`, `SysState`, …) give the accepted state of the time step instead of the last state the solver tried. Before `init!` and after `find_steady_state!` they give the state of `init`, `find_steady_state!` or the last call of `residual!`. `s.pos`, `s.vel` and `s.vel_kite` are read-only now; KPS3 gains `s.vel`.
#### Fixed
- `bin/run_julia` always starts the active Julia. It started the channel `1.14` instead of `1.14+opt` if
  both were installed
- `bin/install -i` did not recognize a supported Julia version that belongs to a juliaup channel with another
  name, e.g. `release`, and asked to install it again
- The scripts started from `examples/menu2.jl` failed on Julia 1.14 with "cannot define function include; it
  already has a value"
- `bin/create_sys_image --version` used the default Julia instead of the requested one in its last step
- The unit damping and the unit spring constant of the tether in `data/settings.yaml` were ignored, because
  the keys still had the old names `damping` and `c_spring`; the default values of KiteUtils, which are the
  same, were used instead. The keys are now `axial_damping` and `axial_stiffness`. Rename them in your own
  copies of `settings.yaml`, too, otherwise changes of these values have no effect
- KPS4: on Julia 1.14, each time step allocated 32 bytes per spring for each evaluation of the residual
- KPS3: the elevation of the kite used for the correction of the steering by gravity is that of the state the residual is evaluated for, not that of the previous call of the residual. The results change noticeably when the kite is steered, by some meters after 50 s in one test, and are closer to those with much stricter solver tolerances.
- KPS4: the springs of the kite used the higher damping `rel_damping * c` only in tension and the damping `c` of the tether in compression, so the spring force jumped by `(rel_damping - 1) * c * spring_vel` whenever a moving kite spring passed its unstressed length, which hurts the step size control of the solver. They now use `rel_damping * c` in compression too. This slightly changes the results of simulations in which kite springs are compressed.
- KPS3: the damping force of a compressed (slack) tether segment was multiplied by the compression stiffness (`0.05 * k`), which made it orders of magnitude too large. It is now `c * spring_vel`, as for a stretched segment and as in KPS4. This changes the results of simulations in which tether segments become slack.

### KiteModels v0.13.2 2026-10-29
#### Added
- `winch_model: "MatlabMachine"` (KPS3 and KPS4): the model of the asynchronous machine,
  implemented in Matlab, see the `MatlabMachine` of WinchModels.jl. `next_step!` and `init!` pass the
  reel-out speed and the tether force to `update_winch_state!`
#### Fixed
- An unknown `winch_model` now stops with a clear error message. KPS4 failed with a conversion
  error, KPS3 silently simulated without winch dynamics; KPS3 still allows an empty `winch_model`

### KiteModels v0.13.1 2026-10-22
#### Added
- The initial azimuth `set.azimuths[1]` is taken into account (KPS3 and KPS4, #243): `find_steady_state!` and `init!` place the kite at this azimuth in the wind reference frame, with or without `trim`; also `init!(s; steady_state=false)`. The kite is kept at the prescribed azimuth instead of balancing its lateral forces, but the tether particles are also balanced laterally, so the tether is pushed sideways by the wind. Like a kite below its natural elevation, a kite at an azimuth is not in equilibrium: it has a side slip angle. Without steering, KPS4 swings back towards the azimuth zero, while the one-point kite of KPS3 is laterally unstable and moves further away from it. The default azimuth of zero keeps the previous behaviour.
- The initial steering `set.steerings[1]` [%] (KPS3 and KPS4) and the initial heading `set.headings[1]` (KPS4) are taken into account (#243). The steering is set in `clear!`, like the depower, so the steady state is solved with it; a steering other than zero makes the kite turn. The heading is applied by `init!` after the steady state was found: the kite points A, C and D are rotated about the line from the KCU to the kite (point B), so that `calc_heading` returns the prescribed heading, while the position of the kite, its elevation and azimuth and the lengths of all springs stay the same. A kite with a heading other than zero is not in equilibrium and flies towards its nose. KPS3 ignores the heading, because the one-point kite has no heading of its own. The defaults of zero keep the previous behaviour.
- The initial rates `set.elevation_rates[1]` and `set.azimuth_rates[1]` (KPS3 and KPS4) and `set.heading_rates[1]` (KPS4) are taken into account by `init!` (#243). For the elevation and azimuth rates, the velocities of a rotation of the tether and the kite as a rigid body about the winch are added to the initial state. For the heading rate, the kite points A, C and D also rotate about the line from the KCU to the kite. The accelerations are not changed, so the simulation starts with a transient: with an elevation rate of -5 °/s, the tether force of KPS4 drops from 502 N to 48 N within 0.1 s. With rates, the initial pitch rate of KPS4 is calculated from the velocities of the particles instead of being zero. KPS3 ignores the heading rate. The defaults of zero keep the previous behaviour.
- `docs/sysimage.md`, documenting the rules by which `create_sys_image` checks the memory and chooses the number of image threads, and the peak memory measured in the AWEMeta.jl workflows
#### Changed
- `bin/install` follows the repository scripts page of KiteUtils: without parameters it never prompts and changes nothing outside the repository except the Julia depot; it no longer changes the juliaup default, installs Revise, adds the alias `jl` or precompiles the test and docs environments. These are offered by the new interactive mode `bin/install -i`, which selects the Julia version with a juliaup directory override. Stale manifests are backed up as `*.bak` instead of being deleted, other `*.default` configuration files are copied if missing, and the system image is only deleted if the manifest changed. A failing resolve is no longer retried without the pinned versions, but stops the installation. The options `--update`, `--test` and `--version` are removed; `bin/update_default_manifests` now updates the packages, runs the tests and commits the default manifests itself, for every Julia version with a default manifest, and asks before it starts unless `-y` is given.
- on macOS, `create_sys_image` counts twice the free disk space (minus 5 GB) as swap, because macOS writes compressed memory to its swap files (measured: 2.5 : 1); a Mac with 8 GB of RAM now needs about 16 GB of free disk space instead of 27 GB
- `create_sys_image` chooses the number of threads for compiling the system image from the measured memory demand, about 26 GB with one thread and 30 GB with two or more: with at least 34 GB of RAM + swap (including the size the pagefile can grow to on Windows) it uses half of the CPU threads, at most 16, otherwise one; machines with less than 27 GB of RAM use two threads (one if they have fewer than 4 CPU threads) instead of one, on all platforms
- `create_sys_image` stops with an error on all platforms if there is less than 15 GB of RAM (7 GB on macOS) or less than 30 GB of RAM + swap; the bash script checks the RAM, and on Linux also RAM + swap, before doing anything else
- `create_sys_image` respects `JULIA_IMAGE_THREADS` when it is set by the caller
- `create_sys_image` no longer passes `--heap-size-hint=8000M` to Julia: it limited only the Julia process that drives PackageCompiler, not the processes that compile the system image
- `bin/run_julia` no longer sets `MPLBACKEND`, and the workshop instructions no longer install `python3-matplotlib`: matplotlib is no longer used, plotting uses MakieControlPlots
- The compat entry of DocStringExtensions accepts 0.10 (#349).
- The default manifests for Julia 1.12 and 1.13 use KiteUtils 0.13.3, CSV 1.1.0, Parsers 3.0.0, OrderedCollections 2.0.3 and the latest versions of the other packages.
#### Fixed
- `init!(s; steady_state=false)` (KPS4) did not turn `s.pos` into the wind direction, so getters like `calc_azimuth` returned wrong values before the first time step if `upwind_dir` was not -90°.
- KPS3 with turbulence (`use_turbulence` other than zero): `find_steady_state!` and `init!` used the turbulent wind at the kite position before it was turned into the wind direction and to the azimuth, so the steady state was found for the wind of the wrong location if `upwind_dir` was not -90° or the azimuth was not zero.
- `create_sys_image` failed on macOS while checking the memory, because it read `/proc/meminfo`; there it now counts the RAM and the free space of the volume that macOS creates its swap files on, minus 5 GB

### KiteModels v0.13.0 2026-10-17
#### Added
- `save_state(filename, ss)` writes a `SysState` to a human-readable YAML file under the key `sys_state`, without the fields that KPS3 and KPS4 do not use (keyword `exclude`; `KiteModels.UNUSED_FIELDS_KPS3` also leaves out `side_slip`, `alpha3` and `alpha4`, which KPS3 does not have, and `aero_moment_KA_x/y/z`, which is always zero for KPS3), and the dictionary passed as keyword `meta_data` under the key `meta_data`. `examples/test_init_4p.jl` and `examples/test_init_1p.jl` use it to write `output/sys_state_<script name>.yaml` after 80 time steps, and `examples_3d/parking_wind_dir.jl` after 16 s simulation time, with the script name, the simulation time and the date and time of saving as meta data, and they fill in `t_sim`, the wall-clock time of the last time step. Strings, and keys of the meta data that are not plain identifiers, are written as quoted YAML strings.
- `SysState(s)` and `update_sys_state!` (KPS3 and KPS4) store the internal state of the winch, the rate limited set speed `wm.last_set_speed` and the state of the brake `wm.brake` (0 or 1), in the free fields `var_13` and `var_14`, which are `NaN` without a winch model. `init!(s; initial_state)` restores them; saved while the winch ramps up the set speed, the tether length after one more second differs by less than 0.01 mm from the uninterrupted simulation (with a solver tolerance of 1e-6) instead of 0.5 m. Code that writes `var_13` or `var_14` itself should use other fields.
- `load_state(filename)` reads a system state that `save_state` wrote and returns a new `SysState` and the dictionary of the meta data. The number of points and springs is taken from the file; fields that are not in the file keep their default values.
- `init!(s; initial_state)` (KPS3 and KPS4) continues a simulation from a `SysState`, for example one that `load_state` read: the positions and velocities of the particles, the tether length, the reel-out speed, the set values and the internal state of the winch and the depower and steering of the KCU are taken from it, the accelerations are calculated from the residual, for KPS4 the pitch rate of the kite is calculated from the velocities of the particles instead of being set to zero, and the integrator continues at the time of the state. Saved after 40 steps and continued for 20 more, the positions stay within a millimetre of the uninterrupted simulation with a solver tolerance of about 1e-6, because the restarted solver takes different steps: with the default of 1e-3, a turning KPS3 is only accurate to about half a metre, and KPS4 differs by one to two millimetres, depending even on the last digit of the aerodynamic coefficients. `examples_3d/parking_wind_dir.jl` continues from its saved state if `LOAD_SYS_STATE` is true; if the file does not exist yet, it starts at zero and saves the state.
- `SysState(s)` and `update_sys_state!` (KPS3 and KPS4) fill the field `spring_force` with the forces of all springs from `spring_forces`, including the damping force: the tether segments and, for KPS4, the springs of the kite. The new function `n_springs(s)` returns their number.
- `SysState(s)` and `update_sys_state!` (KPS3 and KPS4) fill the fields `aero_force_KA_x/y/z` and `aero_moment_KA_x/y/z`, which were always zero: the total aerodynamic force and moment of the kite in the `KA` body frame (aft-right-up). The moment is taken about the origin of the `KA` frame, the centre between the kite particles C and D, and includes the pitch damping and steering couples. For KPS3, the force is the sum of the lift, drag and steering forces of the kite; the moment stays zero, because the kite is a point mass.
- `SysState(s)` and `update_sys_state!` (KPS3 and KPS4) also fill the per-particle fields `aero_force_x/y/z` (the aerodynamic forces on the kite particles A, B, C and D) and `drag_force_x/y/z` (the drag of the tether, the bridle lines and the KCU), both in ENU. For KPS3, the aerodynamic force acts on the last particle, and the drag forces are those of the tether and the bridle. Both are recomputed from the current state in `update_sys_state!` with the new functions `calc_aero_forces` and `calc_drag_forces` (KPS4) and `calc_drag_force` (KPS3), which `calc_aero_forces!`, `calc_particle_forces!` and `calc_drag` now use too, so the residual is not slower. Without the evaluation of the residual below, `update_sys_state!` would take about 3 µs instead of 1.4 µs.
- `SysState(s)` and `update_sys_state!` (KPS3 and KPS4) fill the particle velocities `VX`, `VY` and `VZ`, which were always zero. For KPS3, they are taken from the state vector of the integrator.
- `SysState(s)` and `update_sys_state!` (KPS3 and KPS4) fill the field `acc`, which was always zero, with the norm of the acceleration of the kite. `next_step!` copies the acceleration of the kite from the state derivative of the integrator to the new field `acc_kite` of `KPS3` and `KPS4` once per time step; after `init!` it is zero.
- `SysState(s)` and `update_sys_state!` (KPS3 and KPS4) fill the fields `turn_rate_x/y/z`, which were always zero, with the angular velocity of the kite in the `KA` body frame. The new function `calc_turn_rates` calculates it from the velocities of the kite particles B, C and D; it agrees with a finite difference of the orientation within 0.1 %. For KPS3, which has no rigid kite frame, they are the finite difference of the orientation since the last call of `update_sys_state!` in an earlier time step. The previous orientation and its time are kept in the model, so a new `SysState` in each time step gives the same turn rates as a reused one; they are zero on the first call.
- `SysState(s)` and `update_sys_state!` (KPS4) fill the field `side_slip`, which was always zero, with the side slip angle that `calc_aero_forces!` calculates from the apparent wind at the kite particle B. For KPS3, which has no kite frame, it is `NaN`.
#### Changed
- The lift and drag coefficients `calc_cl` and `calc_cd` of KPS3 and KPS4 are now of the new type `KiteModels.CubicSpline`, which evaluates the cubic spline from `Dierckx.Spline1D` in Julia instead of in Fortran: about 6 ns instead of 41 ns per call, with the same results (differences below 1e-15). This makes `residual!` of KPS4, which needs six of these calls, about 16 % faster (976 ns instead of 1163 ns). A `Spline1D` that is assigned to `calc_cl` or `calc_cd` is converted automatically.
- `residual!` of KPS4 copies its result faster into the residual vector, which saves about 100 ns per call (872 ns instead of 970 ns).
- `spring_forces(s)` (KPS3 and KPS4) returns the forces that the residual applies, including the damping force (new keyword `damping`, default `true`). Before, it returned only the elastic force, and for KPS4 it used a different stiffness under compression than the residual: the stiffness of tension for the tether segments instead of 10 % of it, and 25 % of it for the springs of the kite instead of `rel_compr_stiffness`. The residual and `spring_forces` now use the same function, `calc_spring_force`. `calc_pre_tension` leaves out the damping force.
- **Breaking:** `SysState(s)` (KPS3 and KPS4) creates a `SysState` with `n_springs(s)` segments instead of none, so that `spring_force` can hold the spring forces. `log!` fails with a `DimensionMismatch` if the `Logger` has a different number of segments, so a `Logger` must now be created with `Logger(P, steps; segments=n_springs(s))`; all examples do this. `SysState(s; with_springs=false)` creates the previous `SysState` without spring forces, which fits `Logger(P, steps)`.
- `SysState(s)` and `update_sys_state!` (KPS3 and KPS4): the field `turn_rates` is now the angular velocity of the kite in the `KA` body frame from `calc_turn_rates`, the same as `turn_rate_x/y/z`. Before, only its z component was set, estimated as `heading_rate - azimuth_rate * sin(elevation)` (Erhard and Strauch, 2013), which in a steered flight could be off by a factor of 2.5 or have the wrong sign. Plots of the body turn rate, like in `examples_3d/parking_4p.jl`, change accordingly. For KPS3, `turn_rates` is the finite difference of the orientation, the same as `turn_rate_x/y/z`.
- `bin/install` runs the test suite only if the new option `--test` is passed. Before, it always ran the tests, including the benchmarks, which can take up to an hour. `bin/update_default_manifests` passes `--test`, so a new default manifest is only written if all tests pass.
- `bin/install` has the new option `--version X.Y` (or `+X.Y`), which uses Julia X.Y for this run without changing the juliaup default.
- `bin/update_default_manifest` is renamed to `bin/update_default_manifests`. It no longer asks for a Julia version and no longer changes the juliaup default, but updates the default manifests for Julia 1.12 and 1.13 one after the other; it stops at the first version whose installation or tests fail.
- The `examples` and `test` projects allow DSP 0.8 (#318). `create_filter` in `examples/filters.jl`, used by `calc_spectrum.jl` and `plot_pitch_stability.jl`, normalizes the cut-off frequency itself instead of passing `fs` to `Lowpass`, which DSP 0.8 removed; this works with DSP 0.7 and 0.8 and gives the same filter.
- The default manifests for Julia 1.12 and 1.13 use DSP 0.8.6, Colors 0.13.3 and MatrixEquations 2.7.0.
- the link checker no longer checks the Zenodo DOI, which often fails with 504 Gateway Timeout, and uses the default timeout of 20 s again
- `SysState(s)` and `update_sys_state!` (KPS3): the fields `alpha3`, `alpha4`, `set_force`, `bearing` and `attractor`, which KPS3 does not have, are now `NaN`, like for KPS4 when they are not set. Before, they stayed zero, which looked like a real angle or bearing of 0.
- KiteModels allows OrdinaryDiffEqCore 4 (#340), and therefore works with the SciMLBase 3 stack (OrdinaryDiffEqBDF 2, Sundials 6.7, NLsolve 5). `init!` calls `DiffEqBase.init` instead of `OrdinaryDiffEqCore.init`, which OrdinaryDiffEqCore 4 no longer exports; both are the same function (`CommonSolve.init`).
- the documentation is no longer deployed as preview for pull requests by dependabot, because these runs have no write access to the repository.
- `.JETLSConfig.toml.default` hides the inferred-type inlay hints of JETLS (`[inlay_hint.types] enabled = false`) and sets `auto_instantiate = "never"` instead of the legacy value `false`, which JETLS 2026.10.14 still accepts with the same meaning.
- The Docs workflow can be started manually (`gh workflow run Docs.yml --ref main`). Before, it only ran on pushes that changed `docs/**`, `src/**` or a `*.toml` file in the root folder, so a fix elsewhere did not rebuild the documentation.
- New regression tests `test/test-cubic-spline.jl` compare `CubicSpline` with `Dierckx.Spline1D` at the knots, between them, at both ends and outside of both ends, and cover a spline with four samples, the conversion on assignment to `calc_cl` and `calc_cd` (KPS3 and KPS4) and the rejection of splines of another degree or boundary condition. The tests of `init!` from a loaded state (KPS4, and during a winch ramp) use a solver tolerance of 1e-6, like for KPS3, because with the default of 1e-3 the result changed by more than the allowed millimetre with a change of the aerodynamic coefficients in the last digit.
#### Fixed
- `copy_examples`, `copy_examples_3d`, `install_examples` and `install_examples_3d` copied the `Project.toml` of the `examples` and `examples_3d` folders into the project of the user. It loads KiteModels from the parent folder (`[sources] KiteModels = {path = ".."}`), which is only valid inside the KiteModels repository, and the examples activated it. Now this file is not copied, and the examples activate their own folder only if it contains a `Project.toml`.
- `calc_aero_forces!` (KPS4) allocated 32 bytes per call with Julia 1.12, because an intermediate `MVector` was not elided, so the allocation tests of `test/bench4.jl` for `calc_aero_forces!` and `residual!` failed. `calc_aero_forces` now works on immutable copies of the positions, velocities and the wind vector.
- `update_sys_state!` (KPS3 and KPS4) read the previous azimuth, heading and time for `azimuth_rate` and `heading_rate` from the `SysState`. A new `SysState` starts with these values at zero, so creating one in each time step, like `SysState(s)` in a loop, returned the angles divided by the simulation time instead of the rates. The previous angles and their time are now kept in the model, the rates use the time of the integrator, which the angles belong to, instead of the start time of the last step, and a further update in the same time step keeps the rates.
- `SysState(s)` and `update_sys_state!` (KPS3 and KPS4) evaluate the residual for the accepted state of the integrator before reading the model. Before, the positions, velocities, forces and the apparent wind stored in the model came from the last residual evaluation of the solver, which can belong to a rejected trial state, so a `SysState` could combine the velocities of the accepted state with the forces of a trial state. This costs about 18 µs per call for KPS4; `next_step!` is not slower.
- KPS3: the heading `s.psi`, which the correction of the influence of gravity on the turn rate (Eq. 30 of Fechner et al., 2015, parameter `c2_cor`) needs, was never set, so the correction was always zero. `next_step!` now sets it to `calc_heading(s)` once per time step, calculated from the accepted state of the integrator and the wind of the new time step; the positions and the apparent wind stored in the model would belong to the last trial state of the solver and to the previous wind, which after a change of the wind direction by 30° gave a heading that was 30° off. This changes the results of KPS3 when the kite flies sideways: with `system.yaml`, gravity turns the kite towards the ground about 8 % slower than before.
- KPS3: `s.v_apparent` was overwritten by `calc_drag` with the apparent wind of each tether segment, so after `residual!` it held the apparent wind of the lowest segment instead of the apparent wind at the kite (for example 12.0 m/s instead of 13.3 m/s). The y-axis of the kite reference frame is calculated from it, so the orientation, `calc_heading`, the turn rates and `v_app` of `SysState` were wrong. The simulation itself was not affected.
- KPS3: for the top tether segment, `calc_res` passed half of the drag of the bridle instead of half of the drag of the segment on to the particle below, because the drag of the bridle overwrote the drag of the segment first. With `system.yaml`, the bridle has a third of the drag area of a segment, so the drag of the tether was too low. This changes the results of KPS3: in the steady state at 70° elevation with a tether length of 392 m, the winch force increases from 301.2 N to 306.7 N and the lift decreases from 327.3 N to 315.8 N.
- KPS3: `vel_kite` was the velocity of the tether particle `segments - 1` instead of the velocity of the kite, because `residual!` overwrote the correct value at its end. The simulation itself was not affected, because `residual!` uses the correct value before overwriting it, but the outputs were: `calc_course` and the fields `course` and `vel_kite` of `SysState`.
- `find_steady_state!(s; trim=true)` (KPS3 and KPS4) could accept a trim with the kite below the horizon. For example, KPS3 with `system.yaml`, a wind speed of 6 m/s, a tether length of 1000 m and `set.elevation = 40°` returned a trim at an elevation of -78°, with the tether hanging below the ground. Such a trim is now rejected like a trim in deep stall, so the solver restarts at other elevations; in this example it finds the natural elevation of 53.9°.
- `update_sys_state!` returned an `azimuth_rate` and a `heading_rate` of `Inf` or `NaN` (and therefore also `turn_rates`) in the first call after `init!`, because the time step was zero; these rates are now zero in this case.
- `examples_3d/parking_4p.jl` initialized the kite with an upwind direction of -90°, but simulated with -80°. The sudden change of the wind direction caused heading oscillations in the first 3 s and a drift of the heading before steering started; now the kite is initialized with the upwind direction of the simulation.

### KiteModels v0.12.1 2026-10-12
#### Added
- `find_steady_state!(s; trim=true)` (KPS3 and KPS4): instead of prescribing `set.elevation`, the vertical force balance of the kite is solved too, so the kite is placed at the elevation where its lift matches gravity (its natural elevation); `set.elevation` is only the start value. For KPS4 all forces including gravity are balanced in this case (with `trim=false`, the accelerations in `yd0` are `-g`, so gravity is not balanced), and the returned accelerations are zero. A second, fully balanced trim exists at low elevations with the kite in deep stall. Solutions with an angle of attack beyond the angle of maximum lift (from `alpha_cl`/`cl_list`) are therefore rejected, and if no valid trim is found from `set.elevation`, the solver is restarted at higher and then at lower elevations, in steps of 10°, with a cheaper solve (no perturbation, no last-resort continuation). If no trim with attached flow is found, an error is thrown instead of returning a deep stall or non-converged state; with `system.yaml` and the Maasvlakte wind profile at 4 m/s this takes 7 s (KPS3) and 11 s (KPS4). The default `trim=false` keeps the previous behaviour.
- `init!(s; trim=true)` passes `trim` to `find_steady_state!`. The initial state is then an equilibrium of the simulation, so the elevation stays constant. If no trim with attached flow is found, `init!` returns `nothing`.
- `find_steady_state!` with `trim=false` (KPS3 and KPS4) logs a warning if the kite is in deep stall (angle of attack beyond the angle of maximum lift). This happens if the prescribed elevation is far below the natural elevation (with `system.yaml`: below about 65° for KPS3 and 45° for KPS4), because then the kite can only be balanced in deep stall; before, such a state was returned silently.
#### Changed
- The keyword argument `delta` of `find_steady_state!` and `init!` is deprecated and ignored. `delta` perturbed the initial state (all particles shifted sideways by `delta` [m], with the velocity `delta` [m/s]), and the returned state was perturbed too, so it was not an equilibrium: the kite moved by up to 0.4° after `init!` even with `trim=true`. Now the steady state is solved without perturbation, with a perturbation of 0.001 only as an internal fallback, and it is always returned without perturbation. The initial states change slightly, also for `steady_state=false`. The examples, tests and `precompile.jl` no longer pass `delta`.
- The keyword argument `stiffness_factor` of `find_steady_state!` and `init!` is deprecated and ignored. Before, the KPS4 steady state was solved for the reduced tether stiffness `stiffness_factor`, which `next_step!` then raised by 0.01 per time step to 1.0, so the initial state was not an equilibrium of the simulation (with a stretched tether and a transient during the first seconds), and the result depended on the chosen value. Now the steady state is always solved for the full tether stiffness, and `s.stiffness_factor` is 1.0 afterwards. A reduced stiffness is only used internally as start value: if the direct solve fails, the stiffness schedules 0.1 → 1.0, 0.1 → 0.3 → 1.0 and 0.3 → 1.0 are tried, and then the previous continuation. In a benchmark with `system.yaml` (wind speeds of 6 to 25 m/s, elevations of 40° to 85°, tether lengths of 50 to 1000 m, with and without trim), all 160 cases were solved, in 0.14 s on average. For KPS3, the first solve uses a fixed stiffness factor of 0.035; the result was already solved for the full stiffness. The initial states change. The examples, tests and `precompile.jl` no longer pass `stiffness_factor`.
- With `trim=true`, `find_steady_state!` (KPS4) starts the search at 80° (or at `set.elevation`, if it is higher) instead of at `set.elevation`, because the solver converges from above the natural elevation, but often not from far below it. The restarts at other elevations are unchanged.
- The cases of `test/test-steady-state-robustness.jl` at an elevation of 50° are moved to 60° and 65°, because at 50° the steady state is in deep stall.
- The steady-state tests of KPS4 (`test/test-kps4.jl` and `test/test-steady-state-kps4.jl`) no longer turn a failing `find_steady_state!` into `@test_broken` when `CI=true`, so a solver regression now fails CI (#314).
- The `examples_3d` project uses the registered KiteViewers 0.7 instead of a git branch, and the default manifests for Julia 1.12 and 1.13 use KiteUtils 0.13.2, KiteViewers 0.7.0 and MakieControlPlots 0.1.21.
#### Fixed
- `find_steady_state!` (KPS4) now solves for the wind at the height of the kite. Before, the wind was set once from the height of the kite before the solver started, which is 0 m after `clear!`, so the kite was balanced for the ground wind (9.51 m/s instead of 12.6 m/s with `system.yaml`); afterwards the wind at the real height was set, which left force residuals of about 130 N on the kite points. The initial state changes: for example, with `system.yaml` the winch force increases from 308 N to 456 N.
- The initial velocities of the particles (KPS4, in `find_steady_state!` and `init!`) caused by reeling out were multiplied by the length of the tether segments (about 25 m with `system.yaml`), and the direction of the KCU was taken from the bridle. With `v_reel_out = 1 m/s` the KCU moved at 20.9 m/s and the kite at 5.0 m/s instead of 1.0 m/s, so the steady state was found for a much lower apparent wind speed. With `trim=true` the kite was therefore placed far below its natural elevation (54.8° instead of 68.2° in `examples/test_init_4p.jl`), and after `init!` it climbed for about 10 s, with a peak of the tether force of more than twice the steady value. Now the velocity of each tether particle points along its tether segment and grows linearly from zero at the winch to `v_reel_out` at the KCU; the kite particles move with the KCU. The initial states change for all simulations with `v_reel_out ≠ 0`.
- The steady state of KPS3 (`find_steady_state!` and `init!`) ignored `v_reel_out`: all particles were at rest and the reel-out speed in the initial state vector was zero, so the initial elevation did not depend on `v_reel_out`, and in the simulation the winch first had to accelerate to the set speed. Now, as for KPS4, the velocity of each particle points along its tether segment and grows linearly from zero at the winch to `v_reel_out` at the kite, and the initial reel-out speed is `v_reel_out`. With `trim=true`, `system.yaml` and a wind speed of 14.5 m/s, the natural elevation decreases from 73.5° to 70.4° for `v_reel_out = 1 m/s` and to 60.9° for 4 m/s, and it stays constant during the simulation. The initial states change for all simulations with `v_reel_out ≠ 0`.

### KiteModels v0.12.0 2026-10-11
#### Changed
- BREAKING: the quaternion written to `SysState` is `KA` (aft-right-up, against ENU),
  the convention KiteUtils 0.13 stores. The model itself is unchanged: `kite_ref_frame`
  and `calc_orient_quat` stay `KS`, and `update_sys_state!` converts at the boundary.
- BREAKING: `roll`, `pitch` and `yaw` are no longer written to `SysState`, which
  dropped them in KiteUtils 0.13. `orient_euler(s)` still reports them, against
  NED, and `euler_KS(ss.orient)` recovers them from a state or a log.
- `turn_rates` is `KA`, so the z component has the opposite sign to before.
- `calc_heading(s)` passes the quaternion rather than Euler angles, skipping a
  round trip through `quat2euler`. The angle is unchanged.
- Requires KiteUtils 0.13. The default manifests for Julia 1.12 and 1.13 use KiteUtils 0.13.1.
- the examples `parking_4p.jl` and `parking_wind_dir.jl` convert `turn_rates` back to `KS` with
  `fromKA2KS_body` for plotting the body turn rate
#### Added
- docstring for `calc_orient_quat`, now also listed in the documentation

### KiteModels v0.11.20 2026-10-11
#### Changed
- Requires KiteUtils 0.12. `SysState(kps)` builds a single-winch, single-tether state,
  so `winch_force`, `l_tether`, `v_reelout`, `set_force`, `set_torque` and `set_speed` hold one
  value instead of four.
- the `examples_3d` project accepts KiteViewers 0.6, and the default manifests for Julia 1.12 and
  1.13 use KiteUtils 0.12.2, KiteViewers 0.6.0, KitePodModels 0.4.2 and AtmosphericModels 0.3.12

### KiteModels v0.11.19 2026-10-10
#### Fixed
- The state of the winch (brake on/off, rate limited set speed) is now updated once per time step
  in `next_step!` (and reset in `init!` to the initial set speed `set.v_reel_out` and the brake
  state after construction, so that repeated calls of `init!` give the same result) instead of on
  every call of the residual function. Before, it depended on the number of residual evaluations
  of the DAE solver, so tiny numerical differences (e.g. between Julia versions) could switch the
  brake at a different moment. With a winch `v_min` of 0.15 m/s this made the reel-out speed of the
  hydra20 simulations of KiteControllers.jl run away on Julia 1.13. The simulation results change
  slightly.
- `find_steady_state!` (KPS3) now finds a real equilibrium. Before, `nlsolve` usually stopped
  because its steps became tiny, with the accelerations of the tether particles still at about
  25 m/s², and on some machines it printed `find_steady_state!: solver did not converge!`. The
  unknowns are now the angles and relative stretches of the tether segments instead of the offsets
  of the particle positions, the solver starts from a slightly stretched tether (the spring force
  has a kink at zero stretch), and, as for KPS4, the elevation of the kite is prescribed instead of
  its vertical force balance, so `calc_elevation(s)` returns `set.elevation`. The tether particles
  and the horizontal force balance of the kite are now solved to `ftol = 1e-6`; a warning is only
  printed if this fails. The horizontal residuals are taken in the plane of the tether, so the
  result no longer depends on `upwind_dir`. The initial state changes: for example, with a 392 m
  tether the kite starts at 70° instead of 64.3°.
#### Changed
- requires WinchModels 0.3.12 (for `update_winch_state!` and `calc_acceleration(...; update_state)`)
- support Julia 1.12 and 1.13 only, as WinchModels 0.3.12 and KiteUtils do: `julia` compat
  `"1.12, 1.13"`, `Manifest-v1.11.toml.default` is removed, `bin/install`,
  `bin/update_default_manifest` and `bin/create_sys_image` no longer offer Julia 1.11, CI tests
  Julia 1.12 instead of 1.11, and the docs no longer mention Julia 1.11
- the default manifests for Julia 1.12 and 1.13 use WinchModels 0.3.12 and the latest versions of
  the other dependencies

### KiteModels v0.11.18 2026-10-10
#### Changed
- The system of equations of `find_steady_state!` (KPS4) is now square and well-posed. Before, one
  unknown had no effect, one equation was missing (its entry stayed `0`), and the x equation of the
  point p8 was used twice, so the elevation of the kite could drift from `set.elevation` by several
  degrees, depending on rounding. Now the elevation of the kite (`pos_kite`, so that
  `calc_elevation(s)` returns `set.elevation`) is prescribed instead of the z balance of the kite
  points C and D (the kite can only be fully balanced at its natural elevation), C and D enter as
  symmetric (x) and antisymmetric (y) combination, and the unused unknown is fixed to zero. The
  initial state of the simulation changes slightly.
#### Fixed
- `find_steady_state!` (KPS4) is more robust: if the first `nlsolve` attempt fails or returns
  a result with a large residual, it is retried without autoscaling and then by continuation
  (solving for an easier `stiffness_factor`/`delta` first and stepping towards the requested values).
  Before, convergence depended on tiny floating-point differences, so e.g. the `hydra20_426`
  project of KiteControllers.jl failed to initialise on Julia 1.13 while it worked on Julia 1.12.
- a residual entry that is not used as equation could keep the value `1e6` after an infeasible
  solver step; it is now reset on every evaluation
- the warning "Warning in test_initial_condition!" for infeasible solver steps is now a debug message
- `find_steady_state!` now also warns if the solver stopped because the steps became small while the
  residual norm is still above `1e-3`; before, such a result was accepted silently. The warning now
  includes the residual norm.
#### Added
- test `test/test-steady-state-robustness.jl` for cases where a single solver attempt does not converge

### KiteModels v0.11.17 2026-10-09
#### Added
- `next_step!` accepts the keyword argument `v_wind_vert` (default `0.0`, fully backward compatible)
  for injecting a constant vertical wind component (updraft/downdraft) at the kite. It is stored in
  the model struct and added to `s.v_wind[3]` by `set_v_wind_ground!` on top of whatever the wind
  model (laminar or turbulent) already produces, so turbulent vertical wind is not overwritten.
  Positive is up. Only `s.v_wind` is affected — `s.v_wind_gnd` and `s.v_wind_tether` stay unchanged,
  so `upwind_dir` and tether drag are unaffected; a future phase 2 could extend the tether. Since
  `v_wind_kite(s)` returns `s.v_wind`, the component shows up in the logged `v_wind_kite` state
  automatically.
- Support for Julia 1.13: `julia` compat entry extended to `1.11, 1.12, 1.13` (also in the `docs`,
  `examples` and `examples_3d` projects), new default manifest `Manifest-v1.13.toml.default` (with
  some packages downgraded to reduce the size of the system image), and `bin/install` offers
  Julia 1.13 as a third choice (the default if it is already the active juliaup channel).

#### Changed
- `Parameters` compat widened to `0.12, 0.13`.
- `bin/install` and `bin/create_sys_image` pick the default manifest generically as
  `Manifest-v<julia_major>.toml.default` and fail if it is missing; `bin/create_sys_image` no longer
  deletes the obsolete `data/model_*.bin` files, and `bin/create_sys_image2` also backs up
  `Manifest-v1.13.toml` when updating.
- README and documentation: links to `WinchModels`, `KitePodModels` and `AtmosphericModels` point to
  the OpenSourceAWE organisation, the package diagram is taken from `KiteUtils.jl`, Julia 1.12 is
  the recommended version, and the reference to the meta-package `KiteSimulators` was dropped.

#### Removed
- `bin/setup_env` (the `LD_PRELOAD`/`LD_LIBRARY_PATH` workaround) and `bin/jetls_with_env`, which
  depended on it. `bin/install`, `bin/run_julia`, `bin/create_sys_image` and `bin/create_sys_image2`
  no longer source it, and the retry without these overrides is gone. `copy_bin()` no longer copies
  `setup_env`.
- Obsolete `data/model*.bin` / `data/prob*.bin` entries from `.gitignore`.

### KiteModels v0.11.16 2026-08-10
#### Added
- `next_step!` and `set_v_wind_ground!` accept the keyword argument `interpolate` (default `false`,
  the previous behaviour), which is passed on to `calc_turbulent_wind`: the turbulence is then
  interpolated trilinearly between the grid points of the wind field instead of being read at the
  nearest one, so the kite no longer flies through steps in the wind. Without turbulence it has no
  effect. `examples_3d/parking_wind_dir.jl` switches it on via its `INTERPOLATE` parameter.
- `test/test-update-sys-state.jl` covers `update_sys_state!` for both `KPS3` and `KPS4`: every field
  against the getter it comes from, the `zoom` scaling, `nothing` set values logging as `NaN`, the
  turn rate around the body z-axis, and the shortest-angle difference that keeps `heading_rate` and
  `azimuth_rate` free of spikes at the wrap boundary.

#### Changed
- `calc_turbulent_wind` no longer duplicates the wind field lookup: it forwards to
  `AtmosphericModels.calc_turbulent_wind`, which the two fixes below had brought it in line with
  anyway. The results are bit-identical, the signature `(am, pos, upwind_dir, t)` is unchanged, and
  the new keyword argument `interpolate` is passed through, so the turbulence can now be
  interpolated between grid points instead of being read at the nearest one.
- `set_v_wind_ground!` had a second copy of the mean wind profile for the case
  `use_turbulence == 0`. It now takes both the mean and the turbulent wind from
  `calc_turbulent_wind`, so the height profile has one implementation. The turbulent branch
  used to evaluate the wind field at `pos_kite(s)[3]` and ignore the `height` argument; it now
  uses `height`, which every caller in this package passes as `calc_height(s)` anyway.

#### Fixed
- `calc_turbulent_wind` scaled the sampled turbulence with `rel_turbo(am)` only. As of
  `AtmosphericModels` 0.3.8 the stored wind field has the reference intensity instead of being
  pre-scaled by `use_turbulence`, so the factor is now applied here; without it, every simulation
  would have flown at full Cabauw turbulence regardless of the setting. `AtmosphericModels` compat
  raised to `0.3.8` accordingly — with an older version the field is pre-scaled and the factor
  would be applied twice.
- `calc_turbulent_wind` took the `rel_turbs` correction for `set.v_wind` (`rel_turbo(am)`) while
  the wind field itself may have been loaded for a different ground wind speed. It now reads
  `am.wf.v_wind_gnd`, the speed the loaded field was generated for, so the two can no longer
  disagree.

### KiteModels v0.11.15 2026-07-24
#### Added
- Added `CLAUDE.md` with guidance for Claude Code when working in this repository
- Added `bin/release` script for creating a new release

#### Changed
- `KPS4.wm` field type widened from `Union{AsyncMachine, TorqueControlledMachine}` to `WinchModels.AbstractWinchModel`, allowing other `WinchModels` subtypes
- `bin/create_sys_image` now prints a success message when the system image is created
- `bin/run_julia` no longer probes for and loads Kaimon

### KiteModels v0.11.14 2026-06-20
#### Added
- Added function `reel_out_speed` to `KiteModels.jl`, `KPS3.jl`, and `KPS4.jl`
- Added `output/` directory to `.gitignore`

#### Changed
- Switched from `ControlPlots` to `MakieControlPlots` across all examples, tests, docs, and scripts (#295)
- Removed `bin/install_controlplots`
- Added a 25 ms delay to each `plot2d` call to match the previous `ControlPlots` behaviour
- Cleaned up `bin/install`: no special handling for `ControlPlots` any more
- `examples/reel_out_4p_torque_control.jl` now uses `reel_out_speed` and interface functions, and plots heading and wind at kite
- Updated PR template: replaced "Lint workflow is passing" with "JETLS is not reporting any warnings"; updated docs check to reference `scripts/build_docu.jl`
- Updated default manifests (`Manifest-v1.11.toml.default`, `Manifest-v1.12.toml.default`)
- Removed obsolete `mwes` files (`mwe_03` – `mwe_14`, `mwe_20`, `mwe_21`)
- Removed `TestEnv` references from remaining `mwes` scripts
- Bumped `MakieControlPlots` to version 0.1.4 to fix a bug with `plot2d` and missing parameter support

#### Fixed
- Fixed plotting issue in examples after migration to `MakieControlPlots`
- Fixed jetls warnings: sorted `using` imports alphabetically in `auto_parking_4p.jl`, `parking_wind_dir.jl`, and `plot_turbulence.jl`
- Fixed jetls warning: removed unused `y_label` assignment in `reel_out_1p.jl`
- Fixed jetls warning: removed redundant `last_heading` initialization in `steering_test_1p.jl` and `steering_test_4p.jl`

### KiteModels v0.11.13 2026-05-14
#### Added
- Use PythonCall (#286): updated to ControlPlots 0.3, which uses PythonCall instead of PyCall
- Documented turbulence in the documentation (`docs/src/projects.md`)
- Forward script arguments to Julia in `bin/run_julia`
- Added `CondaPkg` directory to `.gitignore`
- Added missing imports in `examples/rotations.jl`
- Updated `bin/reuse_lint` script
- Added Julia version selection dialog to `bin/update_default_manifest`
- Run tests also on Julia 1.11 in `bin/install`
- Suppress verbose CondaPkg logs in `bin/setup_env`

#### Changed
- Use `-t auto` in `bin/run_julia` to allow multithreading in the REPL
- Improved `examples_3d/parking_wind_dir.jl` example
- Improved plots in `examples_3d/parking_wind_dir.jl` and `examples_3d/plot_turbulence.jl`
- Updated documentation build (`docs/make.jl`)
- Cleaned up removed `initial_reel_out_4p` example files
- Improved comments throughout the codebase
- Improved messages in `bin/install`

#### Fixed
- Fixed Windows compatibility in `bin/setup_env`
- Fixed bug in `examples/rotations.jl`
- Fixed `Pkg.test()` call for Julia 1.11 in `bin/install`

### KiteModels v0.11.12 2026-05-08
#### Fixed
- fixed `insert_yaml_scalar_in_section` function to properly handle YAML sections at end of file, avoiding duplicate keys when setting `default_turbulence`

### KiteModels v0.11.11 2026-05-06
#### Added
- `calc_heading_rate` and `calc_azimuth_rate` in `update_sys_state!` using shortest-angle difference to avoid wrap-boundary spikes
- `calc_body_rate` (turn rate around z body axis) using the Erhard and Strauch (2013) formula
- `set_default_turbulence` and `get_default_turbulence` functions for managing turbulence settings via `data/gui.yaml`

#### Changed
- switched `AtmosphericModels` from tracking the `main` branch to using the latest released version from the registry
- updated default manifests
- improved parking controller robustness
- updated examples to use the default turbulence setting

### KiteModels v0.11.10 2026-05-03
#### Added
- `run_julia` now supports optional Kaimon startup when available (Julia >= 1.12)

#### Changed
- updated manifests and project constraints to keep environments in sync
- use the latest released `AtmosphericModels` version from the registry
- `create_sys_image` and `install` now always use a branch-independent system image filename (`kps-image-<julia_major>.so`)

#### Fixed
- fixed handling of `upwind_dir` propagation to wind calculation
- fixed `calc_turbulent_wind` and improved controller robustness
- improved Julia 1.11 compatibility in startup/install tooling
- `install` now always ensures `Revise` is available in the global Julia environment
- improved Linux OpenSSL runtime handling to avoid `libssl`/`libcrypto` symbol mismatches
- fixed failure modes in `install` and startup scripts for more reliable launcher behaviour

### KiteModels v0.11.9 2026-04-29
#### Changed
- the `init!` function now supports a `steady_state` keyword argument (default `true`); when set to `false`, the steady state finder is skipped

### KiteModels v0.11.8 2026-04-26
### Added
- the function `calc_turbulent_wind`
- the example `plot_turbulence.jl`
- the script `jetls_with_env` to run jetls with the correct environment

### Changed
- the function `set_v_wind_ground!` now calls `calc_turbulent_wind`
- the example `parking_wind_dir.jl` now uses turbulence and prints the turbulence intensity

#### Fixed
- modify the script `setup_env` to fix issue with Julia 1.12.6
- the front view of the examples `initial_reel_out_4p.jl` and `initial_reel_out_4p_torque_control.jl` is now working

### KiteModels v0.11.7 2026-04-01
#### Changes
- fix the first line of the Bash test scripts in the tests folder
- use `install` before `create_sys_image` in the test scripts
- refactoring: added the script `setup_env` that is sourced by the other scripts in the bin folder

#### Fixed
- added memory check to `create_sys_image2` and use only one thread on systems with 26GB or less RAM

### KiteModels v0.11.6 2026-03-21
#### Added
- the functions `copy_examples_3d()` and `install_examples_3d()`
- add the functions `states(kps)` to determine the number of states of a model
- add parameter `-y` `--yes` to install script

#### Changed
- add parameter `--update` to `install` script and remove it from `create_sys_image` script

### Fixed
- the `create_sys_image2` script now includes `KiteViewers` only if needed for the 3d examples

### KiteModels v0.11.5 2026-03-17
#### Fixed
- fixed citation metadata in CITATION.cff

### KiteModels v0.11.4 2026-03-11
#### Changed
- all files in `src` and all files in the `examples` now free of warnings
- the install script now keeps the currently active Julia version
- fixed all JETLS warnings in the src folder and the examples

#### Added
- the script bin/jetls which checks the syntax of the src files
- the script bin/jetls_examples which checks the syntax in the examples

### KiteModels v0.11.3 2026-03-04
#### Changed
- bumped KiteUtils to 0.11.3
- add parameter `dtmax` to the solver settings to improve stability

### KiteModels v0.11.2 2026-03-03
#### Changed
- fixed most JETLS warnings, only two left
- fixed many warnings in the examples
- suppressed some more warnings in `.JETLSConfig.toml.default`
- the install script now copies `.JETLSConfig.toml.default` to `.JETLSConfig.toml` if it does not exist yet
- deleted unused code
- moved the initialization functions from init.jl to KPS4.jl and renamed `init.jl` to `utils.jl`

### KiteModels v0.11.1 2026-03-02
#### Changed
- first version with good support for MacOS
- the install script now installs qtagg for MacOS
- bumped ControlPlots to 0.2.13 for MacOS support. Plots are blocking now.
- bumped KiteViewers to 0.5.1 for MacOS support. Different text positions, new font.
- updated many other dependencies
- when a plot is closed, the main app gets activated (MacOS)
- when the KiteViewer is displayed, it is brought into the foreground (MacOS)
- updated all examples for MacOS support
- the install script is more robust now and reports warnings at the end (if needed)
- examples_3d is a workspaces now
- improved `create_sys_image` and `install` scripts

#### Fixed
- examples_3d/parking_4p.jl is working now
- examples_3d/show_kite.jl is working now

#### Added
- example `auto_parking.jl`
- example `parking_wind_dir.jl`

### KiteModels v0.11.0 2026-02-20
#### Changed
- remove SymbolicAWEModels
- fix warnings and spelling errors
- improve find_steady_state!, print warning if the solver fails
- test-steady-state-kps4.jl is now a separate test file
- all test files can be executed separately
- test files have been renamed, now all start with `test-`
- use workspaces for the `test`, `examples`, and `docs` folder
- all markdown files are now checked with `markdownlint`
- no more global variables in the main test scripts

#### Fixed
- all examples and tests that call `find_steady_state!` succeed now without warning
- other fixes of examples
- dead or wrong links in README.md and the documentation
- many JETLS warnings, only two left

#### Added
- configuration files from `BestieTemplate.jl`
- installer script `bin/install`
- a warning if `find_steady_state!` does not succeed

### KiteModels v0.10.0 2026-02-06
#### Changed
- Support Julia 1.12
- Bump KitePodModels to 0.4.0
- Bump KiteUtils to 0.11.1
- Breaking: rename `c_spring` to `axial_stiffness` and `damping` to `axial_damping
- Breaking: rename `force` to `winch_force` when SysState is referred to
- Make tests more robust by deleting unused files from the temporary directory and by increasing tolerances

#### Added
- the configuration file `.JETLSConfig.toml`
- the script `reuse_lint` to check the licenses

### KiteModels v0.9.0 2025-07-14
#### Changed
- BREAKING: rename `init_sim!` to `init!`
- removed the parameter `upwind_dir!` from `init!`; use set.upwind_dir instead. Careful: This is in degrees.
- the function `init!` accepts (and ignores) the parameters `delta` and `stiffness_factor` if applied to a SymbolicAWEModel
- bump `KiteUtils.jl` to v0.10.15
- bump `AtmosphericModels` to v0.3.0, the first version that supports turbulent wind fields

#### Added
- add the test script test_interface.jl
- add the field `integrator` to KPS4 and KPS3 structs

### KiteModels v0.8.1 2025-06-20
#### Changed
- renamed POWER to POWER_LINE and STEERING to STEERING_LINE
- improved documentation, fixed example

### KiteModels v0.8.0 2025-06-19
#### Added
- add a tutorial for custom system structures
- add documentation for `SystemStructure` components [#229](https://github.com/ufechner7/KiteModels.jl/pull/229)
- add the `Transform` struct which defines initial orientation of the `SystemStructure` [#214](https://github.com/ufechner7/KiteModels.jl/pull/214)
- add a custom amount of kites to the `SystemStructure` [#208](https://github.com/ufechner7/KiteModels.jl/pull/208)
- make model initialization faster [#222](https://github.com/ufechner7/KiteModels.jl/pull/222)
- implement missing methods for the `SymbolicAWEModel` [#198](https://github.com/ufechner7/KiteModels.jl/pull/198)

#### Changed
- fixed the performance regression when using the `KPS4` model with a winch model of type  `AsyncMachine`
- improved the script `create_sys_image`; it is now also available if you install the package without using git
- make model initialization faster [#222](https://github.com/ufechner7/KiteModels.jl/pull/222)
- make next_step! return nothing [#213](https://github.com/ufechner7/KiteModels.jl/pull/213)
- Change the names of `RamAirKite` to `SymbolicAWESystem` and `PointMassSystem` to `SystemStructure` [#208](https://github.com/ufechner7/KiteModels.jl/pull/208)

### KiteModels v0.7.4 2025-06-08
#### Added
- added licenses to each file, the command `pipx run reuse lint` succeeds now
- add the command above to the CI scripts
- the script `create_xz_file`
- the option to linearize the SymbolicAWEModel system using ModelingToolkit
- a simplified ram air kite model for faster development and testing
- the example `lin_ram_model.jl` to show how to linearize a model
- add the page `Examples SymbolicAWEModel` do the documentation

#### Changed
- the example `ram_air_kite.jl` can now be run like this `SIMPLE=true; include("examples/ram_air_kite.jl")`
- the package `Rotations` is no longer re-exported
- improved documentation

#### Fixed
- small fixes of the SymbolicAWEModel model

### KiteModels v0.7.3 2025-05-05
#### Fixed
- fix function update_sys_state!()

### KiteModels v0.7.2 2025-05-05
#### Changed
- bump KiteUtils to v0.10.5, which provides much more fields for in the SysState

### KiteModels v0.7.1 2025-04-28
#### Changed
- fixed or documented issues found by `Aqua.jl`
- made `DSP` a test dependency
- remove package `OrdinaryDiffEqSDIRK`
- improve documentation for `SymbolicAWEModel`

#### Added
- the examples `calc_spectrum.jl` and `plot_spectrum.jl` to the menu
- the quality insurance package `Aqua.jl`
- added the script `update_default_manifest`
- calculate `side_slip` angle in radian

### KiteModels v0.7.0 2025-04-20
#### Fixed
- fixed broken installation by freezing NLSolversBase to `~7.8.3` in Project.toml

#### Added
- added `mwe_26.jl` for debugging the initial state solver
- the example `ram_air_kite.jl`
- the struct `SystemStructure` for easy definition of the kite power system

#### Changed
- BREAKING: the model KPS_3L was renamed to SymbolicAWEModel
- the SymbolicAWEModel model is using the **VortexStepMethod** with a deforming wing now
- bump KiteUtils to `v0.10`
- bump ModellingToolkit to `9.72`
- bump VortexStepMethod to `1.2.5`
- the file CONTRIBUTING.md was updated

### KiteModels v0.6.17 2025-02-11
#### Changed
- always use the brake if the `set_speed` is zero; this fixes the example `steering_test_4p.jl`

### KiteModels v0.6.16 2025-02-06
#### Changed
- `initial_reel_out_4p.jl` shows a simulation that starts with an initial reel-out speed > 0
- `initial_reel_out_4p_torque_control` runs a simulation with a torque controlled winch and an initial reel-out speed > 0

#### Fixed
- initial reel-out speed handled correctly

### KiteModels v0.6.15 2025-02-03
- log kcu_steering in SysState (output of KCU without applying corrections)
- fix tests for Julia 1.11.3
- cleanup `run_julia`
- add function `calculate_rotational_inertia!()`
- add example `calculate_rotational_inertia.jl` and add it to the menu

### KiteModels v0.6.14 2025-01-16
#### Fixed
- crash due to a new version of `DierckX_jll`

#### Changed
- bump versions in Project.toml
- add upwind_dir to `settings.yaml` file, remove `v_wind_ref` vector
- add `p_speed`, `i_speed` and `max_acc` to winch settings
- replaced `autodiff=false` with `autodiff=AutoFiniteDiff()` to fix warnings
- added package `ADTypes` to provide `AutoFiniteDiff()`
- cleanup code

### KiteModels v0.6.13 2024-12-06
#### Changed
- update the fields `set_steering`, `bearing` and `attractor` of the `SysState` struct
  in the function `update_sys_state!`
- add the parameters `bearing` and `attractor` to the function `next_step!` for logging

#### Fixed
- fix #88: the function `init_sim!()` has the new parameter `upwind_dir` to define the
  initial wind direction

### KiteModels v0.6.12 2024-12-01
#### Changed
- update the fields `set_torque`, `set_force`, `set_speed`, `alpha3`, `alpha4`, `roll`, `pitch`, `yaw`
  of the `SysState` struct in the function `update_sys_state!`
- add the parameter `set_force` to the function `next_step!` for logging
- the four point kite model KPS4 was extended to include aerodynamic damping of pitch oscillations;
  for this purpose, the parameters `cmq` and `cord_length` must be defined in `settings.yaml`
- the four point kite model KPS4 was extended to include the impact of the deformation of the
  kite on the turn rate; for this, the parameter `smc` must be defined in `settings.yaml`
- improve examples
- add the packages `JLD2` and `Colors` to the system image

#### Added
- add examples `calc_spectrum.jl` and `plot_spectrum` to plot the eigenfrequencies of the system
- the script `calculate_rotational_inertia.jl` for calculating the inertia matrix of the kite
- function `menu2()` which displays a menu with scripts for model verification

### KiteModels v0.6.11 2024-11-09
#### Fixed
- fixed bug in spring_forces(), it used 4000N hardcoded max force

#### Changed
- bump KiteUtils to 0.9.0
- the fields AoA, CL2, CD2 and the vectors v_wind_gnd, v_wind_200m and v_wind_kite are now updated
  when converting KPS3 or KPS4 to SysState

#### Added
- add example test_steady_state.jl

### KiteModels v0.6.10 2024-11-01
- fixed the installation of the examples
- updated the documentation
- the package Rotations is now re-exported by KiteModels
- reduce number of dependencies of the examples

### KiteModels v0.6.9 2024-11-01
- added tests for calc_azimuth(s::AKM), the azimuth in wind reference frame
- re-enable logging of the angles of attack of the three plates
- `steering_test_4p.jl` now calculates both `c1` and `c2` of the turn-rate law
- the environment variable `NO_MTK` disables the pre-compilation of the `SymbolicAWEModel` model
  to save time during development
- the script `menu2.jl` for model verification was added

### KiteModels v0.6.8 - 2024-10-23
#### Changed
- the sign of the steering signal was changed. Now, a positive steering signal causes a positive turn rate.
  The turn rate is the derivative of the heading angle.
- all orientation tests pass now (calculation of roll, pitch, yaw, azimuth_north, elevation, heading)
- add example `steering_test_1p.jl`
- improve `steering_test_4p.jl`, use fully powered kite now
- the logged steering signal is now divided by `set.cs_4p`, because the new version of KitePodModels.jl multiplies the steering value with this constant
- update documentation regarding `steering` and `heading`

### KiteModels v0.6.7 - 2024-10-20
#### Changed
- renamed test_init.jl to test_init_4p.jl
- by default, `azimuth` in wind reference frame is now used
- the orientation is now represented in NED reference frame
- the method `calc_heading` has two new, optional parameters: neg_azimuth=false, one_point=false
- the definition of heading and azimuth has changed, which will require adaptions in the controller

#### Added
- example `plot_side_cl.jl`
- example `plot_cl_cd_plate.jl`
- example `steering_test.jl`
- example `test_init_1p.jl`
- the test script `test_orientation.jl` was contributed by Daan van Wolffelaar; currently, some of these tests are still broken (error of about 2%)

#### Fixed
- many of the examples; all examples of `menu.jl` now work

### KiteModels v0.6.6 - 2024-09-03
#### Changed
- the method `next_step!` uses now `upwind_dir` as parameter and not longer `wind_dir`
- install `matplotlib` if it is not already installed after user confirmation in a Julia specific environment
- replaced OrdinaryDiffEq with the three packages OrdinaryDiffEqCore, OrdinaryDiffEqBDF
  and OrdinaryDiffEqSDIRK. This should help to reduce the pre-compilation time.
- set the parameter delta in the examples
- always specify the `system.yaml` file to use in the examples, always use `load_settings` instead of `se`.
This ensures that the settings are always freshly loaded from the file when the script is launched, so any changes
to the settings become immediately effective.
- the SymbolicAWEModel model was replaced by the pure ModelingToolkit (MTK) based version. This allows not only a much faster simulation, but the results are also much more accurate.

### KiteModels v0.6.5 - 2024-08-12
#### Changed
- bump KiteUtils to 0.7.7
- add new examples to menu
- major change to the function that finds the initial equilibrium; the function `init_sim!` has the new
  parameter `delta` which should be in the range of 0.01 to 0.03.
- better error message if `init_sim!`, but no exception any more. I just returns `nothing`.
- remove dependency StatProfilerHTML

#### Added
- add KCU drag, based on kcu_diameter and cd_kcu
- add function bridle_length (not exported)
- unit tests for the KPS3_3L model, based on ModelingToolkit
- script `examples/plot_cl_cd.jl`
- script `examples/plot_cl_cd_plate.jl`
- script `torque_controlled_mtk.jl`

#### Fixed
- correct tether drag based on l_bridle; if the kite has more than 7 bridle lines l_bridle must be larger than bridle_length(se)

### KiteModels v0.6.4 - 2024-08-12
#### Added
- a new kite model, KPS3_3L was contributed by Bart van de Lint. It uses three lines to the ground and three winches for steering a ram-air foil kite.
- caching for the initial equilibrium
- function `KiteModels.install_examples()` that copies the examples, the data folder and installs the required extra packages
- log alpha2, alpha3, alpha4; they must never become negative

#### Fixed
- the calculation of the call-backs per time step was fixed in all examples and the tests

### KiteModels v0.6.3 - 2024-08-06
#### Changed
- the function `copy_examples()` copies now all examples
- updated the documentation
- improved the scripts in the bin folder, not relevant for most users

### KiteModels v0.6.2 - 2024-08-06
#### Changed
- renamed the example `simulate.jl` to `simulate_simple.jl`
- renamed the example `simulate_ii.jl` to `simulate_steering.jl`
- add the script `menu.jl` that provides a menu with all the examples
- bump ControlPlots to 0.1.4
- bump KiteUtils to 0.7.4

### KiteModels v0.6.1 - 2024-07-25
#### Changed
- bump WinchModels to 0.3.2
- bump KitePodModels to 0.3.3
- fix example `reel_out_4p_torque_control.jl`

### KiteModels v0.6.0 - 2024-07-25
#### Changed
- use a new version of `WinchModels.jl` which provides an additional, torque-controlled winch
- add many new winch parameters to `settings.jl`
- BREAKING change: rename `v_ro` to `set_speed` in function step()

### KiteModels v0.5.16 - 2024-06-25
#### Changed
- bump KiteUtils to version 0.6.16
- bump ControlPlots to version 0.0.12

### KiteModels v0.5.15 - 2024-06-18
#### Changed
- bump KiteUtils to version 0.6.12
- drop support for Julia 1.9

### KiteModels v0.5.14 - 2024-05-05
#### Changed
- replace Plots with ControlPlots in the examples

### KiteModels v0.5.13 - 2024-04-14
#### Changed
- use `rel_compr_stiffness` and `rel_damping` from settings.yaml

### KiteModels v0.5.12 - 2024-04-14
#### Changed
- update KiteUtils to v0.6.7
- update Documenter to v1.0

#### Added
- add type `SymbolicAWEModel`, which is now only a copy of `KPS4`, but shall implement a kite with the steering
  lines going to the ground

### KiteModels v0.5.11 - 2024-04-04
#### Added
- document the support for the `DImplicitEuler` solver, which is not very accurate,
  but because it is well known it can serve as a reference
- support changing `max_order` for the `DFBDF`
- further reduced the memory usage

### KiteModels v0.5.10 - 2024-04-03
#### Added
- it is now possible (and suggested) to use the DAE solver DFBDF.

This requires adding the following line to the settings.yaml file:

    solver: "DFBDF"

The new solver is much faster (4x average, 1.8x worst case), has a lot less memory allocations (~ 50%) and is also much more stable in highly dynamic situations.

### KiteModels v0.5.8 - 2024-04-01
#### Added
- new, non-allocating function `update_sys_state!(ss::SysState, s::AKM, zoom=1.0)`

### KiteModels v0.5.7 - 2024-04-01
#### Changed
- improved performance by 10% by implementing custom `norm()` function for 3D vectors

### KiteModels v0.5.6 - 2024-03-30
#### Fixed
- fix the method `clear!(s::KPS4)` which failed for models with less than 6 tether segments

Simulations should work fine now for one to about 28 tether segments (no hard upper limit, but things become slow and the visualization ugly if you have too many segments).
