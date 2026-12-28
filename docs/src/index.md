```@meta
CurrentModule = KiteModels
```

# KiteModels

Documentation for the package [KiteModels](https://github.com/OpenSourceAWE/KiteModels.jl).

The models have the following subcomponents, implemented in separate packages:

- AtmosphericModel from [AtmosphericModels](https://github.com/OpenSourceAWE/AtmosphericModels.jl)
- WinchModel from [WinchModels](https://github.com/aenarete/WinchModels.jl)
- KitePodModel from  [KitePodModels](https://github.com/OpenSourceAWE/KitePodModels.jl)

This package is part of Julia Kite Power Tools, which consists of the following packages:

![Julia Kite Power Tools package overview](https://github.com/OpenSourceAWE/KiteUtils.jl/raw/main/docs/src/kite_power_tools.png)

## What to install

If you want to run simulations and see the results in 3D, please install the package [KiteControllers](https://github.com/OpenSourceAWE/KiteControllers.jl). If you are not interested in 3D visualization or control you can just install this package.

## Installation as package

Install [Julia 1.13 or 1.14](https://ufechner7.github.io/2026/10/24/installing-julia-1.13-and-vscode.html), if you haven't already.

Before installing this software it is suggested to create a new project, for example like this:

```bash
mkdir test
cd test
julia --project="."
```

Then add KiteModels from  Julia's package manager, by typing:

```julia
using Pkg
pkg"add KiteModels"
```

at the Julia prompt. You can run the unit tests with the command (careful, can take 60 min):

```julia
pkg"test KiteModels"
```

You can copy the examples to your project with:

```julia
using KiteModels
KiteModels.install_examples()
KiteModels.install_examples_3d() # this step is optional, it will cost some extra time
```

This also adds the extra packages, needed for the examples to the project, and installs the environment of the
separate process that shows the plots. The latter is needed once per Julia version and takes several minutes. Furthermore, it creates a folder `data`
with some example input files. You can now run the examples with the command:

```julia
include("examples/menu.jl")
```

This might take two minutes. To speed up the model initialization, you can create a system image:

```bash
cd bin
./create_sys_image
```

If you now launch Julia with `./bin/run_julia` and then run the above example again, it should be about three
times faster.

## Installation from git

Install the Julia installer [juliaup](https://ufechner7.github.io/2026/10/24/installing-julia-1.13-and-vscode.html), if you haven't already. The install script below installs a supported Julia version if needed. The supported versions are 1.13 and 1.14; the optimized build of Julia 1.14, the juliaup channel `1.14+opt`, is supported, too.

Before installing this software it is suggested to create a new folder, for example like this:

```bash
mkdir awe
cd awe
```

Then add KiteModels from git:

```bash
git clone https://github.com/OpenSourceAWE/KiteModels.jl.git
cd KiteModels.jl
```

Then, run the install script in interactive mode:

```bash
cd bin
./install -i
cd ..
```

With `-i`, the script asks a few questions: it installs or selects a supported Julia version, offers to add the alias `jl` for `bin/run_julia` to your shell configuration, to install Revise and to run the tests. Then it installs the tested package versions and precompiles the package and the examples. It also installs the environment of the separate process that shows the plots, so MakieControlPlots does not have to be installed by hand.

You can now launch Julia:

```bash
./bin/run_julia
```

and run one of the two example menus:

```julia
menu() # or menu2()
```

To reduce the start time, you can create a system image (this can take 30min):

```bash
cd bin
./create_sys_image
```

If you now launch Julia with `./bin/run_julia` and then run the above example again, the time-to-first-plot
should be much faster.

## News

### October 2026

- `find_steady_state!` and `init!` are now much more robust: in a benchmark with wind speeds of 6 to 25 m/s,
  elevations of 40° to 85° and tether lengths of 50 to 1000 m, all cases were solved. The keyword arguments
  `delta` and `stiffness_factor` are no longer needed; they are deprecated and ignored. The new keyword argument
  `trim=true` places the kite at its natural elevation, where all forces are balanced, so that the elevation
  stays constant after `init!`

### May 2026

- a turbulent wind field is now available and can be used with the examples. It uses the package [AtmosphericModels.jl](https://github.com/OpenSourceAWE/AtmosphericModels.jl) to generate 3D turbulent wind field files on request. The first
menu entry in `menu2()` allows you to set a turbulence between 0.0 and 1.0, relative to the one year average turbulence
at Cabauw, NL.

### February 2026

- the `SymbolicAWEModel` has been moved to a separate package [SymbolicAWEModels.jl](https://github.com/OpenSourceAWE/SymbolicAWEModels.jl) for better maintainability

### November 2024

- the four point kite model KPS4 was extended to include aerodynamic damping of pitch oscillations;
  for this purpose, the parameters `cmq` and `cord_length` must be defined in `settings.yaml`
- the four point kite model KPS4 was extended to include the impact of the deformation of the
  kite on the turn rate; for this, the parameter `smc` must be defined in `settings.yaml`

### October 2024

- the orientation is now represented with respect to the NED reference frame
- azimuth is now calculated in wind reference frame. This allows it to handle changes of the wind direction
  during flight correctly.
- many unit tests added by a new contributor
- many tests for model verification added; they can be accessed using the `menu2.jl` script
- the documentation was improved

## Provides

The types [`KPS3`](@ref) and [`KPS4`](@ref), representing the one point and four point kite models, together with the high level simulation interface consisting of the functions [`init!`](@ref) and [`next_step!`](@ref). Other kite models can be added inside or outside of this package by implementing the non-generic methods required for an AbstractKiteModel.

Additional functions to provide inputs and outputs of the model on each time step. In particular the constructor [`SysState`](@ref) can be called once per time step to create a SysState struct for
logging or for displaying the state in a viewer. For the KPS3 and KPS4 model, once per time step the [`residual!`](@ref) function is called as many times as needed to find the solution at the end
of the time step. The formulas are based on basic physics and aerodynamics and can be quite simple because a differential algebraic notation is used.

## One point model

This model assumes the kite to be a point mass. This is sufficient to model the aerodynamic forces, but the dynamic concerning the turning action of the kite is not realistic.
When combined with a controller for the turn rate it can be used to simulate a pumping kite power system with medium accuracy.

## Four point model

This model assumes the kite to consist of four-point masses with aerodynamic forces acting on points B, C and D. It reacts much more realistically than the one-point model because it has rotational inertia in every axis.

![Four point kite power system model](kps4.png)

## Tether

The tether is modeled as point masses, connected by spring-damper elements. Aerodynamic drag is modeled realistically. When reeling out or in the unstretched length of the spring-damper elements
is varied. This does not translate into physics directly, but it avoids adding point masses at run-time, which would be even worse because it would introduce discontinuities. When using
Dyneema or similar high-strength materials for the tether the resulting system is very stiff which is a challenge for the solver.

## Reference frames and control inputs

- a positive `set_torque` will accelerate the reel-out, a negative `set_torque` counteract the pulling force of the kite. The unit is [N/m] as seen at the motor/generator axis.
- the `depower` settings are dimensionless and can be between zero and one. A value equal to $\mathrm{depower\_zero}/100$ from the `settings.yaml` file means that the kite is fully powered.
- the `heading` angle, the direction the nose of the kite is pointing to, is zero towards zenith and positive to the right as seen from the ground station. The `course`, the direction of the velocity of the kite, is measured the same way. Neither depends on the wind direction.
- the `steering` input, dimensionless and in the range of -1.0 .. 1.0. A positive steering input turns the kite to the left as seen from the ground station, a negative turn rate (derivative of the heading).

A definition of the reference frames can be found in the [reference frames documentation](https://OpenSourceAWE.github.io/KiteUtils.jl/dev/reference_frames/).

## Further reading

The one point and four point kite models are described in detail in [Dynamic Model of a Pumping Kite Power System](http://arxiv.org/abs/1406.6218).

## See also

- [Research Fechner](https://research.tudelft.nl/en/publications/?search=Fechner+wind&pageSize=50&ordering=rating&descending=true) for the scientific background of this code
- the package [KiteUtils](https://github.com/OpenSourceAWE/KiteUtils.jl)
- the packages [WinchModels](https://github.com/aenarete/WinchModels.jl) and [KitePodModels](https://github.com/OpenSourceAWE/KitePodModels.jl) and [AtmosphericModels](https://github.com/OpenSourceAWE/AtmosphericModels.jl)
- the packages [WinchControllers](https://github.com/OpenSourceAWE/WinchControllers.jl), [KiteControllers](https://github.com/OpenSourceAWE/KiteControllers.jl) and [KiteViewers](https://github.com/OpenSourceAWE/KiteViewers.jl)
- The package [RobustKiteControllers](https://github.com/OpenSourceAWE/RobustKiteControllers.jl) which provides path following controllers, but no reel-in control yet.
- the [VortexStepMethod](https://github.com/OpenSourceAWE/VortexStepMethod.jl)

Authors: Uwe Fechner ([uwe.fechner.msc@gmail.com](mailto:uwe.fechner.msc@gmail.com)), Bart van de Lint ([bart@vandelint.net](mailto:bart@vandelint.net))
