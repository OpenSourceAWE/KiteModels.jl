# Copyright (c) 2020, 2021, 2022, 2024 Uwe Fechner, Bart van de Lint and Daan van Wolffelaar
# SPDX-License-Identifier: MIT

#= Models of a kite-power system in implicit form: residual = f(y, yd)

This model implements a 3D mass-spring system with reel-out. It uses six tether segments (the number can be
configured in the file data/settings.yaml). Two kite models are provided, the one point and the four point
kite model. The spring constant and the axial_damping decrease with the segment length. The aerodynamic kite forces are
calculated, depending on reel-out speed, depower and steering settings.

Scientific background: http://arxiv.org/abs/1406.6218 =#

module KiteModels

using PrecompileTools: @compile_workload, @setup_workload
using Logging
using Dierckx, DocStringExtensions, Interpolations, LinearAlgebra, NLsolve, NonlinearSolve,
      OrdinaryDiffEqBDF, OrdinaryDiffEqCore, OrdinaryDiffEqNonlinearSolve, Parameters,
      StaticArrays, Statistics, Suppressor
import Sundials
using Pkg, Reexport
import KiteUtils
import KiteUtils: init!, next_step!, update_sys_state!
import KiteUtils: SysState, calc_course, calc_elevation, calc_heading
@reexport using KitePodModels
@reexport using WinchModels
@reexport using AtmosphericModels
@reexport using KiteGeometry
using Rotations
import Base.zero
import DiffEqBase
import DiffEqBase.init

export EXP, EXPLOG, KPS3, KPS4, KVec3, LOG, ProfileLaw, SimFloat                       # constants and types
export calc_set_cl_cd!, calc_turbulent_wind, copy_bin, copy_examples, copy_examples_3d, update_sys_state!  # helper functions
export clear!, find_steady_state!, residual!                                           # low level workers
export init!, init_pos_vel, next_step!, reinit!                                        # high level workers
export calc_azimuth, calc_course, calc_elevation, calc_heading, calc_height, calc_orient_quat, pos_kite # getters
export calc_azimuth_east, calc_azimuth_north
export cl_cd, lift_drag, lift_over_drag, reel_out_speed, tether_length, unstretched_length, v_wind_kite, winch_force     # getters
export calculate_rotational_inertia!
export copy_model_settings, install_examples_3d, kite_ref_frame, menu2, orient_euler, reactivate_host_app
export get_default_turbulence, load_state, n_springs, save_state, set_default_turbulence, spring_forces, states
export system_definition, upwind_dir
import LinearAlgebra: norm

set_zero_subnormals(true)       # required to avoid drastic slow down on Intel CPUs when numbers become very small

# Constants
const G_EARTH = 9.81            # gravitational acceleration
const BRIDLE_DRAG = 1.1         # should probably be removed

# Type definitions
"""
    const SimFloat = Float64

This type is used for all real variables, used in the Simulation. Possible alternatives: Float32, Double64, Dual
Other types than Float64 or Float32 do require support of Julia types by the solver.
"""
const SimFloat = Float64

"""
   const KVec3    = MVector{3, SimFloat}

Basic 3-dimensional vector, stack allocated, mutable.
"""
const KVec3    = MVector{3, SimFloat}
const KVec4    = MVector{4, SimFloat}

"""
   const SVec3    = SVector{3, SimFloat}

Basic 3-dimensional vector, stack allocated, immutable.
"""
const SVec3    = SVector{3, SimFloat}

"""
    const AKM = AbstractKiteModel

Short alias for the AbstractKiteModel.
"""
const AKM = AbstractKiteModel

"""
    struct CubicSpline

Cubic B-spline, created from a `Dierckx.Spline1D` of degree 3 with the boundary condition
"nearest" (the default), and evaluated in Julia instead of in Fortran, which is about 7 times
faster. It is used for the lift and drag coefficients `calc_cl` and `calc_cd` of KPS3 and
KPS4. A `Spline1D` is converted automatically when it is assigned to one of these fields.

Usage:
```julia
calc_cl = CubicSpline(Spline1D(set.alpha_cl, set.cl_list))
cl = calc_cl(5.0)
```
"""
struct CubicSpline
    "knots"
    t::Vector{SimFloat}
    "B-spline coefficients"
    c::Vector{SimFloat}
end
function CubicSpline(spline::Spline1D)
    spline.k == 3 || throw(ArgumentError("CubicSpline needs a spline of degree 3, not $(spline.k)"))
    spline.bc == 3 || throw(ArgumentError("CubicSpline needs a spline with the boundary condition \"nearest\""))
    CubicSpline(copy(spline.t), copy(spline.c))
end
Base.convert(::Type{CubicSpline}, spline::Spline1D) = CubicSpline(spline)

# Evaluate the spline at x with the algorithm of de Boor. Outside of the knots, the value at the
# nearest knot is returned, like Dierckx does with the boundary condition "nearest".
function (sp::CubicSpline)(x::Real)
    t, c = sp.t, sp.c
    n = length(t)
    x = clamp(SimFloat(x), t[4], t[n-3])
    # index of the knot interval with t[l] <= x < t[l+1]
    l = clamp(searchsortedlast(t, x), 4, n - 4)
    @inbounds begin
        d0, d1, d2, d3 = c[l-3], c[l-2], c[l-1], c[l]
        a3 = (x - t[l])   / (t[l+3] - t[l]);   d3 = (1 - a3) * d2 + a3 * d3
        a2 = (x - t[l-1]) / (t[l+2] - t[l-1]); d2 = (1 - a2) * d1 + a2 * d2
        a1 = (x - t[l-2]) / (t[l+1] - t[l-2]); d1 = (1 - a1) * d0 + a1 * d1
        a3 = (x - t[l])   / (t[l+2] - t[l]);   d3 = (1 - a3) * d2 + a3 * d3
        a2 = (x - t[l-1]) / (t[l+1] - t[l-1]); d2 = (1 - a2) * d1 + a2 * d2
        a3 = (x - t[l])   / (t[l+1] - t[l]);   d3 = (1 - a3) * d2 + a3 * d3
    end
    d3
end

# Perturbations of the initial state, tried in this order by the steady state solvers: delta
# shifts all particles sideways by delta [m] and gives them the velocity delta [m/s]. A perturbed
# start can help the nonlinear solver, but the returned steady state is never perturbed.
const STEADY_STATE_DELTAS = (0.0, 0.001)

# With trim=true, the KPS4 steady state solver starts at this elevation [°], or at
# set.elevation if it is higher: the solver converges from above the natural elevation,
# but often diverges or finds a deep stall trim from far below it.
const TRIM_START_ELEVATION = 80.0

# If no trim with attached flow is found from the start elevation, the steady state solvers
# restart at higher and lower elevations, in steps of TRIM_RESTART_STEP [°]
const TRIM_RESTART_STEP = 10.0

# The steady state solvers can converge to a trim with the kite below the horizon (with the
# tether hanging below the ground); such a trim is rejected like a trim in deep stall
above_horizon(s::AKM) = 0.0 < calc_elevation(s) < pi/2

function warn_delta_deprecated(delta, f)
    isnothing(delta) || Base.depwarn("The keyword argument `delta` of `$f` is deprecated and " *
        "ignored: the steady state is solved without perturbation (with a small perturbation " *
        "only as fallback) and returned without perturbation.", f)
    nothing
end

function warn_stiffness_factor_deprecated(stiffness_factor, f)
    isnothing(stiffness_factor) || Base.depwarn("The keyword argument `stiffness_factor` of `$f` is " *
        "deprecated and ignored: the steady state is always solved for the full tether stiffness " *
        "(with a reduced stiffness only as an internal start value).", f)
    nothing
end

function __init__()
    if isdir(joinpath(pwd(), "data")) && isfile(joinpath(pwd(), "data", "system.yaml"))
        set_data_path(joinpath(pwd(), "data"))
    end
end

include("KPS4.jl") # include code, specific for the four point kite model
include("KPS3.jl") # include code, specific for the one point kite model
include("system_definition.jl")
include("utils.jl") # functions to calculate the initial state vector, the initial masses and initial springs

function menu2()
    Main.include("examples/menu2.jl")
end

function reactivate_host_app()
    Sys.isapple() || return nothing
    term = get(ENV, "TERM_PROGRAM", "")
    cmd = if term == "vscode"
        `osascript -e 'tell application "Visual Studio Code" to activate'`
    elseif term == "Apple_Terminal"
        `osascript -e 'tell application "Terminal" to activate'`
    elseif term == "iTerm.app" || term == "iTerm2"
        `osascript -e 'tell application "iTerm" to activate'`
    else
        nothing
    end
    if cmd !== nothing
        try
            run(pipeline(cmd, stdout=devnull, stderr=devnull))
        catch
        end
    end
    nothing
end

# Calculate the lift and drag coefficient as a function of the angle of attack alpha.
function set_cl_cd!(s::AKM, alpha)
    angle =  rad2deg(alpha)
    s.alpha_2 = angle
    if angle > 180.0
        angle -= 360.0
    end
    if angle < -180.0
        angle += 360.0
    end
    s.param_cl = s.calc_cl(angle)
    s.param_cd = s.calc_cd(angle)
    nothing
end

# Calculate the angle of attack alpha from the apparent wind velocity vector
# v_app and the z unit vector of the kite reference frame.
function calc_alpha(v_app, vec_z)
    π/2.0 - acos(-(v_app ⋅ vec_z) / norm(v_app))
end

"""
    set_depower_steering!(s::AKM, depower, steering)

Setter for the depower and steering model inputs.

Parameters:
- depower:   Relative depower,  must be between 0 .. 1.0
- steering:  Relative steering, must be between -1.0 .. 1.0.

This function sets the variables s.depower, s.steering and s.alpha_depower.

It takes the depower offset c0 and the dependency of the steering sensitivity from
the depower settings into account. The raw steering value is stored in s.kcu_steering.
"""
function set_depower_steering!(s::AKM, depower, steering)
    s.depower  = depower
    s.kcu_steering = steering
    s.alpha_depower = calc_alpha_depower(s.kcu, depower)
    s.steering = (steering - Float64(s.set.c0)) / (1.0 + Float64(s.set.k_ds) * (s.alpha_depower / deg2rad(Float64(s.set.alpha_d_max))))
    nothing
end


"""
    unstretched_length(s::AKM)

Getter for the unstretched tether reel-out length (at zero force) of the accepted state.
"""
function unstretched_length(s::AKM)
    integrator = s.integrator
    isnothing(integrator) ? s.l_tether : integrator.u[end-1]
end

"""
    reel_out_speed(s::AKM)

Return the reel-out speed of the winch of the accepted state in m/s.
"""
function reel_out_speed(s::AKM)
    integrator = s.integrator
    isnothing(integrator) ? s.v_reel_out : integrator.u[end]
end


"""
    lift_drag(s::AKM)

Return a tuple of the scalar lift and drag forces.

**Example:**

    lift, drag = lift_drag(s)
"""
function lift_drag(s::AKM) return (norm(s.lift_force), norm(s.drag_force)) end

"""
    lift_over_drag(s::AKM)

Return the lift-over-drag ratio.
"""
function lift_over_drag(s::AKM)
    lift, drag = lift_drag(s)
    return lift / drag
end

"""
    states(s::KPS3)

Return the number of states of the KPS3 model.
"""
function states(s::KPS3)
    6 * s.set.segments + 2
end

"""
    states(s::KPS4)

Return the number of states of the KPS4 model.
"""
function states(s::KPS4)
    6 * (s.set.segments + KITE_PARTICLES) + 2
end

# accepted state, before init! the last one evaluated: pos 2:P, vel 2:P, length, speed
function state_vector(s::AKM)::Vector{SimFloat}
    integrator = s.integrator
    isnothing(integrator) ? s.trial_y : integrator.u
end

# offset in the positions of the state vector of particle i, the winch 1 not being in it
state_offset(i) = 3 * (i - 2)

# point i of the particles in the state vector u, whose points start after offset
function particle_vector(u, offset, i)
    i == 1 && return zero(SVec3)
    j = offset + state_offset(i)
    SVec3(u[j+1], u[j+2], u[j+3])
end

"""
    particle_positions(s::Union{KPS3, KPS4})

Positions of the particles in ENU of the state of the model: that of the integrator after
[`init!`](@ref), before it the state of `init` or of the last call of [`residual!`](@ref).

Returns an `SVector` with one `SVec3` per particle in [m]; also read as `s.pos`.
"""
function particle_positions(s::Union{KPS3{<:Any, <:Any, P}, KPS4{<:Any, <:Any, P}}) where P
    u = state_vector(s)
    SVector{P, SVec3}(ntuple(i -> particle_vector(u, 0, i), Val(P)))
end

"""
    particle_velocities(s::Union{KPS3, KPS4})

Velocities of the particles in ENU of the state of the model, as for
[`particle_positions`](@ref).

Returns an `SVector` with one `SVec3` per particle in [m/s]; also read as `s.vel`.
"""
function particle_velocities(s::Union{KPS3{<:Any, <:Any, P}, KPS4{<:Any, <:Any, P}}) where P
    u = state_vector(s)
    SVector{P, SVec3}(ntuple(i -> particle_vector(u, 3 * (P - 1), i), Val(P)))
end

# index of the particle of the kite: the last one of KPS3, point B of KPS4
kite_particle(::KPS3{<:Any, <:Any, P}) where P = P
kite_particle(::KPS4{<:Any, <:Any, P}) where P = P - 2

# place the kite of a model that has no integrator at pos [m]
function set_pos_kite!(s::AKM, pos)
    i = state_offset(kite_particle(s))
    s.trial_y[i+1:i+3] .= pos
    nothing
end

# s.pos, s.vel and s.vel_kite read the state vector of the model
@inline function Base.getproperty(s::Union{KPS3, KPS4}, name::Symbol)
    name === :pos      && return particle_positions(s)
    name === :vel      && return particle_velocities(s)
    name === :vel_kite && return particle_velocities(s)[kite_particle(s)]
    getfield(s, name)
end
Base.propertynames(s::Union{KPS3, KPS4}, private::Bool=false) =
    (fieldnames(typeof(s))..., :pos, :vel, :vel_kite)

"""
    v_wind_kite(s::AKM)

Return the vector of the wind speed at the height of the kite.
"""
function v_wind_kite(s::AKM) s.v_wind end

"""
    calc_turbulent_wind(am, pos, upwind_dir, t; interpolate=false)

Calculate the wind velocity vectors at the kite and at the mid-tether point.

When `am.set.use_turbulence == 0.0`, returns the mean wind based on a log/power-law
height profile. When `use_turbulence != 0.0`, returns the fully turbulent wind vectors
looked up from the pre-computed wind field via `get_wind`.

Forwards to `AtmosphericModels.calc_turbulent_wind`, which takes `upwind_dir` as a keyword
argument; the positional argument order used here is kept for backwards compatibility.

Parameters:
- `am`:          atmospheric model (settings are read from `am.set`)
- `pos`:         3D position of the kite [m]; `pos[3]` is used as height (clamped to 6 m minimum)
- `upwind_dir`:  upwind direction in radians; zero is north, clockwise positive
- `t`:           current simulation time [s]
- `interpolate`: if `true`, interpolate the turbulence trilinearly between the surrounding grid
                 points instead of using the nearest one

Returns a tuple `(v_wind, v_wind_tether)` where:
- `v_wind`:        wind velocity vector at kite height [m/s]
- `v_wind_tether`: wind velocity vector at half the kite height [m/s]
"""
function calc_turbulent_wind(am, pos, upwind_dir, t; interpolate=false)
    AtmosphericModels.calc_turbulent_wind(am, pos, t; upwind_dir, interpolate)
end

"""
    set_v_wind_ground!(s::AKM, height, v_wind_gnd=s.set.v_wind; upwind_dir=-pi/2, interpolate=false)

Set the vector of the wind-velocity at the height of the kite. As parameter the height,
the ground wind speed [m/s] and the upwind direction [radians] are needed.
Is called by the function next_step!.

Both the mean and the turbulent wind come from [`calc_turbulent_wind`](@ref), evaluated at the
horizontal position of the kite and at `height`; `interpolate` is passed on to it. Since that
function reads the ground wind speed from the settings, a `v_wind_gnd` differing from
`s.set.v_wind` rescales the result; it has no effect while turbulence is switched on, where the
wind field itself sets the speed.

`s.v_wind_vert` (set via the `v_wind_vert` keyword of [`next_step!`](@ref), default `0.0`) is added
to the vertical component of `s.v_wind` after it is computed, on top of any vertical turbulence
already present — it is a mean updraft/downdraft superimposed on the wind model, not a replacement
for it. Positive is up. `s.v_wind_gnd` and `s.v_wind_tether` are unaffected: the tether wind stays
horizontal, and `upwind_dir` (which reads `s.v_wind_gnd`) is unaffected too.
"""
function set_v_wind_ground!(s::AKM, height, v_wind_gnd=s.set.v_wind; upwind_dir=-pi/2, interpolate=false)
    if height < AtmosphericModels.MIN_KITE_HEIGHT
        height = AtmosphericModels.MIN_KITE_HEIGHT
    end
    wind_dir = -upwind_dir - pi/2
    s.v_wind_gnd .= [v_wind_gnd * cos(wind_dir), v_wind_gnd * sin(wind_dir), 0.0]
    pos = pos_kite(s)
    v_wind, v_wind_tether = calc_turbulent_wind(s.am, SVec3(pos[1], pos[2], height), upwind_dir, s.t_0;
                                                interpolate)
    scale = if s.set.use_turbulence == 0.0 && v_wind_gnd != s.set.v_wind
        v_wind_gnd / s.set.v_wind
    else
        1.0
    end
    s.v_wind .= scale * v_wind
    s.v_wind[3] += s.v_wind_vert
    s.v_wind_tether .= scale * v_wind_tether
    s.rho = calc_rho(s.am, height)
    nothing
end

function upwind_dir(s::AKM)
    upwind_dir(s.v_wind_gnd)
end
function upwind_dir(v_wind_gnd)
    if v_wind_gnd[1] == 0.0 && v_wind_gnd[2] == 0.0
        return NaN
    end
    wind_dir = atan(v_wind_gnd[2], v_wind_gnd[1])
    -(wind_dir + π/2)
end

"""
    tether_length(s::AKM)

Calculate and return the real, stretched tether length.
"""
function tether_length(s::AKM)
    length = 0.0
    pos = s.pos
    for i in 1:s.set.segments
        length += norm(pos[i+1] - pos[i])
    end
    return length
end

"""
    orient_euler(s::AKM)

Calculate and return the orientation of the kite in euler angles (roll, pitch, yaw)
as SVector.
"""
function orient_euler(s::AKM; one_point=false)
    q = QuatRotation(calc_orient_quat(s; one_point))
    roll, pitch, yaw = quat2euler(q)
    SVector(roll, pitch, yaw)
end

"""
    calc_orient_quat(s::AKM; viewer=false, one_point=false)

Orientation of the kite as a quaternion in the `KS` convention (against NED).
"""
function calc_orient_quat(s::AKM; viewer=false, one_point=false)
    if viewer
        x, _, z = kite_ref_frame(s)
        pos_kite_ = pos_kite(s)
        pos_before = pos_kite_ .+ z

        rotation = rot(pos_kite_, pos_before, -x)
    else
        x, y, z = kite_ref_frame(s; one_point) # in ENU reference
        x = fromENU2NED(x)
        y = fromENU2NED(y)
        z = fromENU2NED(z)

        # reference frame for the orientation: NED (north, east, down)
        ax = @SVector [1, 0, 0]
        ay = @SVector [0, 1, 0]
        az = @SVector [0, 0, 1]
        rotation = rot3d(ax, ay, az, x, y, z)
    end
    q = QuatRotation(rotation)
    return Rotations.params(q)
end

function calc_orient_quat_old(s::AKM)
    x, y, z = kite_ref_frame(s) # in ENU reference

    ax = [0, 1, 0] # in ENU reference frame this is pointing to the south
    ay = [1, 0, 0] # in ENU reference frame this is pointing to the west
    az = [0, 0, -1] # in ENU reference frame this is pointing down
    rotation = rot3d(ax, ay, az, x, y, z)
    q = QuatRotation(rotation)
    return Rotations.params(q)
end

"""
    calc_elevation(s::AKM)

Determine the elevation angle of the kite in radian.
"""
function calc_elevation(s::AKM)
    KiteUtils.calc_elevation(pos_kite(s))
end

"""
    calc_azimuth(s::AKM)

Determine the azimuth angle of the kite in wind reference frame in radian.
Positive anti-clockwise when seen from above.
"""
function calc_azimuth(s::AKM)
    azn = KiteUtils.azimuth_north(pos_kite(s))
    azn2azw(azn; upwind_dir = upwind_dir(s))
end

"""
    calc_azimuth_east(s::AKM)

Determine the azimuth_east angle of the kite in radian: the angle of its horizontal position
from the east axis, positive anti-clockwise when seen from above.
"""
function calc_azimuth_east(s::AKM)
    KiteUtils.azimuth_east(pos_kite(s))
end

"""
    calc_azimuth_north(s::AKM)

Determine the azimuth_north angle of the kite in radian.
Positive anti-clockwise when seen from above.
"""
function calc_azimuth_north(s::AKM)
    KiteUtils.azimuth_north(pos_kite(s))
end

"""
    calc_heading(s::AKM; upwind_dir_=upwind_dir(s), neg_azimuth=false, one_point=false, respos=true)

Determine the heading angle of the kite in radian.
"""
function calc_heading(s::AKM; upwind_dir_=upwind_dir(s), neg_azimuth=false, one_point=false, respos=true)
    attitude = fromKS2KA(calc_orient_quat(s; one_point))
    elevation = calc_elevation(s)
    # use azimuth in wind reference frame
    if neg_azimuth
        azimuth = -calc_azimuth(s)
    else
        azimuth = calc_azimuth(s)
    end
    calc_heading(attitude, elevation, azimuth; upwind_dir=upwind_dir_, respos)
end

"""
    calc_course(s::AKM)

Determine the course angle of the kite in radian.
Undefined if the velocity of the kite is near zero.
"""
function calc_course(s::AKM, neg_azimuth=false)
    elevation = calc_elevation(s)
    if neg_azimuth
        azimuth = -calc_azimuth(s)
    else
        azimuth = calc_azimuth(s)
    end
    KiteUtils.calc_course(s.vel_kite, elevation, azimuth)
end

"""
    calculate_rotational_inertia!(s::AKM, include_kcu::Bool=true, around_kcu::Bool=false)

Calculate the rotational inertia (Ixx, Ixy, Ixz, Iyy, Iyz, Izz) for a kite model from settings.
Modifies the kite model by initializing the masses.

Parameters:
- X: x-coordinates of the point masses.
- Y: y-coordinates of the point masses.
- Z: z-coordinates of the point masses.
- M: masses of the point masses.
- `include_kcu`: Include the kcu in the rotational inertia calculation?
- `around_kcu`: Uses the kcu as the rotation point.

Returns:
The tuple  Ixx, Ixy, Ixz, Iyy, Iyz, Izz where:
- Ixx: rotational inertia around the x-axis.
- Ixy: rotational inertia around the xy-plane.
- Ixz: rotational inertia around the xz-plane.
- Iyy: rotational inertia around the y-axis.
- Iyz: rotational inertia around the yz-plane.
- Izz: rotational inertia around the z-axis.

"""
function calculate_rotational_inertia!(s::AKM, include_kcu::Bool=true, around_kcu::Bool=false)
    points = KiteUtils.get_particles(s.set.height_k, s.set.h_bridle, s.set.width, s.set.m_k, [0, 0, 0], [0, 0, -1], [10, 0, 0])

    pos_matrix = [points[begin+1] points[begin+2] points[begin+3] points[begin+4] points[begin+5]]
    X = pos_matrix[begin, :]
    Y = pos_matrix[begin+1, :]
    Z = pos_matrix[begin+2, :]

    masses = init_masses!(s)
    M = masses[s.set.segments+1:end]

    if !include_kcu
        X = X[begin+1:end]
        Y = Y[begin+1:end]
        Z = Z[begin+1:end]
        M = M[begin+1:end]
    end

    if around_kcu
        Ixx, Ixy, Ixz, Iyy, Iyz, Izz = KiteUtils.calculate_rotational_inertia(X, Y, Z, M, false, points[begin+1])
    else
        Ixx, Ixy, Ixz, Iyy, Iyz, Izz = KiteUtils.calculate_rotational_inertia(X, Y, Z, M)
    end

    Ixx, Ixy, Ixz, Iyy, Iyz, Izz
end

# mutable struct SysState{P}
#     "time since start of simulation in seconds"
#     time::Float64
#     "time needed for one simulation time-step"
#     t_sim::Float64
#     "state of system state control"
#     sys_state::Int16
#     "mechanical energy [Wh]"
#     e_mech::Float64
#     "orientation of the kite (quaternion, order w,x,y,z)"
#     orient::MVector{4, Float32}
#     "elevation angle in radians"
#     elevation::MyFloat
#     "azimuth angle in radians"
#     azimuth::MyFloat
#     "tether length [m]"
#     l_tether::MyFloat
#     "reel out velocity [m/s]"
#     v_reelout::MyFloat
#     "tether force [N]"
#     force::MyFloat
#     "depower settings [0..1]"
#     depower::MyFloat
#     "steering settings [-1..1]"
#     steering::MyFloat
#     "heading angle in radian"
#     heading::MyFloat
#     "course angle in radian"
#     course::MyFloat
#     "norm of apparent wind speed [m/s]"
#     v_app::MyFloat
#     "velocity vector of the kite"
#     vel_kite::MVector{3, MyFloat}
#     "vector of particle positions in x"
#     X::MVector{P, MyFloat}
#     "vector of particle positions in y"
#     Y::MVector{P, MyFloat}
#     "vector of particle positions in z"
#     Z::MVector{P, MyFloat}
#     var_01::MyFloat
#     var_02::MyFloat
#     ...
#     var_16::MyFloat
# end

function update_sys_state!(ss::SysState, s::AKM, zoom=1.0)
    # the positions, velocities and forces of the model must belong to the accepted state
    integrator = s.integrator
    isnothing(integrator) || update_caches!(s, integrator)
    ss.time = s.t_0
    pos, vel = s.pos, s.vel
    P = length(pos)
    for i in 1:P
        ss.X[i] = pos[i][1] * zoom
        ss.Y[i] = pos[i][2] * zoom
        ss.Z[i] = pos[i][3] * zoom
        ss.VX[i], ss.VY[i], ss.VZ[i] = vel[i]
    end
    orient = fromKS2KA(calc_orient_quat(s))
    ss.orient .= orient
    ss.elevation = calc_elevation(s)
    azimuth = calc_azimuth(s)
    ss.azimuth = azimuth
    ss.winch_force[1] = winch_force(s)
    heading = calc_heading(s)
    ss.heading = heading
    # the angles belong to the accepted state at the time of the integrator; t_0 is the start
    # time of the last step. The rates use the angles in full precision, not the Float32 ones
    # of the SysState.
    t = isnothing(integrator) ? s.t_0 : integrator.t
    update_rates!(s, azimuth, heading, orient, t)
    ss.azimuth_rate = s.azimuth_rate
    ss.heading_rate = s.heading_rate
    ss.course = calc_course(s)
    ss.v_app = norm(s.v_apparent)
    ss.l_tether[1] = s.l_tether
    ss.v_reelout[1] = s.v_reel_out
    ss.depower = s.depower
    ss.steering = s.steering/s.set.cs_4p
    ss.kcu_steering = s.kcu_steering/s.set.cs_4p
    ss.vel_kite .= s.vel_kite
    ss.acc = norm(s.acc_kite)
    ss.t_sim = 0.0
    ss.AoA = deg2rad(s.alpha_2)
    if isa(s, KPS4)
        ss.alpha3 = deg2rad(s.alpha_3)
        ss.alpha4 = deg2rad(s.alpha_4)
        ss.side_slip = s.side_slip
        ss.set_force[1] = something(s.set_force, NaN)
        if isnothing(s.bearing)
            ss.bearing = NaN
        else
            ss.bearing = s.bearing
        end
        if isnothing(s.attractor)
            ss.attractor = [NaN, NaN]
        else
            ss.attractor = s.attractor
        end
        force, moment = calc_aero_force_moment(s)
        ss.aero_force_KA_x[1],  ss.aero_force_KA_y[1],  ss.aero_force_KA_z[1]  = force
        ss.aero_moment_KA_x[1], ss.aero_moment_KA_y[1], ss.aero_moment_KA_z[1] = moment
        i_A = s.set.segments + 2
        for (i, f) in zip(i_A:i_A+3, aero_point_forces(s))
            ss.aero_force_x[i], ss.aero_force_y[i], ss.aero_force_z[i] = f
        end
        for (i, f) in pairs(tether_drag_forces(s))
            ss.drag_force_x[i], ss.drag_force_y[i], ss.drag_force_z[i] = f
        end
        ss.turn_rates .= calc_turn_rates(s)
    else
        # KPS3 has no side slip angle, no angles of attack alpha3 and alpha4, no set force,
        # bearing or attractor; NaN marks them as not available, like the set values of KPS4
        # when they are not set
        ss.side_slip    = NaN
        ss.alpha3       = NaN
        ss.alpha4       = NaN
        ss.set_force[1] = NaN
        ss.bearing      = NaN
        ss.attractor   .= NaN
        # KPS3: the kite is a point mass on the last particle, without an aerodynamic moment
        force = SVec3(s.lift_force) + SVec3(s.drag_force) + SVec3(s.steering_force)
        ss.aero_force_x[P], ss.aero_force_y[P], ss.aero_force_z[P] = force
        x, y, z = kite_ref_frame(s)
        ss.aero_force_KA_x[1], ss.aero_force_KA_y[1], ss.aero_force_KA_z[1] =
            fromKS2KA_body(SVec3(force ⋅ x, force ⋅ y, force ⋅ z))
        for (i, f) in pairs(tether_drag_forces(s))
            ss.drag_force_x[i], ss.drag_force_y[i], ss.drag_force_z[i] = f
        end
        # KPS3 has no rigid kite frame with particle velocities, so the turn rates are the
        # finite difference of the orientation, calculated by update_rates!
        ss.turn_rates .= s.turn_rates
    end
    ss.turn_rate_x[1], ss.turn_rate_y[1], ss.turn_rate_z[1] = ss.turn_rates
    # the spring forces are only stored if the SysState was created with room for them
    if !isempty(ss.spring_force)
        length(ss.spring_force) == n_springs(s) || throw(ArgumentError(
            "the SysState has $(length(ss.spring_force)) spring forces, but the model has " *
            "$(n_springs(s)) springs; create it with SysState(s; with_springs=true)"))
        ss.spring_force .= s isa KPS4 ? spring_forces(s; prn=false) : spring_forces(s)
    end
    ss.set_steering = s.kcu.set_steering
    ss.set_torque[1] = something(s.set_torque, NaN)
    ss.set_speed[1] = something(s.sync_speed, NaN)
    # internal state of the winch, needed to continue a simulation from this state
    wm = s.wm
    ss.var_13 = isnothing(wm) ? NaN : wm.last_set_speed
    ss.var_14 = isnothing(wm) ? NaN : wm.brake
    cl, cd = cl_cd(s)
    ss.CL2 = cl
    ss.CD2 = cd
    ss.v_wind_gnd  .= s.v_wind_gnd
    ss.v_wind_200m .= s.v_wind_gnd * calc_wind_factor(s.am, 200.0)
    ss.v_wind_kite .= s.v_wind
    nothing
end

# Rates of the azimuth, the heading and, for KPS3, the orientation `orient`: the finite
# difference of the values at the time `t` and the values of the last update with a smaller
# time, which are kept in the model. A new SysState in each time step therefore gives the same
# rates as a reused one, and further updates in the same time step keep the rates. On the
# first update after init! the rates are zero.
function update_rates!(s::AKM, azimuth, heading, orient, t)
    t > s.t_last || return nothing
    dt = t - s.t_last # Inf on the first update
    # use the shortest-angle difference to avoid artificial spikes at wrap boundaries
    wrap(delta) = atan(sin(delta), cos(delta))
    s.azimuth_rate = isfinite(dt) ? wrap(azimuth - s.azimuth_last) / dt : 0.0
    s.heading_rate = isfinite(dt) ? wrap(heading - s.heading_last) / dt : 0.0
    if s isa KPS3
        s.turn_rates .= calc_turn_rates(s.orient_last, orient, dt)
        s.orient_last .= orient
    end
    s.azimuth_last = azimuth
    s.heading_last = heading
    s.t_last = t
    nothing
end

"""
    calc_turn_rates(orient_0, orient_1, dt)

Turn rates in the body frame of a kite that turned from the orientation `orient_0` to the
orientation `orient_1` (quaternions `[w, x, y, z]`, `KA` convention) in the time `dt`. Zero if
`dt` is not positive or `orient_0` is not set (all zero).

Returns an `SVec3` in [rad/s].
"""
function calc_turn_rates(orient_0, orient_1, dt)
    (dt > 0 && norm(orient_0) > 0.5) || return zero(SVec3)
    rotation = RotationVec(QuatRotation(orient_0...)' * QuatRotation(orient_1...))
    SVec3(rotation.sx, rotation.sy, rotation.sz) / dt
end

"""
    SysState(s::AKM, zoom=1.0; with_springs=true)

Constructor for creating a SysState object from a kite model (KPS3 or KPS4).
The SysState object can be used either for logging or for displaying the
system state in a viewer. Optionally the position arrays can be zoomed
according to the requirements of the viewer.

The field `spring_force` holds the forces of all springs (see [`spring_forces`](@ref)), or is
empty if `with_springs` is `false`. The free fields `var_13` and `var_14` hold the internal
state of the winch, the rate limited set speed `wm.last_set_speed` and the state of the
brake `wm.brake` (0 or 1), so that [`init!`](@ref) can continue a simulation from the
`SysState`; they are `NaN` without a winch model. A `Logger` for this SysState must be created with the
same number of segments: `Logger(P, steps; segments=n_springs(s))`, or `Logger(P, steps)`
with `with_springs=false`.
"""
function SysState(s::AKM, zoom=1.0; with_springs=true)
    ss = SysState(length(s.pos)::Int; segments = with_springs ? n_springs(s) : 0)
    update_sys_state!(ss, s, zoom)
    ss
end

"""
    n_springs(s::AKM)

Number of springs of the model: the tether segments and, for KPS4, the springs of the kite.
"""
n_springs(s::KPS4) = length(s.springs)
n_springs(s::KPS3) = s.set.segments

"fields of SysState that KPS3 and KPS4 do not use"
const UNUSED_FIELDS = (:set_ext_force_x, :set_ext_force_y, :set_ext_force_z, :gamma_distribution,
                       :flap_angle, :twist_angles, :twist_vel, :pulley_len, :pulley_vel)
"""fields of SysState that KPS3 does not use: `UNUSED_FIELDS`, the angles of the four-point kite
and the aerodynamic moment, which is always zero for a point mass"""
const UNUSED_FIELDS_KPS3 = (UNUSED_FIELDS..., :side_slip, :alpha3, :alpha4,
                            :aero_moment_KA_x, :aero_moment_KA_y, :aero_moment_KA_z)

"""
    save_state(filename, ss::SysState; meta_data=Dict(), exclude=KiteModels.UNUSED_FIELDS)

Write the system state `ss` to the YAML file `filename`: the entries of the dictionary
`meta_data` under the key `meta_data`, and the fields of `ss` under the key `sys_state`, except
the fields in `exclude`, by default the fields that KPS3 and KPS4 do not use. For KPS3, pass
`exclude=KiteModels.UNUSED_FIELDS_KPS3` to also leave out `side_slip`, `alpha3` and `alpha4`,
which it does not have, and the aerodynamic moment `aero_moment_KA_x/y/z`, which is always zero.
Scalars are written as numbers, vectors as YAML flow sequences, NaN and Inf as `.nan` and
`.inf`, all other values as quoted strings. The keys of `meta_data` are written as strings,
quoted unless they are plain identifiers.

Example:
```julia
ss = SysState(kps4)
save_state("output/sys_state.yaml", ss; meta_data=Dict("script" => "test_init_4p"))
```
The file can be read back with [`load_state`](@ref).
"""
function save_state(filename, ss::SysState; meta_data=Dict(), exclude=UNUSED_FIELDS)
    # double-quoted YAML string; escape_string only writes escapes that YAML knows too, e.g.
    # \n, \" and \e, unlike repr, which writes \$
    yaml_str(x) = "\"" * escape_string(string(x), ('"',)) * "\""
    # keys that are plain identifiers are written as they are, all others are quoted, also the
    # words that YAML reads as a boolean or null
    function yaml_key(key)
        str = string(key)
        plain = occursin(r"^[A-Za-z_][A-Za-z0-9_]*$", str) &&
                lowercase(str) ∉ ("true", "false", "yes", "no", "on", "off", "y", "n", "null")
        plain ? str : yaml_str(str)
    end
    function yaml_num(x)
        x isa Real || return yaml_str(x)
        x isa AbstractFloat || return string(x)
        isnan(x) && return ".nan"
        isinf(x) && return x > 0 ? ".inf" : "-.inf"
        # shortest representation that round-trips, without the type suffix; for Float32 the
        # exponent is written as f, e.g. 1.0f-5
        replace(sprint(show, x; context=:typeinfo=>typeof(x)), 'f' => 'e')
    end
    yaml_val(x) = x isa AbstractVector ? "[" * join(yaml_num.(x), ", ") * "]" : yaml_num(x)
    open(filename, "w") do io
        println(io, "meta_data:", isempty(meta_data) ? " {}" : "")
        for key in sort!(collect(keys(meta_data)); by=string)
            println(io, "  ", yaml_key(key), ": ", yaml_val(meta_data[key]))
        end
        println(io, "sys_state:")
        for name in fieldnames(typeof(ss))
            name in exclude && continue
            println(io, "  ", name, ": ", yaml_val(getfield(ss, name)))
        end
    end
    nothing
end

"""
    load_state(filename)

Read a system state from the YAML file `filename` that [`save_state`](@ref) wrote. Returns the
tuple `(sys_state, meta_data)` of a new `SysState` and the `Dict` of the meta data.

The number of points and of springs of the `SysState` is taken from the length of the fields
`X` and `spring_force` in the file. Fields that are not in the file, for example because they
were excluded when saving, keep the default values of `SysState`: zero, except for the
orientation, which is the unit quaternion. A file with `elevation`, `azimuth`, `heading`,
`course` or `AoA` instead of the per-wing lists loads them into the first wing.

Example:
```julia
sys_state, meta_data = load_state("output/sys_state_test_init_4p.yaml")
```
"""
function load_state(filename)
    yaml  = KiteUtils.YAML.load_file(filename)
    state = yaml["sys_state"]
    ss = SysState(length(state["X"])::Int; segments=length(get(state, "spring_force", ()))::Int)
    for name in propertynames(ss)
        haskey(state, String(name)) || continue
        value = state[String(name)]
        field = getproperty(ss, name)
        if field isa AbstractVector
            length(value) == length(field) || throw(ArgumentError(
                "$name has $(length(value)) elements in $filename, but the SysState expects $(length(field))"))
            field .= value
        else
            setproperty!(ss, name, value)
        end
    end
    ss, get(yaml, "meta_data", Dict())
end

function calc_pre_tension(s::AKM)
    # the pre-tension is the elastic stretch, so the damping force is left out
    forces = spring_forces(s; damping=false)
    av_force = 0.0
    for i in 1:s.set.segments
        av_force += forces[i]
    end
    av_force /= s.set.segments
    res = av_force/s.set.axial_stiffness
    if res < 0.0 res = 0.0 end
    if isnan(res) res = 0.0 end
    return res + 1.0
end

# KPS3 always uses the brake of the winch, KPS4 for the AsyncMachine and the MatlabMachine or if
# the set speed is zero
function use_brake(s::AKM)
    s isa KPS4 || return true
    s.wm isa Union{AsyncMachine, MatlabMachine} || (!isnothing(s.sync_speed) && s.sync_speed == 0.0)
end

# reset the state of the winch (brake, rate limited set speed) to the state after construction
# and the initial set speed, so that repeated calls of init! give the same result
function init_winch_state!(s::AKM)
    wm = s.wm
    isnothing(wm) && return nothing
    s.sync_speed = s.set.v_reel_out
    wm.brake = true
    wm.last_set_speed = s.sync_speed
    update_winch_state!(wm, s.sync_speed; use_brake=use_brake(s), speed=reel_out_speed(s),
                        force=winch_force(s))
end

# Set the model to the system state `ss`, which update_sys_state! wrote for a model of the same
# type with the same number of points: the positions and velocities of the particles, the
# tether length, the reel-out speed, the set values and the internal state of the winch and
# the actual and set values of depower and steering of the KCU. Returns the state vector y0 and its derivative yd0. The SysState holds no
# accelerations, so they are calculated from the residual for zero accelerations.
function init_from_state!(s::AKM, ss::SysState; upwind_dir)
    P = length(s.pos)
    length(ss.X) == P || throw(ArgumentError(
        "the initial state has $(length(ss.X)) points, but the model has $P"))
    s.l_tether   = ss.l_tether[1]
    s.v_reel_out = ss.v_reelout[1]
    # the set values and the internal state of the winch; init! has reset them
    s.sync_speed = isnan(ss.set_speed[1])  ? nothing : Float64(ss.set_speed[1])
    s.set_torque = isnan(ss.set_torque[1]) ? nothing : Float64(ss.set_torque[1])
    wm = s.wm
    if !isnothing(wm) && !isnan(ss.var_13)
        wm.last_set_speed = ss.var_13
        wm.brake          = ss.var_14 != 0
    end
    s.kcu.depower      = ss.depower
    s.kcu.set_depower  = ss.depower
    s.kcu.steering     = ss.kcu_steering * s.set.cs_4p
    s.kcu.set_steering = ss.set_steering
    set_depower_steering!(s, get_depower(s.kcu), get_steering(s.kcu))
    # the state vector holds the positions of the particles 2:P, then their velocities
    n   = 3 * (P - 1)
    pos = [Float64(c) for i in 2:P for c in (ss.X[i], ss.Y[i], ss.Z[i])]
    vel = [Float64(c) for i in 2:P for c in (ss.VX[i], ss.VY[i], ss.VZ[i])]
    y0  = vcat(pos, vel, s.l_tether, s.v_reel_out)
    yd0 = vcat(vel, zeros(n), s.v_reel_out, 0.0)
    s.trial_y .= y0
    set_v_wind_ground!(s, calc_height(s), s.set.v_wind; upwind_dir)
    # the residual of the accelerations is veld - acc, so for veld = 0 it is -acc
    res = zeros(length(y0))
    residual!(res, yd0, y0, s, 0.0)
    yd0[n+1:2n] .= -res[n+1:2n]
    yd0[end]     = -res[end]
    y0, yd0
end

"""
    init!(s::AKM; prn=false, steady_state=true, trim=false,
                  initial_state=nothing) -> Union{OrdinaryDiffEqCore.ODEIntegrator, Sundials.IDAIntegrator, Nothing}

Initializes the integrator of the model (KPS3 and KPS4 only).

Parameters:
- s:     an instance of an abstract kite model
- prn: if set to true, print the detailed solver results
- steady_state: if `true` (default), call `find_steady_state!` to solve for an equilibrium
  before constructing the integrator. If `false`, skip the steady-state solver and initialise
  directly from the current model parameters via `KiteModels.init`; this is faster but
  produces a non-equilibrium starting point, which is useful when the caller has already
  set up a consistent state or when the steady-state solver is known to struggle (e.g.
  unusual wind conditions). Returns `nothing` if steady-state solving fails.
- trim: if `true`, the steady state is found at the natural elevation of the kite, where its
  lift matches gravity, instead of at `s.set.elevation`; see `find_steady_state!`. If no trim
  with attached flow is found, `nothing` is returned. Ignored if `steady_state` is `false`.
- initial_state: a `SysState` to continue a simulation from, for example from
  [`load_state`](@ref). The model gets the positions and velocities of the particles, the
  tether length, the reel-out speed, the set values and the internal state of the winch and
  the depower and steering of the KCU from it, and `steady_state` and `trim` are ignored.
  The integrator continues at `initial_state.time`, which must be the time of the state,
  `integrator.t` when it was saved; a `SysState` from `update_sys_state!` holds the start
  time of the last time step instead. For KPS4, the pitch rate of the kite is calculated from
  the velocities of the particles; it differs by O(dt) from the change of the pitch angle
  during the last time step, which `next_step!` uses otherwise. The state of the controllers
  of the caller is not restored.

Without `initial_state`, the initial state is taken from the section `initial` of the
settings; for KPS3 and KPS4 only the first value of each vector is used:
- `l_tethers`, `v_reel_outs` and `depowers`: the tether length, the reel-out speed and the
  depower setting.
- `elevations`: the elevation of the kite; with `trim=true` only the start value of the search
  for the natural elevation.
- `azimuths`: the azimuth of the kite in the wind reference frame; see `find_steady_state!`.
- `steerings`: the steering setting [%] of the KCU.
- `headings` (KPS4 only): the heading of the kite. After the steady state was found, the kite
  is turned about the line from the KCU to the kite, which keeps the position of the kite and
  the lengths of all springs; the tether is not changed. A kite with a heading other than zero
  is not in equilibrium: it flies towards its nose. The one-point kite of KPS3 has no heading
  of its own, so the heading is ignored.
- `elevation_rates` and `azimuth_rates`: the tether and the kite rotate as a rigid body about
  the winch, so that the elevation and the azimuth of the kite change with these rates [°/s].
- `heading_rates` (KPS4 only): the kite also rotates about the line from the KCU to the kite,
  so that its heading changes with this rate [°/s].
  The rates only set the velocities, not the accelerations, so the initial state is not
  consistent with them, which causes a transient during the first fraction of a second. For
  example, with an elevation rate of -5 °/s the tether force of KPS4 drops from 502 N to 48 N
  within 0.1 s. Without steering, the heading rate decays within about 0.1 s.
- `kite_distances` is ignored.

The steady state is solved with the steering applied; its symmetric forces are balanced, but a
steering other than zero makes the kite turn.

The keyword arguments `delta` and `stiffness_factor` are deprecated and ignored: with
`steady_state=true`, the initial state is an equilibrium for the full tether stiffness.

Returns:
An instance of an `ODEIntegrator` or `IDAIntegrator`, or `nothing` if initialization fails.
"""
function init!(s::AKM; stiffness_factor=nothing, delta=nothing, prn=false, steady_state=true,
               trim=false, initial_state=nothing
               )::Union{OrdinaryDiffEqCore.ODEIntegrator, Sundials.IDAIntegrator, Nothing}
    warn_delta_deprecated(delta, :init!)
    warn_stiffness_factor_deprecated(stiffness_factor, :init!)
    clear!(s)
    init_winch_state!(s)
    upwind_dir = deg2rad(Float64(s.set.upwind_dir))
    s.stiffness_factor = 1.0

    y0, yd0 = if !isnothing(initial_state)
        init_from_state!(s, initial_state; upwind_dir)
    elseif steady_state
        try
            KiteModels.find_steady_state!(s; upwind_dir, prn, trim)
        catch e
            if e isa AssertionError || (e isa ErrorException && startswith(e.msg, "find_steady_state!:"))
                println("ERROR: Failure to find initial steady state in find_steady_state! function!")
                e isa ErrorException && println(e.msg)
                return nothing
            else
                rethrow(e)
            end
        end
    else
        y0, yd0 = KiteModels.init(s; upwind_dir)
        set_v_wind_ground!(s, calc_height(s),
            s.set.v_wind; upwind_dir)
        y0, yd0
    end
    y0  = Vector{SimFloat}(y0)
    yd0 = Vector{SimFloat}(yd0)
    if isnothing(initial_state)
        set_initial_heading!(s, y0, yd0)
        set_initial_rates!(s, y0, yd0)
    end

    if s.set.solver=="IDA"
        solver  = Sundials.IDA(linear_solver=Symbol(s.set.linear_solver), max_order = s.set.max_order)
    elseif s.set.solver=="DImplicitEuler"
        solver  = DImplicitEuler(autodiff=AutoFiniteDiff())
    elseif s.set.solver=="DFBDF"
        solver  = DFBDF(autodiff=AutoFiniteDiff(), max_order=Val{s.set.max_order}())
    else
        println("Error! Invalid solver in settings.yaml: $(s.set.solver)")
        return nothing
    end

    dt = 1/s.set.sample_freq
    t_start = isnothing(initial_state) ? 0.0 : Float64(initial_state.time)
    tspan   = (t_start, t_start + dt)
    abstol  = s.set.abs_tol # max error in m/s and m

    differential_vars = ones(Bool, length(y0))
    prob    = DAEProblem{true}((res, yd, y, p, t) -> Base.invokelatest(residual!, res, yd, y, p, t), yd0, y0, tspan, s; differential_vars)
    integrator = DiffEqBase.init(prob, solver; abstol=abstol, reltol=s.set.rel_tol, save_everystep=false,
                        dtmax=s.set.dtmax, initializealg=OrdinaryDiffEqCore.NoInit())
    s.integrator = integrator
    if isa(s, KPS4)
        _, pitch, _ = orient_euler(s)
        rates = !isnothing(initial_state) || has_initial_rates(s)
        s.pitch_rate = rates ? calc_pitch_rate(s) : 0.0
        s.pitch = pitch
    end
    isnothing(initial_state) && (s.v_reel_out = s.set.v_reel_out)
    return integrator
end

# true if one of the initial rates of the settings that the model uses is not zero; the
# one-point kite of KPS3 has no heading of its own, so it ignores the heading rate
function has_initial_rates(s::AKM)
    s.set.elevation_rate != 0 || s.set.azimuth_rate != 0 || (s isa KPS4 && s.set.heading_rate != 0)
end

# Add the velocities of the initial rates of the settings to the initial state y0 and its
# derivative yd0: the tether and the kite rotate as a rigid body about the winch, so that the
# elevation and the azimuth of the kite change with s.set.elevation_rate and s.set.azimuth_rate,
# and for KPS4 the kite points A, C and D also rotate about the line from the KCU to the kite
# (point B) with s.set.heading_rate. The accelerations are not changed, so the initial state is
# not consistent with the rates, which causes a short transient. Afterwards the state of the
# model is updated by evaluating the residual.
function set_initial_rates!(s::AKM, y0, yd0)
    has_initial_rates(s) || return nothing
    P = length(s.pos)
    n = 3 * (P - 1)                 # index offset of the velocities in y0
    pos(i) = particle_vector(y0, 0, i)
    function add_velocity!(i, v)
        i0 = state_offset(i)
        y0[n+i0+1:n+i0+3] .+= v
        yd0[i0+1:i0+3]    .+= v
    end
    kite = pos(kite_particle(s))
    z = SVec3(0, 0, 1)
    e_h = normalize(SVec3(kite[1], kite[2], 0))   # horizontal direction from the winch to the kite
    omega = deg2rad(s.set.elevation_rate) * (e_h × z) + deg2rad(s.set.azimuth_rate) * z
    for i in 2:P
        add_velocity!(i, omega × pos(i))
    end
    if s isa KPS4 && s.set.heading_rate != 0
        # rotation of the kite as in heading_after_rotation!, scaled with the change of the
        # heading per angle of rotation, so that the heading changes with s.set.heading_rate
        rate = deg2rad(s.set.heading_rate) / heading_slope!(s, y0, yd0)
        segments = s.set.segments
        kcu  = pos(segments+1)
        axis = normalize(kite - kcu)
        for i in (segments+2, segments+4, segments+5)   # A, C and D
            add_velocity!(i, rate * (axis × (pos(i) - kcu)))
        end
    end
    residual!(zeros(SimFloat, length(y0)), yd0, y0, s, 0.0)
    nothing
end

# Copy the acceleration of the kite from the derivative `du` of the state vector of the
# integrator, which holds the positions of the particles 2:P, then their velocities. Called
# after each time step; not after init!, because without trim the accelerations of the
# initial state are -g for KPS4 instead of the real ones, so acc_kite stays zero until then.
function update_acc_kite!(s::AKM, du)
    P = length(s.pos)
    i = 3 * (P - 1) + state_offset(kite_particle(s))
    s.acc_kite .= (du[i+1], du[i+2], du[i+3])
    nothing
end


# Evaluate the residual for the accepted state of the integrator. The solver evaluates it
# for trial states too, so without this the forces and the apparent wind stored in the
# model could belong to a rejected trial state; the number of iterations
# s.iter is not changed. Called by update_sys_state!, not by next_step!, because it costs
# about 15 % of a time step.
function update_caches!(s::AKM, integrator)
    iter = s.iter
    u = Vector{SimFloat}(integrator.u)
    residual!(similar(u), Vector{SimFloat}(integrator.du), u, s, integrator.t)
    s.iter = iter
    nothing
end

"""
    next_step!(s::AKM, integrator; set_speed = nothing, set_torque=nothing, set_force=nothing, bearing = nothing
               attractor=nothing, v_wind_gnd=s.set.v_wind, upwind_dir=-pi/2, v_wind_vert=0.0,
               dt=1/s.set.sample_freq, interpolate=false)

Calculates the next simulation step. Either `set_speed` or `set_torque` must be provided.

Parameters:
- s:            an instance of an abstract kite model
- integrator:   an integrator instance as returned by the function [`init!`](@ref)
- set_speed:         set value of reel out speed in m/s or nothing
- set_torque:   set value of the torque in Nm or nothing
- set_force:    set value of the force in N or nothing (only for logging, not used otherwise)
- bearing:      set value of heading/ course in radian or nothing (only for logging, not used otherwise)
- attractor:    the attractor coordinates [azimuth, elevation] in radian or nothing (only for logging)
- `v_wind_gnd`: wind speed at reference height in m/s
- `upwind_dir`: upwind direction in radians, the direction the wind is coming from. Zero is at north;
                clockwise positive. Default: -pi/2, wind from west.
- `v_wind_vert`: constant vertical wind velocity at the kite, positive up [m/s]. Added on top of
                whatever the wind model (laminar or turbulent) already produces; does not affect
                `s.v_wind_gnd` or the tether wind. Default `0.0`, fully backward compatible.
- dt:           time step in seconds
- `interpolate`: if `true`, interpolate the turbulence between the grid points of the wind field
                instead of using the nearest one. Removes the steps a kite flying through the
                field sees; without turbulence it makes no difference.

Returns:
`Nothing`
"""
function next_step!(s::AKM, integrator; set_speed = nothing, set_torque=nothing, set_force=nothing, bearing = nothing,
                    attractor=nothing, v_wind_gnd=s.set.v_wind, upwind_dir=-pi/2, v_wind_vert=0.0,
                    dt=1/s.set.sample_freq, interpolate=false)
    s.integrator = integrator
    KitePodModels.on_timer(s.kcu)
    KiteModels.set_depower_steering!(s, get_depower(s.kcu), get_steering(s.kcu))
    s.sync_speed = set_speed
    s.set_torque = set_torque
    s.v_wind_vert = v_wind_vert
    if isa(s, KPS4)
        s.set_force = set_force
        s.bearing = bearing
        s.attractor = attractor
    end
    s.t_0 = integrator.t
    wm = s.wm
    # speed and force at the start of the time step: the values of the last call of the residual
    isnothing(wm) || update_winch_state!(wm, s.sync_speed; use_brake=use_brake(s),
                                         speed=s.v_reel_out, force=winch_force(s))
    set_v_wind_ground!(s, calc_height(s), v_wind_gnd; upwind_dir, interpolate)
    if isa(s, KPS3)
        # heading for the correction of the influence of gravity on the turn rate, Eq. 30 of
        # Fechner et al. (2015); kept constant during the time step. The kite frame of KPS3
        # is built from the apparent wind, so it must be the one of the new wind.
        s.v_apparent .= s.v_wind - s.vel_kite
        s.psi = calc_heading(s)
    end
    s.iter = 0
    if s.set.solver == "IDA"
        Sundials.step!(integrator, dt, true)
    else
        OrdinaryDiffEqCore.step!(integrator, dt, true)
    end
    update_acc_kite!(s, integrator.du)
    if s.stiffness_factor < 1.0
        s.stiffness_factor+=0.01
        if s.stiffness_factor > 1.0
            s.stiffness_factor = 1.0
        end
    end
    if isa(s, KPS4)
        _, pitch, _ = orient_euler(s)
        s.pitch_rate = (pitch - s.pitch) / dt
        s.pitch = pitch
    end
    return nothing
end

function update_yaml_scalar(lines::Vector{String}, key::AbstractString, value)
    value_str = repr(value)
    result = String[]
    updated = false
    pattern = Regex("^(\\s*" * escape_string(key) * "\\s*)([^#]*?)(\\s*(?:#.*)?)\$")
    for line in lines
        stripped = lstrip(line)
        if !updated && startswith(stripped, key)
            matched = match(pattern, line)
            if isnothing(matched)
                push!(result, key * " " * value_str)
            else
                prefix, _, suffix = matched.captures
                push!(result, prefix * value_str * suffix)
            end
            updated = true
        else
            push!(result, line)
        end
    end
    return result, updated
end

function insert_yaml_scalar_in_section(lines::Vector{String}, section::AbstractString, key::AbstractString, value)
    value_str = repr(value)
    result = String[]
    in_section = false
    inserted = false
    section_indent = 0
    child_indent = "    "
    section_found = false

    for line in lines
        stripped = lstrip(line)
        indent = length(line) - length(stripped)

        if !inserted && in_section && !isempty(stripped)
            if indent <= section_indent
                push!(result, child_indent * key * " " * value_str)
                inserted = true
                in_section = false
            elseif indent > section_indent
                child_indent = line[begin:indent]
            end
        end

        push!(result, line)

        if !inserted && startswith(stripped, section)
            in_section = true
            section_found = true
            section_indent = indent
            child_indent = line[begin:indent] * "    "
        end
    end

    # If still in section at end of file, insert the key before finishing
    if !inserted && in_section
        push!(result, child_indent * key * " " * value_str)
        inserted = true
    end

    # Only add a new section if the section was never found
    if !inserted && !section_found
        push!(result, section)
        push!(result, child_indent * key * " " * value_str)
    end
    return result, true
end

"""
    set_default_turbulence([value])

Read or prompt for the `default_turbulence` setting in `data/gui.yaml` and
persist the new value. If `gui.yaml` does not exist, it is created from
`gui.yaml.default`.
"""
function set_default_turbulence(value::Union{Nothing, Real}=nothing)
    gui_yaml = joinpath(get_data_path(), "gui.yaml")
    gui_yaml_default = gui_yaml * ".default"

    if !isfile(gui_yaml)
        if isfile(gui_yaml_default)
            cp(gui_yaml_default, gui_yaml)
        else
            println("Missing $gui_yaml and fallback $gui_yaml_default")
            return nothing
        end
    end

    lines = KiteUtils.readfile(gui_yaml)
    dict = KiteUtils.YAML.load_file(gui_yaml)
    current = get(get(dict, "gui", Dict{Any, Any}()), "default_turbulence", nothing)
    if !isnothing(current)
        current = try
            Float64(current)
        catch
            println("Could not read current default_turbulence in $gui_yaml")
            return nothing
        end
    end

    if isnothing(value)
        if isnothing(current)
            println("Current default_turbulence is not set.")
        else
            println("Current default_turbulence: $current")
        end
        print("Enter new default_turbulence [0.0..1.0] (blank to cancel): ")
        input = strip(readline())
        if isempty(input)
            println("Cancelled.")
            return nothing
        end
        value = try
            parse(Float64, input)
        catch
            println("Invalid number: $input")
            return nothing
        end
    end

    new_value = Float64(value)
    if new_value < 0.0 || new_value > 1.0
        println("Value out of range. Please use a value between 0.0 and 1.0")
        return nothing
    end

    new_lines, updated = update_yaml_scalar(lines, "default_turbulence:", new_value)
    if !updated
        new_lines, updated = insert_yaml_scalar_in_section(lines, "gui:", "default_turbulence:", new_value)
        if !updated
            println("Could not update default_turbulence in $gui_yaml")
            return nothing
        end
    end

    KiteUtils.writefile(new_lines, gui_yaml)
    println("default_turbulence set to: $new_value")
    return new_value
end

"""
    get_default_turbulence() -> Union{Float64, Nothing}

Read the configured `default_turbulence` from `data/gui.yaml`. If the file does
not exist it is created from `gui.yaml.default`.
"""
function get_default_turbulence()
    gui_yaml = joinpath(get_data_path(), "gui.yaml")
    gui_yaml_default = gui_yaml * ".default"

    if !isfile(gui_yaml)
        if isfile(gui_yaml_default)
            cp(gui_yaml_default, gui_yaml)
        else
            println("Missing $gui_yaml and fallback $gui_yaml_default")
            return nothing
        end
    end

    dict = KiteUtils.YAML.load_file(gui_yaml)
    if !haskey(dict, "gui") || !haskey(dict["gui"], "default_turbulence")
        println("Could not read current default_turbulence in $gui_yaml")
        return nothing
    end

    try
        return Float64(dict["gui"]["default_turbulence"])
    catch
        println("Could not read current default_turbulence in $gui_yaml")
        return nothing
    end
end


# files of an examples folder that are only valid inside the KiteModels repository
const REPO_ONLY_FILES = ("Project.toml", "Project.toml.license", "Manifest.toml")

example_files(src_path) = filter(f -> f ∉ REPO_ONLY_FILES, readdir(src_path))

"""
    copy_examples()

Copy all example scripts to the folder "examples"
(it will be created if it doesn't exist). The `Project.toml` of the examples
folder is not copied; it is only valid inside the KiteModels repository.
"""
function copy_examples(; overwrite=true)
    PATH = "examples"
    if ! isdir(PATH)
        mkdir(PATH)
    end
    src_path = joinpath(@__DIR__, "..", PATH)
    copy_files("examples", example_files(src_path); overwrite)
end

"""
    copy_examples_3d()

Copy all 3D example scripts to the folder "examples_3d"
(it will be created if it doesn't exist). The `Project.toml` of the examples_3d
folder is not copied; it is only valid inside the KiteModels repository.
"""
function copy_examples_3d(; overwrite=true)
    PATH = "examples_3d"
    if ! isdir(PATH)
        mkdir(PATH)
    end
    src_path = joinpath(@__DIR__, "..", PATH)
    copy_files("examples_3d", example_files(src_path); overwrite)
end

function copy_model_settings(; overwrite=true)
    files = ["settings.yaml", "system.yaml"]
    dst_path = abspath(joinpath(pwd(), "data"))
    copy_files("data", files; overwrite)
    set_data_path(joinpath(pwd(), "data"))
    println("Copied $(length(files)) files to $(dst_path) !")
end

function install_examples(add_packages=true)
    copy_examples()
    copy_settings()
    copy_bin()
    copy_model_settings()
    if add_packages
        Pkg.add(["KiteUtils", "KitePodModels", "WinchModels", "MakieControlPlotsClient",
                 "LaTeXStrings", "StatsBase", "Timers", "Rotations"])
        # the examples plot in a separate process, which has its own environment
        code = "using MakieControlPlotsClient; install_worker()"
        run(`$(Base.julia_cmd()[1]) --startup-file=no --project=$(Base.active_project()) -e $code`)
    end
end

"""
    install_examples_3d(add_packages=true, overwrite=false)

Install 3D examples into the current working directory.

This function copies the `examples_3d` scripts and required helper files. If `add_packages`
is `true`, it also installs the packages used by the 3D example scripts.
If `overwrite` is `false`, existing files are kept.
"""
function install_examples_3d(add_packages=true, overwrite=false)
    copy_examples_3d(; overwrite)
    if overwrite || !isfile(joinpath("data", "settings.yaml")) || !isfile(joinpath("data", "system.yaml"))
        copy_settings()
    end
    copy_bin(; overwrite)
    copy_model_settings(; overwrite)
    if add_packages
        Pkg.add(["KiteUtils", "KitePodModels", "WinchModels", "MakieControlPlots",
                 "LaTeXStrings", "StatsBase", "Timers", "Rotations", "KiteViewers"])
    end
end

function copy_files(relpath, files; overwrite=true)
    if ! isdir(relpath)
        mkdir(relpath)
    end
    src_path = joinpath(@__DIR__, "..", relpath)
    for file in files
        src = joinpath(src_path, file)
        dst = joinpath(relpath, file)
        if overwrite || !isfile(dst)
            cp(src, dst, force=true)
            chmod(dst, 0o774)
        end
    end
    files
end

function create_bridle(se)
    # create the bridle
    bridle = KiteUtils.get_particles(se.height_k, se.h_bridle, se.width, se.m_k)
    return bridle
end
function bridle_length(se)
    # calculate the bridle length
    bridle = create_bridle(se)[2:end]
    len = norm(bridle[1] - bridle[2])
    len += norm(bridle[1] - bridle[4])
    len += norm(bridle[1] - bridle[5])
    len += norm(bridle[3] - bridle[2])
    len += norm(bridle[3] - bridle[4])
    len += norm(bridle[3] - bridle[5])
    return len
end


"""
    copy_bin()

Copy the scripts create_sys_image and run_julia to the folder "bin"
(it will be created if it doesn't exist).
"""
function copy_bin(; overwrite=true)
    PATH = "bin"
    if ! isdir(PATH)
        mkdir(PATH)
    end
    src_path = joinpath(@__DIR__, "..", PATH)
    dst = joinpath(PATH, "create_sys_image")
    if overwrite || !isfile(dst)
        cp(joinpath(src_path, "create_sys_image2"), dst, force=true)
        chmod(dst, 0o774)
    end
    dst = joinpath(PATH, "run_julia")
    if overwrite || !isfile(dst)
        cp(joinpath(src_path, "run_julia"), dst, force=true)
        chmod(dst, 0o774)
    end
    PATH = "test"
    if ! isdir(PATH)
        mkdir(PATH)
    end
    src_path = joinpath(@__DIR__, "..", PATH)
    dst = joinpath(PATH, "create_sys_image.jl")
    if overwrite || !isfile(dst)
        cp(joinpath(src_path, "create_sys_image2.jl"), dst, force=true)
        chmod(dst, 0o664)
    end
    dst = joinpath(PATH, "test_for_precompile.jl")
    if overwrite || !isfile(dst)
        cp(joinpath(src_path, "test_for_precompile.jl"), dst, force=true)
        chmod(dst, 0o664)
    end
    dst = joinpath(PATH, "update_packages.jl")
    if overwrite || !isfile(dst)
        cp(joinpath(src_path, "update_packages.jl"), dst, force=true)
        chmod(dst, 0o664)
    end
end

include("precompile.jl")

end
