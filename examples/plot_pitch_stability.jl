# Copyright (c) 2022, 2024 Uwe Fechner
# SPDX-License-Identifier: MIT
#
# Analyzes the pitch stability of the kite by applying sinusoidal
# excitation and measuring the angle-of-attack response over time.
# Supports configurable excitation amplitude, frequency, and depower.

using Pkg
if isfile(joinpath(@__DIR__, "Project.toml")) && dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

using DSP, KiteModels, LinearAlgebra, StatsBase
using KiteUtils: Settings, load_settings

set::Settings = if haskey(ENV, "USE_V9")
    deepcopy(load_settings("system_v9.yaml"))
else
    deepcopy(load_settings("system.yaml"))
    error("No valid data for the V3 kite available.")
end

using MakieControlPlotsClient


set.abs_tol=0.0006
set.rel_tol=0.00001
set.l_tether=200
set.v_wind = 8.0
set.cmq = 0.0 # -0.09

# the following values can be changed to match your interest
dt::Float64 = 0.05
fg = 2            # cut-off frequency for the filter in Hz
use_butter  = true
order = 4         # order of the Butterworth filter
set.solver="DFBDF" # IDA or DFBDF
STEPS = 600
const PLOT = true
PRINT = true
STATISTIC = false
V_WIND_200    = 7.0
DEPOWER       = 0.38
AMP_EX = 0.0
F_EX = 2.45 # frequency of excitation
# end of user parameter section #

TIME = 0.0:dt:(STEPS-1)*dt
SIN = sin.(2π*TIME*F_EX)

function set_tether_diameter!(set, d; c_spring_4mm = 614600, damping_4mm = 473)
    set.d_tether = d
    set.axial_stiffness = c_spring_4mm * (d/4.0)^2
    set.axial_damping = damping_4mm * (d/4.0)^2
end

set_tether_diameter!(set, set.d_tether)

if PLOT
    using Pkg
    if isfile(joinpath(@__DIR__, "Project.toml")) && dirname(Pkg.project().path) != @__DIR__
        Pkg.activate(@__DIR__)
    end
    using MakieControlPlotsClient
end

FORCE = zeros(STEPS)

include("filters.jl")
include("winch_controller.jl")
wcs::WinchSpeedController = WinchSpeedController(dt=dt)

function simulate(kps4, integrator, logger, steps)
    local filtered_force
    iter = 0
    last_measurement = 0.0
    butter = create_filter(fg; dt, order)
    buffer = zeros(steps)
    buffer2 = zeros(steps)
    for i in 1:steps
        force = norm(kps4.forces[1])
        FORCE[i] = force
        if use_butter
            filtered_force = apply_filter(butter, force, buffer, i)
        else
            filtered_force = ema_filter(force, last_measurement, fg, dt)
        end
        delayed_v_reelout = apply_delay(kps4.v_reel_out, buffer2, i; delay=2)
        v_set = 0.0
        set_torque = calc_set_torque(set, wcs, v_set, delayed_v_reelout, filtered_force)
        set_torque += AMP_EX*SIN[i]
        next_step!(kps4, integrator; set_torque, dt)
        sys_state = KiteModels.SysState(kps4)
        aoa = kps4.alpha_2
        sys_state.var_01 = aoa
        log!(logger, sys_state)
        iter += kps4.iter
    end
    nothing
end

elev = set.elevation
depower = DEPOWER

set.depower = 100*depower

kcu::KCU = KCU(set)
kps4::KPS4 = KPS4(kcu)
logger = Logger(set.segments + 5, STEPS; segments=n_springs(kps4))
set.elevations[1] += 5
set.v_wind = V_WIND_200
integrator = KiteModels.init!(kps4; prn=STATISTIC)
if ! isnothing(integrator)
    simulate(kps4, integrator, logger, STEPS)
    set_depower_steering(kps4.kcu, depower, 0.0)
    simulate(kps4, integrator, logger, STEPS)
end
elev = rad2deg(logger.elevations_vec[end][1])
V_WIND_KITE= norm(kps4.v_wind)
set.elevation = 67.36

aoa = kps4.alpha_2
orient_vec = orient_euler(kps4)
alpha_depower = rad2deg(kps4.alpha_depower)
pitch = rad2deg(orient_vec[2]) + alpha_depower
v_app = norm(kps4.v_apparent)
# v_200 = calc_wind_factor(kps4.am, 200) * V_WIND
height = logger.Z_vec[end][end-2]
if PRINT
    print("Depower: $depower, alpha_dp: $(round(alpha_depower, digits=2)), aoa: $(round(aoa, digits=2)), ")
    print("pitch: $(round(pitch, digits=2))")
    println(", elevation: $(round((elev), digits=2)), height:$(round(height, digits=2))")
end
if PLOT
    display(plot(logger.time_vec, rad2deg.(first.(logger.elevations_vec)), logger.var_01_vec, xlabel="time [s]", ylabels=["elevation [°]", "aoa [°]"],
            fig="depower: $(depower), cmq:"*repr(set.cmq)))
    sleep(0.2)
end
save_log(logger, "tmp")

function calc_aoa_amplitude(filename)
    log = load_log(filename)
    sl  = log.syslog
    # last 4 seconds
    aoa = sl.var_01[end-(Int64(1/dt)*4):end]
    aoa = aoa .- mean(aoa)
    0.5 * (maximum(aoa) - minimum(aoa))
end

function plot_force_speed(filename)
    log = load_log(filename)
    sl  = log.syslog
    display(plot(log.syslog.time, first.(sl.winch_force), first.(sl.v_reelout);
            ylabels=["force [N]", "v_reelout [m/s]"],
            fig="force_speed"*repr(set.cmq), ysize=10))
end

# plot_force_speed("tmp")
# filename = "tmp"
# lg = load_log(filename)
# sl = lg.syslog
println("AOA amplitude: ", round(calc_aoa_amplitude("tmp"), digits=3), "°")
nothing

