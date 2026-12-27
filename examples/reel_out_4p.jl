# Copyright (c) 2022, 2024 Uwe Fechner
# SPDX-License-Identifier: MIT
#
# Simulates the reel-out phase using the KPS4 (four-point) kite model.
# Configurable reel-out speed, solver settings, and optional 2D plotting
# of the kite trajectory and winch force over time.

using KiteModels
using Printf
using KiteUtils: Settings, load_settings

set::Settings = deepcopy(load_settings("system.yaml"))

# the following values can be changed to match your interest
dt::Float64 = 0.05
set.solver="DFBDF" # IDA or DFBDF
STEPS = 600
const PLOT = true
PRINT = false
STATISTIC = false
ALPHA_ZERO = 8.8
const FRONT_VIEW = false
ZOOM = true
# end of user parameter section #

set.alpha_zero = ALPHA_ZERO
set.version = 2

kcu::KCU = KCU(set)
kps4::KPS4 = KPS4(kcu)

if PLOT
    using Pkg
    if isfile(joinpath(@__DIR__, "Project.toml")) && dirname(Pkg.project().path) != @__DIR__
        Pkg.activate(@__DIR__)
    end
    using MakieControlPlotsClient
end

v_time = zeros(STEPS)
v_speed = zeros(STEPS)
v_force = zeros(STEPS)

function simulate(integrator, steps, plot=false)
    iter = 0
    for i in 1:steps
        if PRINT
            lift, drag = KiteModels.lift_drag(kps4)
            @printf "%.2f: " round(integrator.t, digits=2)
            println("lift, drag  [N]: $(round(lift, digits=2)), $(round(drag, digits=2))")
        end
        acc = 0.0
        if kps4.t_0 > 15.0
            acc = 0.1
        end
        set_speed = kps4.sync_speed+acc*dt
        v_time[i] = kps4.t_0
        v_speed[i] = kps4.v_reel_out
        v_force[i] = winch_force(kps4)
        next_step!(kps4, integrator; set_speed, dt)
        iter += kps4.iter
        
        if plot
            reltime = i*dt-dt
            if mod(i, 5) == 1
                if FRONT_VIEW
                    plot2d(kps4.pos, reltime; zoom=ZOOM, front=true,
                                            segments=set.segments, fig="front_view")
                else
                    plot2d(kps4.pos, reltime; zoom=ZOOM, front=false, xlim=(35,75), dx=3,
                                            segments=set.segments, fig="side_view")
                end
                sleep(0.025)
            end
        end
    end
    iter / steps
end

integrator = KiteModels.init!(kps4; prn=STATISTIC)
kps4.sync_speed = 0.0

av_steps = if PLOT
    simulate(integrator, STEPS, true)
else
    println("\nStarting simulation...")
    simulate(integrator, 100)
    runtime = @elapsed av_steps = simulate(integrator, STEPS-100)
    println("\nSolver: $(set.solver)")
    println("Total simulation time: $(round(runtime, digits=3)) s")
    speed = (STEPS-100) / runtime * dt
    println("Simulation speed: $(round(speed, digits=2)) times realtime.")
    av_steps
end
lift, drag = KiteModels.lift_drag(kps4)
println("lift, drag  [N]: $(round(lift, digits=2)), $(round(drag, digits=2))")
println("Average number of callbacks per time step: $(round(av_steps, digits=2))")

if PLOT
    local p
    p = plotx(v_time, v_speed, v_force; ylabels=["v_reelout  [m/s]","tether_force [N]"], fig="winch")
    display(p)
    reactivate_host_app()
end
# savefig("docs/src/reelout_force_4p.png")

# Solver: DFBDF, reltol=0.000001
# Total simulation time: 1.049 s
# Simulation speed: 23.83 times realtime.
# lift, drag  [N]: 545.24, 102.55
# Average number of callbacks per time step: 625.604

# Solver: DFBDF, reltol=0.001
# Total simulation time: 0.165 s
# Simulation speed: 151.64 times realtime.
# lift, drag  [N]: 545.61, 102.62
# Average number of callbacks per time step: 101.33

# Solver: IDA
# Total simulation time: 1.385 s
# Simulation speed: 18.05 times realtime.
# lift, drag  [N]: 543.58, 102.19
# Average number of callbacks per time step: 756.074
