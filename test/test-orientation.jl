# SPDX-FileCopyrightText: 2025 Uwe Fechner, Daan van Wolffelaar
# SPDX-License-Identifier: MIT

using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

using KiteUtils
using KiteModels
using KitePodModels

using LinearAlgebra
using StaticArrays
using Test

"""
    create_kite_model(x, y, z, pos, upwind_dir_deg)

Create a kite model with a given kite reference frame, kite position and
upwind direction.

x, y, z:        Kite reference frame in ENU coordinates
pos:            Kite position in ENU coordinates
upwind_dir_deg: upwind direction in degrees
"""
function create_kite_model(x, y, z, pos, upwind_dir_deg)
    kcu::KCU = KCU(se())
    s::KPS4 = KPS4(kcu)

    s.x = x
    s.y = y
    s.z = z

    KiteModels.set_v_wind_ground!(s, pos[begin+2]; upwind_dir=deg2rad(upwind_dir_deg))

    KiteModels.set_pos_kite!(s, pos)
    s
end  

create_kite_model(x, y, z, pos) = create_kite_model(x, y, z, pos, -90)

"""
    obtain_results(s)

Return the tuple (roll, pitch, yaw, azimuth_north, elevation, heading) of the kite model s
"""
function obtain_results(s)
    roll, pitch, yaw = orient_euler(s)
    elevation = calc_elevation(s)
    azimuth_north = calc_azimuth_north(s)
    heading = calc_heading(s)
    return rad2deg(roll), rad2deg(pitch), rad2deg(yaw), rad2deg(azimuth_north), rad2deg(elevation), rad2deg(heading)
end

@testset verbose=true "Test roll, pitch, yaw, azimuth, elevation and heading..." begin

# The nose is turned by psi from zenith to the right as seen from the ground station, and the kite
# flies nose first, for positions all around the ground station and several wind directions.
@testset "heading and course of a kite flying nose first, azimuth_east $(azimuth_east)°" for
        azimuth_east in (0, 50, 90, 200, -70)
    for elevation in (20, 65), upwind_dir in (-90, 0, 135), psi in (0, 90, -90, 30, -150)
        phi, beta = deg2rad(azimuth_east), deg2rad(elevation)
        outward = SVector(cos(beta) * cos(phi), cos(beta) * sin(phi), sin(beta))
        zenith  = SVector(-sin(beta) * cos(phi), -sin(beta) * sin(phi), cos(beta))
        right   = outward × zenith
        nose    = cosd(psi) * zenith + sind(psi) * right
        s = create_kite_model(nose, -outward × nose, -outward, 100outward, upwind_dir)
        # the velocities follow the positions in the state vector
        i = 3 * (length(s.pos) - 1) + KiteModels.state_offset(KiteModels.kite_particle(s))
        s.trial_y[i+1:i+3] .= 20nose
        @test s.vel_kite ≈ 20nose
        @test rad2deg(calc_azimuth_east(s)) ≈ rad2deg(wrap2pi(phi)) atol=1e-4
        @test rad2deg(wrap2pi(calc_heading(s) - deg2rad(psi))) ≈ 0 atol=1e-4
        @test rad2deg(wrap2pi(calc_course(s) - deg2rad(psi))) ≈ 0 atol=1e-4
    end
end

# Kite at an elevation of 45 degrees and with 0 roll pitch yaw and azimuth. Heading is then 180 degrees"
@testset "elevation 45" begin
    s = create_kite_model((0, 1, 0), (1, 0, 0), (0, 0, -1), # Orientation
                          (0, sqrt(2)/2, sqrt(2)/2))        # Pos ENU
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            0,      atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           0,      atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             0,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       45,     atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         180,    atol=1e-4, rtol=1e-4)
end

# Kite at an elevation of 60 degrees and with 0 roll pitch yaw and azimuth. Heading is then 180 degrees"
@testset "elevation 60" begin
    s = create_kite_model((0, 1, 0), (1, 0, 0), (0, 0, -1), # Orientation
                          (0, 0.5, sqrt(3)/2))              # Pos ENU
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            0,      atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           0,      atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             0,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       60,     atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         180,    atol=1e-4, rtol=1e-4)
end

# Kite at an elevation of -60 degrees and with 0 roll pitch yaw and azimuth. Heading is then 0 degrees"
@testset "elevation -60" begin
    s = create_kite_model((0, 1, 0), (1, 0, 0), (0, 0, -1), # Orientation
                          (0, 0.5, -sqrt(3)/2))             # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            0,      atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           0,      atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             0,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       -60,    atol=1e-4, rtol=1e-4)
    @test wrap2pi(deg2rad(heading)) ≈ 0     atol=deg2rad(1e-4)
end

# Kite at an azimuth of 45 degrees and with 0 roll pitch yaw and elevation. Heading is then 90 degrees"
@testset "azimuth 45" begin
    s = create_kite_model((0, 1, 0), (1, 0, 0), (0, 0, -1), # Orientation
                          (-sqrt(2)/2, sqrt(2)/2, 0))       # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            0,      atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           0,      atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             0,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   45,     atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       0,      atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         90,     atol=1e-4, rtol=1e-4)
end

# Kite at an azimuth of 60 degrees and with 0 roll pitch yaw and elevation. Heading is then 90 degrees"
@testset "azimuth 60" begin
    s = create_kite_model((0, 1, 0), (1, 0, 0), (0, 0, -1), # Orientation
                          (-sqrt(3)/2, 1/2, 0))             # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            0,      atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           0,      atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             0,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   60,     atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       0,      atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         90,     atol=1e-4, rtol=1e-4)
end


# Kite at an azimuth of -60 degrees and with 0 roll pitch yaw and elevation. Heading is then 270 degrees"
@testset "azimuth -60" begin
    s = create_kite_model((0, 1, 0), (1, 0, 0), (0, 0, -1), # Orientation
                           (sqrt(3)/2, 1/2, 0))             # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            0,      atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           0,      atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             0,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   -60,    atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       0,      atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         270,    atol=1e-4, rtol=1e-4)
end

# Kite at an azimuth of 60 degrees and with 45 degrees pitch, 0 roll yaw and elevation. Heading is then 41 degrees"
@testset "pitch azimuth" begin
    s = create_kite_model((0, sqrt(2)/2, sqrt(2)/2), (1, 0, 0), (0, sqrt(2)/2, -sqrt(2)/2),   # Orientation
                          (-sqrt(3)/2, 1/2, 0))                                                 # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            0,      atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           45,     atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             0,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   60,     atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       0,      atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         40.8933946491309,    atol=1e-4, rtol=1e-4)
end

# Kite at an elevation of 60 degrees and with 45 degrees yaw, 0 roll pitch and elevation. Heading is then 131 degrees"
@testset "yaw elevation" begin
    s = create_kite_model((sqrt(2)/2, sqrt(2)/2, 0), (sqrt(2)/2, -sqrt(2)/2, 0), (0, 0, -1),    # Orientation
                          (0, 1/2, sqrt(3)/2))                                                  # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            0,      atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           0,      atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             45,     atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       60,     atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         130.89339464913093,    atol=1e-4, rtol=1e-4)
end

# Kite at an elevation and azimuth of 45 degrees and with 0 roll pitch and yaw. Heading is then 125 degrees"
@testset "azimuth 45 elevation 45" begin
    s = create_kite_model((0, 1, 0), (1, 0, 0), (0, 0, -1), # Orientation
                          (-1/2, 1/2, sqrt(2)/2))           # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            0,      atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           0,      atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             0,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   45,     atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       45,     atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         125.26438968275465,    atol=1e-4, rtol=1e-4)
end

# Kite at an elevation and azimuth of 45 degrees and 90 degrees roll. With 0 pitch and yaw. Heading is then 125 degrees and should not change due to roll"
@testset "roll azimuth elevation" begin
    s = create_kite_model((0, 1, 0), (0, 0, -1), (-1, 0, 0), # Orientation
                          (-1/2, 1/2, sqrt(2)/2))           # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(roll,            90,     atol=1e-4, rtol=1e-4)
    @test isapprox(pitch,           0,      atol=1e-4, rtol=1e-4)
    @test isapprox(yaw,             0,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   45,     atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       45,     atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         125.26438968275465,    atol=1e-4, rtol=1e-4)
end

# Kite pointing towards zenith and z-axis towards groundstation at elevation and azimuth equal to 0, should give a heading of 0."
@testset "base orientation" begin
    s = create_kite_model((0, 0, 1), (-1, 0, 0), (0, -1, 0), # Orientation
                          (0, 1, 0))                         # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       0,      atol=1e-4, rtol=1e-4)
    @test wrap2pi(deg2rad(heading)) ≈ 0     atol=deg2rad(1e-4)
end

# Kite pointing towards west, to the left as seen from the groundstation, and z-axis towards groundstation at elevation and azimuth equal to 0, should give a heading of 270."
@testset "base orientation heading 270" begin
    s = create_kite_model((-1, 0, 0), (0, 0, -1), (0, -1, 0), # Orientation
                          (0, 1, 0))                          # Pos
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       0,      atol=1e-4, rtol=1e-4)
    @test isapprox(heading,         270,     atol=1e-4, rtol=1e-4)
end

# Kite is same place and orientation as base orientation, rotate the windframe x axis 45 degrees to the west"
@testset "upwind_dir dir 45" begin
    s = create_kite_model((0, 0, 1), (-1, 0, 0), (0, -1, 0), # Orientation
                          (0, 1, 0),                         # Pos
                          45+180)                            # upwind_dir  
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       0,      atol=1e-4, rtol=1e-4)
    @test wrap2pi(deg2rad(heading)) ≈ 0     atol=deg2rad(1e-4)
end

# Kite is same place and orientation as base orientation, rotate the windframe x axis 60 degrees to the west"
@testset "upwind_dir dir 60" begin
    s = create_kite_model((0, 0, 1), (-1, 0, 0), (0, -1, 0), # Orientation
                          (0, 1, 0),                         # Pos
                          60+180)                            # upwind_dir  
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)

    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       0,      atol=1e-4, rtol=1e-4)
    @test wrap2pi(deg2rad(heading)) ≈ 0     atol=deg2rad(1e-4)
end

# Kite is same place and orientation as base orientation, rotate the windframe x axis 60 degrees to the east"
@testset "upwind_dir dir -60" begin
    s = create_kite_model((0, 0, 1), (-1, 0, 0), (0, -1, 0), # Orientation
                          (0, 1, 0),                         # Pos
                          -60+180)                           # upwind_dir  
    roll, pitch, yaw, azimuth_north, elevation, heading = obtain_results(s)
    
    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
    @test isapprox(elevation,       0,      atol=1e-4, rtol=1e-4)
    @test wrap2pi(deg2rad(heading)) ≈ 0     atol=deg2rad(1e-4)
end

# Kite is same place and orientation as base orientation, rotate the windframe x axis 45 degrees to the west"
@testset "upwind_dir dir 45 azimuth wind" begin
    s = create_kite_model((0, 0, 1), (-1, 0, 0), (0, -1, 0), # Orientation
                          (0, 1, 0),                         # Pos
                          45+180)                            # upwind_dir  
    azimuth = rad2deg(calc_azimuth(s))
    azimuth_north = rad2deg(calc_azimuth_north(s))
    @test isapprox(azimuth,         45,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
end

# Kite is same place and orientation as base orientation, rotate the windframe x axis 60 degrees to the west"
@testset "upwind_dir dir 60 azimuth wind" begin
    s = create_kite_model((0, 0, 1), (-1, 0, 0), (0, -1, 0), # Orientation
                          (0, 1, 0),                         # Pos
                          60+180)                            # upwind_dir  
    upwind_dir_ = rad2deg(upwind_dir(s))
    azimuth = rad2deg(calc_azimuth(s))
    azimuth_north = rad2deg(calc_azimuth_north(s))

    @test isapprox(azimuth,         60,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)
end

# Kite is same place and orientation as base orientation, rotate the windframe x axis 60 degrees to the east"
@testset "upwind_dir dir -60 azimuth wind" begin
    s = create_kite_model((0, 0, 1), (-1, 0, 0), (0, -1, 0), # Orientation
                          (0, 1, 0),                         # Pos
                          -60+180)                           # upwind_dir  
    azimuth = rad2deg(calc_azimuth(s))
    azimuth_north = rad2deg(calc_azimuth_north(s))

    @test isapprox(azimuth,         -60,      atol=1e-4, rtol=1e-4)
    @test isapprox(azimuth_north,   0,      atol=1e-4, rtol=1e-4)

end

@testset "set_v_wind_ground! with turbulence" begin
    set_ = deepcopy(se())
    set_.use_turbulence = 0.1        # enable turbulence branch
    kcu_ = KCU(set_)
    s = KPS4(kcu_)
    # place the kite at a realistic position (height 100 m, 50 m downwind)
    KiteModels.set_pos_kite!(s, [50.0, 0.0, 100.0])
    height = 100.0

    KiteModels.set_v_wind_ground!(s, height)

    # all three wind vectors must contain only finite values
    @test all(isfinite, s.v_wind)
    @test all(isfinite, s.v_wind_tether)
    @test all(isfinite, s.v_wind_gnd)
    # wind must be non-zero
    @test norm(s.v_wind) > 0.0
    @test norm(s.v_wind_tether) > 0.0

    # determinism: same (position, t_0) must produce identical vectors
    v_wind_1        = copy(s.v_wind)
    v_wind_tether_1 = copy(s.v_wind_tether)
    KiteModels.set_v_wind_ground!(s, height)
    @test s.v_wind        ≈ v_wind_1
    @test s.v_wind_tether ≈ v_wind_tether_1
end
end
nothing
    
calc_azimuth