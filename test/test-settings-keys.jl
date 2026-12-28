# SPDX-FileCopyrightText: 2026 Uwe Fechner
# SPDX-License-Identifier: MIT

using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end
using KiteModels, KiteUtils, Test

set_data_path(joinpath(dirname(dirname(pathof(KiteModels)::String)), "data"))

# KiteUtils silently ignores keys that are not a field of Settings
@testset "tether keys of settings.yaml" begin
    set = load_settings("system.yaml")
    tether = se_dict()["tether"]
    @test all(key -> hasfield(Settings, Symbol(key)), keys(tether))
    # the values are read from the file and not left over from before
    set.axial_damping = 1.0
    set.axial_stiffness = 1.0
    set = load_settings("system.yaml")
    @test set.axial_damping == tether["axial_damping"]
    @test set.axial_stiffness == tether["axial_stiffness"]
end
nothing
