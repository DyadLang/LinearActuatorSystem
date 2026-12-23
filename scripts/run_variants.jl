# Run the actuator with every friction variant, compare the digital and the
# continuous controller, and plot the friction laws.
#
#   julia +dyad-3.6.0 --project=scripts scripts/run_variants.jl
#
# Writes plots/variants_stroke.png, plots/variants_low_speed.png,
# plots/digital_vs_continuous.png and plots/friction_curves.png.

using LinearActuatorSystem
using DyadInterface: symbolic_container
using SciMLBase, OrdinaryDiffEqDefault
using Plots
gr()   # the Dyad environment defaults to plotly; GR writes PNGs without a browser

const LAS = LinearActuatorSystem
const PLOTS = mkpath(joinpath(@__DIR__, "..", "plots"))

variants = [
    "No friction" => LAS.LinearActuatorNoFrictionTransient,
    "Linear"      => LAS.LinearActuatorLinearFrictionTransient,
    "Coulomb"     => LAS.LinearActuatorCoulombFrictionTransient,
    "Stribeck"    => LAS.LinearActuatorTransient,
]

# -- 1. The nominal stroke: 3000 rpm cruise, 800 N load from 0.3 s ------------
results = Dict(name => A() for (name, A) in variants)

p_speed = plot(title = "Motor speed", xlabel = "t [s]", ylabel = "n [rpm]", legend = :topright)
p_zoom = plot(title = "Load hit at 0.3 s (zoom)", xlabel = "t [s]", ylabel = "n [rpm]", legend = false)
p_cur = plot(title = "Armature current", xlabel = "t [s]", ylabel = "i [A]", legend = false)
p_pos = plot(title = "Carriage position", xlabel = "t [s]", ylabel = "x [mm]", legend = false)
for (name, _) in variants
    r = results[name]
    sol, sys = r.sol, symbolic_container(r)
    plot!(p_speed, sol, idxs = sys.n_rpm, label = name)
    plot!(p_zoom, sol, idxs = sys.n_rpm, label = name)
    plot!(p_cur, sol, idxs = sys.i_a, label = name)
    plot!(p_pos, sol, idxs = 1000 * sys.x_carriage, label = name)
    i_hold = sol(0.5, idxs = sys.i_a)
    println(rpad(name, 12), " current holding the 800 N load at 0.5 s = ", round(i_hold, digits = 3), " A")
end
xlims!(p_zoom, 0.28, 0.4); ylims!(p_zoom, 2600, 3100)   # after plotting: the series recipe resets limits
fig = plot(p_speed, p_zoom, p_cur, p_pos, layout = (2, 2), size = (1100, 800))
savefig(fig, joinpath(PLOTS, "variants_stroke.png"))

# -- 2. A slow move with no load, where the friction laws really differ ------
# Same compiled models, new parameter values: no rebuild needed. At 100 rpm
# the screw turns at 2 rad/s, right at the Stribeck peak.
p_low = plot(title = "Slow move: 100 rpm, no load", xlabel = "t [s]", ylabel = "n [rpm]",
             legend = :topright)
p_err = plot(title = "Tracking error", xlabel = "t [s]", ylabel = "e [rpm]", legend = false)
for (name, _) in variants
    r = results[name]
    sys = symbolic_container(r)
    prob = remake(r.sol.prob; p = [sys.profile.n_max => 100.0, sys.F_load => 0.0])
    sol = solve(prob)
    plot!(p_low, sol, idxs = sys.n_rpm, label = name)
    plot!(p_err, sol, idxs = sys.n_rpm - sys.n_ref_rpm, label = name)
end
savefig(plot(p_low, p_err, layout = (2, 1), size = (900, 700)), joinpath(PLOTS, "variants_low_speed.png"))

# -- 3. Digital (discrete + C++) vs continuous controller --------------------
cont = LAS.LinearActuatorContinuousTransient()
dig = results["Stribeck"]
csys, dsys = symbolic_container(cont), symbolic_container(dig)
p_n = plot(title = "Load hit: digital vs continuous", xlabel = "t [s]", ylabel = "n [rpm]",
           legend = :bottomright)
plot!(p_n, cont.sol, idxs = csys.n_rpm, label = "continuous")
plot!(p_n, dig.sol, idxs = dsys.n_rpm, label = "digital (2 kHz speed, 20 kHz C++ current)")
xlims!(p_n, 0.28, 0.4); ylims!(p_n, 2600, 3100)
# The C++ output is held between its 20 kHz samples: zoom in to see the steps.
tz = range(0.3, 0.30148, length = 600)
p_v = plot(title = "Voltage command right after the load hit", xlabel = "t [s]", ylabel = "v* [V]",
           legend = :bottomright)
plot!(p_v, tz, cont.sol(tz, idxs = csys.controller.v_ref).u, label = "continuous")
plot!(p_v, tz, dig.sol(tz, idxs = dsys.controller.v_ref).u, label = "C++ (held)", linetype = :steppost)
savefig(plot(p_n, p_v, layout = (2, 1), size = (900, 700)), joinpath(PLOTS, "digital_vs_continuous.png"))

# -- 4. The friction laws themselves -----------------------------------------
fc = LAS.FrictionCurvesAnalysis()
fsys = symbolic_container(fc)
wv = fc.sol[fsys.f_none.w]
p_fc = plot(title = "Screw friction torque vs speed", xlabel = "w [rad/s]", ylabel = "τ_f [N·m]",
            legend = :topleft)
for (lbl, comp) in (("No friction", fsys.f_none), ("Linear", fsys.f_lin),
                    ("Coulomb", fsys.f_coul), ("Stribeck", fsys.f_strib))
    plot!(p_fc, wv, fc.sol[comp.tau_f], label = lbl)
end
savefig(p_fc, joinpath(PLOTS, "friction_curves.png"))

println("Plots written to ", PLOTS)
