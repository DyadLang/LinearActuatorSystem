# Monte Carlo: how much does the load-hit response vary across motor-to-motor,
# screw-to-screw and load-to-load spread?
#
#   julia +dyad-3.6.0 --project=scripts scripts/monte_carlo.jl [N]     (default N = 100)
#
# The model is built and compiled once. Every run only swaps parameter values
# (`remake`), so a run costs one ODE solve.
#
# Outputs: plots/monte_carlo_N<N>.png and plots/monte_carlo_N<N>.csv

using LinearActuatorSystem
using DyadInterface: symbolic_container
using SciMLBase, OrdinaryDiffEqDefault
using SymbolicIndexingInterface: getp
using Distributions, Random, Statistics
using Plots
gr()

const N = length(ARGS) >= 1 ? parse(Int, ARGS[1]) : 100
const PLOTS = mkpath(joinpath(@__DIR__, "..", "plots"))

# ---------------------------------------------------------------------------
# 1. Build the nominal model once (digital controller, Stribeck screw friction)
# ---------------------------------------------------------------------------
nominal = LinearActuatorSystem.LinearActuatorTransient()
sys = symbolic_container(nominal)
prob0 = nominal.sol.prob
dt = sys.drivetrain
fr = dt.friction                 # friction-law fields live on the element itself

# ---------------------------------------------------------------------------
# 2. Uncertain parameters: symbol => distribution
# ---------------------------------------------------------------------------
uncertain = [
    # motor-to-motor spread (datasheet tolerances, 1σ)
    "R_a [Ω]"          => (sys.R_a, Normal(1.0, 0.05)),           # ±5 %
    "L_a [H]"          => (sys.L_a, Normal(1e-3, 0.05e-3)),       # ±5 %
    "k_m [N·m/A]"      => (sys.k_m, Normal(0.05, 0.001)),         # ±2 %
    "J_m [kg·m²]"      => (sys.J_m, Normal(1e-5, 0.05e-5)),       # ±5 %
    # screw friction: wide, it is the least known
    "tau_C [N·m]"      => (fr.law__tau_C, Uniform(0.02, 0.06)),
    "tau_brk/tau_C"    => (nothing, Uniform(1.2, 2.5)),           # ratio, applied below
    "d [N·m·s/rad]"    => (fr.law__d, Uniform(2e-4, 1e-3)),
    # operating conditions
    "m_carriage [kg]"  => (dt.m_carriage, Uniform(8.0, 12.0)),
    "F_load [N]"       => (sys.F_load, Uniform(600.0, 1000.0)),
]
names_ = first.(uncertain)

rng = Xoshiro(2026)
samples = [[rand(rng, last(last(u))) for u in uncertain] for _ in 1:N]

function parameter_map(x)
    pm = Pair[]
    for (i, (_, (sym, _))) in enumerate(uncertain)
        sym === nothing || push!(pm, sym => x[i])
    end
    tau_C = x[findfirst(==("tau_C [N·m]"), names_)]
    ratio = x[findfirst(==("tau_brk/tau_C"), names_)]
    push!(pm, fr.law__tau_brk => tau_C * ratio)
    return pm
end

# ---------------------------------------------------------------------------
# 3. Ensemble: one remake per sample, reduce each run to a few numbers
# ---------------------------------------------------------------------------
const TGRID = collect(0.0:2e-4:0.55)          # the forward stroke, up to the end of cruise
const n_target = getp(prob0, sys.profile.n_max)(prob0)
const t_load = getp(prob0, sys.t_load)(prob0)
const TOL = 0.01 * n_target                   # "recovered" = within 1 % of the cruise speed

prob_func(prob, ctx) = remake(prob; p = parameter_map(samples[ctx.sim_id]))

function output_func(sol, ctx)
    SciMLBase.successful_retcode(sol) || return ((; ok = false), false)
    n = sol(TGRID, idxs = sys.n_rpm).u
    ia = sol(TGRID, idxs = sys.i_a).u
    after = TGRID .>= t_load
    dip = n_target - minimum(n[after])
    # recovery: first time after the load hit from which |error| stays within TOL
    err = abs.(n .- n_target)
    last_bad = findlast(j -> after[j] && err[j] > TOL, eachindex(err))
    recovered = last_bad === nothing || last_bad < length(TGRID)
    t_rec = !recovered ? NaN : last_bad === nothing ? 0.0 : TGRID[last_bad] - t_load
    # current needed to hold speed under load: mean over the last 50 ms of cruise
    tail = TGRID .>= TGRID[end] - 0.05
    i_hold = sum(ia[tail]) / count(tail)
    i_peak = maximum(abs, ia)
    return ((; ok = true, n, dip, t_rec, recovered, i_hold, i_peak), false)
end

# No deep copy per run: remake already builds a fresh parameter object, and a
# deep copy of the whole compiled problem costs far more than the solve.
ens = EnsembleProblem(prob0; prob_func, output_func, safetycopy = false)
println("Running $N simulations...")
t0 = time()
# Serial on purpose: with EnsembleThreads the runs share mutable callback state
# (the discrete-time controllers) and either corrupt each other or crash.
esol = solve(ens, EnsembleSerial(); trajectories = N)
println("Done in ", round(time() - t0, digits = 1), " s")

ok = [r.ok for r in esol.u]
println(count(ok), " of $N runs succeeded")
runs = esol.u[ok]
X = reduce(hcat, samples[ok])'
dip = [r.dip for r in runs]
t_rec = [r.t_rec for r in runs]
recovered = [r.recovered for r in runs]
i_hold = [r.i_hold for r in runs]
i_peak = [r.i_peak for r in runs]
I_max = getp(prob0, sys.I_max)(prob0)

# ---------------------------------------------------------------------------
# 4. Summarise
# ---------------------------------------------------------------------------
pct(v, q) = round(quantile(v, q), sigdigits = 3)
println("\nSpeed dip after the load hit [rpm]:  median ", pct(dip, 0.5),
        ", 5–95 % ", pct(dip, 0.05), " … ", pct(dip, 0.95), ", worst ", round(maximum(dip), sigdigits = 3))
tr = t_rec[recovered]
println("Recovery time to ±", TOL, " rpm [s]:  median ", pct(tr, 0.5),
        ", 95 % ", pct(tr, 0.95), ", worst ", round(maximum(tr), sigdigits = 3))
println("Holding current under load [A]:     median ", pct(i_hold, 0.5),
        ", worst ", round(maximum(i_hold), sigdigits = 3), "  (limit ", I_max, " A)")
println("Peak current [A]:                   median ", pct(i_peak, 0.5),
        ", worst ", round(maximum(i_peak), sigdigits = 3))
println("Did not recover before the end of cruise: ", count(!, recovered), " of ", length(runs), " runs")

println("\nCorrelation of each parameter with the speed dip:")
for (j, nm) in enumerate(names_)
    println("  ", rpad(nm, 18), lpad(round(cor(X[:, j], dip), digits = 2), 6))
end

# ---------------------------------------------------------------------------
# 5. Plots
# ---------------------------------------------------------------------------
Nmat = reduce(hcat, [r.n for r in runs])
lo, md, hi = (mapslices(row -> quantile(row, q), Nmat; dims = 2)[:] for q in (0.05, 0.5, 0.95))

p1 = plot(TGRID, Nmat[:, 1:min(end, 60)], color = :steelblue, alpha = 0.15, label = false,
          title = "Motor speed, $(length(runs)) runs", xlabel = "t [s]", ylabel = "n [rpm]")
plot!(p1, TGRID, md, ribbon = (md .- lo, hi .- md), color = :black, fillalpha = 0.2,
      lw = 2, label = "median, 5–95 %", legend = :bottomright)
p2 = plot(TGRID, Nmat[:, 1:min(end, 60)], color = :steelblue, alpha = 0.15, label = false,
          title = "Load hit", xlabel = "t [s]", ylabel = "n [rpm]")
plot!(p2, TGRID, md, ribbon = (md .- lo, hi .- md), color = :black, fillalpha = 0.2, lw = 2, label = false)
xlims!(p2, t_load - 0.01, t_load + 0.08); ylims!(p2, n_target - 1.2maximum(dip), n_target + 60)
p3 = histogram(dip, bins = 30, label = false, title = "Speed dip", xlabel = "rpm", ylabel = "runs")
jF = findfirst(==("F_load [N]"), names_)
p4 = scatter(X[:, jF], dip, ms = 3, msw = 0, label = false,
             title = "Dip vs load force", xlabel = "F_load [N]", ylabel = "dip [rpm]")
fig = plot(p1, p2, p3, p4, layout = (2, 2), size = (1100, 800))
png_file = joinpath(PLOTS, "monte_carlo_N$N.png")
csv_file = joinpath(PLOTS, "monte_carlo_N$N.csv")
savefig(fig, png_file)

open(csv_file, "w") do io
    println(io, join([names_; "dip_rpm"; "t_recover_s"; "recovered"; "i_hold_A"; "i_peak_A"], ","))
    for k in axes(X, 1)
        println(io, join([X[k, :]; dip[k]; t_rec[k]; recovered[k]; i_hold[k]; i_peak[k]], ","))
    end
end
println("\nWrote ", png_file, " and ", csv_file)
