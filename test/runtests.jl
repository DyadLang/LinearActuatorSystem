using LinearActuatorSystem
using Test

include("../generated/tests.jl")

using DyadInterface: symbolic_container
using SciMLBase

const LAS = LinearActuatorSystem

@testset "C++ current controller library" begin
    @test LAS.cpp_current_ctrl_version() == 1
    # one step from rest with 1 A error: v = kp*e, integ = ki*Ts*e
    v, integ = LAS.cpp_current_step(4.0, 4000.0, 5e-5, 23.52, 0.0, 1.0, 0.0)
    @test v ≈ 4.0
    @test integ ≈ 0.2
    # saturation clamps the output and freezes the integrator
    v, integ = LAS.cpp_current_step(100.0, 4000.0, 5e-5, 23.52, 0.0, 1.0, 0.0)
    @test v ≈ 23.52
    @test integ == 0.0
end

@testset "Friction laws" begin
    r = LAS.FrictionCurvesAnalysis()
    s = r.sol
    sys = symbolic_container(r)
    at(t, comp) = s(t, idxs = getproperty(getproperty(sys, comp), :tau_f))
    # ramp w(t) = -5 + 10 t, so w = 2 rad/s (= w_brk) at t = 0.7 and w = 5 at t = 1
    @test s(0.7, idxs = sys.f_strib.w) ≈ 2.0 atol = 1e-6
    @test at(1.0, :f_none) == 0
    @test at(1.0, :f_lin) ≈ 5e-4 * 5 atol = 1e-9
    @test at(1.0, :f_coul) ≈ 0.04 + 5e-4 * 5 atol = 1e-6
    @test at(0.7, :f_strib) ≈ 0.08 + 5e-4 * 2 atol = 1e-3   # peak = tau_brk (+ d·w_brk)
    @test at(0.0, :f_strib) ≈ -at(1.0, :f_strib) atol = 1e-6   # odd in w
end

@testset "Actuator, all friction variants" begin
    # Holding current at 3000 rpm cruise against the 800 N load:
    # (carriage force · lead/2π / gear + screw friction / gear + motor damping) / k_m
    w_m = 3000 * 2π / 60                 # motor speed
    w_s = w_m / 5                        # screw speed
    v_c = w_s * 0.005 / 2π               # carriage speed
    tau_load = (800 + 100 * v_c) * 0.005 / 2π / 5 + 1e-5 * w_m
    i_hold(tau_screw) = (tau_load + tau_screw / 5) / 0.05
    expected = Dict(
        LAS.LinearActuatorNoFrictionTransient => i_hold(0.0),
        LAS.LinearActuatorLinearFrictionTransient => i_hold(5e-4 * w_s),
        LAS.LinearActuatorCoulombFrictionTransient => i_hold(0.04 + 5e-4 * w_s),
        LAS.LinearActuatorTransient => i_hold(0.04 + 5e-4 * w_s),   # Stribeck hump is gone at cruise
    )
    for (A, i_ss) in expected
        r = A()
        s = r.sol
        @test SciMLBase.successful_retcode(s)
        @test s(0.5, idxs = r."n_rpm") ≈ 3000 atol = 1.0       # integral action removes the error
        @test s(0.5, idxs = r."i_a") ≈ i_ss rtol = 2e-3
        dip = 3000 - minimum(s(0.3:1e-4:0.4, idxs = r."n_rpm").u)
        @test 200 < dip < 400                                   # a visible but bounded dip
        @test s(0.9, idxs = r."x_carriage") ≈ 0.025 rtol = 0.01 # 25 mm stroke
        @test abs(s[r."x_carriage"][end]) < 1e-4                # and back home
    end
end

@testset "Digital controller tracks the continuous design" begin
    dig = LAS.LinearActuatorTransient()
    cont = LAS.LinearActuatorContinuousTransient()
    @test SciMLBase.successful_retcode(cont.sol)
    dip(r) = 3000 - minimum(r.sol(0.3:1e-4:0.4, idxs = r."n_rpm").u)
    overshoot(r) = maximum(r.sol(0.3:1e-4:0.4, idxs = r."n_rpm").u) - 3000
    # sampling costs some phase: a deeper dip and more overshoot, but not much
    @test dip(cont) < dip(dig) < 1.2 * dip(cont)
    @test overshoot(dig) < 40
    @test dig.sol(0.5, idxs = dig."i_a") ≈ cont.sol(0.5, idxs = cont."i_a") rtol = 1e-3
end
