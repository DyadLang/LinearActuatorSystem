# Julia implementation of the `external component CppCurrentController`
# declared in DigitalController.dyad.
#
# Three pieces:
#   1. Locating, and if needed building, the shared library.
#   2. Julia structs that match the C structs in cpp/current_controller.h
#      byte for byte, so they can be handed to C++ by pointer.
#   3. `cpp_current_step`, a thin wrapper around `ccall`.
#   4. `CppCurrentController(; name, ...)`, which returns a ModelingToolkit
#      System whose output is a discrete (sample-and-hold) value updated by a
#      periodic event that calls into C++.

using ModelingToolkit
using ModelingToolkit: t_nounits as t
import Libdl

# --------------------------------------------------------------------------
# Locating / building the shared library
# --------------------------------------------------------------------------

"Directory holding the C++ sources."
const CPP_DIR = normpath(joinpath(@__DIR__, "..", "cpp"))

"Path of the compiled controller library (current_controller.dll/.so/.dylib)."
const CURRENT_CTRL_LIB = joinpath(CPP_DIR, "build", "current_controller." * Libdl.dlext)

"""
    build_current_controller(; cxx = "g++")

Compile `cpp/current_controller.cpp` into `cpp/build/current_controller.<dlext>`.
On Windows this expects the MSYS2 UCRT64 g++; the runtime is linked
statically so the DLL depends only on system libraries.
"""
function build_current_controller(; cxx = Sys.iswindows() && isfile(raw"C:\msys64\ucrt64\bin\g++.exe") ?
                                       raw"C:\msys64\ucrt64\bin\g++.exe" : "g++")
    mkpath(dirname(CURRENT_CTRL_LIB))
    src = joinpath(CPP_DIR, "current_controller.cpp")
    flags = ["-std=c++17", "-O2", "-shared"]
    Sys.iswindows() ? append!(flags, ["-static-libgcc", "-static-libstdc++"]) : push!(flags, "-fPIC")
    cmd = `$cxx $flags -o $CURRENT_CTRL_LIB $src`
    # g++ needs its own bin dir on PATH to find cc1plus/as on Windows.
    env = Sys.iswindows() ? addenv(cmd, "PATH" => dirname(cxx) * ";" * get(ENV, "PATH", "")) : cmd
    @info "Building C++ current controller" cmd
    run(env)
    return CURRENT_CTRL_LIB
end

"""
Make sure the compiled library exists and is newer than the C++ sources,
building it if not. Called whenever a model containing the C++ block is built,
so a fresh clone needs no separate build step as long as a C++ compiler is
installed.
"""
function _check_current_ctrl_lib()
    sources = joinpath.(CPP_DIR, ("current_controller.cpp", "current_controller.h"))
    if !isfile(CURRENT_CTRL_LIB)
        try
            build_current_controller()
        catch err
            error("""
                The C++ current controller library is missing and could not be built:
                    $CURRENT_CTRL_LIB
                Install a C++ compiler (g++; on Windows the MSYS2 UCRT64 toolchain) and run
                `LinearActuatorSystem.build_current_controller()` or `julia scripts/build_cpp.jl`.
                Build error: $(sprint(showerror, err))""")
        end
    elseif any(src -> mtime(src) > mtime(CURRENT_CTRL_LIB), sources)
        # Windows cannot replace a DLL that is loaded; then keep using the old one.
        try
            build_current_controller()
        catch err
            @warn "C++ sources are newer than $CURRENT_CTRL_LIB but rebuilding failed; using the existing library. Restart Julia and rebuild if you changed the C++." exception = err
        end
    end
    return nothing
end

# --------------------------------------------------------------------------
# The C ABI, mirrored in Julia
# --------------------------------------------------------------------------

"Mirror of `CurrentCtrlParams` in current_controller.h."
struct CurrentCtrlParams
    kp::Cdouble
    ki::Cdouble
    Ts::Cdouble
    v_max::Cdouble
end

"Mirror of `CurrentCtrlState` in current_controller.h."
mutable struct CurrentCtrlState
    integ::Cdouble
end

"""
    cpp_current_step(kp, ki, Ts, v_max, integ, i_ref, i_meas) -> (v, integ_next)

Call the C++ controller for one sample. The integrator state goes in and
comes back out, so no state hides inside the C++ library.
"""
function cpp_current_step(kp, ki, Ts, v_max, integ, i_ref, i_meas)
    p = Ref(CurrentCtrlParams(kp, ki, Ts, v_max))
    s = Ref(CurrentCtrlState(integ))
    v = ccall((:current_ctrl_step, CURRENT_CTRL_LIB), Cdouble,
              (Ref{CurrentCtrlParams}, Ref{CurrentCtrlState}, Cdouble, Cdouble),
              p, s, i_ref, i_meas)
    return v, s[].integ
end

"Version number reported by the loaded C++ library."
cpp_current_ctrl_version() = ccall((:current_ctrl_version, CURRENT_CTRL_LIB), Cint, ())

# --------------------------------------------------------------------------
# The Dyad component
# --------------------------------------------------------------------------

# The affect run at each sample: read inputs and parameters, call C++, write
# back the held output and the integrator state.
function _cpp_current_affect!(m, o, ctx, integrator)
    v, integ = cpp_current_step(o.kp, o.ki, o.Ts, o.v_max, m.x_int, o.i_ref, o.i_meas)
    return (; v_hold = v, x_int = integ)
end

function CppCurrentController(; name, kp = 4.0, ki = 4000.0, v_max = 23.52, Ts = 5e-5)
    _check_current_ctrl_lib()
    Ts_num = Float64(Ts)   # structural: fixes the event period

    vars = @variables begin
        i_ref(t), [input = true, description = "Current reference"]
        i_meas(t), [input = true, description = "Measured current"]
        v(t), [output = true, description = "Voltage command"]
    end
    pars = @parameters begin
        kp = kp, [description = "Proportional gain"]
        ki = ki, [description = "Integral gain"]
        v_max = v_max, [description = "Voltage command limit"]
        Ts = Ts_num, [description = "Sample period"]
    end
    # Values that only change at sample instants.
    discs = @discretes begin
        v_hold(t) = 0.0, [description = "Held voltage command (C++ output)"]
        x_int(t) = 0.0, [description = "Integrator state, passed to C++"]
    end

    affect = ModelingToolkit.ImperativeAffect(_cpp_current_affect!;
        modified = (; v_hold, x_int),
        observed = (; i_ref, i_meas, kp, ki, Ts, v_max))
    sample_event = ModelingToolkit.SymbolicDiscreteCallback(Ts_num, affect)

    return System([v ~ v_hold], t, vars, [pars; discs];
        name, discrete_events = [sample_event])
end
