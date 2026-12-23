# Build the C++ current controller shared library used by CppCurrentController.
#
#   julia +dyad-3.6.0 --project=. scripts/build_cpp.jl
#
# Building a model that contains the C++ block builds the library on its own
# when it is missing, so this script is only needed to rebuild by hand.
# Equivalent shell command (MSYS2 UCRT64 g++ on Windows):
#   g++ -std=c++17 -O2 -shared -static-libgcc -static-libstdc++ \
#       -o cpp/build/current_controller.dll cpp/current_controller.cpp
#
# Windows locks a loaded DLL: run this when no Julia session has the package
# loaded. That is also why it includes only the helper file rather than
# loading the package.
module BuildCpp
include(joinpath(@__DIR__, "..", "dyad", "cpp_current_controller.jl"))
end

lib = BuildCpp.build_current_controller()
println("Built ", lib)
println("Library reports version ", BuildCpp.cpp_current_ctrl_version())
println("Smoke test, one step from rest with 1 A error: ",
        BuildCpp.cpp_current_step(4.0, 4000.0, 5e-5, 23.52, 0.0, 1.0, 0.0))
