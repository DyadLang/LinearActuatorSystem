using Logging: global_logger
using GitHubActions: GitHubActionsLogger
get(ENV, "GITHUB_ACTIONS", "false") == "true" && global_logger(GitHubActionsLogger())

import Pkg
import DyadHarness

# This repository is a single Dyad demo; its project is the repository root.
demo = dirname(@__DIR__)
name = Pkg.TOML.parsefile(joinpath(demo, "Project.toml"))["name"]

@info "Instantiating project" demo
withenv("JULIA_PKG_PRECOMPILE_AUTO" => "0") do
    Pkg.activate(demo)
    Pkg.resolve()
    Pkg.instantiate()
end

# Regenerate before testing, so tests exercise the pinned compiler output.
@info "Compiling Dyad sources" demo
cd(demo) do
    run(`$(DyadHarness.dyad_cli_path) compile .`)
end

@info "Running tests" demo
Pkg.test()

@info "Generating Dyad documentation" demo
cd(demo) do
    run(`$(DyadHarness.dyad_cli_path) document $name`)
end

docs_dir = joinpath(demo, "docs")
if isfile(joinpath(docs_dir, "Project.toml"))
    @info "Instantiating docs environment" demo
    withenv("JULIA_PKG_PRECOMPILE_AUTO" => "0") do
        Pkg.activate(docs_dir)
        Pkg.instantiate()
    end
end
