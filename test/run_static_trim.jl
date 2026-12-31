using JuliaC

# Build `file` with the environment `project` as a strict trimmed executable, run it, and check that it prints `marker`
# and does not load LLVM.
function build_and_run(file::String, project::String, name::String, marker::String)
    mktempdir() do build
        image = ImageRecipe(file=joinpath(@__DIR__, file), project=project,
            output_type="--output-exe", trim_mode="safe",
            julia_args=["--startup-file=no", "--heap-size-hint=4G", "--experimental"])
        compile_products(image)
        link = LinkRecipe(image_recipe=image, outname=joinpath(build, name),
            rpath="@bundle", ld_flags=Sys.islinux() ? ["-Wl,-z,noexecstack"] : String[])
        link_products(link)
        bundle = joinpath(build, "bundle")
        bundle_products(BundleRecipe(link_recipe=link, output_dir=bundle))
        executable = joinpath(bundle, "bin", name)
        diagnostics, output = IOBuffer(), IOBuffer()
        command = addenv(`$executable`, "JULIA_LOAD_PATH" => "@stdlib",
            "JULIA_DEPOT_PATH" => joinpath(build, "empty-depot"))
        loader_log = joinpath(build, "ld_debug")
        Sys.islinux() && (command = addenv(command, "LD_DEBUG" => "libs", "LD_DEBUG_OUTPUT" => loader_log))
        ok = success(pipeline(command; stdout=output, stderr=diagnostics))
        text, messages = String(take!(output)), String(take!(diagnostics))
        loader_logs = Sys.islinux() ? filter(path -> startswith(basename(path), "ld_debug."), readdir(build; join=true)) : String[]
        loader_messages = join(read.(loader_logs, String))
        print(text)
        if !ok
            print(stderr, messages)
            error("The trimmed executable $name failed.")
        end
        occursin(marker, text) || error("The checks of $name did not execute.")
        occursin("libLLVM", loader_messages) && error("The trimmed executable $name loaded LLVM.")
    end
    return nothing
end

function (@main)(::Vector{String})::Cint
    root = dirname(@__DIR__)
    build_and_run("static_trim.jl", root, "static_rclc", "Static RCLC trim test passed")
    # Replaying bags needs ROSBags, which the environment of the replay program adds.
    build_and_run("replay_trim.jl", joinpath(@__DIR__, "replay_trim"), "replay_rclc", "Replay trim test passed")
    println("Strict static RCLC trim test completed. Peak RSS: ", Sys.maxrss())
    return 0
end
