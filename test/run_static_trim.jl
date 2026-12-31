using JuliaC

function (@main)(::Vector{String})::Cint
    root = dirname(@__DIR__)
    mktempdir() do build
        image = ImageRecipe(file=joinpath(@__DIR__, "static_trim.jl"), project=root,
            output_type="--output-exe", trim_mode="safe",
            julia_args=["--startup-file=no", "--heap-size-hint=4G", "--experimental"])
        compile_products(image)
        link = LinkRecipe(image_recipe=image, outname=joinpath(build, "static_rclc"),
            rpath="@bundle", ld_flags=Sys.islinux() ? ["-Wl,-z,noexecstack"] : String[])
        link_products(link)
        bundle = joinpath(build, "bundle")
        bundle_products(BundleRecipe(link_recipe=link, output_dir=bundle))
        executable = joinpath(bundle, "bin", "static_rclc")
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
            error("Static RCLC trim executable failed.")
        end
        occursin("Static RCLC trim test passed", text) || error("Static callback checks did not execute.")
        occursin("libLLVM", loader_messages) && error("The trimmed static node loaded LLVM.")
    end
    println("Strict static RCLC trim test completed. Peak RSS: ", Sys.maxrss())
    return 0
end
