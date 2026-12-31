using Clang.Generators

include(joinpath(@__DIR__, "..", "src", "bindings_location.jl"))

function writable(directory)
    try
        mkpath(directory)
        probe = tempname(directory; cleanup=false)
        touch(probe)
        rm(probe)
        return true
    catch exception
        exception isa Union{Base.IOError, SystemError} || rethrow()
        return false
    end
end

# The bindings go next to the rclc they are generated from, unless its ROS prefix is not writable, like an apt install.
function default_output(env=ENV)
    location = rclc_location(env)
    isnothing(location) && error("rclc/rclc.h was not found in AMENT_PREFIX_PATH.")
    output = prefix_bindings(location.prefix)
    return writable(dirname(output)) ? output : home_bindings(env)
end

function generate(output=default_output())
    output = abspath(output)
    prefixes = filter(!isempty, split(get(ENV, "AMENT_PREFIX_PATH", ""), ':'))
    isempty(prefixes) && error("Source the ROS workspace before generating RCLC bindings.")
    includes = String[]
    for prefix in prefixes
        directory = joinpath(prefix, "include")
        isdir(directory) || continue
        push!(includes, directory)
        # Add only ROS 2 package dirs (include/<pkg>/<pkg>); others, e.g. cyclonedds' include/dds/features.h, shadow glibc headers.
        # Stricter alternative: start at "rclc", recursively collect <depend>/<build_export_depend> names from
        # share/<pkg>/package.xml, and add include/<pkg> only for packages in that set.
        append!(includes, filter(d -> isdir(joinpath(d, basename(d))), readdir(directory; join=true)))
    end
    location = rclc_location()
    isnothing(location) && error("rclc/rclc.h was not found in AMENT_PREFIX_PATH.")
    rclc = location.header
    headers = [rclc, joinpath(dirname(rclc), "executor.h")]
    compiler = get(ENV, "CC", "cc")
    diagnostics = IOBuffer()
    run(pipeline(`$compiler -E -x c -v /dev/null`; stdout=diagnostics, stderr=diagnostics))
    args = ["-x", "c", "-std=c11"]
    collecting = false
    for line in split(String(take!(diagnostics)), '\n')
        startswith(line, "#include <...>") && (collecting = true; continue)
        startswith(line, "End of search list.") && break
        collecting && push!(args, "-isystem" * strip(line))
    end
    any(startswith("-isystem"), args) || error("Could not determine the C compiler's system include directories.")
    append!(args, ["-I" * directory for directory in includes])
    mkpath(dirname(output))
    temporary = output * ".tmp"
    options = Dict(
        "general" => Dict{String, Any}(
            "library_name" => "\"librclc\"",
            "library_names" => Dict(
                "rcl/[^/]+[.]h" => "\"librcl\"",
                "rcutils/[^/]+[.]h" => "\"librcutils\""),
            "output_file_path" => temporary,
            "module_name" => "CBindings",
            "print_enum_as_integer" => true,
            "print_using_CEnum" => false,
            "use_deterministic_symbol" => true,
            "smart_de_anonymize" => true,
            "extract_c_comment_style" => "disable"),
        "codegen" => Dict{String, Any}("use_ccall_macro" => true))
    context = create_context(headers, args, options)
    build!(context, BUILDSTAGE_NO_PRINTING)
    roots = Set(Symbol.([
        "rcutils_get_default_allocator", "rclc_support_t",
        "rcl_get_zero_initialized_node", "rcl_get_zero_initialized_publisher",
        "rcl_get_zero_initialized_subscription", "rcl_get_zero_initialized_timer",
        "rcl_get_zero_initialized_client", "rclc_executor_get_zero_initialized_executor",
        "RCL_RET_OK", "RCL_RET_TIMEOUT", "RCL_RET_CLIENT_TAKE_FAILED", "rclc_executor_handle_invocation_t"]))
    found = Set(node.id for node in context.dag.nodes)
    missing = setdiff(roots, found)
    isempty(missing) || error("Missing ROS declarations: ", missing)
    pending = findall(node -> node.id in roots, context.dag.nodes)
    selected = Set{Int}()
    while !isempty(pending)
        index = pop!(pending)
        index in selected && continue
        push!(selected, index)
        append!(pending, context.dag.nodes[index].adj)
    end
    options["general"]["output_exclusivelist"] =
        [string(context.dag.nodes[index].id) for index in selected]
    try
        build!(context, BUILDSTAGE_PRINTING_ONLY)
        metadata = "const ROS_DISTRO = $(repr(get(ENV, "ROS_DISTRO", "")))\nconst ARCH = $(repr(Sys.ARCH))\n"
        text = replace(read(temporary, String), "module CBindings\n" => "module CBindings\n\n" * metadata; count=1)
        write(temporary, text)
        run(`$compiler $args -M -MQ $output -MF $(output * ".d") $headers`)
        mv(temporary, output; force=true)
    finally
        rm(temporary; force=true)
    end
    println("Generated RCLC bindings from ", rclc)
    println("Peak RSS: ", Sys.maxrss())
    return nothing
end

isempty(ARGS) ? generate() : generate(only(ARGS))
