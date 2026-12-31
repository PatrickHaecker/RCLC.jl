include("bindings_location.jl")

const bindings_path = let path = find_bindings()
    isnothing(path) && error(LazyString(
        "RCLC native bindings are missing for the sourced ROS environment. Source ROS, then run julia --startup-file=no --project=",
        joinpath(@__DIR__, "..", "gen"),
        " -e 'using Pkg; Pkg.instantiate(); include(joinpath(dirname(Base.active_project()), \"generate.jl\"))'.",
    ))
    path
end
include(bindings_path)
const bindings_hash = hash(read(bindings_path, String))

using EnumX: @enumx

@enumx RCLReturnCode::Cint begin
    OK = Cint(CBindings.RCL_RET_OK)
    CLIENT_TAKE_FAILED = Cint(CBindings.RCL_RET_CLIENT_TAKE_FAILED)
end

Base.@noinline throw_ros_distro_mismatch(distro::String) =
    error(lazy"RCLC bindings were generated for ROS $(CBindings.ROS_DISTRO), but ROS $distro is sourced. Regenerate the bindings and restart Julia.")

# The precompile cache does not depend on the environment variables, so a cache built with another ROS workspace sourced
# can hold other bindings than those of the sourced one. Without bindings at run time, e.g. in a deployed executable,
# there is nothing to compare.
Base.@noinline throw_bindings_mismatch(path::String) =
    error(lazy"RCLC was precompiled with the bindings $bindings_path, but the sourced ROS environment has different bindings in $path. Recompile RCLC with `Base.compilecache(Base.identify_package(\"RCLC\"))` and restart Julia.")

function __init__()
    CBindings.ARCH == Sys.ARCH || error("RCLC bindings were generated for another architecture. Regenerate them for this system.")
    distro = get(ENV, "ROS_DISTRO", "")
    isempty(distro) || distro == CBindings.ROS_DISTRO ||
        throw_ros_distro_mismatch(distro)
    path = find_bindings()
    isnothing(path) || hash(read(path, String)) == bindings_hash || throw_bindings_mismatch(path)
end

function allocate(::Type{T}) where T
    pointer = Ptr{T}(Base.Libc.malloc(sizeof(T)))
    pointer == C_NULL && throw(OutOfMemoryError())
    return pointer
end

function allocate(value::T) where T
    pointer = allocate(T)
    unsafe_store!(pointer, value)
    return pointer
end
