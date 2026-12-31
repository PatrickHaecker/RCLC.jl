# Shared with gen/generate.jl, which cannot load RCLC before the bindings exist.

"""
    rclc_location(env=ENV)

Return the first sourced ROS prefix holding `rclc/rclc.h` and the header's path, or `nothing`.

The prefixes are searched in the order of `AMENT_PREFIX_PATH`, so an overlay workspace wins over its underlay, as for
any other ROS package. ROS 2 installs the header either as `include/rclc/rclc.h` or as `include/rclc/rclc/rclc.h`.
"""
function rclc_location(env=ENV)
    for prefix in split(get(env, "AMENT_PREFIX_PATH", ""), ':'; keepempty=false),
            directory in ("include", joinpath("include", "rclc"))
        header = joinpath(prefix, directory, "rclc", "rclc.h")
        isfile(header) && return (; prefix=String(prefix), header)
    end
    return nothing
end

"""
    prefix_bindings(prefix)

Return the path of the bindings generated from the rclc installed in the ROS `prefix`.
"""
prefix_bindings(prefix) = joinpath(prefix, "share", "RCLC.jl", "bindings.jl")

"""
    home_bindings(env=ENV)

Return the path of the bindings for an rclc in a ROS prefix that is not writable, in `ROS_HOME` (default `~/.ros`).
"""
home_bindings(env=ENV) = joinpath(get(() -> joinpath(homedir(), ".ros"), env, "ROS_HOME"), "RCLC.jl",
    "bindings-$(get(env, "ROS_DISTRO", ""))-$(Sys.ARCH).jl")

"""
    find_bindings(env=ENV)

Return the path of the bindings for the sourced ROS environment, or `nothing` if they have not been generated.

The bindings next to the rclc in use come first, then those in `ROS_HOME`.
"""
function find_bindings(env=ENV)
    location = rclc_location(env)
    if !isnothing(location)
        path = prefix_bindings(location.prefix)
        isfile(path) && return path
    end
    path = home_bindings(env)
    return isfile(path) ? path : nothing
end
