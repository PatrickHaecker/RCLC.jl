# This callback is called when the next message has been requested by `ros2 bag play`. It stops the simulation when, e.g., the file has finished playing.
playbag_callback(rclc::ARclc) = (rclc.playbag.response.success || stop!(rclc); return nothing)

# Pick a ROS 2 domain not currently used by a Fast DDS participant on this host. A participant keeps its shared-memory discovery port `port = 7400 + 250 * domain_id` alive through two files under `/dev/shm`: the segment `fastrtps_port<port>` and the semaphore `sem.fastrtps_port<port>_mutex`. A cleanly closed participant removes both, but one that terminated abnormally can leave only the semaphore behind (the segment gone, the mutex leaked). Reopening such a half-cleaned port makes Fast DDS fail with `std::bad_alloc` in `open_port_internal`, so a domain is treated as occupied when *either* file is present. The domains are scanned from a random start, which keeps concurrently starting instances from contending for the same domain, and the first free one is returned without checking the rest. The `1:232` range is the largest whose derived port stays below the 65535 cap Fast DDS enforces. The domain ID is only likely free, as no atomic check is done.
function likely_unused_ros_domain_id()
    start = rand(1:232)
    for offset in 0:231
        domain = mod1(start + offset, 232)
        segment = "fastrtps_port$(7400 + 250 * domain)"
        any(ispath, "/dev/shm/" .* (segment, "sem.$(segment)_mutex")) || return string(domain)
    end
    "No free Fast DDS shared-memory ROS domain in 1:232." |> error
end

"""
    run_when_playbag_ready(f, rclc::ARclc, file)

Open the playbag and run the provided function `f` with `rclc` as its argument when the
playbag is ready to play the bag file `file`. The playbag is closed when the file has
finished playing.
"""
function run_when_playbag_ready(f, rclc::ARclc, file::AbstractString)
    isempty(rclc.subscription_specs) && "No subscriptions defined in `rclc` object." |> ArgumentError |> throw
    isfile(file) || lazy"ROS2 bag file $file not found." |> ArgumentError |> throw

    # Restrict Fast DDS to its shared-memory transport for this same-host node and player. This removes the UDP sockets whose buffering and ephemeral-port contention cause spurious take failures under load, and it needs no UDP ports at all. Both the node and the inherited-environment `ros2 bag play` process read `FASTDDS_BUILTIN_TRANSPORTS`. SHM is mandatory here rather than a default, so an externally provided value is overridden: the domain selection below detects in-use domains through the shared-memory discovery segments, so any other transport would both reintroduce the port contention and leave that detection blind.
    ENV["FASTDDS_BUILTIN_TRANSPORTS"] = "SHM"

    # Isolate this bag player and its RCLC node in their own ROS 2 domain so that concurrently running instances do not discover each other's DDS participants and cross-talk on the shared topics. The node (initialized by `prepare!` below) and the inherited-environment `ros2 bag play` process both read `ROS_DOMAIN_ID`, so setting it here moves the whole pair to one domain. An externally provided value is respected, letting a caller pin distinct domains deterministically; otherwise an unused domain is chosen.
    get!(likely_unused_ros_domain_id, ENV, "ROS_DOMAIN_ID")

    # Create the playbag command playing only the relevant topics for performance reasons and start in a stopped state.
    topic_names = (s.topic_name for s in rclc.subscription_specs)
    cmd = `ros2 bag play --start-paused --topics $topic_names -- $file`

    # We need to wait with the first `request` until the playbag is ready. Otherwise we'd get an `rclc.playbag.response.success == false` in the callback. The playbag is ready after it has printed eight lines to its stderr. That's why, we create a pipe to read its stderr.
    ros_stderr = Pipe()

    # To debug, use `ps = run(cmd, stdin, stdout, stderr; wait=false)` instead (although it will block).
    ps = run(cmd, devnull, devnull, ros_stderr, wait=false)

    try
        # Initialize the Rclc object immediately after starting the `ros2 bag play` process to do it in parallel to the playbag process getting ready and thus reducing overall latency.
        prepare!(rclc)
        rclc.playing = true

        # Read 8 lines and discard them. This effectively waits until 8 lines are printed. Let's hope, that `ros2 bag play`'s output is stable across storage implementations and versions.
        for _ in 1:8
            copyline(devnull, ros_stderr)
        end
        # Close the pipe to prevent further output from the process each cycle, which would significantly slow down the simulation and block it when the pipe's buffer is full.
        close(ros_stderr)

        process_exited(ps) && lazy"The ros2 bag play process $cmd exited before we could start spinning." |> error

        # The `getproperty` method was defined during the `@spin!` call above. However, since the world age hasn't increased, it cannot be used in `f`, which can be quite surprising. Therefore, we use `invokelatest` here to avoid this issue in the following code.
        invokelatest(f, rclc)
    finally
        kill(ps)
    end
end

function spin!(rclc::ARclc, file::AbstractString)
    # When the playbag is ready, we request the next message. This triggers two callbacks:
    # - The playbag's callback stops the simulation if the request was unsuccessful.
    # - The subscription's callback does its regular processing. When the processing is done, it requests the next message and returns control to the ROS client library.
    run_when_playbag_ready(rclc, file) do rclc
        # Request the first message to get everything going.
        request(rclc.playbag)

        # Keep one additional request "in the air" to reduce round-trip latency. With this there is an overhead of around 20 µs per iteration of an empty Julia callback on a 2023 notebook. Without this we get around 30 µs. More requests in the queue do not bring additional benefits.
        request(rclc.playbag)

        # Process all messages.
        while !rclc.stopped
            @spin!(rclc, 1)
        end
    end
end

"""
    @spin!(rclc, file::Union{String, Symbol, Expr}))

Plays the provided ROS2 bag file with a `ros2 bag play` process and controls it to spin the RCLC object as fast as the callbacks can process the messages.
"""
macro spin!(rclc::Union{Symbol, Expr}, file::Union{String, Symbol, Expr})
    # We need to define the additional client at parse time. Everything else is done at runtime in the `spin!` function.
    quote
        @addclient!($rclc, "playbag", "rosbag2_interfaces", "PlayNext", "/rosbag2_player/play_next", $playbag_callback)
        $spin!($rclc, $file)
    end |> esc
end
"""
    @spin_ready!(rclc, file::Union{String, Symbol, Expr}))

Fake a @spin_ready! macro for simplicity of use with a @spin! macro. Static tests should not be done on this macro, as users of this macro should not be checked in.
"""
macro spin_ready!(rclc::Union{Symbol, Expr}, file::Union{String, Symbol, Expr})
    # We need to define the additional client at parse time. Everything else is done at runtime in the `spin!` function.
    quote
        @addclient!($rclc, "playbag", "rosbag2_interfaces", "PlayNext", "/rosbag2_player/play_next", $playbag_callback)
        $spin!($rclc, $file)
    end |> esc
end