using RCLC

@importrosmsg std_msgs/UInt8 as TrimOctet
function trim_receive! end

@ROSNode TrimNode begin
    @publisher output::TrimOctet
    @subscription input::TrimOctet = trim_receive!
    @timer tick
end

mutable struct TrimState
    sent::Int
    received::Int
end
TrimState() = TrimState(0, 0)
trim_receive!(_::TrimNode, state::TrimState) = (state.received += 1; nothing)
function trim_tick!(node::TrimNode, state::TrimState)
    state.sent += 1
    node.output.data = state.sent % UInt8
    @publish node.output
    state.sent == 1 && error("Expected trim-test callback error")
    return nothing
end

function trim_node(body::B, state::TrimState, topic::String) where B
    TrimNode(body, "rclc_static_trim";
        output = topic, input = @callback(topic(state)),
        tick = @callback(0.01 => trim_tick!(state)))
end

@ROSNode TrimStopNode begin
    @timer tick
end
trim_stop!(_::TrimStopNode) = error("Expected stop policy error")

function trim_replay(state::TrimState)
    published = Ref(0)
    observe(node, _, message) = (published[] += Int(message.data) + Int(RCLC.now(node)); nothing)
    TrimNode("rclc_trim_replay", Replay(observe);
        output = "/rclc_trim_output", input = @callback("/rclc_trim_input"(state)),
        tick = @callback(1e-8 => trim_tick!(state))) do node

        for (k, time) in enumerate(1000:4:1040)
            RCLC.deliver!(message -> (message.data = k % UInt8; nothing), node, 1, time)
        end
        RCLC.finish!(node)
        @assert RCLC.now(node) == 1040
        @assert node.error_count == 1
    end
    return published[]
end

function (@main)(::Vector{String})::Cint
    first, second = TrimState(), TrimState()
    trim_node(first, "/rclc_trim_first") do a
        trim_node(second, "/rclc_trim_second") do b
            @assert typeof(a) === typeof(b)
            @assert a.output !== b.output
            GC.gc()
            deadline = time_ns() + UInt64(5_000_000_000)
            while (first.received < 2 || second.received < 2) && time_ns() < deadline
                spin!(a, 1)
                spin!(b, 1)
            end
            @assert first.received >= 2 && second.received >= 2
            @assert a.error_count == b.error_count == 1
            @assert a.last_error.exception isa ErrorException
            @assert !isempty(a.last_error.backtrace)
        end
        @assert a.ready
    end
    caught = false
    try
        TrimStopNode("rclc_trim_stop"; tick = @callback(0.001 => trim_stop!()), error_policy = StopAndPropagate()) do node
            spin!(node)
        end
    catch exception
        exception isa ErrorException || rethrow()
        caught = true
    end
    @assert caught
    replayed = TrimState()
    @assert trim_replay(replayed) == (1 + 1010) + (2 + 1020) + (3 + 1030) + (4 + 1040)
    @assert replayed.received == 11 && replayed.sent == 4
    @ccall puts("Static RCLC trim test passed: real publisher/subscription/timer callbacks, same-type instances, GC, continue/stop, replay, and cleanup"::Cstring)::Cint
    @ccall printf("Peak RSS bytes: %lu\n"::Cstring; Sys.maxrss()::Culong)::Cint
    return 0
end
