module ReplayTests

using RCLC
using Test

@importrosmsg std_msgs/UInt8 as ReplayOctet
function first! end
function second! end
function slow! end
function fast! end

@ROSNode ReplayNode begin
    @publisher output::ReplayOctet
    @subscription first::ReplayOctet = first!
    @subscription second::ReplayOctet = second!
    @timer slow = slow!
    @timer fast = fast!
end

const Log = Vector{Tuple{Symbol, Int64, UInt8}}
first!(node::ReplayNode, log::Log) = (push!(log, (:first, RCLC.now(node), node.first.data)); nothing)
second!(node::ReplayNode, log::Log) = (push!(log, (:second, RCLC.now(node), node.second.data)); nothing)
slow!(node::ReplayNode, log::Log) = (push!(log, (:slow, RCLC.now(node), node.second.data)); nothing)
function fast!(node::ReplayNode, log::Log)
    push!(log, (:fast, RCLC.now(node), node.second.data))
    node.output.data = length(log) % UInt8
    @publish node.output
    return nothing
end

# Periods of 20 ns and 10 ns keep the deadlines exact.
function replay_node(body::B, log::Log, backend::Replay; policy=ContinueOnError()) where B
    slow, fast = 2e-8, 1e-8
    ReplayNode(body, "replay_test", backend;
        output = "/output", first = @callback("/first"(log)), second = @callback("/second"(log)),
        slow = @callback(slow(log)), fast = @callback(fast(log)), error_policy = policy)
end

set(value) = message -> (message.data = UInt8(value); nothing)

@testset "Replay order" begin
    log = Log()
    published = Tuple{Symbol, UInt8, Int64, Union{Nothing, Tuple{String, Int64}}}[]
    observe(node, name, message) = (push!(published, (name, message.data, RCLC.now(node), RCLC.cause(node))); nothing)
    replay_node(log, Replay(observe)) do node
        @test node.ready
        @test RCLC.resources(node).native.support == C_NULL
        @test RCLC.subscription_topics(node) == ("/first", "/second")
        RCLC.deliver!(set(1), node, Val(:first), 1000)
        @test isnothing(RCLC.cause(node))
        # The fast timer is due at 1010, after the message at 1010.
        RCLC.deliver!(set(2), node, Val(:second), 1010)
        # The gap until 1035 fires every deadline, slow before fast at 1020 by declaration.
        RCLC.deliver!(set(3), node, 1, 1035)
        RCLC.deliver!(set(4), node, 2, 1040; cause = ("bag", Int64(9)))
        @test RCLC.cause(node) == ("bag", 9)
        @test RCLC.now(node) == 1040
        @test RCLC.steady(node) == 1040
        RCLC.finish!(node)
        @test RCLC.now(node) == 1040
        @test RCLC.cause(node) == ("fast", 4)
    end
    @test log == [(:first, 1000, 0x01), (:second, 1010, 0x02), (:fast, 1010, 0x02), (:slow, 1020, 0x02),
        (:fast, 1020, 0x02), (:fast, 1030, 0x02), (:first, 1035, 0x03), (:second, 1040, 0x04),
        (:slow, 1040, 0x04), (:fast, 1040, 0x04)]
    @test published == [(:output, 0x03, 1010, ("fast", 1)), (:output, 0x05, 1020, ("fast", 2)),
        (:output, 0x06, 1030, ("fast", 3)), (:output, 0x0a, 1040, ("fast", 4))]
end

@testset "Replay control" begin
    log = Log()
    replay_node(log, Replay()) do node
        @test_throws ArgumentError spin!(node, 1)
        @test_throws ArgumentError RCLC.deliver!(set(1), node, 3, 1000)
        @test isempty(log) && RCLC.now(node) == 0
        RCLC.deliver!(set(1), node, Val(:first), 1000)
        @test_throws ArgumentError RCLC.advance!(node, 999)
        stop!(node)
        RCLC.deliver!(set(2), node, Val(:second), 1100)
        RCLC.finish!(node)
        @test RCLC.now(node) == 1100
        @test node.callback_calls == 1
    end
    @test log == [(:first, 1000, 0x01)]

    failing = Replay((_, _, _) -> error("Expected observer failure"))
    @test_throws ErrorException replay_node(Log(), failing; policy=StopAndPropagate()) do node
        RCLC.deliver!(set(1), node, Val(:first), 1000)
        RCLC.advance!(node, 1011)
    end
    replay_node(Log(), failing) do node
        RCLC.deliver!(set(1), node, Val(:first), 1000)
        RCLC.advance!(node, 1030)
        @test node.error_count == 2
        @test node.last_error.callback === :fast
    end
end

@ROSNode ReplayClientNode begin
    @client trigger::std_srvs/Trigger
end

@ROSNode LiveTimerNode begin
    @timer tick
end

@testset "Replay rejections" begin
    @test_throws ArgumentError ReplayClientNode(_ -> nothing, "replay_client", Replay(); trigger = @callback("/trigger" => identity()))
    LiveTimerNode("replay_live"; tick = @callback(1.0 => (_ -> nothing)())) do node
        @test_throws ArgumentError RCLC.advance!(node, 0)
        @test abs(RCLC.now(node) - round(Int64, time() * 1e9)) < 1_000_000_000
        before = Int64(time_ns())
        @test before <= RCLC.steady(node) <= Int64(time_ns())
    end
end

@testset "Replay allocations" begin
    replay_node(sizehint!(Log(), 16), Replay()) do node
        fill! = set(7)
        RCLC.deliver!(fill!, node, Val(:first), 0)
        RCLC.deliver!(fill!, node, 1, 1)
        @test @allocated(RCLC.deliver!(fill!, node, 1, 2)) == 0
        @test @allocated(RCLC.deliver!(fill!, node, Val(:second), 3)) == 0
    end
end

@testset "Independent replays" begin
    function replay_all(log)
        replay_node(log, Replay()) do node
            for (k, t) in enumerate(1000:7:1300)
                RCLC.deliver!(set(k), node, isodd(k) ? 1 : 2, t)
            end
            RCLC.finish!(node)
        end
        return log
    end
    expected = replay_all(Log())
    @test fetch.([Threads.@spawn(replay_all(Log())) for _ in 1:4]) == fill(expected, 4)
end

end
