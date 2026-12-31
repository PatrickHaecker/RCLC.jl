module ReplayBagTests

using RCLC
using ROSBags
using ROSMessages: ROSMessages
using Test

@importrosmsg std_msgs/UInt8 as BagOctet
function bag_first! end
function bag_second! end
function bag_tick! end

@ROSNode BagNode begin
    @publisher output::BagOctet
    @subscription first::BagOctet = bag_first!
    @subscription second::BagOctet = bag_second!
    @timer tick = bag_tick!
end

const Event = Tuple{Symbol, Int64, UInt8, Union{Nothing, Tuple{String, Int64}}}
mutable struct BagState
    log::Vector{Event}
    ticks::Int
end
BagState() = BagState(Event[], 0)

function echo!(node::BagNode, data::UInt8)
    node.output.data = data
    @publish node.output
    return nothing
end
cause(node::BagNode) = backend_is_replay(node) ? RCLC.cause(node) : nothing
backend_is_replay(node::BagNode) = !(RCLC.backend(node) isa RCLC.Live)
bag_first!(node::BagNode, state::BagState) = (push!(state.log, (:first, RCLC.now(node), node.first.data, cause(node))); echo!(node, node.first.data))
bag_second!(node::BagNode, state::BagState) = (push!(state.log, (:second, RCLC.now(node), node.second.data, cause(node))); nothing)
function bag_tick!(node::BagNode, state::BagState)
    state.ticks += 1
    push!(state.log, (:tick, RCLC.now(node), UInt8(state.ticks), cause(node)))
    echo!(node, UInt8(100 + state.ticks))
    return nothing
end

# Callbacks that only count, for measuring the allocations of replay itself.
mutable struct Count
    n::Int
end
bag_first!(node::BagNode, count::Count) = (count.n += 1; echo!(node, node.first.data))
bag_second!(::BagNode, count::Count) = (count.n += 1; nothing)
bag_tick!(node::BagNode, count::Count) = (count.n += 1; echo!(node, 0x00))

const FIRST, SECOND, OUTPUT = "/rclc_bag_first", "/rclc_bag_second", "/rclc_bag_output"
bag_node(body::B, state, backend; period = 0.01, first = FIRST) where B = BagNode(body, "replay_bag_test", backend;
    output = OUTPUT, first = @callback(first(state)), second = @callback(SECOND(state)), tick = @callback(period(state)))

const T0 = 1_700_000_000_000_000_000
ms(t) = T0 + 1_000_000 * t

function write_bag(path, rows)
    buffer = ROSMessages.SerializedMessage()
    try
        BagWriter(path) do writer
            for (topic, time, value) in rows
                ROSMessages.serialize!(buffer, BagOctet(data = UInt8(value)))
                write!(writer, topic, BagOctet, time, buffer)
            end
        end
    finally
        ROSMessages.fini!(buffer)
    end
    return Bag(path)
end

function replayed(bags...; kwargs...)
    state = BagState()
    bag_node(node -> replay!(node, bags...; kwargs...), state, Replay())
    return state.log
end
withoutcause(log) = [event[1:3] for event in log]

mktempdir() do directory
    a = write_bag(joinpath(directory, "a"), [(FIRST, ms(t), t) for t in (0, 4, 8, 12, 25, 30)])
    b = write_bag(joinpath(directory, "b"), [(SECOND, ms(t), t) for t in (4, 10, 20, 31)])
    apath, bpath = only(a.files).path, only(b.files).path
    merged = BagWriter(joinpath(directory, "merged"), a, b) do writer
        foreach(m -> write!(writer, m), messages(a, b))
    end
    merged = Bag(joinpath(directory, "merged"))

    @testset "Replay of bags" begin
        log = replayed(a, b)
        # At 4 ms the bag named first goes first. A timer due at the time of a message fires after it.
        @test withoutcause(log) == [(:first, ms(0), 0x00), (:first, ms(4), 0x04), (:second, ms(4), 0x04),
            (:first, ms(8), 0x08), (:second, ms(10), 0x0a), (:tick, ms(10), 0x01), (:first, ms(12), 0x0c),
            (:second, ms(20), 0x14), (:tick, ms(20), 0x02), (:first, ms(25), 0x19), (:first, ms(30), 0x1e),
            (:tick, ms(30), 0x03), (:second, ms(31), 0x1f)]
        @test log[2][4] == (apath, 2) && log[3][4] == (bpath, 1) && log[6][4] == ("tick", 1)
        # A split recording replays like a bag merged from it.
        @test withoutcause(replayed(merged)) == withoutcause(log)
        @test replayed(a, b) == log
        @test replayed([a, b]) == log
    end

    @testset "Replay offsets and window" begin
        shifted = withoutcause(replayed(a, b; offsets = (0, 1_000_000)))
        @test (:second, ms(5), 0x04) in shifted && (:second, ms(32), 0x1f) in shifted
        window = withoutcause(replayed(a, b; start = ms(8), stop = ms(25)))
        @test filter(e -> e[1] !== :tick, window) == [(:first, ms(8), 0x08), (:second, ms(10), 0x0a), (:first, ms(12), 0x0c), (:second, ms(20), 0x14)]
    end

    @testset "Replay output bag" begin
        state = BagState()
        out = joinpath(directory, "out")
        BagWriter(out) do writer
            bag_node(node -> replay!(node, a, b), state, Replay(RCLC.BagOutput(writer)))
        end
        output = Bag(out)
        rows = [(m.topic, m.timestamp, unsafe_load(m.data, 5)) for m in messages(output)]
        echoed = [(OUTPUT, e[2], e[1] === :tick ? 0x64 + e[3] : e[3]) for e in state.log if e[1] !== :second]
        @test rows == echoed
        @test [(c.source, c.source_id) for c in causes(output)] == [e[4] for e in state.log if e[1] !== :second]
        @test only(topics(output)).type == "std_msgs/msg/UInt8"
    end

    @testset "Replay allocates nothing per message" begin
        rows(n) = [(FIRST, ms(t), t % 256) for t in 0:n-1]
        many, few = write_bag(joinpath(directory, "many"), rows(1000)), write_bag(joinpath(directory, "few"), rows(100))
        allocations(bag) = bag_node(node -> @allocated(replay!(node, bag)), Count(0), Replay())
        allocations(few)
        @test allocations(many) - allocations(few) < 900
    end

    @testset "Replay rejections" begin
        @test_throws ArgumentError bag_node(node -> replay!(node, a), BagState(), Replay(); first = SECOND)
        @test_throws ArgumentError bag_node(node -> replay!(node, a), BagState(), RCLC.Live(); period = 1.0)
        wrong = BagWriter(joinpath(directory, "wrong")) do writer
            write!(writer, FIRST, "std_msgs/msg/Int8", ms(0), UInt8[0, 1, 0, 0, 7])
        end
        @test_throws ROSBags.BagError replayed(Bag(joinpath(directory, "wrong")))
        stopped = BagState()
        bag_node(stopped, Replay()) do node
            RCLC.deliver!(identity, node, 1, ms(0))
            stop!(node)
            replay!(node, a, b)
        end
        @test length(stopped.log) == 1
    end

    # Replay delivers the messages that `ros2 bag play` publishes, per topic in the same order.
    @testset "Replay compared with ros2 bag play" begin
        if isnothing(Sys.which("ros2"))
            @test_skip "no ros2"
        else
            live = BagState()
            bag_node(live, RCLC.Live(); period = 100.0) do node
                command = `ros2 bag play --disable-keyboard-controls --delay 1 $(joinpath(directory, "merged"))`
                player = run(pipeline(command; stdout = devnull, stderr = devnull); wait = false)
                try
                    deadline = time() + 30
                    while length(live.log) < 10 && time() < deadline
                        spin!(node, 1)
                    end
                finally
                    kill(player)
                end
            end
            pertopic(log, topic) = [e[3] for e in log if e[1] === topic]
            @test pertopic(live.log, :first) == pertopic(replayed(merged), :first)
            @test pertopic(live.log, :second) == pertopic(replayed(merged), :second)
        end
    end
end

end
