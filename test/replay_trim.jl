using RCLC
using ROSBags
using ROSMessages: ROSMessages

@importrosmsg std_msgs/UInt8 as TrimByte
function trim_input! end

@ROSNode TrimReplayNode begin
    @publisher output::TrimByte
    @subscription input::TrimByte = trim_input!
    @timer tick
end

mutable struct TrimTotals
    sum::Int
    ticks::Int
end
function trim_input!(node::TrimReplayNode, totals::TrimTotals)
    totals.sum += node.input.data
    node.output.data = node.input.data
    @publish node.output
    return nothing
end
trim_tick!(_::TrimReplayNode, totals::TrimTotals) = (totals.ticks += 1; nothing)

function write_input(path::String)
    buffer = ROSMessages.SerializedMessage()
    BagWriter(path) do writer
        for k in 1:100
            ROSMessages.serialize!(buffer, TrimByte(data = k % UInt8))
            write!(writer, "/trim_input", TrimByte, 1_000_000 * k, buffer)
        end
    end
    ROSMessages.fini!(buffer)
    return nothing
end

function (@main)(::Vector{String})::Cint
    directory = mktempdir()
    input, output = joinpath(directory, "input"), joinpath(directory, "output")
    write_input(input)
    totals = TrimTotals(0, 0)
    BagWriter(output) do writer
        TrimReplayNode("rclc_trim_bag_replay", Replay(RCLC.BagOutput(writer));
                output = "/trim_output", input = @callback("/trim_input"(totals)),
                tick = @callback(0.01 => trim_tick!(totals))) do node
            replay!(node, Bag(input))
        end
    end
    count = 0
    for m in messages(Bag(output))
        count += 1
        @assert unsafe_load(m.data, 5) == count % UInt8
    end
    # The first message at 1 ms starts the timer, whose deadlines 11 ms to 91 ms lie before the last message at 100 ms.
    @assert totals.sum == 5050 && totals.ticks == 9 && count == 100
    rm(directory; recursive = true)
    @ccall puts("Replay trim test passed: bag replay into a static node with its output written to a bag"::Cstring)::Cint
    return 0
end
