"""
    RCLC.now(node)::Int64

Return the current time of `node` in nanoseconds since the Unix epoch.

A live node reads the system clock. A replayed node returns the recorded time of the event it processes, so it
measures the recorded intervals however fast the replay runs. Read the time of a node only through this function,
not through `time_ns` or `clock_gettime`, so that the node computes the same under replay as live.
"""
now(::ARclc) = system_time()
now(node::StaticNode) = now(backend(node))
now(::Live) = system_time()
now(replay::ReplayBackend) = replay.clock.now

function system_time()
    timespec = Ref{NTuple{2, Clong}}()
    @ccall clock_gettime(0::Cint #= CLOCK_REALTIME =#, timespec::Ref{NTuple{2, Clong}})::Cint
    seconds, nanoseconds = timespec[]
    return Int64(seconds) * 1_000_000_000 + Int64(nanoseconds)
end

replay_backend(replay::ReplayBackend) = replay
replay_backend(::Live) = throw_argument_error("This node is live. Construct it with Replay() to replay messages into it.")

function ready_replay(node::StaticNode)
    native = resources(node).native
    native.ready && !native.closed || throw_argument_error("This static node is not ready.")
    return replay_backend(backend(node))
end

function after_callback(node::StaticNode)
    state = resources(node)
    state.execution.interrupted && throw_interrupt_exception()
    propagate_failure(error_policy(node), state.failures)
    return nothing
end

# The earliest deadline and the position of its timer among the entities. Ties go to the timer declared first.
earliest_timer(_::Int64, ::Tuple{}, best::Tuple{Int64, Int}, _::Int) = best
function earliest_timer(start::Int64, entries::Tuple, best::Tuple{Int64, Int}, position::Int)
    entry = first(entries)
    if entry isa StaticTimer
        due = start + (entry.fired + 1) * Int64(entry.period)
        due < best[1] && (best = (due, position))
    end
    return earliest_timer(start, Base.tail(entries), best, position + 1)
end

with_entity(_, ::Tuple{}, _::Int) = nothing
with_entity(f::F, entries::Tuple, position::Int) where F =
    position == 1 ? (f(first(entries)); nothing) : with_entity(f, Base.tail(entries), position - 1)

fire!(node::StaticNode, entry::StaticTimer) = (entry.fired += 1; dispatch_callback(node, entry); after_callback(node))
fire!(_::StaticNode, _) = nothing

# Fire the timers due before `limit`, or also at `limit` if `inclusive`, in the order of their deadlines.
function fire_timers!(node::StaticNode, replay::ReplayBackend, limit::Int64, inclusive::Bool)
    clock = replay.clock
    execution = resources(node).execution
    while !execution.stopped
        due, position = earliest_timer(clock.start, values(entities(node)), (typemax(Int64), 0), 1)
        position == 0 && return nothing
        due < limit || inclusive && due == limit || return nothing
        clock.now = due
        with_entity(entry -> fire!(node, entry), values(entities(node)), position)
    end
    return nothing
end

"""
    RCLC.advance!(node, time::Integer) -> node

Fire the timers of the replayed `node` that are due before `time`, then set its current time to `time`.

`time` is in nanoseconds since the Unix epoch. The first call starts the clock: a timer with period `p` is due at
`time + k·p` for `k = 1, 2, …`. Each later `time` must not be earlier than the current time. A timer due exactly at
`time` fires after the messages at `time`, i.e. at the next call of `advance!` or [`RCLC.finish!`](@ref), so a timer
due at `t0 + p` sees a message delivered at `t0 + p`. During a timer callback, the current time is its deadline.
"""
function advance!(node::StaticNode, time::Integer)
    clock = ready_replay(node).clock
    t = Int64(time)
    if clock.started
        t >= clock.now || throw(ArgumentError(lazy"Replay time $t is before the current time $(clock.now)."))
        fire_timers!(node, backend(node), t, false)
    else
        clock.start = t
        clock.started = true
    end
    clock.now = t
    return node
end

"""
    RCLC.finish!(node) -> node

Fire the timers of the replayed `node` that are due at its current time.

Call it after the last message, so that a replay ends at the time of its last message. No timer due later fires.
"""
function finish!(node::StaticNode)
    replay = ready_replay(node)
    replay.clock.started && fire_timers!(node, replay, replay.clock.now, true)
    return node
end

function receive!(fill!::F, node::StaticNode, entry::StaticSubscription) where F
    fill!(entry.message)
    dispatch_callback(node, entry)
    after_callback(node)
    return nothing
end

with_subscription(_, ::Tuple{}, _::Int) = nothing
function with_subscription(f::F, entries::Tuple, index::Int) where F
    entry = first(entries)
    entry isa StaticSubscription || return with_subscription(f, Base.tail(entries), index)
    index == 1 && return (f(entry); nothing)
    return with_subscription(f, Base.tail(entries), index - 1)
end

"""
    RCLC.subscription_topics(node)::Tuple{Vararg{String}}

Return the topics of the subscriptions of `node` in the order of their declaration.

The index of a topic in this tuple selects its subscription in [`RCLC.deliver!`](@ref).
"""
subscription_topics(node::StaticNode) = subscription_topics(values(entities(node)))
subscription_topics(::Tuple{}) = ()
subscription_topics(entries::Tuple) = first(entries) isa StaticSubscription ?
    (first(entries).topic, subscription_topics(Base.tail(entries))...) : subscription_topics(Base.tail(entries))

"""
    RCLC.deliver!(fill!, node, subscription, time::Integer) -> node

Deliver a message received at `time` to a subscription of the replayed `node`.

Fire the timers due before `time` with [`RCLC.advance!`](@ref), call `fill!(message)` to write the message into the
buffer of the subscription, and call the callback of the subscription. `subscription` is `Val(:name)` for the
subscription declared as `name`, or the index of its topic in [`RCLC.subscription_topics`](@ref). The buffer is
initialized with `ROSMessages.init!`, so `fill!` can deserialize into it with `ROSMessages.deserialize!`. After
`stop!(node)`, the clock still advances, but no callback is called.
"""
function deliver!(fill!::F, node::StaticNode, name::Val, time::Integer) where F
    entry = entity(node, name)::StaticSubscription
    advance!(node, time)
    resources(node).execution.stopped || receive!(fill!, node, entry)
    return node
end

function deliver!(fill!::F, node::StaticNode, index::Integer, time::Integer) where F
    1 <= index <= length(subscription_topics(node)) || throw(ArgumentError(lazy"The node has no subscription $index."))
    advance!(node, time)
    resources(node).execution.stopped && return node
    with_subscription(entry -> receive!(fill!, node, entry), values(entities(node)), Int(index))
    return node
end

"""
    replay!(node, bags...; kwargs...) -> node

Replay recorded bags into `node`, which is constructed with [`Replay`](@ref).

`using ROSBags` defines the methods of this function.
"""
function replay! end
