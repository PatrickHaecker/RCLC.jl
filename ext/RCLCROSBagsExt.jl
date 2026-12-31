module RCLCROSBagsExt

using RCLC: RCLC, StaticNode, StaticPublisher, StaticSubscription, BagOutput, entities, ready_replay, deliver!, finish!
using ROSBags: Bag, BagWriter, TypedTopic, messages, write!
using ROSMessages: ROSMessages

# The topics of the subscriptions in the order of their declaration, each with the message type of its subscription.
typed_topics(::Tuple{}) = ()
typed_topics(entries::Tuple) = first(entries) isa StaticSubscription ?
    (TypedTopic(first(entries).topic, typeof(first(entries).message)), typed_topics(Base.tail(entries))...) :
    typed_topics(Base.tail(entries))

RCLC.replay!(node::StaticNode, bags::Bag...; kwargs...) = RCLC.replay!(node, collect(Bag, bags); kwargs...)

function RCLC.replay!(node::StaticNode, bags::AbstractVector{Bag}; offsets = zeros(Int64, length(bags)),
        start::Integer = typemin(Int64), stop::Integer = typemax(Int64))
    ready_replay(node)
    topics = typed_topics(values(entities(node)))
    isempty(topics) && throw(ArgumentError("The node has no subscription to replay messages into."))
    allunique(map(topic -> topic.name, topics)) ||
        throw(ArgumentError("Replay delivers each topic to one subscription, but two subscriptions of the node have the same topic."))
    paths = [file.path for bag in bags for file in bag.files]
    stream = messages(bags; topics, offsets, start, stop)
    try
        for m in stream
            node.stopped && break
            deliver!(message -> (ROSMessages.deserialize!(message, m); nothing), node, m.index, m.timestamp; cause = (paths[m.position], m.id))
        end
        node.stopped || finish!(node)
    finally
        close(stream)
    end
    return node
end

function RCLC.observe(output::BagOutput{<:BagWriter}, node::StaticNode, entry::StaticPublisher{M}, ::Symbol) where M
    ROSMessages.serialize!(output.buffer, entry.message)
    time = RCLC.now(node)
    # One call per case, so that the keyword argument has a concrete type, which a trimmed program needs.
    cause = RCLC.cause(node)
    if isnothing(cause)
        write!(output.writer, entry.topic, M, time, output.buffer)
    else
        write!(output.writer, entry.topic, M, time, output.buffer; cause)
    end
    return nothing
end

end
