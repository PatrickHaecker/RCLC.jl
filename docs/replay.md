# Replay — design

**Status:** implemented and documented in the [README](../README.md#replay). This document keeps the reasons for the design.

Replay drives a node of the [static interface](../README.md#static-interface) from recorded ROS 2 bags in the same process, without an `rcl` context, a DDS participant or a `ros2 bag play` subprocess. Reading the bags is the job of [ROSBags.jl](https://github.com/PatrickHaecker/ROSBags.jl), which RCLC.jl takes as a weak dependency.

The playback of the [dynamic interface](../README.md#simulation) through `ros2 bag play` stays until replay delivers the same messages (see [Tests](#tests)).

## Why

`ros2 bag play` publishes a recording over DDS. The node receives it like live data, which has three limits:

- **One bag.** A recording split into several bags, e.g. one per recorder, has to be merged into one file before it can be played.
- **One consumer.** Deterministic playback needs a `play_next` service call per message, issued from the subscription callback. A second node in another process races the first for that step and misses messages.
- **Wall-clock time.** A node that measures intervals with the system clock sees them shrink when the bag plays faster than it was recorded. Its timers fire in wall-clock time, so their order relative to the messages is not the recorded one (see [Simulation Accuracy](../README.md#simulation-accuracy)).

Replay removes all three. ROSBags.jl merges the bags, a single loop delivers the messages and fires the timers, and the node reads the recorded time.

## Structure

- **A replay backend in RCLC.jl.** It is part of the node's type, so publishing and reading the clock dispatch statically. A replayed node therefore stays trimmable like a live one. The backend initializes no `rcl` context and joins no DDS domain. It does not depend on ROSBags.jl, so its tests feed it messages listed in memory.
- **`RCLCROSBagsExt`**, a package extension, defines `replay!` by feeding the merged stream of ROSBags.jl into the backend.
- A node that runs live does not load ROSBags.jl.

## The node

- **The same callbacks.** A message reaches a subscription through the callback the subscription was configured with. The callback reads the message from the same `node.input` as live. The callback and everything it calls run the same code under replay as live, so a node is tested as it is deployed.
- **The same configuration.** A replayed node is configured like a live one, with the same topics, periods and callback arguments. The topic of a subscription selects the bag topic it receives.
- **Deserialization into the subscription.** A payload is deserialized with `ROSMessages.deserialize!` into the message of its subscription, while ROSBags.jl's cursor is still on its row. The message type of each subscription is fixed by its `@ROSNode` declaration, so the topic of a row selects the subscription and its message type through static dispatch. Nothing is copied or allocated per message.
- **Error policies.** `ContinueOnError` and `StopAndPropagate` apply as live. `stop!(node)` ends the replay after the current callback.
- **Clients** are rejected by replay with an error until a use case defines what their requests receive.

## Time

- **A virtual clock.** During replay, a node's current time is the timestamp of the event being processed, not the wall clock. RCLC.jl gets a function returning the current time of a node: live it is the system time, in replay the recorded time. A node reads its current time only through this function, never through `time_ns` or `clock_gettime`, so that it measures the same intervals under replay as live. A message's `messages.timestamp` in the bag, the time the recorder received it, is its time. Header stamps inside the payload are data and pass through unchanged.
- **Order of events.** Events are ordered by the key `(time, kind, position)`. At equal times messages go before timers, so a timer due at a time sees every message received at that time. A watchdog therefore counts a message received exactly at its deadline as on time. Messages with equal times are ordered by ROSBags.jl's merge key, i.e. by the position of their bag in the call and then by their row id. Timers with equal deadlines are ordered by their declaration in `@ROSNode`.
- **Timer deadlines.** A timer with period `p` is due at `t0 + k·p` for `k = 1, 2, …`, in integer nanoseconds, where `t0` is the time of the first message delivered, so deadlines do not drift. Every period fires, also during a gap in the recording, as it would live. No timer due after the last message fires. The phase of the timers in the recorded run is not in the bag and is not reconstructed.
- **No pacing.** Replay runs as fast as the callbacks return. Playing at the recorded speed is what `ros2 bag play` is for.

## Published messages

- **Observation.** What a node publishes is handed to the function given to `Replay`, as `published(node, name, message)`, instead of being sent over DDS. The function reads the time of the publication with `RCLC.now(node)` and its cause with `RCLC.cause(node)`. The function is part of the node's type, so the call dispatches statically. The message is the publisher's own `node.output`, which every publish sends by reference. The observer therefore receives it under the rule that holds for every subscription callback: the message is valid during the call, and an observer that keeps it copies it. `@publish node.output` therefore calls `publish(node, Val(:output))`, which reaches the node's backend.
- **Output bags.** `RCLC.BagOutput(writer)`, whose writing method the extension defines, writes the published messages into a derived bag through ROSBags.jl, serialized with `ROSMessages.serialize!`. The timestamp of a row is the time of the event whose callback published it. Its cause is the input bag file and row id, or the name of the timer and the number of its deadline. Such a bag replays as the input of a later stage, which then runs without the node that produced it.

## Several recordings

Each call to `replay!` drives one node through one recording and runs single-threaded. Independent recordings replay in parallel on separate threads, each with its own node instance, as the static interface allows several instances of one node type without a global registry. Delivering the output of one node to the subscriptions of another node in the same replay is not part of this design.

## Interface

The interface is documented in the [README](../README.md#replay).

```julia
using RCLC, ROSBags

BagWriter("output") do writer
    CounterNode("counter", Replay(RCLC.BagOutput(writer));
            output = "/count",
            input = @callback("/counter"(state)),
            tick = @callback(period => on_tick!(state))) do node

        replay!(node, Bag("recording/gnss"), Bag("recording/main"); offsets = (0, 250_000))
    end
end
```

`replay!` feeds the merged stream of ROSBags.jl to `RCLC.deliver!`, selecting the subscription by the index of the row's topic in `RCLC.subscription_topics(node)`. It ends with `RCLC.finish!`. Each topic goes to one subscription, so `replay!` rejects a node with two subscriptions of the same topic.

## Tests

- The callbacks of a replayed node are called in the order of the key above, including ties between messages and timers, gaps longer than a timer period and the end of the recording. These tests feed events from memory and need no ROS installation.
- The sequence of `(topic, timestamp, payload)` that replay delivers equals the sequence that a subscriber receives from `ros2 bag play` for the same recording. Where the two disagree, replay is wrong until shown otherwise.
- A recording split across bags replays identically to a derived bag merged from it.
- Replaying the same bags twice gives the same callback sequence. Independent replays on several threads give the same sequences as one after another.
- Replay allocates nothing per message.
- A replayed node builds with `juliac --trim=safe`.
- A consumer's output under replay is compared with a live run only under `ros2 bag play --rate 1`, within a tolerance. The virtual clock deliberately differs from a wall clock, which faster playback compresses.
