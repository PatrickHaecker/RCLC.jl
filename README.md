# RCLC.jl

*Interface to the ROS 2 rclc library*

**RCLC.jl** enables a simple to use Julia ROS 2 client with low overhead and a small dependency.

## Prerequisites
To use this package you need a ROS 2 installation with the [C library `rclc`](https://github.com/ros2/rclc) installed (in a Debian-based environment, e.g., by installing the package ros-ROSDISTRO-rclc with the suitable ROS 2 distribution), a Julia process with the sourced ROS 2 work directory.

Use `ros-humble-rclc` on Ubuntu 22.04/Humble or `ros-jazzy-rclc` on Ubuntu 24.04/Jazzy, provided by the ROS apt repository. Each package includes the headers, shared library, and CMake configuration. A ROS package manifest that depends on rclc declares it for rosdep, so no rclc source checkout or separate development package is needed.

For an existing source-based installation, move the rclc checkout outside the ROS workspace and rebuild the install space before regenerating bindings. Otherwise, the source package or its previously installed library can override the apt package.

### Generate native bindings

After sourcing ROS, run from the package root:

```shell
julia --startup-file=no --project=gen -e 'using Pkg; Pkg.instantiate(); include(joinpath(dirname(Base.active_project()), "generate.jl"))'
```

The generator requires Julia 1.11 or later and a C compiler (`cc`, or the executable named by `CC`). It uses the installed ROS headers and the compiler's system include directories. The isolated generator environment contains Clang.jl. RCLC's runtime environment contains neither Clang nor CEnum.

The generated private `CBindings` module belongs to the rclc it is generated from. It is written to `share/RCLC.jl/bindings.jl` in the first prefix of `AMENT_PREFIX_PATH` holding rclc. If that prefix is not writable, as for an apt installation, it is written to `RCLC.jl/bindings-<distro>-<arch>.jl` in `ROS_HOME` (default `~/.ros`). RCLC loads the bindings from the same places in the same order, so an overlay workspace with its own rclc gets its own bindings. Regenerate them and restart Julia after switching ROS distributions or changing native headers. Loading bindings generated for a different sourced distribution or CPU architecture fails explicitly, as does loading an RCLC precompiled with other bindings than those of the sourced ROS environment.

`generate.jl` takes an optional output path as its only argument, which RCLC does not search. Next to the output, it writes a Makefile-style dependency file (`bindings.jl.d`) listing the included headers, so a build system can regenerate the bindings when a header changes.

The native allocation and initialization path has a standalone trim smoke test in `test/trim.jl`. Compile it with JuliaC's `--trim=safe --experimental`, using the RCLC project as the application environment. It does not cover the separate runtime message-generation and callback-accessor paths.

To enable the package you need to write:

```julia
using RCLC
```

## Static interface

Declare the node's entities and message types at module scope. Callback functions may be forward-declared before the node and have their methods defined afterward:

```julia
using RCLC
@importrosmsg std_msgs/UInt8 as CountMessage

function receive_count! end

@ROSNode CounterNode begin
    @publisher output::CountMessage
    @subscription input::CountMessage = receive_count!
    @timer tick
end

mutable struct CounterState
    ticks::Int
    last::UInt8
end

function receive_count!(node::CounterNode, state::CounterState)
    state.last = node.input.data
    return nothing
end

function on_tick!(node::CounterNode, state::CounterState)
    state.ticks += 1
    node.output.data = state.ticks % UInt8
    @publish node.output
    state.ticks == 10 && stop!(node)
    return nothing
end

function run_counter(topic::String, period::Real)
    state = CounterState(0, 0x00)
    return CounterNode("counter";
            output = topic,
            input = @callback(topic(state)),
            tick = @callback(period => on_tick!(state))) do node

        spin!(node)
        return state
    end
end

run_counter("/counter", 0.1)
```

The constructor is evaluated in the calling function, not in global scope. Topics, periods, callback arguments, node names, and namespaces are runtime values. Arguments retain their concrete tuple types, and callback function values retain their concrete callable types. No types or accessors are defined during initialization or spinning. The scoped constructor calls `close` after normal completion, a body exception, or a partial initialization failure.

### Callback configuration

`@callback topic(state, network)` binds arguments to the function named in the declaration. It is equivalent to:

```julia
(value=topic, args=(state, network))
```

If the function was omitted from the declaration, supply it explicitly:

```julia
@callback topic => receive_count!(state)
# Equivalent value:
(value=topic, callback=receive_count!, args=(state,))
```

Do not provide the function in both places. The eventual call prepends the node: `receive_count!(node, state)`. Callbacks must return `nothing`.

For zero additional arguments, use `@callback topic()`. Use parentheses around a macro invocation inside constructor keyword arguments, as in the complete example. Literal string topics can also be used: `@callback "/counter"(state)`. For an implicit timer callback, bind the period to a variable and use `@callback period(state)`. `0.1(state)` is Julia multiplication, not callback syntax. The explicit `@callback 0.1 => on_tick!(state)` form accepts a literal period.

Named functions, callable structs, and closures can be configured locally. Their concrete types must be visible to the AOT compiler; runtime `eval` and discovery of new callback types are not supported by the static interface. Mutating a captured state object does not require `Core.Box`. Reassigning a captured local binding can introduce boxing, as with ordinary Julia closures.

For example, omit the declaration-time function and supply a locally constructed callable:

```julia
@ROSNode ConfigurableNode begin
    @subscription input::CountMessage
end

function receive_one(topic::String)
    state = CounterState(0, 0x00)
    callback = (node, state) -> (state.last = node.input.data; nothing)
    return ConfigurableNode("configured";
            input = @callback(topic => callback(state))) do node
        spin!(node, 1)
        return state
    end
end
```

The expanded named-tuple forms are also accepted directly by the constructor; `@callback` is syntax, not a required configuration object.

### Entity declarations

- `@publisher output::Message`: configure with a topic string, access the message as `node.output`, and send it with `@publish node.output`.
- `@subscription input::package/Message = callback!`: configure with `@callback`, and access the received message as `node.input`.
- `@timer tick = callback!`: configure with `@callback`; periods are positive, finite seconds and are rounded to integer nanoseconds.
- `@client trigger::std_srvs/Trigger = callback!`: configure with a service name through `@callback`. Fill `node.trigger.request`, call `request(node.trigger)`, and read `node.trigger.response` in the callback.

Any receiving declaration may omit its function and receive it at configuration time. Message declarations can use a bound Julia type, or import with `package/Message`. A client can also use `(Request, Response)` as its type. Use `@importrosmsg ... as Alias` before the declaration when a ROS name conflicts with a Julia name, as `std_msgs/UInt8` does.

The entity set is fixed and must be configured exactly once. Configuration order does not affect the node's type. The same declaration can create several independent instances with different topic names and argument values. For example, two nested `CounterNode(...) do node ... end` scopes own separate messages, resources, callback contexts, and lifetimes. No global instance registry is used. The scopes must remain alive while their executors are in use. As with librclc, do not concurrently operate on one executor from multiple tasks.

Internally, each instance groups its native handles and initialization flags, execution control, and failure records in separate concrete state objects. The public properties remain flat: `node.ready`, `node.stopped`, `node.callback_calls`, `node.error_count`, `node.cleanup_error`, and `node.last_error`.

`ROSString` and `Sequence` do not own their backing memory. Keep Julia buffers assigned to outgoing messages alive through publication or request submission, using node arguments or `GC.@preserve`. RCLC retains a separate owner for the C-initialized outgoing defaults so cleanup does not free borrowed Julia buffers. Replace outgoing variable-size fields as whole values rather than changing the ownership of pointers inside their C-initialized backing buffers. Incoming subscription and response buffers remain C-owned and are finalized on close.

### Callback errors

`ContinueOnError()` is the default. Each failed callback is caught at the C entry point, a compact diagnostic is written to standard error (file descriptor 2), and subsequent callbacks run. The node does not stop or rethrow the failure. The failed function is not resumed, and partially completed application updates are not rolled back.

`node.error_count` counts failures. `node.last_error` retains the last callback name, original exception, and raw backtrace. Backtrace symbolication is not performed in the trimmed callback path. Each failure is also reported to standard error through `Core.stderr`. Under a full pipe that output may be truncated.

Pass `error_policy = StopAndPropagate()` as a keyword argument to the static node constructor to stop invoking callbacks after the first failure and rethrow it after the C executor returns to Julia. `ContinueOnError()` is the default. The scoped constructor then releases the node's resources. Initialization and native API errors are not silently treated as successful operations.

An `InterruptException` is cancellation, not a recoverable callback failure. It is contained at the C entry point and propagated only after the executor returns to Julia, followed by scoped cleanup. It is not logged as an application error.

### Garbage collection during spinning

By default, a spin call keeps its thread GC-unsafe while `rclc_executor_spin_some` blocks, so a garbage collection requested by another thread waits for the call to return. An idle spin can block for up to 100 ms. Pass `gc_safe = true` to the node constructor to let the collector proceed during these waits:

```julia
function run_counter(topic::String, period::Real)
    state = CounterState(0, 0x00)
    return CounterNode("counter";
            output = topic,
            input = @callback(topic(state)),
            tick = @callback(period => on_tick!(state)),
            gc_safe = true) do node
        spin!(node)
        return state
    end
end
```

The option is a node property. It is stored in the node's type, so the spin calls compile to a single C call with no runtime branch. It requires Julia 1.12 or newer and throws `ArgumentError` on older versions. The dynamic interface accepts the same option as a positional argument, for example `@Rclc("NODE_NAME", true) do rclc`. The option only affects the spin call itself. Its arguments are native or RCL-allocated, so no Julia-managed memory is exposed during the wait. Other C calls, such as publishing, remain GC-unsafe.

### Replay

A node of the static interface can be driven from recorded ROS 2 bags instead of the ROS middleware. Pass `Replay()` after the node name, load [ROSBags.jl](https://github.com/PatrickHaecker/ROSBags.jl) and call `replay!`:

```julia
using RCLC, ROSBags

CounterNode("counter", Replay();
        output = "/counter_out",
        input = @callback("/counter"(state)),
        tick = @callback(period => on_tick!(state))) do node

    replay!(node, Bag("recording/gnss"), Bag("recording/main"))
end
```

A replayed node initializes no `rcl` context and joins no DDS domain. Its callbacks are configured and called as live, so the same code runs under replay and live.

- `replay!(node, bags...; offsets, start, stop)` reads the bags as one stream in timestamp order, with a clock offset per bag and the time window `start <= timestamp + offset < stop`. Each message is deserialized into the buffer of the subscription with its topic and delivered to its callback. Each topic goes to one subscription, and a recorded type has to match the type of its subscription. The bags are read in the process, so a recording split into several bags needs no merge, and the replay runs as fast as the callbacks return.
- `RCLC.now(node)` returns the current time in nanoseconds since the Unix epoch: the system time of a live node, and the recorded time of the processed event under replay. `RCLC.steady(node)` returns a monotonic time with an arbitrary origin for measuring intervals live, which does not jump when the system time is corrected, and the same recorded time as `RCLC.now` under replay. Read the time of a node only through these functions, so that replay reproduces the intervals of the recording however fast it runs.
- Timers run in recorded time. A timer with period `p` is due at `t0 + k·p` for `k = 1, 2, …`, where `t0` is the time of the first message, so deadlines do not drift. At equal times, messages go before timers. Timers with equal deadlines fire in the order of their declaration. Every period fires, also in gaps of the recording. No timer due after the last message fires.
- Every `@publish` calls the function given to `Replay(published)` as `published(node, name, message)`, with the name of the publisher. The message is valid only during the call. `RCLC.now(node)` is the time of the publication, and `RCLC.cause(node)` its cause: the bag file and row id of the message being processed, or the name of the timer and the number of its deadline. `Replay(RCLC.BagOutput(writer))` writes the published messages into a `ROSBags.BagWriter` with these timestamps and causes, so a later stage can replay the output without the node.
- `stop!(node)` ends the replay. The error policies apply as live. A replayed node cannot have clients. `spin!` throws an `ArgumentError` for a replayed node.

Messages from other sources are delivered one at a time, without ROSBags.jl:

```julia
for (k, time) in enumerate(recorded_times)
    RCLC.deliver!(message -> (message.data = k % UInt8; nothing), node, Val(:input), time)
end
RCLC.finish!(node)
```

`RCLC.deliver!(fill!, node, subscription, time; cause)` fires the timers due before `time`, calls `fill!` on the message buffer of the subscription and calls the subscription's callback. The subscription is selected by `Val(:name)` or by the index of its topic in `RCLC.subscription_topics(node)`. The buffer is initialized with `ROSMessages.init!`, so `fill!` can deserialize a payload into it with `ROSMessages.deserialize!`. `RCLC.advance!(node, time)` fires the timers due before `time` without a message, and `RCLC.finish!(node)` fires the timers due at the current time, which ends a replay. The design and its reasons are in [docs/replay.md](docs/replay.md).

### Trimming

`test/static_trim.jl` exercises real static publisher/subscription/timer callbacks, same-type instances, GC rooting, both error policies, replay, and cleanup. `test/replay_trim.jl` replays a bag into a node with ROSBags.jl and writes the node's output into a bag. It is built with its own environment in `test/replay_trim`, which adds ROSBags.jl. Service-client request/reply behavior is covered separately by `test/static.jl`. From the package root, run the strict JuliaC builds of both programs with:

```shell
julia --startup-file=no --project=test/trim -e 'using Pkg; Pkg.instantiate()'
julia --startup-file=no --project=test/trim test/run_static_trim.jl
```

The script uses JuliaC from the separate `test/trim` environment, not as an RCLC runtime or test dependency. Linux builds disable executable stacks for the callback trampoline objects. The native executables are tested without a Julia package environment and must not load LLVM. The current callback implementation is validated on x86-64 Linux. The dynamic interface and its bag playback through `ros2 bag play` are not part of this test.

## Legacy dynamic interface

The existing dynamic interface remains in `src/dynamic.jl`. It retains runtime registration, `PointCloud2` layout discovery, and bag playback. It is separate from the static implementation and is not guaranteed to trim. Its redesign is deferred.

### Usage
A quick workflow would be something along the lines put into a function:

```julia
@Rclc("NODE_NAME") do rclc
    @addpublisher! rclc.julia_name::package_name/MsgName = "topic_name"
    @addsubscription! rclc.julia_name::package_name/MsgName = "topic_name": callback
    @addtimer!(rclc, PERIOD_IN_SECONDS, rclc -> time() |> println)
    @spin!(rclc)
end
```

The callbacks in the last argument of `@addsubscription!` and `@addtimer!` can refer to already defined local or global functions or being a closure possibly binding some additional variables. Within the callbacks (directly or indirectly), you might want to publish some message. You can do this by writing the information into `rclc.julia_name` and afterwards calling

```julia
@publish(rclc.julia_name)
```

The syntax of `@addpublisher!` and `@addsubscription!` is closely related to [declarations of typed Julia variables](https://docs.julialang.org/en/v1/manual/types/#Type-Declarations), where `julia_name` is a user-defined name for the message bound to the `Rclc` object, `package_name` and `MsgName` identify the ROS type and the `topic_name` completes the publisher or subscription. If you prefer the usual function call syntax, you can write the relevant two lines above as follows:

```julia
@addpublisher!(rclc, julia_name, package_name, MsgName, "topic_name")
@addsubscription!(rclc, julia_name, package_name, MsgName, "topic_name", callback)
```

You obviously do not always need exactly one publisher, one subscription and one timer, so remove unneeded calls and have multiple calls if needed.

The `julia_name` is an identifier which needs to be unique per `Rclc` object, i.e. it is not supported to define the same identifier more than once across all publishers and subscriptions of an `Rclc` object.

### Message Types
`@addpublisher!`, `@addsubscription!` and `@addclient!` automatically define the Julia types needed to read or write the ROS topics, using [ROSMessages.jl](https://github.com/PatrickHaecker/ROSMessages.jl), whose macros and types `RCLC.jl` reexports. The macros are used to create the types during macro expansion and therefore during precompilation time so that all the types are defined after the containing function is macro-expanded. They reuse a mutable type imported before for the same ROS type, under any name. If you want to explicitly use the type, e.g. by a type annotation, in the file before the function containing the macro calls, e.g in an included file, or if you want to rename or override its fields, you can import the type manually after loading the `RCLC.jl` package:

```julia
@importrosmsg package_name/MsgName
```

See the [documentation of ROSMessages.jl](https://github.com/PatrickHaecker/ROSMessages.jl) for renaming types, overriding fields, generating files with the definitions and the mutability of message types.

A manually imported `sensor_msgs/PointCloud2` used for a subscription must be mutable and have the form `Cloud{T} <: AbstractVector{T}`. RCLC defines `PointData` in the importing module for the point types of its subscriptions.

### Manually Defined Type
It is possible to define the type of a publisher manually instead of using the automatically defined type by `RCLC.jl`. To work correctly, the manually defined type needs to have the same memory layout as the ROS type including all uses of pointers/references and therefore including mutability for all (sub)types. The type effectively needs to be ABI-compatible, but not API-compatible. You can choose between the following two syntaxes:

```julia
@addpublisher! rclc.julia_name::package_name/MsgName↦julia_type = "topic_name"
@addpublisher!(rclc, julia_name, package_name, MsgName, julia_type, "topic_name")
```

This defines a mapping of the ROS type defined by `package_name` and `MsgName` and the `julia_type` such that RCLC uses `julia_type` when ROS uses the corresponding ROS type. This can be useful, e.g., to
- change identifiers like
  - type names
  - field names
- add type information
  - supertype
  - `Enum` instead of `Integer`
  - units with `Unitful.jl`
  - fixed point integers with FixedPointNumbers

Field overrides of `@importrosmsg` cover these cases, too, without duplicating the definition and with a check of the memory layout.

### Memory Management
The [`do`-block](https://docs.julialang.org/en/v1/manual/functions/#Do-Block-Syntax-for-Function-Arguments) is used to free the memory allocated by the C library `rclc` when leaving the block.

Native structure sizes, layouts, zero-initialization functions, and constants come from the generated bindings. Structure storage allocated with `malloc` is released with `free`. Client storage is allocated and released through the same ROS allocator. The support object is finalized before releasing its allocator.

## Run-time Parametrization
The topic of a ROS message is either a `String` literal or a variable containing a `String`.

## Publisher State
Fields of published objects retain their values after assignment; neither the `@publish` annotation nor callback completion resets them. However, a function cannot assume these values remain unchanged from the previous cycle, as any callback or method call can modify them due to the field's public accessibility. Consequently, users must explicitly reset field values each cycle if required by their application logic or ensure that no other modifications occur.

## Multiple Nodes
It's possible to have multiple `node`s in one Julia process by creating multiple `Rclc` objects, which effectively creates one `rclc executor` per `node`. This saves memory, as only one Julia process is needed per computer.

## Multithreading
If you want to have multiple nodes within one Julia process, you can prefix the do-blocks (probably all but the last one) with

```julia
Threads.@spawn
```

You probably want to make sure to start the Julia process with [multiple threads](https://docs.julialang.org/en/v1/manual/multi-threading/).
Within one `node` (and therefore one `rclc executor`), you need to respect [`rclc`'s limitations](https://github.com/ros2/rclc?tab=readme-ov-file#known-issueslimitations).

## Simulation
A bag file can be simulated in the playbag mode by providing its path to `@spin`.

```julia
@spin!(rclc, "/path/to/bagfile")
```

Ensure that no other publishers for the topics subscribed to by the Rclc object are active during the simulation.

A replay of recorded messages into a static node in the same process, with timers in recorded time, is described in [Replay](#replay).

## Limitations
### Simulation Accuracy
ROS has a known weakness when it comes to simulation (refer, for example, to [this question](https://robotics.stackexchange.com/q/112483) and the overwhelming responses it has received). To accurately simulate a bag file, `ros2 bag play` shall be started
_after_ the program's subscriptions have been added and the executor is spinning. However, to simulate accurately, the program's timers shall fire in exactly the right total order given by all subscription and publishing events, using the same ROS time as when the measurement were recorded. This means that `ros2 bag play` shall not be started _before_ the program's timers are added and the executor is spinning. This requires delicate coordination, which is not yet implemented for the general case, partly because `rclc` lacks the necessary support (see [Clocks](#clocks)). However, this coordination is done when no timer is used, and the simulation is started from `RCLC.jl` (see [Simulation](#simulation)).

### Clocks
`RCLC.jl` currently does not support ROS time, as rclc does not support it. `RCLC.now` returns the system time of a live node and the recorded time of a replayed one.

### Stability
The interface is not stable, yet, and will probably be changed in the future.

### Functionality
Only basic ROS functionality is available. E.g. parameters, actions and servers are not available, yet.