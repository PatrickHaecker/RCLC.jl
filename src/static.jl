abstract type StaticNode <: ARclc end

struct ContinueOnError end
struct StopAndPropagate end

struct CallbackFailure
    callback::Symbol
    exception::Any
    backtrace::typeof(backtrace())
end

@kwdef mutable struct StaticNativeResources
    support::Cptr = C_NULL
    allocator::Cptr = C_NULL
    node::Cptr = C_NULL
    executor::Cptr = C_NULL
    support_initialized::Bool = false
    node_initialized::Bool = false
    executor_initialized::Bool = false
    ready::Bool = false
    closed::Bool = false
end

@kwdef mutable struct StaticExecutionState
    stopped::Bool = false
    interrupted::Bool = false
    callback_calls::Int = 0
end

@kwdef mutable struct StaticFailureState
    error_count::Int = 0
    cleanup_error::Cint = Integer(RCLReturnCode.OK)
    last_error::Union{Nothing, CallbackFailure} = nothing
end

@kwdef struct StaticResources
    name::String
    namespace::String = ""
    native::StaticNativeResources = StaticNativeResources()
    execution::StaticExecutionState = StaticExecutionState()
    failures::StaticFailureState = StaticFailureState()
end

const STATIC_PROPERTIES = (ready=:native, stopped=:execution, callback_calls=:execution, error_count=:failures, cleanup_error=:failures, last_error=:failures)

mutable struct StaticPublisher{M}
    topic::String
    message::M
    owner::M
    pointer::Cptr
    message_initialized::Bool
    initialized::Bool
end

mutable struct StaticSubscription{M,F,A}
    name::Symbol
    topic::String
    message::M
    callback::F
    args::A
    pointer::Cptr
    cfunction::Union{Nothing, Base.CFunction}
    message_initialized::Bool
    initialized::Bool
end

mutable struct StaticTimer{F,A}
    name::Symbol
    period::UInt64
    callback::F
    args::A
    pointer::Cptr
    cfunction::Union{Nothing, Base.CFunction}
    initialized::Bool
    # The name for the cause of a replayed event, and the number of deadlines fired in replay.
    label::String
    fired::Int64
end

mutable struct StaticClient{Q,S,F,A}
    name::Symbol
    topic::String
    request::Q
    response::S
    request_owner::Q
    callback::F
    args::A
    pointer::Cptr
    cfunction::Union{Nothing, Base.CFunction}
    seq_counter::Base.RefValue{Int64}
    request_initialized::Bool
    response_initialized::Bool
    initialized::Bool
end

const StaticCallbackEntity = Union{StaticSubscription, StaticTimer, StaticClient}

# The backend of a node that runs on the ROS middleware.
struct Live end

"""
    Replay(published = nothing)

Select the replay backend for a static node, which is driven from recorded messages instead of the ROS middleware.

A replayed node initializes no `rcl` context and joins no DDS domain. Its time is the recorded time of the event it
processes (see [`RCLC.now`](@ref)). Its timers fire at their deadlines in recorded time. Every `@publish` calls
`published(node, name::Symbol, message)` with the node, the name of the publisher and its message, which is valid only
during the call, so copy what has to be kept. The time and the cause of the publication are `RCLC.now(node)` and
[`RCLC.cause(node)`](@ref RCLC.cause). [`RCLC.BagOutput`](@ref) writes the published messages into a bag. `nothing`
discards published messages. A replayed node has no clients.

See also [`replay!`](@ref), [`RCLC.deliver!`](@ref).
"""
struct Replay{F}
    published::F
end
Replay() = Replay(nothing)

mutable struct ReplayClock
    now::Int64
    start::Int64
    started::Bool
    # The cause of the current event, with an empty source for a message delivered without a cause.
    source::String
    source_id::Int64
end

# Each replayed node owns its clock, so one `Replay` can configure several nodes.
struct ReplayBackend{F}
    published::F
    clock::ReplayClock
end
backend_state(::Live) = Live()
backend_state(replay::Replay) = ReplayBackend(replay.published, ReplayClock(0, 0, false, "", 0))

check_backend(::Live, _) = nothing
check_backend(::ReplayBackend, entries::NamedTuple) =
    static_foreach(entry -> entry isa StaticClient && throw_argument_error("A replayed node cannot have clients."), values(entries))

resources(node::StaticNode) = getfield(node, :resources)
entities(node::StaticNode) = getfield(node, :entities)
error_policy(node::StaticNode) = getfield(node, :error_policy)
backend(node::StaticNode) = getfield(node, :backend)
entity(node::StaticNode, ::Val{N}) where N = getfield(entities(node), N)

function static_message(::Type{M}) where M
    isconcretetype(M) && ismutabletype(M) || throw(ArgumentError("Static ROS messages must have a concrete mutable outer type."))
    all(isbitstype, fieldtypes(M)) || throw(ArgumentError("Static ROS message fields must have inline C-compatible representations."))
    applicable(typesupport, M) || throw(ArgumentError("Import or bind the ROS message before declaring the static node."))
    return M()
end

function callback_configuration(configuration::NamedTuple, default::D) where D
    haskey(configuration, :value) && haskey(configuration, :args) || throw(ArgumentError("Use @callback value(args...) to configure a callback."))
    configuration.args isa Tuple || throw(ArgumentError("Callback arguments must be a tuple."))
    if haskey(configuration, :callback)
        isnothing(default) || throw(ArgumentError("Specify the callback function in either the declaration or configuration, not both."))
        length(configuration) == 3 && all(key -> key in keys(configuration), (:value, :callback, :args)) ||
            throw(ArgumentError("Unexpected callback configuration fields."))
        return configuration.callback, configuration.args
    end
    isnothing(default) && throw(ArgumentError("This entity needs @callback value => function(args...)."))
    length(configuration) == 2 || throw(ArgumentError("Unexpected callback configuration fields."))
    return default, configuration.args
end

callback_configuration(_, _) = throw(ArgumentError("Use @callback value(args...) to configure a callback."))

static_entity(::Val{:publisher}, _::Symbol, ::Type{M}, ::Nothing, topic::AbstractString) where M = StaticPublisher(String(topic), static_message(M), static_message(M), C_NULL, false, false)

function static_entity(::Val{:subscription}, name::Symbol, ::Type{M}, default::D, configuration::NamedTuple) where {M,D}
    callback, args = callback_configuration(configuration, default)
    configuration.value isa AbstractString || throw(ArgumentError("A subscription topic must be a string."))
    return StaticSubscription(name, String(configuration.value), static_message(M), callback, args, C_NULL, nothing, false, false)
end

function static_entity(::Val{:timer}, name::Symbol, ::Nothing, default::D, configuration::NamedTuple) where D
    callback, args = callback_configuration(configuration, default)
    period = configuration.value
    period isa Real && isfinite(period) && period > 0 || throw(ArgumentError("A timer period must be a finite positive number of seconds."))
    nanoseconds = round(UInt64, period * 1_000_000_000)
    nanoseconds > 0 || throw(ArgumentError("A timer period must be at least one nanosecond."))
    return StaticTimer(name, nanoseconds, callback, args, C_NULL, nothing, false, String(name), Int64(0))
end

function static_entity(::Val{:client}, name::Symbol, ::Type{Q}, ::Type{S}, default::D, configuration::NamedTuple) where {Q,S,D}
    callback, args = callback_configuration(configuration, default)
    configuration.value isa AbstractString || throw(ArgumentError("A service name must be a string."))
    isconcretetype(Q) && ismutabletype(Q) && isconcretetype(S) && ismutabletype(S) || throw(ArgumentError("Static service messages must have concrete mutable outer types."))
    all(isbitstype, fieldtypes(Q)) && all(isbitstype, fieldtypes(S)) || throw(ArgumentError("Static service message fields must have inline C-compatible representations."))
    applicable(service_typesupport, Q) || throw(ArgumentError("Import the ROS service before declaring the static node."))
    return StaticClient(name, String(configuration.value), Q(), S(), Q(), callback, args, C_NULL, nothing, Ref(Int64(0)), false, false, false)
end

static_entity(::Val, name::Symbol, _, _, _) = throw(ArgumentError(lazy"Invalid configuration for entity $name."))

static_entity(::Val, name::Symbol, _, _, _, _) = throw(ArgumentError(lazy"Invalid configuration for entity $name."))

validate_callback(::StaticNode, ::StaticPublisher) = nothing
validate_callback(node::StaticNode, entity::StaticCallbackEntity) = applicable(entity.callback, node, entity.args...) ? nothing : throw(ArgumentError(lazy"Callback $(entity.name) is not applicable to this node and its configured arguments."))

static_foreach(_, ::Tuple{}) = nothing
static_foreach(f::F, entries::Tuple{H, Vararg}) where {F,H} = (f(first(entries)); static_foreach(f, Base.tail(entries)); nothing)

"""
    @callback value(args...)
    @callback value => function(args...)

Bind a runtime topic, service name, or timer period and arguments to a callback.
"""
macro callback(expression::Expr)
    explicit = Meta.isexpr(expression, :call, 3) && expression.args[1] === :(=>)
    value, call = explicit ? (expression.args[2], expression.args[3]) : (nothing, expression)
    Meta.isexpr(call, :call) || throw(ArgumentError("@callback needs value(args...) or value => function(args...)."))
    !explicit && call.args[1] === :* && length(call.args) > 1 && call.args[2] isa Number &&
        throw(ArgumentError("Use a period variable in value(args...) or an explicit value => function(args...) binding; numeric juxtaposition is multiplication."))
    any(arg -> Meta.isexpr(arg, :parameters), call.args) && throw(ArgumentError("Callback arguments are positional."))
    args = Expr(:tuple, call.args[2:end]...)
    return esc(explicit ?
        :((value=$value, callback=$(call.args[1]), args=$args)) :
        :((value=$(call.args[1]), args=$args)))
end

function node_declarations(caller::Module, body::Expr)
    Meta.isexpr(body, :block) || throw(ArgumentError("@ROSNode needs a begin/end declaration block."))
    declarations = NamedTuple[]
    kinds = Dict(Symbol("@publisher") => :publisher, Symbol("@subscription") => :subscription,
        Symbol("@timer") => :timer, Symbol("@client") => :client)
    for line in body.args
        line isa LineNumberNode && continue
        Meta.isexpr(line, :macrocall) || throw(ArgumentError("Expected @publisher, @subscription, @timer, or @client."))
        kind = get(kinds, line.args[1], nothing)
        isnothing(kind) && throw(ArgumentError("Unknown ROS entity declaration."))
        length(line.args) == 3 || throw(ArgumentError("Each entity declaration takes one expression."))
        declaration = line.args[3]
        field, callback = Meta.isexpr(declaration, :(=)) ? declaration.args : (declaration, nothing)
        if kind === :timer
            field isa Symbol || throw(ArgumentError("A timer declaration needs a name."))
            name, message, response = field, nothing, nothing
        else
            if Meta.isexpr(field, :call, 3) && field.args[1] === :/ && Meta.isexpr(field.args[2], :(::), 2)
                name, package = field.args[2].args
                message = Expr(:call, :/, package, field.args[3])
            else
                Meta.isexpr(field, :(::), 2) || throw(ArgumentError("An entity declaration needs name::MessageType."))
                name, message = field.args
            end
            name isa Symbol || throw(ArgumentError("An entity name must be a symbol."))
            response = nothing
            if Meta.isexpr(message, :call, 3) && message.args[1] === :/
                package, type = message.args[2:3]
                package isa Symbol && type isa Symbol || throw(ArgumentError("Use package/Message for ROS imports."))
                imported = Base.invokelatest(importrosmsg, caller, String(package), kind === :client ? "srv" : "msg", String(type); mutable=true)
                message, response = kind === :client ? imported : (imported, nothing)
            elseif kind === :client
                Meta.isexpr(message, :tuple, 2) || throw(ArgumentError("A client needs package/Service or (Request, Response)."))
                message, response = message.args
            end
        end
        kind === :publisher && !isnothing(callback) && throw(ArgumentError("Publishers do not have receive callbacks."))
        startswith(String(name), "_") && throw(ArgumentError("Entity names beginning with _ are reserved."))
        name in (keys(STATIC_PROPERTIES)..., :namespace, :error_policy) && throw(ArgumentError(lazy"Entity name $name is reserved."))
        any(declaration -> declaration.name === name, declarations) && throw(ArgumentError(lazy"Duplicate ROS entity name $name."))
        push!(declarations, (; kind, name, message, response, callback))
    end
    isempty(declarations) && throw(ArgumentError("A ROS node needs at least one entity."))
    return declarations
end

"""
    @ROSNode Name begin
        @publisher output::Message
        @subscription input::package/Message = callback!
        @timer tick = callback!
        @client service::package/Service = callback!
    end

Declare a fixed ROS node interface with a scoped do-block constructor.

The constructor `Name(body, nodename[, backend]; entities...)` runs the node on the ROS middleware, or replays
recorded messages into it with `backend = Replay(…)` (see [`Replay`](@ref)).
"""
macro ROSNode(name::Symbol, body::Expr)
    declarations = node_declarations(__module__, body)
    implementation = gensym(name)
    names = Tuple(declaration.name for declaration in declarations)
    builds = map(declarations) do declaration
        (; kind, message, response, callback) = declaration
        entity_name = declaration.name
        parameters = Any[:(Val($(QuoteNode(kind)))), QuoteNode(entity_name), message]
        kind === :client && push!(parameters, response)
        append!(parameters, [callback, :(getfield(configuration, $(QuoteNode(entity_name))))])
        Expr(:call, GlobalRef(RCLC, :static_entity), parameters...)
    end
    properties = map(declarations) do declaration
        value = :($(GlobalRef(RCLC, :entity))(node, Val($(QuoteNode(declaration.name)))))
        declaration.kind in (:publisher, :subscription) && (value = :($value.message))
        :(field === $(QuoteNode(declaration.name)) && return $value)
    end
    for (property, group) in pairs(STATIC_PROPERTIES)
        value = :(getproperty(getproperty($resources(node), $(QuoteNode(group))), $(QuoteNode(property))))
        push!(properties, :(field === $(QuoteNode(property)) && return $value))
    end
    quote
        abstract type $name <: $StaticNode end
        struct $implementation{E,P,G,B} <: $name
            entities::E
            resources::$StaticResources
            error_policy::P
            backend::B
        end
        $(GlobalRef(RCLC, :gc_safe_spin))(::$implementation{E,P,G}) where {E,P,G} = G
        function $name(body::B, nodename::AbstractString, backend::Union{$Live, $Replay}=$Live(); namespace::AbstractString="", error_policy::Union{$ContinueOnError, $StopAndPropagate}=$ContinueOnError(), gc_safe::Bool=false, bindings...) where B
            configuration = (; bindings...)
            length(configuration) == $(length(names)) && all(name -> name in keys(configuration), $names) ||
                throw(ArgumentError(Base.LazyString("Configure exactly these entities: ", $(join(string.(names), ", ")))))
            entries = NamedTuple{$names}(($(builds...),))
            state = $(GlobalRef(RCLC, :backend_state))(backend)
            $(GlobalRef(RCLC, :check_backend))(state, entries)
            node = if $(GlobalRef(RCLC, :check_gc_safe))(gc_safe)
                $implementation{typeof(entries), typeof(error_policy), true, typeof(state)}(entries, $StaticResources(name=String(nodename), namespace=String(namespace)), error_policy, state)
            else
                $implementation{typeof(entries), typeof(error_policy), false, typeof(state)}(entries, $StaticResources(name=String(nodename), namespace=String(namespace)), error_policy, state)
            end
            $static_foreach(entry -> $validate_callback(node, entry), values(entries))
            try
                $prepare!(node)
                GC.@preserve node body(node)
            finally
                Base.close(node)
            end
        end
        function Base.getproperty(node::$name, field::Symbol)
            $(properties...)
            return getfield(node, field)
        end
        Base.propertynames(::$name) = ($names..., $(keys(STATIC_PROPERTIES))...)
    end |> esc
end

function report_callback_failure(node::StaticNode, name::Symbol)
    state = resources(node)
    write(Core.stderr, "RCLC callback failed: ", state.name, "/", String(name), "; see node.last_error and node.error_count.\n")
    return nothing
end

callback_allowed(::ContinueOnError, ::StaticFailureState) = true
callback_allowed(::StopAndPropagate, failures::StaticFailureState) = isnothing(failures.last_error)
function record_callback_failure(policy::Union{ContinueOnError, StopAndPropagate}, node::StaticNode, entry::StaticCallbackEntity, exception, trace::typeof(backtrace()))
    state = resources(node)
    failures = state.failures
    failures.error_count += 1
    if policy isa ContinueOnError || isnothing(failures.last_error)
        failures.last_error = CallbackFailure(entry.name, exception, trace)
    end
    policy isa StopAndPropagate && (state.execution.stopped = true)
    report_callback_failure(node, entry.name)
    return nothing
end

function dispatch_callback(node::StaticNode, entry::StaticCallbackEntity)
    state = resources(node)
    execution = state.execution
    execution.interrupted && return nothing
    callback_allowed(error_policy(node), state.failures) || return nothing
    execution.callback_calls += 1
    try
        entry.callback(node, entry.args...)::Nothing
    catch exception
        if exception isa InterruptException || exception isa LoadError && exception.error isa InterruptException
            execution.interrupted = execution.stopped = true
        else
            record_callback_failure(error_policy(node), node, entry, exception, catch_backtrace())
        end
    end
    return nothing
end

# Outgoing messages may replace fields with borrowed Julia buffers. Only finalize
# the untouched C-initialized owner, not those borrowed pointers.
function copy_message_fields!(destination::M, source::M) where M
    ntuple(Val(fieldcount(M))) do index
        setfield!(destination, index, getfield(source, index))
    end
    return nothing
end

function initialize_message!(entry::StaticPublisher)
    init!(entry.owner)
    entry.message_initialized = true
    copy_message_fields!(entry.message, entry.owner)
    return nothing
end

function initialize_message!(entry::StaticSubscription)
    init!(entry.message)
    entry.message_initialized = true
    return nothing
end

initialize_message!(::StaticTimer) = nothing

function initialize_entity!(node::StaticNode, entry::StaticPublisher{M}) where M
    native = resources(node).native
    initialize_message!(entry)
    entry.pointer = allocate(CBindings.rcl_get_zero_initialized_publisher())
    @ccall_rcl_ok :librclc.rclc_publisher_init_default(entry.pointer::Cptr, native.node::Cptr, typesupport(M)::Cptr, entry.topic::Cstring)::Cint
    entry.initialized = true
    return nothing
end

function initialize_entity!(node::StaticNode, entry::StaticSubscription{M}) where M
    native = resources(node).native
    initialize_message!(entry)
    entry.pointer = allocate(CBindings.rcl_get_zero_initialized_subscription())
    @ccall_rcl_ok :librclc.rclc_subscription_init_default(entry.pointer::Cptr, native.node::Cptr, typesupport(M)::Cptr, entry.topic::Cstring)::Cint
    entry.initialized = true
    wrapper = (::Ptr{M}) -> dispatch_callback(node, entry)
    owner = @cfunction($wrapper, Cvoid, (Ptr{M},))
    entry.cfunction = owner
    @ccall_rcl_ok :librclc.rclc_executor_add_subscription(native.executor::Cptr, entry.pointer::Cptr, entry.message::Ref{M}, owner::Cptr, CBindings.ON_NEW_DATA::CBindings.rclc_executor_handle_invocation_t)::Cint
    return nothing
end

function initialize_entity!(node::StaticNode, entry::StaticTimer)
    native = resources(node).native
    entry.pointer = allocate(CBindings.rcl_get_zero_initialized_timer())
    wrapper = (::Cptr, ::Int64) -> dispatch_callback(node, entry)
    owner = @cfunction($wrapper, Cvoid, (Cptr, Int64))
    entry.cfunction = owner
    @ccall_rcl_ok :librclc.rclc_timer_init_default(entry.pointer::Cptr, native.support::Cptr, entry.period::UInt64, owner::Cptr)::Cint
    entry.initialized = true
    @ccall_rcl_ok :librclc.rclc_executor_add_timer(native.executor::Cptr, entry.pointer::Cptr)::Cint
    return nothing
end

function initialize_entity!(node::StaticNode, entry::StaticClient{Q,S}) where {Q, S}
    native = resources(node).native
    init!(entry.request_owner)
    entry.request_initialized = true
    copy_message_fields!(entry.request, entry.request_owner)
    init!(entry.response)
    entry.response_initialized = true
    allocator = unsafe_load(Ptr{CBindings.rcl_allocator_t}(native.allocator))
    allocate_client = allocator.allocate
    entry.pointer = @ccall $allocate_client(sizeof(CBindings.rcl_client_t)::Csize_t, allocator.state::Cptr)::Cptr
    entry.pointer == C_NULL && throw(OutOfMemoryError())
    unsafe_store!(Ptr{CBindings.rcl_client_t}(entry.pointer), CBindings.rcl_get_zero_initialized_client())
    @ccall_rcl_ok :librclc.rclc_client_init_default(entry.pointer::Cptr, native.node::Cptr, service_typesupport(Q)::Cptr, entry.topic::Cstring)::Cint
    entry.initialized = true
    wrapper = (::Ptr{S}) -> dispatch_callback(node, entry)
    owner = @cfunction($wrapper, Cvoid, (Ptr{S},))
    entry.cfunction = owner
    @ccall_rcl_ok :librclc.rclc_executor_add_client(native.executor::Cptr, entry.pointer::Cptr, entry.response::Ref{S}, owner::Cptr)::Cint
    return nothing
end

callback_handle_count(::StaticPublisher) = 0
callback_handle_count(::StaticCallbackEntity) = 1
prepare!(node::StaticNode) = prepare!(node, backend(node))

function check_unprepared(native::StaticNativeResources)
    native.closed && throw(ArgumentError("A closed static node cannot be prepared again."))
    native.ready && throw(ArgumentError("This static node is already prepared."))
    return nothing
end

function prepare!(node::StaticNode, ::Live)
    state = resources(node)
    native = state.native
    check_unprepared(native)
    native.allocator = allocate(CBindings.rcutils_get_default_allocator())
    native.support = allocate(CBindings.rclc_support_t)
    arguments = [PROGRAM_FILE; ARGS]
    @ccall_rcl_ok :librclc.rclc_support_init(native.support::Cptr, length(arguments)::Cint, arguments::Ptr{Ptr{UInt8}}, native.allocator::Cptr)::Cint
    native.support_initialized = true
    native.node = allocate(CBindings.rcl_get_zero_initialized_node())
    @ccall_rcl_ok :librclc.rclc_node_init_default(native.node::Cptr, state.name::Cstring, state.namespace::Cstring, native.support::Cptr)::Cint
    native.node_initialized = true
    native.executor = allocate(CBindings.rclc_executor_get_zero_initialized_executor())
    count = mapreduce(callback_handle_count, +, values(entities(node)); init=0)
    context = Ptr{CBindings.rclc_support_t}(native.support).context
    @ccall_rcl_ok :librclc.rclc_executor_init(native.executor::Cptr, context::Cptr, max(1, count)::Csize_t, native.allocator::Cptr)::Cint
    native.executor_initialized = true
    static_foreach(entry -> initialize_entity!(node, entry), values(entities(node)))
    native.ready = true
    return node
end

# A replayed node needs the C-initialized messages but no `rcl` handles, which `close` then has nothing to finalize.
function prepare!(node::StaticNode, ::ReplayBackend)
    native = resources(node).native
    check_unprepared(native)
    static_foreach(initialize_message!, values(entities(node)))
    native.ready = true
    return node
end

function record_cleanup_error(node::StaticNode, code::Cint)
    code == Integer(RCLReturnCode.OK) && return nothing
    failures = resources(node).failures
    failures.cleanup_error == Integer(RCLReturnCode.OK) && (failures.cleanup_error = code)
    return nothing
end

function close_entity!(node::StaticNode, entry::StaticPublisher)
    entry.initialized && record_cleanup_error(node, @ccall :librcl.rcl_publisher_fini(entry.pointer::Cptr, resources(node).native.node::Cptr)::Cint)
    entry.initialized = false
    entry.pointer == C_NULL || Base.Libc.free(entry.pointer)
    entry.pointer = C_NULL
    entry.message_initialized && fini!(entry.owner)
    entry.message_initialized = false
    return nothing
end

function close_entity!(node::StaticNode, entry::StaticSubscription)
    entry.initialized && record_cleanup_error(node, @ccall :librcl.rcl_subscription_fini(entry.pointer::Cptr, resources(node).native.node::Cptr)::Cint)
    entry.initialized = false
    entry.pointer == C_NULL || Base.Libc.free(entry.pointer)
    entry.pointer = C_NULL
    entry.message_initialized && fini!(entry.message)
    entry.message_initialized = false
    entry.cfunction = nothing
    return nothing
end

function close_entity!(node::StaticNode, entry::StaticTimer)
    entry.initialized && record_cleanup_error(node, @ccall :librcl.rcl_timer_fini(entry.pointer::Cptr)::Cint)
    entry.initialized = false
    entry.pointer == C_NULL || Base.Libc.free(entry.pointer)
    entry.pointer = C_NULL
    entry.cfunction = nothing
    return nothing
end

function close_entity!(node::StaticNode, entry::StaticClient)
    entry.initialized && record_cleanup_error(node, @ccall :librcl.rcl_client_fini(entry.pointer::Cptr, resources(node).native.node::Cptr)::Cint)
    entry.initialized = false
    if entry.pointer != C_NULL
        allocator = unsafe_load(Ptr{CBindings.rcl_allocator_t}(resources(node).native.allocator))
        deallocate = allocator.deallocate
        @ccall $deallocate(entry.pointer::Cptr, allocator.state::Cptr)::Cvoid
        entry.pointer = C_NULL
    end
    entry.request_initialized && fini!(entry.request_owner)
    entry.request_initialized = false
    entry.response_initialized && fini!(entry.response)
    entry.response_initialized = false
    entry.cfunction = nothing
    return nothing
end

function Base.close(node::StaticNode)
    state = resources(node)
    native = state.native
    native.closed && return nothing
    if native.executor_initialized
        record_cleanup_error(node, @ccall ("librclc").rclc_executor_fini(native.executor::Cptr)::Cint)
        native.executor_initialized = false
    end
    static_foreach(entry -> close_entity!(node, entry), values(entities(node)))
    native.executor == C_NULL || Base.Libc.free(native.executor)
    native.executor = C_NULL
    if native.node_initialized
        record_cleanup_error(node, @ccall :librcl.rcl_node_fini(native.node::Cptr)::Cint)
        native.node_initialized = false
    end
    native.node == C_NULL || Base.Libc.free(native.node)
    native.node = C_NULL
    if native.support_initialized
        record_cleanup_error(node, @ccall ("librclc").rclc_support_fini(native.support::Cptr)::Cint)
        native.support_initialized = false
    end
    native.support == C_NULL || Base.Libc.free(native.support)
    native.allocator == C_NULL || Base.Libc.free(native.allocator)
    native.support = native.allocator = C_NULL
    native.ready = false
    native.closed = true
    state.failures.cleanup_error == Integer(RCLReturnCode.OK) || error("ROS finalization failed; see node.cleanup_error.")
    return nothing
end

function publish(entry::StaticPublisher{M}) where M
    entry.initialized || throw_argument_error("This publisher is closed.")
    @ccall_rcl_ok :librcl.rcl_publish(entry.pointer::Cptr, entry.message::Ref{M}, C_NULL::Cptr)::Cint
    return nothing
end

publish(node::StaticNode, name::Val) = publish(node, backend(node), name)
publish(node::StaticNode, ::Live, name::Val) = publish(entity(node, name)::StaticPublisher)
function publish(node::StaticNode, replay::ReplayBackend, ::Val{N}) where N
    entry = entity(node, Val(N))::StaticPublisher
    entry.message_initialized || throw_argument_error("This publisher is closed.")
    observe(replay.published, node, entry, N)
    return nothing
end

# The publisher entry gives an observer the topic without a lookup at run time.
observe(::Nothing, ::StaticNode, ::StaticPublisher, ::Symbol) = nothing
observe(published::F, node::StaticNode, entry::StaticPublisher, name::Symbol) where F = (published(node, name, entry.message); nothing)

function request(entry::StaticClient{Q}) where Q
    entry.initialized || throw_argument_error("This client is closed.")
    @ccall_rcl_ok :librcl.rcl_send_request(entry.pointer::Cptr, entry.request::Ref{Q}, entry.seq_counter::Ref{Int64})::Cint
    return nothing
end

stop!(node::StaticNode) = (resources(node).execution.stopped = true; nothing)
propagate_failure(::ContinueOnError, ::StaticFailureState) = nothing
Base.@noinline throw_callback_failure(failure::CallbackFailure) = throw(failure.exception)

function propagate_failure(::StopAndPropagate, failures::StaticFailureState)
    failure = failures.last_error
    isnothing(failure) && return nothing
    throw_callback_failure(failure)
end

function spin_ready!(node::StaticNode, iterations::Real=Inf64)
    state = resources(node)
    native, execution, failures = state.native, state.execution, state.failures
    native.ready && !native.closed || throw_argument_error("This static node is not ready.")
    backend(node) isa Live || throw_argument_error("A replayed node is driven by replay! or RCLC.deliver!, not by spin!.")
    iterations >= 0 || throw_argument_error("The callback count must be nonnegative.")
    mapreduce(callback_handle_count, +, values(entities(node)); init=0) > 0 || throw_argument_error("This static node has no callbacks to spin.")
    propagate_failure(error_policy(node), failures)
    execution.interrupted && throw_interrupt_exception()
    execution.stopped = false
    target = execution.callback_calls + iterations
    while execution.callback_calls < target && !execution.stopped
        # With a GC-safe node, a collection on another thread does not wait for the executor to leave spin_some, which can block for up to 100 ms while idle.
        result = spin_some(native.executor, UInt64(100_000_000), gc_safe_spin(node))
        result == Integer(RCLReturnCode.OK) || throw_rcl_error(":librclc.rclc_executor_spin_some", result)
        execution.interrupted && throw_interrupt_exception()
        propagate_failure(error_policy(node), failures)
        yield()
    end
    return node
end

spin!(node::StaticNode, iterations::Real=Inf64) = spin_ready!(node, iterations)
spin!(_::StaticNode, _::AbstractString) = throw(ArgumentError("Replay a bag into a node constructed with Replay() with replay!, which `using ROSBags` defines."))
spin_ready!(_::StaticNode, _::AbstractString) = throw(ArgumentError("Replay a bag into a node constructed with Replay() with replay!, which `using ROSBags` defines."))
