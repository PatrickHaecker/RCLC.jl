"""
  * N subscriptions can subscribe to 1 topic. The subscriptions can be from the same node.
  * M publishers can publish to 1 topic. The publishers can be from the same node.
  * T Topics can use 1 msg file. The topics can be from the same node.
  * 1 configured publisher will use 1 msg file
  * A [topic name](https://design.ros2.org/articles/topic_and_service_names.html#ros-2-topic-and-service-name-constraints) is in general not a [valid Julia variable name](https://docs.julialang.org/en/v1/manual/variables/#man-allowed-variable-names), as it can for example start
    - with a slash if it's an absolute name
    - with a tilde if it uses the private namespace substitution character
    - with an alphanumeric if it's a relative name
    - with a curly brace if it uses a substitution
  * A message identifier consists of the package name and the msg name.
    - Every package name, assuming the [ROS 1 specification](https://www.ros.org/reps/rep-0144.html) is still valid for ROS 2, is a valid Julia variable name
      + starts with a lowercase alphabetic
      + otherwise only contains lowercase alphanumerics and underscores
      + uses a single underscore consecutively
      + is at least two characters long
    - Every [msg name](https://design.ros2.org/articles/legacy_interface_definition.html#naming-of-messages-and-services) is a valid Julia variable name as it
      + starts with an uppercase alphabetic
      + otherwise only contains alphanumerics
"""

# Freeing Strategy
# ----------------
#
# As the following code uses a C library with manual memory management, a strategy is needed how to reliably free this memory.
#
# The freeing should happen according to the following requirements
# - Put the freeing calls next to the corresponding allocation calls to simplify checking memory correctness.
# - Freeing needs to happen in the correct order. This typically means in reversed allocation order. Here it only means Rclc objects need to be freed last, since the other objects need values from the Rclc object in order to free their resources, e.g. rclc_node. Otherwise they are independent of each other.
#
# There are multiple approaches to achieve that. The implementation uses a do block when creating the Rclc object. The object is used inside the do block. At the end of the do block the resources get freed. This approach is used for maximum robustness. In addition, every resource freeing logic checks whether all needed pointers are still valid before freeing as a small overhead or a small memory leak is preferable compared to an error. The memory leak could happen as the freeing of some resources is skipped if a needed pointer is NULL.
#
# Approaches, which have been considered, but not selected:
# - Use one finalizer per object freeing their own resources:
#   This does not work as according to https://discourse.julialang.org/t/897/2 finalizers are called in any order if all objects are dead. Therefore, the finalizers for Publisher, Subscription, Timer and Rclc objects race as soon as the Rclc object goes out of scope, as then all objects are dead at the same time. Additionally, as do-blocks do not support `where` in Julia 1.11, an anonymous function would be needed for some finalizers: https://discourse.julialang.org/t/do-block-syntax-with-where-keyword/115131
# - Use one finalizer per object freeing their own resources, but calling into Rclc's finalizer first from all other finalizers and calling all other finalizers first from Rclc's finalizer in the beginning.:
#   This does not work as you cannot immediately call finalize within a finalizer (https://discourse.julialang.org/t/115365). So you can't just register a finalizer in each object and call Rclc's finalizer from the other objects' finalizer.
# - Let all finalizers register for finalizing the Rclc object instead of their original object and providing the real object to finalize via a closure. Note that Rclc's fields can only be finalized, if Rclc is also scheduled for finalization due to holding a reference:
#   This does not work in a straightforward way as the corresponding finalizer function then gets the Rclc object as an argument. Therefore, the T from Publisher{T} is undefined in the function as this is no longer a function argument where the T is defined as a type parameter. It can be provided by interpolating into the closure, but then it becomes a normal variable and no static type variable which is needed for the used @ccall. As a workaround use @eval. Note that the finalizers are called deterministically in the inverse registration order because they are all registered for the same object. This is in contrast to finalizers of different objects, whose order is non-deterministic.
# Finalizers are not used, because they have some problems (https://discourse.julialang.org/t/can-i-mimick-finalizing-for-immutables-is-an-immutable-file-handler-unfeasible/104687) and they are especially problematic if the program gets interrupted and they want to access C pointers of a library being in an invalid state.

# Interrupt Handling Strategy
# ---------------------------
# Requirement
# If the user hits Control+C, the program should exit immediately without any further output.
#
# Possible execution locations the program can be in when an interrupt signal is fired
# - In Julia code before spinning, e.g. during initialization
# - In Julia code executing a callback
# - In Julia code executing a finalizer
# - In C code during initialization
# - In C code doing rclc/rcl/DDA processing
# - In C code in an OS call waiting to receive data
# - In C code during freeing of memory
#
# Possible tools to fulfill the requirements
# - Base.exit_on_sigint
# - Base.disable_sigint
# - Base.reenable_sigint
# - A global atomic const Ref Bool tracking the state of being interrupted
# - Routing stdout and stderr via Julia when calling into C code
#
# Solutions due to observed problems
# - Use Base.exit_on_sigint(false) to enable the InterruptException so that it can be caught to avoid printing.
# - Catch the InterruptExceptions
# - Only clean up C memory if we know we are in a valid state (i.e. no InterruptException)
#
# Non-Solutions
# - Redirecting stdout and stderr, e.g. to handle output from finalizers, is possible and does work in principle, however, stdout and stderr are shared process-wide by all threads. That means deactivating the output while in C code in one thread deactivates output from the other thread, too. This might be solvable by yet another thread which periodically polls the redirected outputs and pipes a filtered version to the original outputs, but this effort seems to be out of proportion.
# - disable_sigint does not seem to help at all. This can be tested with a simple program "disable_sigint() do; @ccall(sleep(8::Cuint)::Cuint); end" (potentially put into a package for app creation). It does not prevent interruption, as indicated (https://stackoverflow.com/a/72739765)

# Use the msg type as a type parameter instead of adding a separate field because @ccall needs a static type which a type parameter is, but a field is not.
"Specifies a ROS 2 topic by providing unique type information with the package name and the Julia msg type as well as the internally used name"
struct TopicSpec{julia_type}
    julia_name::Symbol
    package_name::String
    msg_name::Symbol
    topic_name::String
end


const PublisherSpec = TopicSpec

"""
    bindlate(T::Type, package_name, msg_name)

Define the C functions of the ROS type `package_name/msg/msg_name` for the manually defined message type `T` unless it has them, and return whether it had to.

`@addpublisher!` with `↦` defines them while it is expanded if `T` exists already. Otherwise the publisher defines them when it is created, and then needs `invokelatest` to call them.

```jldoctest
julia> mutable struct Color; r::Float32; g::Float32; b::Float32; a::Float32; end

julia> RCLC.bindlate(Color, "std_msgs", :ColorRGBA)
true

julia> RCLC.bindlate(Color, "std_msgs", :ColorRGBA)
false
```
"""
function bindlate(T::Type, package_name::AbstractString, msg_name::Symbol)
    applicable(typesupport, T) && return false
    ROSMessages.bindtype(parentmodule(T), T, package_name, "msg", String(msg_name))
    return true
end

struct Publisher{T}
    rclc_publisher::Cptr
    message::T
    finalize!::Function

    function Publisher{T}(rclc::ARclc, topic_name::AbstractString, package_name::AbstractString, msg_name::Symbol) where T
        late = bindlate(T, package_name, msg_name)
        type_support = late ? invokelatest(typesupport, T) : typesupport(T)
        rclc_publisher = allocate(CBindings.rcl_get_zero_initialized_publisher())
        # Create a reliable publisher: https://micro.ros.org/docs/tutorials/programming_rcl_rclc/pub_sub/#initialization
        @ccall_rcl_ok :librclc.rclc_publisher_init_default(rclc_publisher::Cptr, rclc.node::Cptr, type_support::Cptr, topic_name::Cstring)::Int32
        message = T()
        # This call might not be needed anymore since the specification compliant initialization in ROSMessages has been added and this only gets the pointer to the message struct. However, it could still allocate some memory in message types containing heap values like a String or a Sequence or it could modify some global variables and until documentation of these functions is available, that is hard to tell. Tests have shown, that the corresponding …__fini call is necessary to avoid a segfault. Therefore, we also keep the …__init function to not mess with something we haven't understood.
        late ? invokelatest(init!, message) : init!(message)

        finalize! = function ()
            if rclc_publisher != C_NULL
                if rclc.node != C_NULL
                    @ccall :librcutils.rcutils_reset_error()::Cvoid
                    @ccall_rcl_ok :librclc.rcl_publisher_fini(rclc_publisher::Cptr, rclc.node::Cptr)::Int32
                end
                Base.Libc.free(rclc_publisher)
            end
            return nothing
        end

        return new{T}(rclc_publisher, message, finalize!)
    end
end

function publish(p::Publisher{T})::Nothing where T
    rc = @ccall :librcl.rcl_publish(p.rclc_publisher::Cptr, p.message::Ref{T}, C_NULL::Cptr)::Int32
    rc == Integer(RCLReturnCode.OK) || println(stderr, "RCL error publishing message $(p.message)")
    return nothing
end
# Forward declare function as it currently gets generated only at runtime, but gets returned during precompilation time by the following macro without being exported.
function getpublisher end
"""
    @publish(rclc.julia_name)

Publish the message belonging to the corresponding publisher.
"""
macro publish(identifier::Expr)
    return :($publish($(identifier.args[1]), Val($(identifier.args[2])))) |> esc
end
publish(rclc::ARclc, ::Val{N}) where N = publish(getpublisher(rclc, N))

struct SubscriptionSpec{T,F}
    topic_spec::TopicSpec{T}
    callback::F
end
function SubscriptionSpec{T}(julia_name::Symbol, package_name::AbstractString, msg_name::Symbol, topic_name::AbstractString, callback) where T
    topic_spec = TopicSpec{T}(julia_name, package_name, msg_name, topic_name)
    return SubscriptionSpec{T, typeof(callback)}(topic_spec, callback)
end
Base.getproperty(x::SubscriptionSpec, s::Symbol) = s === :callback ? getfield(x, s) : getproperty(getfield(x, :topic_spec), s)

struct Subscription{T}
    message::T
    # By storing the wrapped C callback instead of the Julia function pointer it is preserved from garbage collection between adding the subscription to rclc and starting spinning. Otherwise, the callback from the C code will point to garbage collected memory jumping to either unallocated memory leading to a segmentation fault or to invalid instructions. Alternatively, the wrapper could be @eval'ed as this is done in a global context and therefore does not get garbage collected, but that is probably slower and due to variable interpolation slightly harder to read. As another alternative, a global variable could be used, but this takes additional management steps.
    wrapped_callback_c::Base.CFunction
    finalize!::Function

    function Subscription{T}(rclc::ARclc, topic_name::AbstractString, package_name::AbstractString, msg_name::Symbol, callback, julia_name::Symbol) where T
        # Create a reliable subscription: https://micro.ros.org/docs/tutorials/programming_rcl_rclc/pub_sub/#subscription
        rclc_subscription = allocate(CBindings.rcl_get_zero_initialized_subscription())
        type_support = typesupport(T)
        @ccall_rcl_ok :librclc.rclc_subscription_init_default(rclc_subscription::Cptr, rclc.node::Cptr, type_support::Cptr, topic_name::Cstring)::Int32

        # Special case PointCloud2 as it has a parametric constructor. Initialize as UInt8 until the exact type is known after receiving the first data.
        pointcloud = package_name == "sensor_msgs" && msg_name === :PointCloud2
        message = pointcloud ? T{UInt8}() : T()

        initialized = false
        # The following code is using the recommended pattern from https://docs.julialang.org/en/v1/manual/methods/#Defining-methods-in-local-scope
        wrapper = if pointcloud
            # Use a type assert although it is not necessary here. There are two reasons:
            # - providing a hint to the type inference what types we are dealing with even if the callback might not provide the necessary information (cannot really controlled by RCLC.jl)
            # - making it absolutely clear, what this closure needs to get in order to work with the @cfunction so that future code changes won't break it
            ::Ptr{T} -> try
                rclc.callback_calls += 1
                if !initialized
                    typed_message = retype_pointcloud(T, message, topic_name)
                    rclc.subscriptions[julia_name] = new{typeof(typed_message)}(typed_message, rclc.subscriptions[julia_name].wrapped_callback_c, rclc.subscriptions[julia_name].finalize!)
                    initialized = true
                end
                # The specific PointData type exists only in a new world age and might get accessed. Additionally, the properties to access the subscriptions, publishers etc. exist only in a new world age and might get accessed in the callback. Julia <= 1.11 had less strict world age semantics, so this worked without the `invokelatest`. However, Julia 1.12 works according to the spec needing `invokelatest`.
                invokelatest(callback, rclc)
                # Request the next message if playbag mode is active.
                rclc.playing && request(rclc.playbag)
            catch
                @handle_callback_exception
            finally
                return nothing
            end
        else
            # Encapsulate Julia exceptions within Julia: https://docs.julialang.org/en/v1/manual/calling-c-and-fortran-code/#Creating-C-Compatible-Julia-Function-Pointers (third note)
            ::Ptr{T} -> try
                rclc.callback_calls += 1
                # The properties to access the subscriptions, publishers etc. exist only in a new world age and might get accessed in the callback. Julia <= 1.11 had less strict world age semantics, so this worked without the `invokelatest`. However, Julia 1.12 works according to the spec needing `invokelatest`.
                invokelatest(callback, rclc)
                # Request the next message if playbag mode is active.
                rclc.playing && request(rclc.playbag)
            catch
                @handle_callback_exception
            finally
                return nothing
            end
        end
        wrapped_callback_c = @cfunction($wrapper, Cvoid, (Ptr{T},))

        @ccall_rcl_ok :librclc.rclc_executor_add_subscription(rclc.executor::Cptr, rclc_subscription::Cptr, message::Ref{T}, wrapped_callback_c::Cptr, CBindings.ON_NEW_DATA::CBindings.rclc_executor_handle_invocation_t)::Int32

        finalize! = function ()
            if rclc_subscription != C_NULL
                if rclc.node != C_NULL
                    @ccall :librcutils.rcutils_reset_error()::Cvoid
                    @ccall_rcl_ok :librclc.rcl_subscription_fini(rclc_subscription::Cptr, rclc.node::Cptr)::Int32
                end
                Base.Libc.free(rclc_subscription)
            end
            return nothing
        end

        return new{T}(message, wrapped_callback_c, finalize!)
    end
end


struct TimerSpec{F}
    period_nanoseconds::UInt64
    callback::F
end

struct Timer
    # Store wrapper so that it won't be garbage collected while in use by librclc.
    wrapped_callback_c::Base.CFunction
    finalize!::Function

    function Timer(rclc::ARclc, period_nanoseconds::UInt64, callback)
        rclc_timer = allocate(CBindings.rcl_get_zero_initialized_timer())
        wrapper = function (::Cptr, ::Clonglong)
            # Encapsulate Julia exceptions within Julia: https://docs.julialang.org/en/v1/manual/calling-c-and-fortran-code/#Creating-C-Compatible-Julia-Function-Pointers (third note)
            try
                rclc.callback_calls += 1
                # The properties to access the subscriptions, publishers etc. exist only in a new world age and might get accessed in the callback. Julia <= 1.11 had less strict world age semantics, so this worked without the `invokelatest`. However, Julia 1.12 works according to the spec needing `invokelatest`.
                invokelatest(callback, rclc)
            catch
                @handle_callback_exception
            end
            return nothing
        end
        wrapped_callback_c = @cfunction($wrapper, Cvoid, (Cptr, Clonglong))
        @ccall_rcl_ok :librclc.rclc_timer_init_default(rclc_timer::Cptr, rclc.support::Cptr, period_nanoseconds::UInt64, wrapped_callback_c::Cptr)::Int32
        @ccall_rcl_ok :librclc.rclc_executor_add_timer(rclc.executor::Cptr, rclc_timer::Cptr)::Int32

        finalize! = function ()
            if rclc.executor != C_NULL && rclc_timer != C_NULL
                @ccall :librcutils.rcutils_reset_error()::Cvoid
                @ccall_rcl_ok :librclc.rclc_executor_remove_timer(rclc.executor::Cptr, rclc_timer::Cptr)::Int32
                @ccall_rcl_ok :librclc.rcl_timer_fini(rclc_timer::Cptr)::Int32
                Base.Libc.free(rclc_timer)
            end
            return nothing
        end

        return new(wrapped_callback_c, finalize!)
    end
end


struct ClientSpec{Request, Response, Callback}
    julia_name::Symbol
    topic_name::String
    callback::Callback
end
ClientSpec{Request, Response}(julia_name::Symbol, topic_name::String, callback) where {Request, Response} =
    ClientSpec{Request, Response, typeof(callback)}(julia_name, topic_name, callback)

struct Client{Request, Response}
    rclc_client::Cptr
    request::Request
    response::Response
    seq_counter::Ref{Int64}
    wrapped_callback_c::Base.CFunction
    finalize!::Function

    function Client{Request, Response}(rclc::ARclc, topic_name::String, callback) where {Request, Response}
        allocator = unsafe_load(Ptr{CBindings.rcl_allocator_t}(rclc.allocator))
        allocate_client = allocator.allocate
        rclc_client = @ccall $allocate_client(sizeof(CBindings.rcl_client_t)::Csize_t, allocator.state::Cptr)::Ptr{CBindings.rcl_client_t}
        rclc_client == C_NULL && throw(OutOfMemoryError())
        unsafe_store!(rclc_client, CBindings.rcl_get_zero_initialized_client())
        type_support = service_typesupport(Request)
        @ccall_rcl_ok :librclc.rclc_client_init_default(rclc_client::Cptr, rclc.node::Cptr, type_support::Cptr, topic_name::Cstring)::Cint

        # Encapsulate Julia exceptions within Julia: https://docs.julialang.org/en/v1/manual/calling-c-and-fortran-code/#Creating-C-Compatible-Julia-Function-Pointers (third note)
        wrapper = ::Ptr{Response} -> try
            rclc.callback_calls += 1
            # The properties to access the subscriptions, publishers etc. exist only in a new world age and might get accessed in the callback. Julia <= 1.11 had less strict world age semantics, so this worked without the `invokelatest`. However, Julia 1.12 works according to the spec needing `invokelatest`.
            invokelatest(callback, rclc)
        catch e
            e isa InterruptException || e isa LoadError && e.error isa InterruptException ? exit(0) : println(stderr, "Julia exception in $callback: $e")
        finally
            return nothing
        end

        wrapped_callback_c = @cfunction($wrapper, Cvoid, (Ptr{Response},))

        request = Request()
        init!(request)
        response = Response()
        init!(response)

        @ccall_rcl_ok :librclc.rclc_executor_add_client(rclc.executor::Cptr, rclc_client::Cptr, response::Ref{Response}, wrapped_callback_c::Cptr)::Cint

        finalize! = function ()
            fini!(request)
            fini!(response)
            if rclc_client != C_NULL
                if rclc.node != C_NULL
                    @ccall :librcutils.rcutils_reset_error()::Cvoid
                    @ccall_rcl_ok :librclc.rcl_client_fini(rclc_client::Cptr, rclc.node::Cptr)::Cint
                end
                deallocate = allocator.deallocate
                @ccall $deallocate(rclc_client::Cptr, allocator.state::Cptr)::Cvoid
            end
            return nothing
        end

        return new{Request, Response}(rclc_client, request, response, Ref{Int64}(), wrapped_callback_c, finalize!)
    end
end

function request(c::Client{Request})::Nothing where Request
    rc = @ccall :librcl.rcl_send_request(c.rclc_client::Cptr, c.request::Ref{Request}, c.seq_counter::Ref{Int64})::Int32
    rc == Integer(RCLReturnCode.OK) || println(stderr, "RCL error $rc sending request $(c.request)")
    return nothing
end


# Idea: The callbacks might not get the Rclc struct, but a separate struct constructed at end of precompilation time with only relevant data structures during run-time, i.e. all the publisher messages, all the subscriptions (to keep it simple and not block some future use cases and this also seems to be the default for C++ and Python) and possible the timers if there is any valuable information in that (probably last call).
@kwdef mutable struct Rclc{Node<:Val, G} <: ARclc
    ready::Bool = false
    stopped::Bool = false
    playing::Bool = false
    namespace::String = ""
    nodename::String = ""
    support::Cptr = C_NULL
    allocator::Cptr = C_NULL
    node::Cptr = C_NULL
    executor::Cptr = C_NULL
    publishers::Dict{Symbol, Publisher} = Dict{Symbol, Publisher}()
    subscriptions::Dict{Symbol, Subscription} = Dict{Symbol, Subscription}()
    timers::Vector{Timer} = Timer[]
    clients::Dict{Symbol, Client} = Dict{Symbol, Client}()
    publisher_specs::Vector{PublisherSpec} = PublisherSpec[]
    subscription_specs::Vector{SubscriptionSpec} = SubscriptionSpec[]
    timer_specs::Vector{TimerSpec} = TimerSpec[]
    client_specs::Vector{ClientSpec} = ClientSpec[]
    callback_calls::Int = 0
    finalize!::Function = () -> nothing
end
Rclc{T,G}(nodename::AbstractString) where {T<:Val, G} = (check_gc_safe(G); Rclc{T,G}(; nodename))
Rclc{T,G}(namespace::AbstractString, nodename::AbstractString) where {T<:Val,G} = (check_gc_safe(G); Rclc{T,G}(; namespace, nodename))
gc_safe_spin(::Rclc{N,G}) where {N,G} = G
Base.broadcastable(rclc::ARclc) = Ref(rclc)

"""
Create an Rclc object. The optional `gc_safe` argument (a literal `true` or `false`) makes all spinning of this node GC-safe, see [`spin!`](@ref).
"""
macro Rclc end

macro Rclc(nodename::Union{Symbol, String}, gc_safe::Bool=false)
    type = Val{nodename |> Symbol}
    return :($Rclc{$type, $gc_safe}($nodename)) |> esc
end

"""
    @Rclc(f, nodename::Union{Symbol, String}, gc_safe::Bool=false)

Support the do-block syntax with automatic management of the rclc resources.
For a usage example see [`RCLC`](@ref).
"""
macro Rclc(f::Expr, nodename::Union{Symbol, String}, gc_safe::Bool=false)
    rclc = f.args[1].args[1]

    return quote
        # Construct the Rclc object outside the `try` so that the variable is guaranteed to be defined in the `catch`/`else` blocks. The constructor only allocates a Julia struct (no C resources), so it cannot leave anything to clean up if it throws.
        $rclc = @Rclc($nodename, $gc_safe)
        # Finalize in all cases except if there is an InterruptException as then finalizers can fail and are unnecessary anyway.
        try
            $f($rclc)
        catch e
            e isa InterruptException || e isa LoadError && e.error isa InterruptException || $rclc.finalize!()
            rethrow(e)
        else
            $rclc.finalize!()
        end
    end |> esc
end


"Adds a publisher to the provided Rclc object. A Julia type compatible to the ROS type identified by the package name and the type's name needs to exist, typically by calling @importrosmsg first.."
function addpublisher!(rclc::ARclc, (; julia_name, package_name, msg_name, topic_name)::PublisherSpec{T}) where T
    rclc.publishers[julia_name] = Publisher{T}(rclc, topic_name, package_name, msg_name)
    return rclc
end

"Import a ROS message as a Julia struct and add a publisher to the rclc object using that."
macro addpublisher! end

"""
    @addpublisher!(rclc, julia_name, package_name, msg_name, topic_name)
    @addpublisher!(rclc, julia_name, package_name, msg_name, "topic_name")
"""
macro addpublisher!(rclc::Symbol, julia_name::Symbol, package_name::Symbol, msg_name::Symbol, topic_name::Union{Symbol, String})
    T = importrosmsg(__module__, String(package_name), "msg", String(msg_name); mutable = true)
    return :($push!(Base.getproperty($rclc, :publisher_specs), $PublisherSpec{$T}($(julia_name |> QuoteNode), $(package_name |> String), $(msg_name |> QuoteNode), $topic_name))) |> esc
end

"""
    @addpublisher!(rclc, julia_name, package_name, msg_name, julia_type, topic_name)
    @addpublisher!(rclc, julia_name, package_name, msg_name, julia_type, "topic_name")
"""
macro addpublisher!(rclc::Symbol, julia_name::Symbol, package_name::Symbol, msg_name::Symbol, julia_type::Symbol, topic_name::Union{Symbol, String})
    isdefined(__module__, julia_type) && ROSMessages.bindtype(__module__, getglobal(__module__, julia_type), String(package_name), "msg", String(msg_name))
    return :($push!(Base.getproperty($rclc, :publisher_specs), $PublisherSpec{$julia_type}($(julia_name |> QuoteNode), $(package_name |> String), $(msg_name |> QuoteNode), $topic_name))) |> esc
end

"""
    @addpublisher! rclc.julia_name::package_name/msg_name = "topic_name"
    @addpublisher! rclc.julia_name::package_name/msg_name↦julia_type = "topic_name"

`topic_name` can be either a literal `String` or a variable name containing a `String`.
"""
macro addpublisher!(spec::Expr)
    @assert spec.head == :(=)

    if spec.args[1].args[1] === :/ # first syntax with import
        rclc = spec.args[1].args[2].args[1].args[1]
        julia_name = spec.args[1].args[2].args[1].args[2].value
        topic_name = spec.args[2].args[2]
        package_name = spec.args[1].args[2].args[2]
        msg_name = spec.args[1].args[3]
        return :(@addpublisher!($rclc, $julia_name, $package_name, $msg_name, $topic_name)) |> esc
    else # second syntax without import
        rclc = spec.args[1].args[2].args[2].args[1].args[1]
        julia_name = spec.args[1].args[2].args[2].args[1].args[2].value
        package_name = spec.args[1].args[2].args[2].args[2]
        msg_name = spec.args[1].args[2].args[3]
        julia_type = spec.args[1].args[3]
        topic_name = spec.args[2].args[2]
        return :(@addpublisher!($rclc, $julia_name, $package_name, $msg_name, $julia_type, $topic_name)) |> esc
    end
end


"Adds a subscription to the provided Rclc object. A Julia type compatible to the ROS type identified by the package name and the type's name needs to exist, typically by calling @importrosmsg first."
function addsubscription!(rclc::ARclc, (; julia_name, package_name, msg_name, topic_name, callback)::SubscriptionSpec{T}) where T
    rclc.subscriptions[julia_name] = Subscription{T}(rclc, topic_name, package_name, msg_name, callback, julia_name)
    return rclc
end

"Import a ROS message as a Julia struct and add a subscription to the rclc object using that."
macro addsubscription! end

"""
    @addsubscription!(rclc, julia_name, package_name, msg_name, topic_name, callback)
    @addsubscription!(rclc, julia_name, package_name, msg_name, "topic_name", callback)
"""
macro addsubscription!(rclc::Symbol, julia_name::Symbol, package_name::Symbol, msg_name::Symbol, topic_name::Union{Symbol, String}, callback)
    # TODO: Ideally this would create an immutable struct. However, this results in an invalid pointer in realloc, because it is not supported, yet.
    T = if (package_name, msg_name) == (:sensor_msgs, :PointCloud2)
        # The type parameter is the `PointData` type, which is only known after receiving the first message.
        name = importrosmsg(__module__, "sensor_msgs", "msg", "PointCloud2"; mutable = true, params = Any[:T], supertype = :(AbstractVector{T}))
        prepare_pointcloud2!(__module__, name)
        name
    else
        importrosmsg(__module__, String(package_name), "msg", String(msg_name); mutable = true)
    end
    return :($push!(Base.getproperty($rclc, :subscription_specs), $SubscriptionSpec{$T}($(julia_name |> QuoteNode), $(package_name |> String), $(msg_name |> QuoteNode), $topic_name, $callback))) |> esc
end

"""
    rclc.julia_name::package_name/msg_name = topic_name: function_name
    rclc.julia_name::package_name/msg_name = "topic_name": function_name
"""
macro addsubscription!(spec::Expr)
    @assert spec.head == :(=)

    rclc = spec.args[1].args[2].args[1].args[1]
    julia_name = spec.args[1].args[2].args[1].args[2].value
    topic_name = spec.args[2].args[2].args[2]
    package_name = spec.args[1].args[2].args[2]
    msg_name = spec.args[1].args[3]
    # callback is either a Symbol (function name) or an Expr (inline lambda definition) which gets evaluated within the caller's scope when the macro returns before addsubscription! is called
    callback = spec.args[2].args[2].args[3]
    return :(@addsubscription!($rclc, $julia_name, $package_name, $msg_name, $topic_name, $callback)) |> esc
end


function addtimer!(rclc::ARclc, (; period_nanoseconds, callback)::TimerSpec)
    push!(rclc.timers, Timer(rclc, period_nanoseconds, callback))
    return rclc
end

"Add a timer that calls `callback` every `period_seconds` seconds."
macro addtimer!(rclc::Symbol, period_seconds::Real, callback)
    period_nanoseconds = round(UInt64, 1_000_000_000 * period_seconds)
    return :($push!(Base.getproperty($rclc, :timer_specs), $TimerSpec($period_nanoseconds, $callback))) |> esc
end


# "Adds a client to the provided Rclc object. The Julia types compatible to the ROS client's request and response type need to exist, typically by calling @importrosmsg first."
function addclient!(rclc::ARclc, (; julia_name, topic_name, callback)::ClientSpec{Request, Response}) where {Request, Response}
    rclc.clients[julia_name] = Client{Request, Response}(rclc, topic_name, callback)
    return rclc
end

"Import a ROS message as a Julia struct and add a subscription to the Rclc object using that."
macro addclient! end

"""
    @addclient(rclc, julia_name, package_name, msg_name, topic_name, callback)
    @addclient(rclc, julia_name, package_name, msg_name, "topic_name", callback)
"""
macro addclient!(rclc::Symbol, julia_name::String, package_name::String, msg_name::String, topic_name::Union{Symbol, String}, callback)
    # TODO: Ideally this would create an immutable struct for Response.
    request_name, response_name = importrosmsg(__module__, package_name, "srv", msg_name; mutable = true)
    return :($push!($rclc.client_specs, $ClientSpec{$request_name, $response_name}($(julia_name |> Symbol |> QuoteNode), $topic_name, $callback))) |> esc
end

"""
    @addclient! rclc.julia_name::package_name/msg_name = topic_name: function_name
    @addclient! rclc.julia_name::package_name/msg_name = "topic_name": function_name
"""
macro addclient!(spec::Expr)
    @assert spec.head == :(=)

    rclc = spec.args[1].args[2].args[1].args[1]
    julia_name = spec.args[1].args[2].args[1].args[2].value
    topic_name = spec.args[2].args[2].args[2]
    package_name = spec.args[1].args[2].args[2]
    msg_name = spec.args[1].args[3]
    # callback is either a Symbol (function name) or an Expr (inline lambda definition) which gets evaluated within the caller's scope when the macro returns before addclient! is called
    callback = spec.args[2].args[2].args[3]
    return :(@addclient!($rclc, $(julia_name |> String), $(package_name |> String), $(msg_name |> String), $topic_name, $callback)) |> esc
end

function prepare!(rclc::ARclc)
    # A second call to `prepare!` would overwrite the pointers stored in `Rclc` and orphan the previous allocations, leaking their DDS participant, which crashes during process teardown. An `Rclc` object is therefore prepared at most once. (A `finalize!`-then-`prepare!` restart with an identical configuration could be supported later by also clearing `ready` in `finalize!`.)
    rclc.ready && "`prepare!` called on an already-prepared `Rclc` object." |> ArgumentError |> throw

    # Initialize basic rclc structs
    rclc.support = allocate(CBindings.rclc_support_t)
    rclc.allocator = allocate(CBindings.rcutils_get_default_allocator())
    # Julia separates the command name from its arguments for logical reasons, but C expects them combined, so fulfill C's wish.
    pushfirst!(ARGS, PROGRAM_FILE)
    @ccall_rcl_ok :librclc.rclc_support_init(rclc.support::Cptr, length(ARGS)::Int32, ARGS::Ptr{Ptr{UInt8}}, rclc.allocator::Cptr)::Int32

    # Create node
    rclc.node = allocate(CBindings.rcl_get_zero_initialized_node())
    @ccall_rcl_ok :librclc.rclc_node_init_default(rclc.node::Cptr, rclc.nodename::Cstring, rclc.namespace::Cstring, rclc.support::Cptr)::Int32

    # Configuration of RCL Executor
    rclc.executor = allocate(CBindings.rclc_executor_get_zero_initialized_executor())

    context = Ptr{CBindings.rclc_support_t}(rclc.support).context
    nhandles = length(rclc.subscription_specs) + length(rclc.timer_specs) + length(rclc.client_specs)
    @ccall_rcl_ok :librclc.rclc_executor_init(rclc.executor::Cptr, context::Cptr, nhandles::Csize_t, rclc.allocator::Cptr)::Cint

    rclc.finalize! = function ()
        # Finalize each entity group and immediately drop it, so a repeated finalize! does not run their C finalizers a second time.
        foreach(s -> s.finalize!(), rclc.subscriptions |> values)
        empty!(rclc.subscriptions)
        foreach(p -> p.finalize!(), rclc.publishers |> values)
        empty!(rclc.publishers)
        foreach(t -> t.finalize!(), rclc.timers)
        empty!(rclc.timers)
        foreach(c -> c.finalize!(), rclc.clients |> values)
        empty!(rclc.clients)

        @ccall :librcutils.rcutils_reset_error()::Cvoid
        # Free each resource and immediately clear its pointer, so a repeated finalize! is a safe no-op
        # instead of a double free.
        if rclc.executor != C_NULL
            @ccall_rcl_ok :librclc.rclc_executor_fini(rclc.executor::Cptr)::Int32
            Base.Libc.free(rclc.executor)
            rclc.executor = C_NULL
        end
        if rclc.node != C_NULL
            @ccall_rcl_ok :librclc.rcl_node_fini(rclc.node::Cptr)::Int32
            Base.Libc.free(rclc.node)
            rclc.node = C_NULL
        end
        if rclc.support != C_NULL
            @ccall_rcl_ok :librclc.rclc_support_fini(rclc.support::Cptr)::Int32
            Base.Libc.free(rclc.support)
            rclc.support = C_NULL
        end
        if rclc.allocator != C_NULL
            Base.Libc.free(rclc.allocator)
            rclc.allocator = C_NULL
        end

        return nothing
    end

    addpublisher!.(rclc, rclc.publisher_specs)
    addsubscription!.(rclc, rclc.subscription_specs)
    addtimer!.(rclc, rclc.timer_specs)
    addclient!.(rclc, rclc.client_specs)

    # TODO: Change `prepare_accessors!` to work on the `…_specs` variables. Then the above `add…!` methods could be called with invokelatest and therefore, the callbacks would not need to call `invokelatest` every time.
    prepare_accessors!(rclc)

    rclc.ready = true

    return rclc
end

# Just before spinning *in the C library* compile the code to have a very fast access to the publisher and to the messages
function prepare_accessors!(rclc::ARclc)
    type = Val{rclc.nodename |> Symbol}

    # The following code assumes types with sharing semantics. For publishers and subscriptions, this means the outermost message type is mutable. For clients, it means that the `Client` type itself has its only mutable value as a `RefValue`.
    # TODO: To support immutable message types, instead of storing the type directly in `Rclc`, a correctly typed `RefValue` would need to be stored.
    @eval function Base.getproperty(rclc::Rclc{$type, G}, s::Symbol) where G
        $((:(s == $(key |> QuoteNode) && return $(val.message)) for type=(:publishers, :subscriptions) for (key, val)=getfield(rclc, type))...)
        $((:(s == $(key |> QuoteNode) && return $val) for (key, val)=rclc.clients)...)
        return getfield(rclc, s)
    end

    @eval function getpublisher(rclc::Rclc{$type, G}, s::Symbol) where G
        $((:(s == $(key |> QuoteNode) && return $val) for (key, val)=rclc.publishers)...)
        lazy"No publisher $s known." |> ArgumentError |> throw
    end

    foreach(rclc.publishers |> values) do value
        precompile(Tuple{typeof(Base.getproperty), value |> typeof, Symbol})
        precompile(Tuple{typeof(RCLC.getpublisher), value.message |> typeof})
    end
    foreach(rclc.subscriptions |> values) do value
        precompile(Tuple{typeof(Base.getproperty), value |> typeof, Symbol})
    end
    foreach(rclc.clients |> values) do value
        precompile(Tuple{typeof(Base.getproperty), value |> typeof, Symbol})
    end
end


"""
    spin!(rclc::ARclc, callback_calls)

Spin multiple times until callback_calls number of callbacks have been called.

The number of called callbacks is the sum of called subscriptions, timers and clients callbacks.

Wait until data is available and then spin once on that data. If multiple data values are
available the callbacks are called multiple times when trying to spin once. This means in
general the method can overshoot, i.e more than the specified number of callbacks can be
called if the data is received faster than it is processed.
"""
function spin!(rclc::ARclc, iterations::Real)
    rclc.ready || prepare!(rclc)
    spin_ready!(rclc, iterations)
end
# Split function into two, as `spin_ready!` shall be allocation-free, while `spin!` does not need to be.
# TODO: prepare! should have a RclcSpecification object as the input and return the Rclc object. This would be cleaner and would allow `spin_ready!` to be a method of `spin!` as it should be. Then this method would be exported and the user could call a GC run between `prepare!` and `spin_ready!`.
# With a GC-safe node, a collection on another thread does not wait for the executor to leave spin_some,
# which can block for up to 100 ms while idle.
function spin_ready!(rclc::ARclc, iterations::Real)
    rclc.stopped = false

    # Loop in Julia instead of in librclc to provide other tasks (e.g. other executors) the opportunity to run if there is only a single thread. If no callback is called, return after a 100 ms timeout, which is also librclc's default. Use the callback call counter to be able to use interruptable code. The `yield()` at the end of each cycle lets the scheduler switch to another task, which is important if there are more tasks than threads.
    target_callback_calls = rclc.callback_calls + iterations
    # `rclc.playing` is fixed for the whole spin session (set once before the first spin), so branch on it here instead of inside the hot loop: the online path stays a tight strict loop, while bag replay uses a variant that tolerates the transient take race.
    if rclc.playing
        # A service client can be flagged ready while its response is not yet takeable (RCL_RET_CLIENT_TAKE_FAILED). During replay reproducibility outranks timing, so re-spin and take it later rather than dropping or skipping the message: no callback runs, so the loop retries on its own. `retrying` arms `retry_deadline` on the first failure of a run so a permanently stuck take still aborts.
        retrying = false
        retry_deadline = 0.0
        while rclc.callback_calls < target_callback_calls && !rclc.stopped
            result = spin_some(rclc.executor, UInt64(100_000_000), gc_safe_spin(rclc))
            if result == Integer(RCLReturnCode.CLIENT_TAKE_FAILED)
                retrying || (retry_deadline = time() + SPIN_TAKE_RETRY_SECONDS)
                retrying = true
                time() < retry_deadline || throw_spin_retry_error(result)
            else
                retrying = false
                result == Integer(RCLReturnCode.OK) || throw_rcl_error(":librclc.rclc_executor_spin_some", result)
            end
            yield()
        end
    else
        # Online, any non-OK result is a failure: a retried message would arrive late and violate the realtime constraints.
        while rclc.callback_calls < target_callback_calls && !rclc.stopped
            result = spin_some(rclc.executor, UInt64(100_000_000), gc_safe_spin(rclc))
            result == Integer(RCLReturnCode.OK) || throw_rcl_error(":librclc.rclc_executor_spin_some", result)
            yield()
        end
    end

    return rclc
end

"""
    spin!(rclc::ARclc)

Spin until stop! is called.
"""
spin!(rclc::ARclc) = spin!(rclc, Inf64)
spin_ready!(rclc::ARclc) = spin_ready!(rclc, Inf64)

# Currently just return the expression to call the corresponding function. However, this allows, e.g., creating the necessary code to access the specific publishers/subscriptions/timers using properties during precompilation.
macro spin!(rclc::Union{Symbol, Expr})
    return :($spin!($rclc)) |> esc
end
macro spin!(rclc::Union{Symbol, Expr}, iterations)
    return :($spin!($rclc, $iterations)) |> esc
end
macro spin_ready!(rclc::Union{Symbol, Expr})
    return :($spin_ready!($rclc)) |> esc
end
macro spin_ready!(rclc::Union{Symbol, Expr}, iterations)
    return :($spin_ready!($rclc, $iterations)) |> esc
end

stop!(rclc::ARclc) = rclc.stopped = true

# TODO: Move content of RCLC.jl into different files, so that the position of this include is not surprising.
include("bag.jl")

# TODO
# A simulation is when the same code is run again on the recording which is useful for debugging or evaluation. A resimulation is when different code is run on the recorded data. The resimulation shall use the same topics, mapping (see below) and ROS message definitions as the original simulation.
# To ensure accurate resimulation, each handle (subscriptions, timers, clients) requires a (explicitly or implicitly provided) mapping of read topics to written topics using their `julia_name`s:
# - clients should be ignored for the moment
# - timers shall not access any messages of subscribed topics, so this should be read_publishers↦written_publishers, which are defined as tuples (read_topics…)↦(written_topics…)
# - subscriptions shall only access messages of their own subscribed topics and as they should always do so, this should also be defined as read_publishers↦written_publishers by the user, but in terms of dependency management it should be (read_subscribtion, read_publishers…)↦(written_publishers…)
# A handle can be calculated if all their read messages are valid. A read message is valid if it has been received by the player, but it has not been invalidated by a handle who would have been run and written to that message. To implement this, the code during runtime needs to ensure that the smallest time stamp of all written messages is larger than the largest time stamp of all read messages. The problem simplifies enormously if all written messages have the same time stamp, which is assumed to be true in the following.
# A handle shall then be calculated during resimulation if all their read messages are valid and their output message time is reached (using the time stamp of the published message from the mapping as the handle's callback time). It follows that during resimulation the handles are only called at their outputs' message time.
# It follows, that each handle needs to update the time stamps of all their written messages. This implies that clock support is required first to implement the accurate simulation.
# It also follows, that RCLC additionally needs to initially (and temporarily) subscribe to all topics which are written, but not read.
#
# As an example, a node with the following two dependencies:
#
# subscription: (input,state)↦(state)
# timer: (state,interface)↦(state,interface)
#
# Therefore, there will be three topics to which the node subscribes anyway, so no additional initial subscription is needed. As both handles have two read topics, it follows, that nothing can be calculated, when only messages of one topic have arrived. They all need to be ignored beside the last one before a message from a different topic arrives. Therefore, in the following all the initial messages from one topic are reduced to a single one. The regular simulation can only be started when at least one message from all written topics has arrived. Until then, the other messages can be saved and the other handles can already be calculated when they are due.
#
# We need to avoid naming conflicts to not subscribe on our simulation-output, where `ros2 bag play --remap` should be useful. We would need to check whether it makes more sense to use `ros2 bag play --clock` as this would support larger simulations with other components or whether that does not work because it might not realize the non-uniform playback. What might complicate things is that [rclc does not really support ROS Time](https://github.com/search?q=repo%3Aros2%2Frclc%20clock&type=code), only somehow uses code from [rcl](https://github.com/ros2/rcl/blob/659734c9d6a0ecdee6f0b8850f6d04e0b4c918ca/rcl/include/rcl/time.h#L50).
