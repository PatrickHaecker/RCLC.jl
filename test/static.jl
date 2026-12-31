module StaticInterfaceTests

using RCLC
using Test

include("service_fixture.jl")

@importrosmsg std_msgs/UInt8 as Octet
function receive! end
function reply! end

@ROSNode TestNode begin
    @publisher output::Octet
    @subscription input::Octet = receive!
    @timer tick
    @client trigger::std_srvs/Trigger = reply!
end

mutable struct State
    sent::Int
    received::Int
    replies::Int
    last::UInt8
end
State() = State(0, 0, 0, 0)
receive!(node::TestNode, state::State) = (state.received += 1; state.last = node.input.data; nothing)
reply!(node::TestNode, state::State) = (state.replies += 1; nothing)
function tick!(node::TestNode, state::State)
    state.sent += 1
    node.output.data = state.sent % UInt8
    @publish node.output
    return nothing
end

function run_node(body::B, state::State, topic; policy=ContinueOnError(), gc_safe=false) where B
    TestNode(body, "static_interface_test";
        output = topic, input = @callback(topic(state)),
        tick = @callback(0.01 => tick!(state)), trigger = @callback("/static_trigger"(state)),
        error_policy = policy, gc_safe)
end

@testset "Callback syntax" begin
    state = State()
    topic = "/static_callback"
    configured = @callback topic(state)
    explicit = @callback topic => tick!(state)
    @test configured == (value=topic, args=(state,))
    @test explicit.callback === tick!
    @test explicit.args === (state,)
    @test (@callback topic()).args === ()
    period = 0.1
    @test (@callback period(state)).value == 0.1
    @test_throws ArgumentError macroexpand(@__MODULE__, :(@callback 0.1(state)))
    @test_throws MethodError macroexpand(@__MODULE__, :(@callback topic))
    @test_throws MethodError macroexpand(@__MODULE__, :(@ROSNode 1 begin end))
    @test_throws MethodError macroexpand(@__MODULE__, :(@ROSNode InvalidNode 1))
    @test_throws ArgumentError macroexpand(@__MODULE__, :(@ROSNode InvalidNode begin
        @publisher output::Octet
        @publisher output::Octet
    end))
end

@testset "Static ROS lifecycle" begin
    state = State()
    closed = run_node(state, "/static_interface_test") do node
        @test node.ready
        @test propertynames(node) == (:output, :input, :tick, :trigger, :ready, :stopped, :callback_calls, :error_count, :cleanup_error, :last_error)
        @test !node.stopped
        @test node.callback_calls == 0
        @test isnothing(node.last_error)
        @test node.output isa Octet
        @test node.trigger.request isa Trigger_Request
        @test !hasfield(typeof(node), :publisher_specs)
        GC.gc()
        deadline = time() + 5
        while state.received < 2 && time() < deadline
            spin!(node, 1)
        end
        @test state.sent > 0
        @test state.received >= 2
        @test node.error_count == 0
        @test_throws ArgumentError prepare!(node)
        @test_throws ArgumentError spin!(node, "/not_a_static_bag")
        @test (@inferred RCLC.dispatch_callback(node, RCLC.entity(node, Val(:input)))) === nothing
        allocations(n, entry) = @allocated RCLC.dispatch_callback(n, entry)
        input = RCLC.entity(node, Val(:input))
        allocations(node, input)
        @test allocations(node, input) == 0
        client = node.trigger
        with_trigger_server(node, Trigger_Request, Trigger_Response, "/static_trigger") do executor
            wait_for_service(node, client)
            @test request(client) === nothing
            reply_deadline = time_ns() + UInt64(5_000_000_000)
            while state.replies == 0 && time_ns() < reply_deadline
                spin_service(executor)
                spin!(node, 1)
            end
        end
        @test state.replies == 1
        @test client.response.success
        return node
    end
    @test !closed.ready
    @test RCLC.resources(closed).native.closed
    @test closed.cleanup_error == 0
    @test close(closed) === nothing
    @test_throws ArgumentError @publish closed.output
    @test_throws ArgumentError spin!(closed)
    reordered = TestNode(identity, "static_reordered";
        trigger = @callback("/trigger"(state)), tick = @callback(1.0 => tick!(state)),
        input = @callback("/reordered"(state)), output = "/reordered")
    @test typeof(reordered) === typeof(closed)
    @test RCLC.resources(reordered).native.closed
end

@testset "Independent same-type instances" begin
    first, second = State(), State()
    run_node(first, "/static_first") do a
        run_node(second, "/static_second") do b
            @test typeof(a) === typeof(b)
            @test a.output !== b.output
            @test RCLC.resources(a).native !== RCLC.resources(b).native
            @test RCLC.resources(a).execution !== RCLC.resources(b).execution
            @test RCLC.resources(a).failures !== RCLC.resources(b).failures
            @test RCLC.resources(a).native.node != RCLC.resources(b).native.node
            GC.gc()
            RCLC.dispatch_callback(a, RCLC.entity(a, Val(:input)))
            @test first.received == 1
            @test second.received == 0
            @test a.callback_calls == 1
            @test b.callback_calls == 0
            stop!(a)
            @test a.stopped
            @test !b.stopped
            RCLC.dispatch_callback(b, RCLC.entity(b, Val(:input)))
            @test second.received == 1
        end
        @test a.ready
    end
end

@ROSNode ErrorNode begin
    @timer tick
end
mutable struct ErrorState
    calls::Int
end
function error_tick!(node::ErrorNode, state::ErrorState)
    state.calls += 1
    state.calls == 1 && error("Expected callback failure")
    state.calls == 3 && stop!(node)
    return nothing
end
interrupt_tick!(node::ErrorNode) = throw(InterruptException())

@importrosmsg std_msgs/String as TextMessage
function memory_reply! end
@ROSNode BorrowedNode begin
    @publisher output::TextMessage
    @client parameters::rcl_interfaces/GetParameters = memory_reply!
end
memory_reply!(node::BorrowedNode) = nothing

@testset "Borrowed outgoing buffers" begin
    text = "borrowed_" * string(time_ns())
    names = [ROSString(text)]
    GC.@preserve text names begin
        BorrowedNode("static_borrowed"; output = "/static_borrowed",
                parameters = @callback("/static_parameters"())) do node
            @test @publish(node.output) === nothing
            node.output.data = ROSString(text)
            node.parameters.request.names = Sequence(pointer(names), UInt(length(names)), UInt(length(names)))
            GC.gc()
            @test @publish(node.output) === nothing
            @test request(node.parameters) === nothing
        end
        @test unsafe_string(names[1]) == text
    end
end

@testset "GC-safe spinning" begin
    state = State()
    @static if VERSION >= v"1.12"
        run_node(state, "/static_gc_safe_test"; gc_safe=true) do node
            @test RCLC.gc_safe_spin(node)
            spin!(node, 1)
            @test node.callback_calls >= 1
            @test state.sent >= 1
        end
    else
        @test_throws ArgumentError run_node(identity, state, "/static_gc_safe_test"; gc_safe=true)
    end
    run_node(state, "/static_gc_unsafe_test") do node
        @test !RCLC.gc_safe_spin(node)
    end
end

@testset "Continue and stop error policies" begin
    state = ErrorState(0)
    ErrorNode("static_continue"; tick = @callback(0.001 => error_tick!(state))) do node
        spin!(node)
        @test state.calls == 3
        @test node.error_count == 1
        @test node.last_error.exception isa ErrorException
        @test !isempty(node.last_error.backtrace)
        @test node.stopped
        @test !RCLC.resources(node).execution.interrupted
        @test spin!(node, 0) === node
        @test !node.stopped
        @test state.calls == 3
        @test node.error_count == 1
    end
    state = ErrorState(0)
    resources = Ref{RCLC.StaticResources}()
    @test_throws ErrorException ErrorNode("static_stop";
            tick = @callback(0.001 => error_tick!(state)), error_policy = StopAndPropagate()) do node
        resources[] = RCLC.resources(node)
        spin!(node)
    end
    @test state.calls == 1
    native = resources[].native
    @test native.closed
    @test native.support == native.allocator == native.node == native.executor == C_NULL
    @test !native.support_initialized && !native.node_initialized && !native.executor_initialized
    @test resources[].execution.stopped
    @test !resources[].execution.interrupted
    @test resources[].failures.error_count == 1
    @test_throws InterruptException ErrorNode("static_interrupt";
            tick = @callback(0.001 => interrupt_tick!())) do node
        resources[] = RCLC.resources(node)
        spin!(node)
    end
    @test resources[].native.closed
    @test resources[].execution.stopped && resources[].execution.interrupted
    @test resources[].failures.error_count == 0
    @test isnothing(resources[].failures.last_error)
end

@testset "Latched callback failure" begin
    state = ErrorState(0)
    ErrorNode("static_latched_failure";
            tick = @callback(1.0 => error_tick!(state)), error_policy = StopAndPropagate()) do node
        entry = RCLC.entity(node, Val(:tick))
        RCLC.dispatch_callback(node, entry)
        failure = node.last_error
        @test node.stopped
        @test node.error_count == 1
        RCLC.dispatch_callback(node, entry)
        @test state.calls == 1
        @test node.callback_calls == 1
        @test node.last_error === failure
        @test_throws ErrorException spin!(node, 0)
    end
end

@testset "Cleanup failure state" begin
    resources = Ref{RCLC.StaticResources}()
    @test_throws ErrorException("ROS finalization failed; see node.cleanup_error.") ErrorNode("static_cleanup_failure";
            tick = @callback(1.0 => interrupt_tick!())) do node
        resources[] = RCLC.resources(node)
        RCLC.record_cleanup_error(node, Cint(1))
        RCLC.record_cleanup_error(node, Integer(RCLC.RCLReturnCode.OK))
        RCLC.record_cleanup_error(node, Cint(2))
        @test node.cleanup_error == 1
        @test node.error_count == 0
        @test isnothing(node.last_error)
    end
    native = resources[].native
    @test native.closed && !native.ready
    @test native.support == native.allocator == native.node == native.executor == C_NULL
    @test !native.support_initialized && !native.node_initialized && !native.executor_initialized
    @test resources[].failures.cleanup_error == 1
    @test !resources[].execution.stopped && !resources[].execution.interrupted
end

@testset "Configuration validation and cleanup" begin
    state = ErrorState(0)
    @test_throws ArgumentError ErrorNode(identity, "missing")
    @test_throws ArgumentError ErrorNode(identity, "extra"; tick = @callback(0.1 => error_tick!(state)), extra = 1)
    @test_throws ArgumentError ErrorNode(identity, "negative"; tick = @callback(-0.1 => error_tick!(state)))
    @test_throws ArgumentError ErrorNode(identity, "missing_function"; tick = (value = 0.1, args = (state,)))
    @test_throws ArgumentError ErrorNode(identity, "bad_arity"; tick = @callback(0.1 => identity(state)))
    @test_throws TypeError ErrorNode(identity, "unsupported_policy"; tick = @callback(0.1 => error_tick!(state)), error_policy = 1)
    reordered = ErrorNode(identity, "reordered"; tick = (args = (state,), callback = error_tick!, value = 1.0))
    @test RCLC.resources(reordered).native.closed
    resources = Ref{RCLC.StaticResources}()
    @test_throws ErrorException ErrorNode("static_body_error"; tick = @callback(1.0 => error_tick!(state))) do node
        resources[] = RCLC.resources(node)
        error("Expected body failure")
    end
    @test resources[].native.closed
    called = Ref(false)
    # Redirect `stderr`, because otherwise CI shows a red error output for expected failures.
    redirect_stderr(devnull) do
        @test_throws ErrorException TestNode("static_partial_failure";
                output = "invalid topic", input = @callback("/valid"(State())),
                tick = @callback(0.1 => tick!(State())), trigger = @callback("/trigger"(State()))) do node
            called[] = true
        end
    end
    @test !called[]
end

end
