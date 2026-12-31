@testset "Generated native bindings" begin
    C = RCLC.CBindings
    @test RCLC.RCLReturnCode.OK isa RCLC.RCLReturnCode.T
    @test Integer(RCLC.RCLReturnCode.OK) == C.RCL_RET_OK
    @test Integer(RCLC.RCLReturnCode.CLIENT_TAKE_FAILED) == C.RCL_RET_CLIENT_TAKE_FAILED
    @test RCLC.RCLReturnCode.OK != RCLC.RCLReturnCode.CLIENT_TAKE_FAILED
    @test C.ON_NEW_DATA != C.ALWAYS
    @test !isdefined(RCLC, :Clang)
    @test !isdefined(C, :CEnum)
    withenv("ROS_DISTRO" => "different_distribution") do
        @test_throws ErrorException RCLC.__init__()
    end
    for value in (C.rcl_get_zero_initialized_node(), C.rcl_get_zero_initialized_publisher(),
            C.rcl_get_zero_initialized_subscription(), C.rcl_get_zero_initialized_timer(),
            C.rcl_get_zero_initialized_client(), C.rclc_executor_get_zero_initialized_executor(),
            C.rcutils_get_default_allocator())
        pointer = RCLC.allocate(value)
        try
            @test pointer isa Ptr{typeof(value)}
            @test unsafe_load(pointer) === value
        finally
            Base.Libc.free(pointer)
        end
    end
end

struct DynamicCallableCallback
    calls::Base.RefValue{Int}
end
(callback::DynamicCallableCallback)(args...) = (callback.calls[] += 1; nothing)
const dynamic_callable_callback = DynamicCallableCallback(Ref(0))

const native_node = @Rclc("RCLC_native_binding_test")
@addpublisher! native_node.byte::std_msgs/Byte = "/rclc_native_binding_test"
@addsubscription! native_node.byte_sub::std_msgs/Byte = "/rclc_native_binding_test": dynamic_callable_callback
@addtimer!(native_node, 1.0, dynamic_callable_callback)
@eval @addclient!(native_node, "trigger", "example_interfaces", "Trigger", "/rclc_native_trigger", dynamic_callable_callback)

@testset "Native lifecycle" begin
    args = copy(ARGS)
    try
        @test RCLC.prepare!(native_node) === native_node
        C = RCLC.CBindings
        context = Ptr{C.rclc_support_t}(native_node.support).context
        @test unsafe_load(Ptr{C.rclc_executor_t}(native_node.executor)).context == context
        @test unsafe_load(Ptr{C.rclc_support_t}(native_node.support).allocator) == native_node.allocator
        @test length(native_node.publishers) == 1
        @test length(native_node.subscriptions) == 1
        @test length(native_node.timers) == 1
        @test length(native_node.clients) == 1
        @test RCLC.publish(native_node.publishers[:byte]) === nothing
        @test_throws ArgumentError RCLC.prepare!(native_node)
    finally
        native_node.finalize!()
        empty!(ARGS)
        append!(ARGS, args)
    end
    @test native_node.support == native_node.allocator == native_node.node == native_node.executor == C_NULL
    @test isempty(native_node.publishers) && isempty(native_node.subscriptions) &&
        isempty(native_node.timers) && isempty(native_node.clients)
    @test native_node.finalize!() === nothing
end
