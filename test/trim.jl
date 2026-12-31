using RCLC
const C = RCLC.CBindings
const librclc = "librclc"
const librcl = "librcl"

function (@main)(::Vector{String})::Cint
    allocator = RCLC.allocate(C.rcutils_get_default_allocator())
    support = RCLC.allocate(C.rclc_support_t)
    node = RCLC.allocate(C.rcl_get_zero_initialized_node())
    executor = RCLC.allocate(C.rclc_executor_get_zero_initialized_executor())
    support_ready = node_ready = executor_ready = false
    try
        @assert C.RCL_RET_OK != C.RCL_RET_CLIENT_TAKE_FAILED
        @assert C.ON_NEW_DATA != C.ALWAYS
        @assert (@ccall librclc.rclc_support_init(support::Ptr{C.rclc_support_t}, 0::Cint, C_NULL::RCLC.Cptr, allocator::Ptr{C.rcl_allocator_t})::Cint) == C.RCL_RET_OK
        support_ready = true
        context = support.context
        @assert (@ccall librclc.rclc_node_init_default(node::Ptr{C.rcl_node_t}, "rclc_trim_test"::Cstring, ""::Cstring, support::Ptr{C.rclc_support_t})::Cint) == C.RCL_RET_OK
        node_ready = true
        @assert (@ccall librclc.rclc_executor_init(executor::Ptr{C.rclc_executor_t}, context::Ptr{C.rcl_context_t}, 1::Csize_t, allocator::Ptr{C.rcl_allocator_t})::Cint) == C.RCL_RET_OK
        executor_ready = true
        @assert unsafe_load(executor).context == context
        callbacks = unsafe_load(allocator)
        allocate_client, deallocate_client = callbacks.allocate, callbacks.deallocate
        client = @ccall $allocate_client(sizeof(C.rcl_client_t)::Csize_t, callbacks.state::RCLC.Cptr)::Ptr{C.rcl_client_t}
        client == C_NULL && throw(OutOfMemoryError())
        unsafe_store!(client, C.rcl_get_zero_initialized_client())
        @assert unsafe_load(client).impl == C_NULL
        @ccall $deallocate_client(client::RCLC.Cptr, callbacks.state::RCLC.Cptr)::Cvoid
    finally
        executor_ready && @assert (@ccall librclc.rclc_executor_fini(executor::Ptr{C.rclc_executor_t})::Cint) == C.RCL_RET_OK
        node_ready && @assert (@ccall librcl.rcl_node_fini(node::Ptr{C.rcl_node_t})::Cint) == C.RCL_RET_OK
        support_ready && @assert (@ccall librclc.rclc_support_fini(support::Ptr{C.rclc_support_t})::Cint) == C.RCL_RET_OK
        Base.Libc.free(executor)
        Base.Libc.free(node)
        Base.Libc.free(support)
        Base.Libc.free(allocator)
    end
    @ccall puts("RCLC native trim test passed"::Cstring)::Cint
    @ccall printf("Peak RSS bytes: %lu\n"::Cstring; Sys.maxrss()::Culong)::Cint
    return 0
end
