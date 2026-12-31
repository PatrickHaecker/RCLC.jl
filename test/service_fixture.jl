const ServiceC = RCLC.CBindings

function with_trigger_server(body::B, node::N, ::Type{Q}, ::Type{S}, topic::String) where {B, N <: RCLC.StaticNode, Q, S}
    native = RCLC.resources(node).native
    service = RCLC.allocate(@ccall ("librcl").rcl_get_zero_initialized_service()::ServiceC.rcl_service_t)
    executor = RCLC.allocate(ServiceC.rclc_executor_get_zero_initialized_executor())
    request_message, response_message = Q(), S()
    request_ready = response_ready = service_ready = executor_ready = false
    try
        RCLC.init!(request_message)
        request_ready = true
        RCLC.init!(response_message)
        response_ready = true
        RCLC.@ccall_rcl_ok :librclc.rclc_service_init_default(service::Ptr{ServiceC.rcl_service_t},
            native.node::RCLC.Cptr, RCLC.service_typesupport(Q)::RCLC.Cptr, topic::Cstring)::Cint
        service_ready = true
        context = Ptr{ServiceC.rclc_support_t}(native.support).context
        RCLC.@ccall_rcl_ok :librclc.rclc_executor_init(executor::Ptr{ServiceC.rclc_executor_t},
            context::Ptr{ServiceC.rcl_context_t}, 1::Csize_t, native.allocator::RCLC.Cptr)::Cint
        executor_ready = true
        success_offset = fieldoffset(S, something(findfirst(==(:success), fieldnames(S))))
        wrapper = function (request::Ptr{Q}, response::Ptr{S})
            unsafe_store!(Ptr{Bool}(Ptr{UInt8}(response) + success_offset), true)
            return nothing
        end
        owner = @cfunction($wrapper, Cvoid, (Ptr{Q}, Ptr{S}))
        RCLC.@ccall_rcl_ok :librclc.rclc_executor_add_service(executor::Ptr{ServiceC.rclc_executor_t},
            service::Ptr{ServiceC.rcl_service_t}, request_message::Ref{Q},
            response_message::Ref{S}, owner::RCLC.Cptr)::Cint
        GC.@preserve request_message response_message owner body(executor)
    finally
        executor_ready && RCLC.@ccall_rcl_ok :librclc.rclc_executor_fini(executor::Ptr{ServiceC.rclc_executor_t})::Cint
        service_ready && RCLC.@ccall_rcl_ok :librcl.rcl_service_fini(service::Ptr{ServiceC.rcl_service_t}, native.node::RCLC.Cptr)::Cint
        request_ready && RCLC.fini!(request_message)
        response_ready && RCLC.fini!(response_message)
        Base.Libc.free(executor)
        Base.Libc.free(service)
    end
end

function wait_for_service(node::RCLC.StaticNode, client)
    available = Ref(false)
    deadline = time_ns() + UInt64(5_000_000_000)
    while !available[] && time_ns() < deadline
        RCLC.@ccall_rcl_ok :librcl.rcl_service_server_is_available(
            RCLC.resources(node).native.node::RCLC.Cptr, client.pointer::RCLC.Cptr, available::Ref{Bool})::Cint
        yield()
    end
    available[] || error("Test service discovery timed out.")
    return nothing
end

function spin_service(executor)
    code = @ccall ("librclc").rclc_executor_spin_some(executor::Ptr{ServiceC.rclc_executor_t}, 1_000_000::UInt64)::Cint
    code in (ServiceC.RCL_RET_OK, ServiceC.RCL_RET_TIMEOUT) || error("Test service executor failed.")
    return nothing
end
