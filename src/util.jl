const Cptr = Ptr{Cvoid}

# How long to keep re-spinning through consecutive RCL_RET_CLIENT_TAKE_FAILED before giving up. The
# take race clears within a spin or two; a value this large is only ever reached if a client is
# permanently stuck, in which case aborting is preferable to spinning forever.
const SPIN_TAKE_RETRY_SECONDS = 5.0
Base.@noinline throw_spin_retry_error(result::Integer) =
    error(LazyString("Call of :librclc.rclc_executor_spin_some kept returning error code ", result, " for over ", SPIN_TAKE_RETRY_SECONDS, " s."))

Base.@noinline throw_argument_error(message::String) = throw(ArgumentError(message))
Base.@noinline throw_interrupt_exception() = throw(InterruptException())
Base.@noinline function throw_rcl_error(symbol_name::String, result::Integer)
    error(LazyString("Call of ", symbol_name, " returned error code ", result, "."))
end

# Node types carry their `gc_safe` setting as a type parameter, so callers pass a constant and only one variant is compiled.
function gc_safe_spin end

# Requesting GC-safe spinning on Julia before 1.12 is rejected at construction, as the executor would otherwise block the garbage collector.
function check_gc_safe(gc_safe::Bool)
    gc_safe && @static VERSION < v"1.12" && throw_argument_error("gc_safe spinning requires Julia 1.12 or newer.")
    return gc_safe
end

@inline function spin_some(executor, timeout::UInt64, gc_safe::Bool)::Cint
    # `@ccall` only accepts `gc_safe` as a literal, so both variants are written out.
    @static if VERSION >= v"1.12"
        if gc_safe
            return @ccall gc_safe=true :librclc.rclc_executor_spin_some(executor::Cptr, timeout::UInt64)::Cint
        else
            return @ccall :librclc.rclc_executor_spin_some(executor::Cptr, timeout::UInt64)::Cint
        end
    else
        return @ccall :librclc.rclc_executor_spin_some(executor::Cptr, timeout::UInt64)::Cint
    end
end

# Throws an ErrorException if the ccall does not return RCL_RET_OK.
macro ccall_rcl_ok(expr::Expr)
    result = gensym()
    symbol_name = expr.args[1].args[1].args .|> string |> join
    error_handler = GlobalRef(@__MODULE__, :throw_rcl_error)
    ok_code = GlobalRef(@__MODULE__, :RCLReturnCode)
    return esc(quote
        # Use a block to act like a single expression which returns the same value as a normal @ccall.
        begin
            $result = @ccall $expr
            $result == Integer($ok_code.OK) || $error_handler($symbol_name, $result)
            $result
        end
    end)
end

# Separate the callback exception handling to allow code reuse. Use a macro to not influence the callstack.
macro handle_callback_exception()
    quote
        exception_stack = current_exceptions()
        # First check all exceptions whether printing makes sense before printing anything.
        for (e, _) in exception_stack
            (e isa InterruptException || e isa LoadError && e.error isa InterruptException) && exit(0)
        end
        for (e, bt) in exception_stack
            println(stderr, "Julia exception in callback caught – but not handled – before returning to librclc:")
            showerror(stderr, e, bt)
            println(stderr, "\n")
        end
    end
end

isbigendian() = ENDIAN_BOM == 0x01020304
