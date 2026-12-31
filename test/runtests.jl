using RCLC
using Test
using Aqua
using AsyncTestSets

# The static tests check allocations, so they run before async Aqua because @allocated includes allocations from all Julia threads.
include("native.jl")
include("static.jl")
include("replay.jl")
include("replay_bags.jl")

# Start the slow, single-threaded Aqua analysis before the remaining tests so it runs in parallel with them, shortening the critical path.
@asynctestset "Aqua.jl" begin
    Aqua.test_all(RCLC)
end

@testset "Bindings location" begin
    mktempdir() do root
        overlay, underlay, home = joinpath.(root, ("overlay", "underlay", "home"))
        env = Dict("AMENT_PREFIX_PATH" => "$overlay::$underlay", "ROS_HOME" => home, "ROS_DISTRO" => "jazzy")
        create(path) = (mkpath(dirname(path)); touch(path))
        @test isnothing(RCLC.rclc_location(env)) && isnothing(RCLC.find_bindings(env))

        header = create(joinpath(underlay, "include", "rclc", "rclc", "rclc.h"))
        @test RCLC.rclc_location(env) == (; prefix=underlay, header)
        @test isnothing(RCLC.find_bindings(env))
        fallback = create(joinpath(home, "RCLC.jl", "bindings-jazzy-$(Sys.ARCH).jl"))
        @test RCLC.find_bindings(env) == fallback
        bindings = create(joinpath(underlay, "share", "RCLC.jl", "bindings.jl"))
        @test RCLC.find_bindings(env) == bindings

        # The bindings of the underlay do not fit the rclc of an overlay.
        create(joinpath(overlay, "include", "rclc", "rclc.h"))
        @test RCLC.rclc_location(env).prefix == overlay
        @test RCLC.find_bindings(env) == fallback
        create(joinpath(overlay, "share", "RCLC.jl", "bindings.jl"))
        @test RCLC.find_bindings(env) == joinpath(overlay, "share", "RCLC.jl", "bindings.jl")
    end
end

# TODO: Test subscriptions and publishers against a running ROS node.
@importrosmsg sensor_msgs/NavSatFix as Fix

@testset "NavSatFix size" begin
    @test Fix |> sizeof == 144
end

# Test the reconstructor
@testset "Reconstructor" begin
    let latitude=12.5, longitude=-45.25
        @test Fix(; latitude, longitude) == Fix!(Fix(); latitude, longitude)
    end
end

# The specifications import their message types, which needs no running ROS system, as `prepare!` is not called.
const rclc = @Rclc("RCLC_test_node3")
mutable struct ManualColor
    r::Float32
    g::Float32
    b::Float32
    a::Float32
end
@addpublisher! rclc.color::std_msgs/ColorRGBA = "/color"
@addpublisher! rclc.manual::std_msgs/ColorRGBA↦ManualColor = "/manual"
@addsubscription! rclc.fix::sensor_msgs/NavSatFix = "/fix": dynamic_callable_callback
@addsubscription! rclc.cloud::sensor_msgs/PointCloud2 = "/cloud": identity
@addtimer!(rclc, 1.0, dynamic_callable_callback)
@eval @addclient!(rclc, "trigger", "example_interfaces", "Trigger", "/trigger", dynamic_callable_callback)

@testset "Specifications import their types" begin
    @test rclc.publisher_specs[1] isa RCLC.PublisherSpec{ColorRGBA} && ismutabletype(ColorRGBA)
    # A manually defined type gets the C functions of its ROS type.
    @test rclc.publisher_specs[2] isa RCLC.PublisherSpec{ManualColor} && RCLC.ROSMessages.rosname(ManualColor) == "std_msgs/msg/ColorRGBA"
    @test !RCLC.bindlate(ManualColor, "std_msgs", :ColorRGBA)
    # The subscription finds the explicitly imported type by its ROS name.
    @test rclc.subscription_specs[1] isa RCLC.SubscriptionSpec{Fix} && !isdefined(@__MODULE__, :NavSatFix)
    @test rclc.subscription_specs[2] isa RCLC.SubscriptionSpec{PointCloud2}
    @test PointCloud2{UInt8}() isa AbstractVector{UInt8} && isempty(PointCloud2{UInt8}()) && isabstracttype(PointData)
    @test only(rclc.client_specs) isa RCLC.ClientSpec{Trigger_Request, Trigger_Response}
    @test RCLC.typesupport(ColorRGBA) != C_NULL && RCLC.service_typesupport(Trigger_Request) != C_NULL
end

@testset "Callable callbacks" begin
    @test rclc.subscription_specs[1].callback === dynamic_callable_callback
    @test only(rclc.timer_specs).callback === dynamic_callable_callback
    @test only(rclc.client_specs).callback === dynamic_callable_callback
end

@testset "Renamed point clouds" begin
    m = Module()
    Core.eval(m, :(using RCLC))
    Core.eval(m, :(@importrosmsg sensor_msgs/PointCloud2 as Cloud{T} <: AbstractVector{T}))
    Core.eval(m, :(const node = @Rclc("renamed_cloud_test")))
    Core.eval(m, :(@addsubscription! node.cloud::sensor_msgs/PointCloud2 = "/cloud": identity))
    Core.eval(m, :(@addsubscription! node.cloud2::sensor_msgs/PointCloud2 = "/cloud2": identity))
    Core.@latestworld
    @test !isdefined(m, :PointCloud2)
    @test all(spec -> spec isa RCLC.SubscriptionSpec{m.Cloud}, m.node.subscription_specs)
    raw = m.Cloud{UInt8}(height = 1, is_dense = true, is_bigendian = RCLC.isbigendian())
    typed = RCLC.retype_pointcloud(m.Cloud, raw, "/helper")
    Core.@latestworld
    pointdata = getglobal(m, RCLC.point_data_symbol("/helper"))
    @test typed isa m.Cloud{pointdata}
    @test pointdata <: m.PointData
    args = copy(ARGS)
    try
        RCLC.prepare!(m.node)
        subscription = getfield(m.node, :subscriptions)[:cloud]
        message = subscription.message
        message.height = 1
        message.is_dense = true
        message.is_bigendian = RCLC.isbigendian()
        callback = subscription.wrapped_callback_c
        GC.@preserve callback ccall(Base.unsafe_convert(Ptr{Cvoid}, callback), Cvoid, (Ptr{Cvoid},), C_NULL)
        Core.@latestworld
        pointdata = getglobal(m, RCLC.point_data_symbol("/cloud"))
        @test getfield(m.node, :subscriptions)[:cloud].message isa m.Cloud{pointdata}
    finally
        getfield(m.node, :finalize!)()
        empty!(ARGS)
        append!(ARGS, args)
    end

    incompatible = Module()
    Core.eval(incompatible, :(using RCLC))
    Core.eval(incompatible, :(@importrosmsg sensor_msgs/PointCloud2 as Cloud))
    @test_throws ArgumentError macroexpand(incompatible, :(@addsubscription! node.cloud::sensor_msgs/PointCloud2 = "/cloud": identity))

    collision = Module()
    Core.eval(collision, :(using RCLC))
    Core.eval(collision, :(abstract type PointData end))
    @test_throws ArgumentError macroexpand(collision, :(@addsubscription! node.cloud::sensor_msgs/PointCloud2 = "/cloud": identity))
end
