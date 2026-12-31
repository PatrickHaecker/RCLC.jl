# Definition of PointCloud2: https://docs.ros.org/en/rolling/p/sensor_msgs/msg/PointCloud2.html
# PointCloud2 message explanation: https://medium.com/@tonyjacob_/pointcloud2-message-explained-853bd9907743

function pointcloud2_pointdata end

function prepare_pointcloud2!(caller::Module, name::Symbol)
    T = Base.invokelatest(getglobal, caller, name)
    T isa UnionAll && T.var.lb === Union{} && T.var.ub === Any && !(T.body isa UnionAll) &&
        T{UInt8} <: AbstractVector{UInt8} && T{Any} <: AbstractVector{Any} ||
        lazy"`$name` must have the form `$name{T} <: AbstractVector{T}` to receive sensor_msgs/PointCloud2." |> ArgumentError |> throw
    if isdefined(caller, :PointData)
        Base.invokelatest(applicable, pointcloud2_pointdata, T) &&
            Base.invokelatest(pointcloud2_pointdata, T) === Base.invokelatest(getglobal, caller, :PointData) ||
            lazy"`PointData` is already defined in $caller but is not associated with `$name`." |> ArgumentError |> throw
    else
        Core.eval(caller, pointcloud2_methods(name))
    end
    return nothing
end

"""
    pointcloud2_methods(PointCloud2::Symbol)

Return the definitions of `PointData` and of the array interface of the imported type `PointCloud2{T} <: AbstractVector{T}`, whose `T` is the `PointData` type of the point cloud.

```jldoctest
julia> methods = RCLC.pointcloud2_methods(:Cloud);

julia> Meta.isexpr(methods.args[2], :abstract)
true

julia> occursin("Base.size(pc::Cloud)", string(methods))
true
```
"""
pointcloud2_methods(PointCloud2::Symbol) = quote
    abstract type PointData end
    $(GlobalRef(RCLC, :pointcloud2_pointdata))(::Type{<:$PointCloud2}) = PointData
    # Hide the gaps from (e.g. the REPL) view
    Base.propertynames(pd::T, private::Bool=false) where T <: PointData = private ? fieldnames(T) : fieldnames(T) |> filter(x -> !startswith(x |> string, "__gap_"))
    Base.show(io::IO, pd::T) where T <: PointData = join(io, pd |> propertynames .|> x -> "$x: $(getfield(pd, x))", ", ")
    Base.show(io::IO, ::MIME"text/plain", pd::T) where T <: PointData = join(io, pd |> propertynames .|> x -> "$x: $(getfield(pd, x))", "\n")

    # PointCloud2 gets typed without using that type for the data field. This is done as the data field is a Sequence containing the number of bytes as size. If the Sequence were to be reinterpreted as a Sequence of PointData, the size and capacity would need to be adapted in every cycle to avoid a segmentation fault when accessing the data field separately e.g. while printing.
    # Provide the reinterpretation functionality to the final type
    Base.reinterpret(::Type{$PointCloud2{T}}, pc::$PointCloud2{UInt8}) where T <: PointData = pc |> pointer_from_objref |> Ptr{$PointCloud2{T}} |> unsafe_load
    # Until the first message defines its `PointData`, a point cloud is a `PointCloud2{UInt8}`.
    Base.size(pc::$PointCloud2) = (Int(pc.width),)
    Base.IndexStyle(::Type{<:$PointCloud2}) = IndexLinear()
    # Load field by field from `point_step`-spaced points, because the trailing padding of `T` may extend beyond `point_step` and thus beyond the data for the last point.
    # LLVM merges adjacent field loads and loads only the used fields after inlining, so this is not slower than loading `T` at once.
    @inline function Base.getindex(pc::$PointCloud2{T}, i::Int) where T <: PointData
        @boundscheck checkbounds(pc, i)
        p = pc.data.data + (i - 1) * pc.point_step
        ntuple(T |> fieldcount |> Val) do k
            p + fieldoffset(T, k) |> Ptr{fieldtype(T, k)} |> unsafe_load
        end |> splat(T)
    end

    # Add a method to allow printing of the raw objects.
    @inline Base.getindex(pc::$PointCloud2{UInt8}, i::Int) = (@boundscheck checkbounds(pc.data, i); unsafe_load(Ptr{UInt8}(pc.data.data), i))
    Base.iterate(pc::$PointCloud2{<:PointData}, i=1) = i <= length(pc) ? (@inbounds(pc[i]), i + 1) : nothing
end

function retype_pointcloud(::Type{T}, pc::AbstractVector, topic::AbstractString) where T
    caller = parentmodule(typeof(pc))
    Core.eval(caller, define_point_data(pc, topic))
    pointdata = Core.eval(caller, point_data_symbol(topic))
    return reinterpret(T{pointdata}, pc)
end

mutable struct StructBuilder
    field_exprs::Array{Expr}
    size::Int
    index::Int
end

# point_data_symbol(topic_identifier::AbstractString) = Symbol("PointData" * replace(topic_identifier, "/" => "__"))
point_data_symbol(topic_identifier::AbstractString) = "PointData:$topic_identifier" |> Symbol

function define_point_data(pc::AbstractVector, topic_identifier::AbstractString)
    @assert pc.height == 1 "Non-trivial height is not implemented, yet"
    @assert pc.is_bigendian == isbigendian() "Changing endianness is not implemented, yet"
    @assert pc.is_dense "Non-dense point clouds are not implemented, yet"
    builder = StructBuilder(Expr[], 0, 1)
    for pf ∈ pc.fields
        parse_point_field!(builder, pf)
    end
    PointData = point_data_symbol(topic_identifier)
    quote
        struct $PointData <: PointData
            $(builder.field_exprs...)
        end
    end
end

function parse_point_field!(builder::StructBuilder, pf)
    type_mapping = [Int8, UInt8, Int16, UInt16, Int32, UInt32, Float32, Float64]
    julia_type = type_mapping[pf.datatype]
    field_base_size = julia_type |> sizeof

    # Platform alignment rules: http://www.catb.org/esr/structure-packing/
    platform_offset = ceil(builder.size; digits=-1, base=field_base_size) |> Int
    platform_offset > pf.offset && "Copying of fields of packed `PointData` structures is not implemented, yet" |> error
    if platform_offset < pf.offset
        gap_name_symbol = Symbol("__gap_$(builder.index)")
        gap_type_symbol = Symbol("NTuple")
        push!(builder.field_exprs, :($gap_name_symbol::$gap_type_symbol{$(pf.offset - platform_offset), UInt8}))
        builder.index += 1
    end

    expr = if pf.count == 1
        :($(pf.name |> Symbol)::$(julia_type |> Symbol))
    else
        :($(pf.name |> Symbol)::$SVector{$(pf.count), $(julia_type |> Symbol)})
    end
    push!(builder.field_exprs, expr)

    builder.size = pf.offset + field_base_size * pf.count
end