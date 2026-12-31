module RCLC

export ARclc, Rclc, @Rclc, @addpublisher!, @publish, @addsubscription!, @addtimer!, @addclient!, @spin!, @spin_ready!, request, stop!, prepare!
export @ROSNode, @callback, ContinueOnError, StopAndPropagate, spin!, spin_ready!, publish, Replay, replay!
export @importrosmsg, @override, @kwdef!, ROSString, ROSU16String, Sequence, Empty

using ROSMessages: ROSMessages, @importrosmsg, @override, @kwdef!, ROSString, ROSU16String, Sequence, Empty, importrosmsg, typesupport, service_typesupport, init!, fini!
using StaticArrays: SVector

abstract type ARclc end

include("native.jl")
include("util.jl")
include("pointcloud2.jl")
include("dynamic.jl")
include("static.jl")
include("replay.jl")

end
