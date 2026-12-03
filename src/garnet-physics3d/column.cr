module Garnet::Physics3D
  class World
    # Vertical reach of a column query when no bounds are given.
    COLUMN_REACH = 10_000_f32

    # Reports whether any solid collider overlaps a vertical column: a Y-axis
    # cylinder of *radius* around `(x, z)` spanning *bottom* to *top*.
    #
    # Sensors and *exclude* are skipped. Use it for planar (top-down)
    # movement, where height only decides which colliders count. Bodies are
    # visible from the moment they're created or teleported; kinematic
    # targets move them at the next step.
    def column_blocked?(x : Number, z : Number, radius : Number, *, bottom : Number = -COLUMN_REACH,
                        top : Number = COLUMN_REACH, exclude : Body? = nil, category : Int = ALL_BITS,
                        mask : Int = ALL_BITS) : Bool
      x, z, radius, bottom, top = column_arguments(x, z, radius, bottom, top, exclude)
      LibGarnetPhysics3D.column_blocked(@native, x, z, radius, bottom, top, exclude.try(&.id) || 0_u64,
        Physics3D.bits(category), Physics3D.bits(mask))
    end

    # Pushes a vertical column (see `#column_blocked?`) out of the solid
    # colliders it overlaps, moving only in X and Z, and returns the resolved
    # `{x, z}`.
    #
    # Each pass tests every overlapped collider at the column's current
    # position; *iterations* bounds the passes. Upright shapes push straight
    # out sideways, so a column slides along walls and around posts.
    def resolve_column(x : Number, z : Number, radius : Number, *, bottom : Number = -COLUMN_REACH,
                       top : Number = COLUMN_REACH, exclude : Body? = nil, category : Int = ALL_BITS,
                       mask : Int = ALL_BITS, iterations : Int = 3) : Tuple(Float32, Float32)
      x, z, radius, bottom, top = column_arguments(x, z, radius, bottom, top, exclude)
      raise ArgumentError.new("Expected at least one column iteration") unless iterations > 0
      output = LibGarnetPhysics3D::Vec3.new
      LibGarnetPhysics3D.column_resolve(@native, x, z, radius, bottom, top, exclude.try(&.id) || 0_u64,
        Physics3D.bits(category), Physics3D.bits(mask), iterations.to_u32, pointerof(output))
      {output.x, output.z}
    end

    private def column_arguments(x, z, radius, bottom, top, exclude) : Tuple(Float32, Float32, Float32, Float32, Float32)
      check(exclude)
      values = {x.to_f32, z.to_f32, radius.to_f32, bottom.to_f32, top.to_f32}
      unless values.all?(&.finite?) && values[2] > 0 && values[4] > values[3]
        raise ArgumentError.new("Expected a finite column with positive radius and top above bottom")
      end
      values
    end
  end
end
