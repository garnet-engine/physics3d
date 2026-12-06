module Garnet::Physics3D
  # World-space 3D wireframe edge emitted by `World#debug_drawing`.
  record DebugLine, a : Vector, b : Vector, body : Body, kind : BodyKind

  # World-space AABB for a collider in a `World`.
  record DebugBounds, body : Body, kind : BodyKind, min : Vector, max : Vector

  # Backend-independent 3D debug wireframe snapshot of a `World`.
  struct DebugDrawing
    getter bounds : Array(DebugBounds)
    getter lines : Array(DebugLine)

    def initialize(@bounds = [] of DebugBounds, @lines = [] of DebugLine)
    end

    def empty? : Bool
      @bounds.empty? && @lines.empty?
    end
  end

  # Bitmask of locked degrees of freedom for `World#generic_joint`.
  @[Flags]
  enum JointAxes : UInt8
    LinX = 1 << 0
    LinY = 1 << 1
    LinZ = 1 << 2
    AngX = 1 << 3
    AngY = 1 << 4
    AngZ = 1 << 5
  end

  # Extended character controller parameters (slope limits and step climbing).
  struct CharacterSettings
    getter margin : Float32
    getter snap : Float32
    getter max_slope_climb_angle : Float32
    getter min_slope_slide_angle : Float32
    getter autostep_max_height : Float32
    getter autostep_min_width : Float32
    getter? autostep_dynamic : Bool

    def initialize(
      @margin : Float32 = 0.01_f32,
      @snap : Float32 = 0.1_f32,
      @max_slope_climb_angle : Float32 = (45.0 * ::Math::PI / 180.0).to_f32,
      @min_slope_slide_angle : Float32 = (30.0 * ::Math::PI / 180.0).to_f32,
      @autostep_max_height : Float32 = 0_f32,
      @autostep_min_width : Float32 = 0_f32,
      @autostep_dynamic : Bool = false,
    )
    end
  end

  class World
    # Adds a Y-aligned cylinder collider with *half_height* and *radius*.
    def cylinder(kind : BodyKind, half_height : Number, radius : Number, *, at : Vector = Vector.zero,
                 category : Int = 1_u32, mask : Int = ALL_BITS, sensor : Bool = false) : Body
      hh, r = half_height.to_f32, radius.to_f32
      raise ArgumentError.new("Expected positive finite cylinder dimensions") unless hh.finite? && r.finite? && hh > 0 && r > 0
      insert(kind, 3, Vector.new(hh, r, 0_f32), at, category, mask, sensor)
    end

    # Adds a Y-aligned cone collider with *half_height* and base *radius*.
    def cone(kind : BodyKind, half_height : Number, radius : Number, *, at : Vector = Vector.zero,
             category : Int = 1_u32, mask : Int = ALL_BITS, sensor : Bool = false) : Body
      hh, r = half_height.to_f32, radius.to_f32
      raise ArgumentError.new("Expected positive finite cone dimensions") unless hh.finite? && r.finite? && hh > 0 && r > 0
      insert(kind, 4, Vector.new(hh, r, 0_f32), at, category, mask, sensor)
    end

    # Adds a convex-hull collider computed from *points* (at least 4 non-coplanar points).
    def convex_hull(kind : BodyKind, points : Indexable(Vector), *, at : Vector = Vector.zero,
                    category : Int = 1_u32, mask : Int = ALL_BITS, sensor : Bool = false) : Body
      check
      raise ArgumentError.new("Convex hull requires at least 4 points") if points.size < 4
      native_pts = points.map { |point| native(point) }
      body = allocate(kind)
      ok = LibGarnetPhysics3D.convex_hull(@native, body.id, native_kind(kind), native_pts.to_unsafe,
        native_pts.size.to_u64, native(at), Physics3D.bits(category), Physics3D.bits(mask), sensor)
      unless ok
        @bodies.delete(body.id)
        raise ArgumentError.new("Degenerate convex hull points")
      end
      body
    end

    # Constrains two bodies to slide along *axis* with optional translation limits and spring motor.
    def prismatic_joint(first : Body, second : Body, *, anchor1 : Vector = Vector.zero, anchor2 : Vector = Vector.zero,
                        axis1 : Vector = Vector.new(1_f32, 0_f32, 0_f32), axis2 : Vector = Vector.new(1_f32, 0_f32, 0_f32),
                        limits : Tuple(Float32, Float32)? = nil, stiffness : Number = 0_f32, damping : Number = 0_f32,
                        break_impulse : Number = 0_f32, contacts : Bool = false) : Joint
      add_extended_joint(3, first, second, anchor1, anchor2, axis1, axis2, limits, 0_f32,
        stiffness.to_f32, damping.to_f32, break_impulse.to_f32, contacts)
    end

    # Creates a 6-DOF generic joint locking the axes named in *locked_axes*.
    def generic_joint(first : Body, second : Body, locked_axes : JointAxes, *,
                      anchor1 : Vector = Vector.zero, anchor2 : Vector = Vector.zero,
                      axis1 : Vector = Vector.new(1_f32, 0_f32, 0_f32), axis2 : Vector = Vector.new(1_f32, 0_f32, 0_f32),
                      stiffness : Number = 0_f32, damping : Number = 0_f32,
                      break_impulse : Number = 0_f32, contacts : Bool = false) : Joint
      add_extended_joint(4, first, second, anchor1, anchor2, axis1, axis2, nil, locked_axes.value.to_f32,
        stiffness.to_f32, damping.to_f32, break_impulse.to_f32, contacts)
    end

    # Sweeps an axis-aligned box of *half_extents* along *direction* and returns the closest hit.
    def boxcast(from : Vector, half_extents : Vector, direction : Vector, distance : Number, *,
                exclude : Body? = nil, category : Int = ALL_BITS, mask : Int = ALL_BITS) : Hit?
      cast_shape_query(0, half_extents, from, direction, distance.to_f32, exclude, category, mask)
    end

    # Sweeps a Y-aligned capsule along *direction* and returns the closest hit.
    def capsulecast(from : Vector, half_height : Number, radius : Number, direction : Vector, distance : Number, *,
                    exclude : Body? = nil, category : Int = ALL_BITS, mask : Int = ALL_BITS) : Hit?
      cast_shape_query(2, Vector.new(half_height.to_f32, radius.to_f32, 0_f32), from, direction, distance.to_f32,
        exclude, category, mask)
    end

    # Returns every non-sensor body overlapping a sphere at *center* with *radius*.
    def overlap_sphere(center : Vector, radius : Number, *, exclude : Body? = nil,
                       category : Int = ALL_BITS, mask : Int = ALL_BITS) : Array(Body)
      r = radius.to_f32
      raise ArgumentError.new("Expected positive finite sphere radius") unless r.finite? && r > 0
      overlap_query(1, Vector.new(r, 0_f32, 0_f32), center, exclude, category, mask)
    end

    # Returns every non-sensor body overlapping a Y-aligned capsule at
    # *center*, with segment *half_height* (caps excluded) and *radius*.
    def overlap_capsule(center : Vector, half_height : Number, radius : Number, *, exclude : Body? = nil,
                        category : Int = ALL_BITS, mask : Int = ALL_BITS) : Array(Body)
      h, r = half_height.to_f32, radius.to_f32
      raise ArgumentError.new("Expected a finite capsule with a positive radius") unless h.finite? && h >= 0 && r.finite? && r > 0
      overlap_query(2, Vector.new(h, r, 0_f32), center, exclude, category, mask)
    end

    # Moves a Y-aligned capsule that isn't a body (segment *half_height*,
    # *radius*, centered at *from*) by *displacement* with the kinematic
    # character controller, and returns the translation it managed.
    #
    # The move slides along walls, climbs slopes up to
    # `settings.max_slope_climb_angle`, steps onto ledges up to
    # `settings.autostep_max_height` high and `autostep_min_width` deep,
    # and, moving down or level, snaps down to ground within `settings.snap`.
    # Sensors and the *exclude* body don't block. Nothing moves: apply the
    # translation yourself. Use it for characters that keep their own
    # position, such as scene entities without a body.
    def move_shape(from : Vector, half_height : Number, radius : Number, displacement : Vector,
                   settings : CharacterSettings = CharacterSettings.new, *, exclude : Body? = nil,
                   category : Int = ALL_BITS, mask : Int = ALL_BITS) : Movement
      check(exclude)
      h, r = half_height.to_f32, radius.to_f32
      unless h.finite? && h >= 0 && r.finite? && r > 0 && settings.margin.finite? && settings.margin > 0
        raise ArgumentError.new("Expected a capsule with a positive radius and a positive margin")
      end
      moved = LibGarnetPhysics3D::Vec3.new
      grounded = LibGarnetPhysics3D.move_shape(@native, 2, native(Vector.new(h, r, 0_f32)), native(from), native(displacement),
        exclude.try(&.id) || 0_u64, Physics3D.bits(category), Physics3D.bits(mask), settings.margin, settings.snap,
        settings.max_slope_climb_angle, settings.min_slope_slide_angle, settings.autostep_max_height,
        settings.autostep_min_width, pointerof(moved))
      Movement.new(vector(moved), grounded)
    end

    # Returns every non-sensor body overlapping a box at *center* with *half_extents*.
    def overlap_box(center : Vector, half_extents : Vector, *, exclude : Body? = nil,
                    category : Int = ALL_BITS, mask : Int = ALL_BITS) : Array(Body)
      overlap_query(0, half_extents, center, exclude, category, mask)
    end

    # Moves a kinematic character body with configurable slope limits and autostepping.
    def move_character(body : Body, displacement : Vector, settings : CharacterSettings) : Movement
      check(body)
      unless @bodies[body.id].kinematic? && settings.margin.finite? && settings.margin > 0
        raise ArgumentError.new("Character motion requires a kinematic body and positive margin")
      end
      moved = LibGarnetPhysics3D::Vec3.new
      grounded = LibGarnetPhysics3D.character_ex(@native, body.id, native(displacement),
        settings.margin, settings.snap, settings.max_slope_climb_angle, settings.min_slope_slide_angle,
        settings.autostep_max_height, settings.autostep_min_width, settings.autostep_dynamic?, pointerof(moved))
      Movement.new(vector(moved), grounded, read_character_collisions)
    end

    # Exports world-space AABB wireframes for every collider in this world.
    def debug_drawing : DebugDrawing
      check
      capacity = {@bodies.size * 2, 32}.max
      buffer = Array(LibGarnetPhysics3D::DebugAabb).new(capacity) { LibGarnetPhysics3D::DebugAabb.new }
      total = LibGarnetPhysics3D.debug_aabbs(@native, buffer.to_unsafe, capacity.to_u64).to_i
      if total > capacity
        buffer = Array(LibGarnetPhysics3D::DebugAabb).new(total) { LibGarnetPhysics3D::DebugAabb.new }
        total = LibGarnetPhysics3D.debug_aabbs(@native, buffer.to_unsafe, total.to_u64).to_i
      end
      bounds = [] of DebugBounds
      lines = [] of DebugLine
      total.times do |idx|
        entry = buffer[idx]
        kind = @bodies[entry.body]?
        next unless kind
        body = Body.new(@world, entry.body)
        lo = vector(entry.min)
        hi = vector(entry.max)
        bounds << DebugBounds.new(body, kind, lo, hi)
        emit_aabb_lines(lo, hi, body, kind, lines)
      end
      DebugDrawing.new(bounds, lines)
    end

    private def add_extended_joint(kind : Int32, first : Body, second : Body, anchor1 : Vector, anchor2 : Vector,
                                   axis1 : Vector, axis2 : Vector, limits : Tuple(Float32, Float32)?, swing : Float32,
                                   stiffness : Float32, damping : Float32, break_impulse : Float32, contacts : Bool) : Joint
      check(first)
      check(second)
      raise ArgumentError.new("Joint requires two distinct bodies") if first == second
      @next_joint += 1
      joint = Joint.new(@world, @next_joint)
      spec = LibGarnetPhysics3D::JointSpec.new(
        kind: kind, anchor1: native(anchor1), anchor2: native(anchor2),
        axis1: native(axis1), axis2: native(axis2),
        limited: !limits.nil?, limit_min: limits ? limits[0] : 0_f32, limit_max: limits ? limits[1] : 0_f32,
        swing: swing, stiffness: stiffness, damping: damping, break_impulse: break_impulse, contacts: contacts
      )
      raise Error.new("Could not create 3D joint") unless LibGarnetPhysics3D.joint(@native, joint.id, first.id, second.id, pointerof(spec))
      joint
    end

    private def cast_shape_query(shape_kind : Int32, dimensions : Vector, from : Vector, direction : Vector,
                                 distance : Float32, exclude : Body?, category : Int, mask : Int) : Hit?
      check(exclude)
      raise ArgumentError.new("Expected positive finite cast distance") unless distance.finite? && distance > 0
      output = LibGarnetPhysics3D::Hit.new
      ok = LibGarnetPhysics3D.cast_shape(@native, shape_kind, native(dimensions), native(from),
        native(direction.normalized), distance, exclude.try(&.id) || 0_u64,
        Physics3D.bits(category), Physics3D.bits(mask), pointerof(output))
      if ok && @bodies.has_key?(output.body)
        Hit.new(Body.new(@world, output.body), output.distance, vector(output.point), vector(output.normal))
      end
    end

    private def overlap_query(shape_kind : Int32, dimensions : Vector, center : Vector, exclude : Body?,
                              category : Int, mask : Int) : Array(Body)
      check(exclude)
      capacity = {@bodies.size, 32}.max
      buffer = Array(UInt64).new(capacity, 0_u64)
      found = LibGarnetPhysics3D.overlap_shape(@native, shape_kind, native(dimensions), native(center),
        exclude.try(&.id) || 0_u64, Physics3D.bits(category), Physics3D.bits(mask), buffer.to_unsafe, capacity.to_u64).to_i
      result = [] of Body
      found.times do |idx|
        id = buffer[idx]
        result << Body.new(@world, id) if @bodies.has_key?(id)
      end
      result
    end

    private def emit_aabb_lines(lo : Vector, hi : Vector, body : Body, kind : BodyKind, lines : Array(DebugLine)) : Nil
      c000 = Vector.new(lo.x, lo.y, lo.z)
      c100 = Vector.new(hi.x, lo.y, lo.z)
      c010 = Vector.new(lo.x, hi.y, lo.z)
      c110 = Vector.new(hi.x, hi.y, lo.z)
      c001 = Vector.new(lo.x, lo.y, hi.z)
      c101 = Vector.new(hi.x, lo.y, hi.z)
      c011 = Vector.new(lo.x, hi.y, hi.z)
      c111 = Vector.new(hi.x, hi.y, hi.z)
      {
        {c000, c100}, {c100, c101}, {c101, c001}, {c001, c000},
        {c010, c110}, {c110, c111}, {c111, c011}, {c011, c010},
        {c000, c010}, {c100, c110}, {c101, c111}, {c001, c011},
      }.each { |(a, b)| lines << DebugLine.new(a, b, body, kind) }
    end
  end
end

module Garnet::Physics3D
  # The vertices of the convex hull of *points*: the points a
  # `ColliderKind::ConvexHull` part keeps. Use it to shrink a dense point
  # cloud, such as a mesh's vertices, once, before building colliders from
  # it. Returns an empty array for fewer than four points or collinear ones.
  def self.hull_points(points : Indexable(Vector)) : Array(Vector)
    return [] of Vector if points.size < 4
    input = points.map do |point|
      raise ArgumentError.new("Expected finite hull points") unless point.all?(&.finite?)
      LibGarnetPhysics3D::Vec3.new(x: point.x, y: point.y, z: point.z)
    end.to_a
    count = LibGarnetPhysics3D.hull(input.to_unsafe, LibC::SizeT.new(input.size), Pointer(LibGarnetPhysics3D::Vec3).null, 0)
    return [] of Vector if count == 0
    output = Array(LibGarnetPhysics3D::Vec3).new(count) { LibGarnetPhysics3D::Vec3.new }
    LibGarnetPhysics3D.hull(input.to_unsafe, LibC::SizeT.new(input.size), output.to_unsafe, LibC::SizeT.new(output.size))
    output.map { |point| Vector.new(point.x, point.y, point.z) }
  end
end
