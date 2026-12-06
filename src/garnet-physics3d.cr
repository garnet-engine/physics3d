require "garnet-math"

{% if flag?(:win32) %}
  # The system libraries Rust's std needs: those printed by
  # `cargo rustc --release -- --print native-static-libs` for
  # x86_64-pc-windows-msvc, plus synchronization.lib for WaitOnAddress,
  # which std links as raw-dylib and so leaves out of that list.
  @[Link(ldflags: "\"#{__DIR__}/../native/target/release/garnet_physics3d.lib\" kernel32.lib ntdll.lib userenv.lib ws2_32.lib dbghelp.lib synchronization.lib")]
{% else %}
  @[Link(ldflags: "\"#{__DIR__}/../native/target/release/libgarnet_physics3d.a\"")]
{% end %}
lib LibGarnetPhysics3D
  struct Vec3
    x : Float32
    y : Float32
    z : Float32
  end

  struct BodyPose
    position : Vec3
    rotation : Float32[4]
  end

  struct Hit
    body : UInt64
    distance : Float32
    point : Vec3
    normal : Vec3
  end

  struct CharacterHit
    body : UInt64
    point : Vec3
    normal : Vec3
    toi : Float32
  end

  struct Contact
    first : UInt64
    second : UInt64
    began : Bool
    sensor : Bool
    point : Vec3
    normal : Vec3
    impulse : Float32
    first_part : UInt32
    second_part : UInt32
  end

  struct JointSpec
    kind : Int32
    anchor1 : Vec3
    anchor2 : Vec3
    axis1 : Vec3
    axis2 : Vec3
    limited : Bool
    limit_min : Float32
    limit_max : Float32
    swing : Float32
    stiffness : Float32
    damping : Float32
    break_impulse : Float32
    contacts : Bool
  end

  struct Motion
    linear : Vec3
    angular : Vec3
  end

  struct ColliderPart
    kind : Int32
    dimensions : Vec3
    offset : Vec3
    rotation : Float32[4]
    points : Vec3*
    point_count : LibC::SizeT
    indices : UInt32*
    index_count : LibC::SizeT
  end

  struct DebugAabb
    body : UInt64
    min : Vec3
    max : Vec3
  end

  fun create = garnet_physics3d_new(gravity : Vec3, seconds : Float32) : Void*
  fun destroy = garnet_physics3d_drop(world : Void*)
  fun insert = garnet_physics3d_insert(world : Void*, id : UInt64, kind : Int32, shape : Int32, dimensions : Vec3, at : Vec3, category : UInt32, mask : UInt32, sensor : Bool)
  fun compound = garnet_physics3d_compound(world : Void*, id : UInt64, kind : Int32, parts : ColliderPart*, count : LibC::SizeT,
                                           at : Vec3, category : UInt32, mask : UInt32, sensor : Bool) : Bool
  fun remove_joint = garnet_physics3d_remove_joint(world : Void*, id : UInt64) : Bool
  fun joint = garnet_physics3d_joint(world : Void*, id : UInt64, first : UInt64, second : UInt64, spec : JointSpec*) : Bool
  fun joint_motor = garnet_physics3d_joint_motor(world : Void*, id : UInt64, axis : Int32, target : Float32, stiffness : Float32, damping : Float32) : Bool
  fun broken_count = garnet_physics3d_broken_count(world : Void*) : LibC::SizeT
  fun broken = garnet_physics3d_broken(world : Void*, offset : LibC::SizeT) : UInt64
  fun impact_count = garnet_physics3d_impact_count(world : Void*) : LibC::SizeT
  fun impact = garnet_physics3d_impact(world : Void*, offset : LibC::SizeT, output : Contact*) : Bool
  fun impact_threshold = garnet_physics3d_impact_threshold(world : Void*, id : UInt64, threshold : Float32)
  fun target_pose = garnet_physics3d_target_pose(world : Void*, id : UInt64, pose : BodyPose*)
  fun teleport_pose = garnet_physics3d_teleport_pose(world : Void*, id : UInt64, pose : BodyPose*)
  fun set_kind = garnet_physics3d_set_kind(world : Void*, id : UInt64, kind : Int32)
  fun apply_impulse = garnet_physics3d_apply_impulse(world : Void*, id : UInt64, impulse : Vec3, point : Vec3, at_point : Bool)
  fun apply_torque_impulse = garnet_physics3d_apply_torque_impulse(world : Void*, id : UInt64, torque : Vec3)
  fun angular_velocity = garnet_physics3d_angular_velocity(world : Void*, id : UInt64, velocity : Vec3)
  fun motion = garnet_physics3d_motion(world : Void*, id : UInt64, output : Motion*) : Bool
  fun material = garnet_physics3d_material(world : Void*, id : UInt64, friction : Float32, restitution : Float32, density : Float32)
  fun kinematic_contacts = garnet_physics3d_kinematic_contacts(world : Void*, id : UInt64, enabled : Bool)
  fun ccd = garnet_physics3d_ccd(world : Void*, id : UInt64, enabled : Bool)
  fun damping = garnet_physics3d_damping(world : Void*, id : UInt64, linear : Float32, angular : Float32)
  fun gravity_scale = garnet_physics3d_gravity_scale(world : Void*, id : UInt64, scale : Float32)
  fun sleep = garnet_physics3d_sleep(world : Void*, id : UInt64, mode : Int32)
  fun sleeping = garnet_physics3d_sleeping(world : Void*, id : UInt64) : Bool
  fun sleep_threshold = garnet_physics3d_sleep_threshold(world : Void*, id : UInt64, linear : Float32, angular : Float32)
  fun heightfield = garnet_physics3d_heightfield(world : Void*, id : UInt64, rows : UInt32, columns : UInt32, samples : Float32*, size : Vec3,
                                                 at : Vec3, category : UInt32, mask : UInt32)
  fun triangle_mesh = garnet_physics3d_triangle_mesh(world : Void*, id : UInt64, vertices : Vec3*, vertices_count : LibC::SizeT,
                                                     indices : UInt32*, indices_count : LibC::SizeT, at : Vec3, category : UInt32, mask : UInt32) : Bool
  fun remove = garnet_physics3d_remove(world : Void*, id : UInt64)
  fun step = garnet_physics3d_step(world : Void*)
  fun set_step = garnet_physics3d_set_step(world : Void*, seconds : Float32)
  fun contact_count = garnet_physics3d_contact_count(world : Void*) : LibC::SizeT
  fun contact = garnet_physics3d_contact(world : Void*, offset : LibC::SizeT, output : Contact*) : Bool
  fun pose = garnet_physics3d_pose(world : Void*, id : UInt64, output : BodyPose*) : Bool
  fun target = garnet_physics3d_target(world : Void*, id : UInt64, position : Vec3)
  fun velocity = garnet_physics3d_velocity(world : Void*, id : UInt64, velocity : Vec3)
  fun teleport = garnet_physics3d_teleport(world : Void*, id : UInt64, position : Vec3) : Bool
  fun cast = garnet_physics3d_cast(world : Void*, from : Vec3, direction : Vec3, distance : Float32, radius : Float32, exclude : UInt64, category : UInt32, mask : UInt32, output : Hit*) : Bool
  fun character = garnet_physics3d_move_character(world : Void*, id : UInt64, delta : Vec3, margin : Float32, snap : Float32, output : Vec3*) : Bool
  fun convex_hull = garnet_physics3d_convex_hull(world : Void*, id : UInt64, kind : Int32, points : Vec3*, count : LibC::SizeT, at : Vec3, category : UInt32, mask : UInt32, sensor : Bool) : Bool
  fun cast_shape = garnet_physics3d_cast_shape(world : Void*, shape_kind : Int32, dimensions : Vec3, from : Vec3, direction : Vec3, distance : Float32, exclude : UInt64, category : UInt32, mask : UInt32, output : Hit*) : Bool
  fun overlap_shape = garnet_physics3d_overlap_shape(world : Void*, shape_kind : Int32, dimensions : Vec3, center : Vec3, exclude : UInt64, category : UInt32, mask : UInt32, output : UInt64*, capacity : LibC::SizeT) : LibC::SizeT
  fun character_ex = garnet_physics3d_move_character_ex(world : Void*, id : UInt64, delta : Vec3, margin : Float32, snap : Float32, max_slope_climb : Float32, min_slope_slide : Float32, autostep_height : Float32, autostep_width : Float32, autostep_dynamic : Bool, output : Vec3*) : Bool
  fun character_hit_count = garnet_physics3d_character_hit_count(world : Void*) : LibC::SizeT
  fun character_hits = garnet_physics3d_character_hits(world : Void*, output : CharacterHit*, capacity : LibC::SizeT) : LibC::SizeT
  fun debug_aabbs = garnet_physics3d_debug_aabbs(world : Void*, output : DebugAabb*, capacity : LibC::SizeT) : LibC::SizeT
  fun column_blocked = garnet_physics3d_column_blocked(world : Void*, x : Float32, z : Float32, radius : Float32, bottom : Float32, top : Float32, exclude : UInt64, category : UInt32, mask : UInt32) : Bool
  fun attach = garnet_physics3d_attach(world : Void*, id : UInt64, part : UInt32, shape : ColliderPart*, category : UInt32, mask : UInt32,
                                       sensor : Bool, friction : Float32, restitution : Float32, density : Float32) : Bool
  fun hull = garnet_physics3d_hull(points : Vec3*, count : LibC::SizeT, output : Vec3*, capacity : LibC::SizeT) : LibC::SizeT
  fun move_shape = garnet_physics3d_move_shape(world : Void*, shape_kind : Int32, dimensions : Vec3, from : Vec3, delta : Vec3,
                                               exclude : UInt64, category : UInt32, mask : UInt32, margin : Float32, snap : Float32,
                                               max_slope_climb : Float32, min_slope_slide : Float32, step_height : Float32,
                                               step_width : Float32, output : Vec3*) : Bool
  fun column_resolve = garnet_physics3d_column_resolve(world : Void*, x : Float32, z : Float32, radius : Float32, bottom : Float32, top : Float32, exclude : UInt64, category : UInt32, mask : UInt32, iterations : UInt32, output : Vec3*) : Bool
end

# Base class for every error raised by Garnet shards.
#
# Each shard raises its own `Error` subclass (for example
# `Garnet::Physics::Error`), so `rescue Garnet::Error` catches any engine
# failure. `ArgumentError` stays reserved for invalid arguments. Shards that
# do not depend on one another each reopen this class with this same
# declaration, so whichever loads first defines it.
class Garnet::Error < Exception
end

# Fixed-step 3D rigid-body simulation backed by Rapier.
#
# Units are meters, radians and seconds. Coordinates are **Y-up**, so the
# default gravity is `-9.81` on Y (see `World::DEFAULT_GRAVITY`). The 2D
# `garnet-physics` world is Y-down and uses `+9.81`; both point down.
module Garnet::Physics3D
  alias Vector = Garnet::Math::Vec3

  # Raised for closed worlds, stale or foreign handles and native failures.
  class Error < Garnet::Error
  end

  # Collision layer bitmask type shared with `garnet-physics`.
  alias Bits = UInt32

  # Bitmask matching every collision layer.
  ALL_BITS = UInt32::MAX

  # Converts a layer bitmask to `Bits`, accepting `UInt64::MAX` as "all layers".
  def self.bits(value : Int) : Bits
    return ALL_BITS if value == UInt64::MAX
    raise ArgumentError.new("Collision bits must fit in UInt32") unless 0 <= value <= UInt32::MAX
    value.to_u32
  end

  # Body simulation mode. Names match `Garnet::Physics::BodyKind`.
  enum BodyKind
    # Never moves; infinite mass. Rapier calls this "fixed".
    Static
    # Moves by position targets only; unaffected by forces and collisions.
    Kinematic
    # Fully simulated.
    Dynamic
    # Deprecated name for `Static`, kept so `:fixed` still autocasts.
    Fixed = Static
  end

  # Deprecated name for `BodyKind`.
  alias Kind = BodyKind

  # Identifies one body in one physics world. A removed handle never resolves again.
  record Body, world : UInt64, id : UInt64
  # Identifies one joint in one physics world.
  record Joint, world : UInt64, id : UInt64

  # The shape of one `ColliderPart`.
  enum ColliderKind
    Box
    Sphere
    Capsule
    # Y-aligned; dimensions X and Y are the half-height and radius.
    Cylinder
    # Y-aligned; dimensions X and Y are the half-height and base radius.
    Cone
    # The convex hull of the part's `points` (at least four, not coplanar).
    ConvexHull
    # Indexed triangles: the part's `points` and `indices`. Must be a body's only part.
    TriangleMesh
  end

  # One part of a body made by `World#compound`, posed in body space.
  #
  # See `World#compound` for the dimension conventions. `points` holds the
  # vertices of a `ConvexHull` or `TriangleMesh`, and `indices` the
  # triangle-mesh corners, three per triangle.
  record ColliderPart, kind : ColliderKind, dimensions : Vector = Vector.new, offset : Vector = Vector.new,
    orientation : Garnet::Math::Quaternion = Garnet::Math::Quaternion.new,
    points : Array(Vector)? = nil, indices : Array(UInt32)? = nil do
    # A convex hull part around *points*.
    def self.convex_hull(points : Indexable(Vector), *, offset : Vector = Vector.new,
                         orientation : Garnet::Math::Quaternion = Garnet::Math::Quaternion.new) : self
      new(:convex_hull, Vector.new, offset, orientation, points.to_a)
    end

    # A triangle-mesh part from indexed triangles.
    def self.triangle_mesh(points : Indexable(Vector), indices : Indexable(UInt32), *, offset : Vector = Vector.new,
                           orientation : Garnet::Math::Quaternion = Garnet::Math::Quaternion.new) : self
      new(:triangle_mesh, Vector.new, offset, orientation, points.to_a, indices.to_a)
    end
  end
  # The closest query hit: the body, distance along the cast, point and surface normal.
  record Hit, body : Body, distance : Float32, point : Vector, normal : Vector

  # Whether a contact or trigger transition began or ended this step.
  enum ContactKind
    Begin
    End
  end

  # One begin or end transition between two bodies, or an impact.
  #
  # For triggers, `first` is the sensor body (the lower body id when both
  # are sensors), and `first_part` and `second_part` name the colliders of
  # each body that overlap: 0 for a body's first collider, otherwise the
  # part number given to `World#attach`. Solid contacts are reported once per
  # pair of bodies, with both parts 0. The same shape is used by
  # `Garnet::Physics::Contact`. The normal points from `first` toward `second`.
  # Point and normal come from the strongest touching manifold. Impulse is the
  # total normal impulse of the step, zero for ended contacts and for pairs the
  # solver does not resolve, such as kinematic against kinematic.
  struct Contact
    getter kind : ContactKind
    getter first : Body
    getter second : Body
    getter point : Vector
    getter normal : Vector
    getter impulse : Float32
    # The collider of `first` involved (see the type's notes).
    getter first_part : UInt32
    # The collider of `second` involved.
    getter second_part : UInt32

    def initialize(@kind : ContactKind, @first : Body, @second : Body,
                   @point : Vector = Vector.new, @normal : Vector = Vector.new, @impulse : Float32 = 0_f32,
                   *, @first_part : UInt32 = 0_u32, @second_part : UInt32 = 0_u32)
    end

    # Creates a transition from a began flag.
    def self.new(first : Body, second : Body, began : Bool, point : Vector = Vector.new,
                 normal : Vector = Vector.new, impulse : Float32 = 0_f32, *,
                 first_part : UInt32 = 0_u32, second_part : UInt32 = 0_u32) : self
      new(began ? ContactKind::Begin : ContactKind::End, first, second, point, normal, impulse,
        first_part: first_part, second_part: second_part)
    end

    # Reports whether the bodies started touching.
    def began? : Bool
      kind.begin?
    end

    # Reports whether the bodies stopped touching.
    def ended? : Bool
      kind.end?
    end

    # Reports whether *body* is one of the endpoints.
    def involves?(body : Body) : Bool
      first == body || second == body
    end
  end

  # Free angular axes of a joint: the twist (or hinge) axis and the two swing axes.
  enum JointAxis
    Twist
    SwingY
    SwingZ
  end

  # A body's linear and angular velocity. See `World#motion`.
  struct Motion
    getter linear : Vector, angular : Vector

    def initialize(@linear, @angular)
    end
  end

  # Poses and transitions copied from one step. Survives later steps and `World#close`.
  class Frame
    # Step counter after this step, starting at 1.
    getter tick : UInt64

    def initialize(@tick, poses : Hash(Body, Garnet::Math::Transform3D), contacts : Array(Contact), triggers = [] of Contact,
                   impacts = [] of Contact, broken_joints = [] of Joint)
      @poses = poses.dup
      @contacts = contacts.dup
      @triggers = triggers.dup
      @impacts = impacts.dup
      @broken_joints = broken_joints.dup
    end

    def impacts : Array(Contact)
      @impacts.dup
    end

    def broken_joints : Array(Joint)
      @broken_joints.dup
    end

    # Returns the pose of *body* at this step. Raises `KeyError` if absent.
    def pose(body : Body) : Garnet::Math::Transform3D
      @poses[body]
    end

    # Returns the pose of *body* at this step, or `nil`.
    def pose?(body : Body) : Garnet::Math::Transform3D?
      @poses[body]?
    end

    # Contact transitions of this step.
    def contacts : Array(Contact)
      @contacts.dup
    end

    # Sensor transitions of this step.
    def triggers : Array(Contact)
      @triggers.dup
    end
  end

  # One slide collision encountered during `World#move_character`.
  struct CharacterCollision
    getter body : Body
    getter point : Vector
    getter normal : Vector
    getter toi : Float32

    def initialize(@body, @point, @normal, @toi)
    end
  end

  # Result of `World#move_character`.
  struct Movement
    getter translation : Vector
    getter? grounded : Bool
    getter collisions : Array(CharacterCollision)

    def initialize(@translation, @grounded, @collisions = [] of CharacterCollision)
    end
  end

  # Fixed-step simulation owning its native resources on the creating thread.
  class World
    # Gravity pointing down in Y-up coordinates.
    DEFAULT_GRAVITY = Vector.new(0_f32, -9.81_f32, 0_f32)

    @@next = Atomic(UInt64).new(1)
    @world : UInt64 = @@next.add(1_u64)
    @next_id = 0_u64
    @next_joint = 0_u64
    @owner = Thread.current
    @bodies = {} of UInt64 => BodyKind
    @contacts = [] of Contact
    @triggers = [] of Contact
    @native : Void*
    # Duration of one step in seconds.
    getter timestep : Float32
    # Number of completed steps.
    getter tick = 0_u64

    # Creates a world stepping *timestep* seconds per tick. *gravity* is in
    # meters per second squared; the default points down the Y-up axis.
    def initialize(@timestep = 1_f32 / 60_f32, gravity : Vector = DEFAULT_GRAVITY)
      raise ArgumentError.new("Expected a positive finite fixed step") unless timestep.finite? && timestep > 0
      @native = LibGarnetPhysics3D.create(native(gravity), timestep)
    end

    # Alias of `#timestep`.
    def seconds : Float32
      timestep
    end

    # Creates a box body from *half* extents.
    def box(kind : BodyKind, half : Vector, *, at : Vector = Vector.new, category : Int = ALL_BITS, mask : Int = ALL_BITS, sensor = false) : Body
      unless half.all? { |value| value.finite? && value > 0 }
        raise ArgumentError.new("Expected positive finite box half-extents")
      end
      insert(kind, 0, half, at, category, mask, sensor)
    end

    # Creates a sphere body.
    def sphere(kind : BodyKind, radius : Number, *, at : Vector = Vector.new, category : Int = ALL_BITS, mask : Int = ALL_BITS, sensor = false) : Body
      radius = radius.to_f32
      raise ArgumentError.new("Expected a positive finite sphere radius") unless radius.finite? && radius > 0
      insert(kind, 1, Vector.new(radius, 0_f32, 0_f32), at, category, mask, sensor)
    end

    # Creates a capsule body whose segment of `2 * half_height` runs along Y.
    def capsule(kind : BodyKind, half_height : Number, radius : Number, *, at : Vector = Vector.new, category : Int = ALL_BITS, mask : Int = ALL_BITS, sensor = false) : Body
      half_height, radius = half_height.to_f32, radius.to_f32
      unless half_height.finite? && radius.finite? && half_height >= 0 && radius > 0
        raise ArgumentError.new("Expected nonnegative capsule half-height and positive radius")
      end
      insert(kind, 2, Vector.new(half_height, radius, 0_f32), at, category, mask, sensor)
    end

    # Samples are row-major in Z, then X. Size gives total width, height scale and depth.
    def heightfield(rows : Int32, columns : Int32, heights : Indexable(Float32), size : Vector,
                    *, at : Vector = Vector.new, category : Int = ALL_BITS, mask : Int = ALL_BITS) : Body
      check
      unless rows >= 2 && columns >= 2 && rows.to_i64 * columns == heights.size &&
             heights.all?(&.finite?) && size.all? { |value| value.finite? && value > 0 }
        raise ArgumentError.new("Expected a finite rectangular heightfield and positive scale")
      end
      samples = heights.to_a
      dimensions, origin = native(size), native(at)
      body = allocate(BodyKind::Static)
      LibGarnetPhysics3D.heightfield(@native, body.id, rows.to_u32, columns.to_u32, samples.to_unsafe, dimensions, origin,
        Physics3D.bits(category), Physics3D.bits(mask))
      body
    end

    # Creates a static triangle-mesh body from indexed triangles.
    def triangle_mesh(vertices : Indexable(Vector), indices : Indexable(UInt32), *, at : Vector = Vector.new,
                      category : Int = ALL_BITS, mask : Int = ALL_BITS) : Body
      check
      unless vertices.size >= 3 && indices.size > 0 && indices.size % 3 == 0 && indices.all? { |i| i < vertices.size }
        raise ArgumentError.new("Expected indexed 3D collision triangles")
      end
      points = vertices.map { |point| native(point) }
      triangles = indices.to_a
      origin = native(at)
      body = allocate(BodyKind::Static)
      built = LibGarnetPhysics3D.triangle_mesh(@native, body.id, points.to_unsafe, LibC::SizeT.new(points.size),
        triangles.to_unsafe, LibC::SizeT.new(triangles.size), origin, Physics3D.bits(category), Physics3D.bits(mask))
      unless built
        @bodies.delete(body.id)
        raise ArgumentError.new("Invalid 3D triangle collider")
      end
      body
    end

    # Reports whether *body* belongs to this open world and has not been removed.
    def includes?(body : Body) : Bool
      !@native.null? && body.world == @world && @bodies.has_key?(body.id)
    end

    # Removes *body* and its joints. Its end transitions are reported by the next step.
    def remove(body : Body) : Nil
      check(body)
      LibGarnetPhysics3D.remove(@native, body.id)
      @bodies.delete(body.id)
    end

    # Creates one body from posed parts.
    #
    # Dimensions by kind: half extents for a box; X as the sphere radius; X
    # and Y as the half-height and radius of a capsule, cylinder or cone.
    # Hulls and triangle meshes take their `points` (and `indices`). A single
    # part becomes the body's only collider; several form a compound, which
    # can't hold a triangle mesh. Raises `ArgumentError` for invalid parts.
    #
    # The body's colliders are visible to queries at once, before the next
    # step.
    def compound(kind : BodyKind, parts : Indexable(ColliderPart), *, at : Vector = Vector.new,
                 category : Int = ALL_BITS, mask : Int = ALL_BITS, sensor = false) : Body
      check
      raise ArgumentError.new("Expected at least one collider part") if parts.empty?
      if parts.size > 1 && parts.any?(&.kind.triangle_mesh?)
        raise ArgumentError.new("A triangle mesh must be a body's only collider part")
      end
      buffers = [] of Array(LibGarnetPhysics3D::Vec3)
      compound = parts.map { |part| native_part(part, buffers) }
      origin = native(at)
      body = allocate(kind)
      built = LibGarnetPhysics3D.compound(@native, body.id, native_kind(kind), compound.to_unsafe, LibC::SizeT.new(compound.size), origin,
        Physics3D.bits(category), Physics3D.bits(mask), sensor)
      unless built
        @bodies.delete(body.id)
        raise ArgumentError.new("Degenerate convex hull or invalid triangle mesh part")
      end
      buffers.clear
      body
    end

    # Adds *part* to *body* as one more collider, with its own collision
    # layers, sensor flag and material, and returns *number*, the part number
    # contacts and triggers report for it (`Contact#first_part`). The body's
    # first collider is part 0, so *number* must be at least 1; give each
    # added part its own. Triangle meshes can't be added. The body's mass
    # includes the part (at *density*).
    #
    # ```
    # body = world.compound(:dynamic, [ColliderPart.new(:box, V.new(1, 1, 1))])
    # world.attach(body, 1, ColliderPart.new(:sphere, V.new(2, 0, 0)), sensor: true)
    # ```
    def attach(body : Body, number : Int, part : ColliderPart, *, category : Int = ALL_BITS, mask : Int = ALL_BITS,
               sensor : Bool = false, friction : Number = 0.5_f32, restitution : Number = 0_f32,
               density : Number = 1_f32) : UInt32
      check(body)
      raise ArgumentError.new("Part numbers start at 1; the body's first collider is part 0") unless number >= 1
      raise ArgumentError.new("A triangle mesh must be a body's only collider part") if part.kind.triangle_mesh?
      buffers = [] of Array(LibGarnetPhysics3D::Vec3)
      native_part = native_part(part, buffers)
      unless LibGarnetPhysics3D.attach(@native, body.id, number.to_u32, pointerof(native_part), Physics3D.bits(category),
               Physics3D.bits(mask), sensor, friction.to_f32, restitution.to_f32, density.to_f32)
        raise ArgumentError.new("Degenerate convex hull part")
      end
      buffers.clear
      number.to_u32
    end

    private def native_part(part : ColliderPart, buffers : Array(Array(LibGarnetPhysics3D::Vec3))) : LibGarnetPhysics3D::ColliderPart
      validate(part)
      points = part.points.try(&.map { |point| native(point) }) || [] of LibGarnetPhysics3D::Vec3
      buffers << points
      indices = part.indices || [] of UInt32
      q = part.orientation
      LibGarnetPhysics3D::ColliderPart.new(kind: part.kind.value, dimensions: native(part.dimensions), offset: native(part.offset),
        rotation: StaticArray[q.x, q.y, q.z, q.w], points: points.to_unsafe, point_count: LibC::SizeT.new(points.size),
        indices: indices.to_unsafe, index_count: LibC::SizeT.new(indices.size))
    end

    private def validate(part : ColliderPart) : Nil
      x, y, z = part.dimensions.x, part.dimensions.y, part.dimensions.z
      valid = case part.kind
              in .box?                         then x > 0 && y > 0 && z > 0
              in .sphere?                      then x > 0
              in .capsule?, .cylinder?, .cone? then x > 0 && y > 0
              in .convex_hull?                 then (part.points.try(&.size) || 0) >= 4
              in .triangle_mesh?
                points = part.points || [] of Vector
                indices = part.indices || [] of UInt32
                points.size >= 3 && !indices.empty? && indices.size % 3 == 0 && indices.all? { |i| i < points.size }
              end
      raise ArgumentError.new("Invalid #{part.kind} collider part") unless valid && part.dimensions.all?(&.finite?)
    end

    # Welds two bodies at local anchors. Anchors are in each body's local space. A positive `break_impulse` removes
    # the joint after a step whose constraint impulse reaches it; see `broken_joints`.
    def fixed_joint(first : Body, second : Body, *, first_anchor : Vector = Vector.new, second_anchor : Vector = Vector.new,
                    break_impulse : Float32? = nil, contacts = false) : Joint
      joint(0, first, second, first_anchor, second_anchor, Vector.new(1_f32, 0_f32, 0_f32), Vector.new(1_f32, 0_f32, 0_f32),
        nil, 0_f32, 0_f32, 0_f32, break_impulse, contacts)
    end

    # Ball-and-socket joint. `axis` is the twist axis in each body's local space.
    # `twist` limits rotation about it in radians; `swing` limits the cone half-angle.
    # A positive `stiffness` or `damping` springs every free axis toward the rest pose,
    # and `joint_motor` retargets an axis later.
    def spherical_joint(first : Body, second : Body, *, first_anchor : Vector = Vector.new, second_anchor : Vector = Vector.new,
                        axis : Vector = Vector.new(0_f32, 1_f32, 0_f32), second_axis : Vector = axis,
                        twist : Range(Float32, Float32)? = nil, swing : Float32? = nil,
                        stiffness = 0_f32, damping = 0_f32, break_impulse : Float32? = nil, contacts = false) : Joint
      if swing && !(swing.finite? && 0 < swing <= ::Math::PI)
        raise ArgumentError.new("Expected a swing limit in (0, PI]")
      end
      joint(1, first, second, first_anchor, second_anchor, axis, second_axis, twist, swing || 0_f32, stiffness, damping, break_impulse, contacts)
    end

    # Hinge about `axis` in each body's local space, with an optional angle range in radians.
    def revolute_joint(first : Body, second : Body, *, axis : Vector, second_axis : Vector = axis,
                       first_anchor : Vector = Vector.new, second_anchor : Vector = Vector.new,
                       limits : Range(Float32, Float32)? = nil, stiffness = 0_f32, damping = 0_f32,
                       break_impulse : Float32? = nil, contacts = false) : Joint
      joint(2, first, second, first_anchor, second_anchor, axis, second_axis, limits, 0_f32, stiffness, damping, break_impulse, contacts)
    end

    # Springs a free joint axis toward `target` radians. Zero stiffness and damping release it.
    def joint_motor(joint : Joint, axis : JointAxis, target : Float32, *, stiffness : Float32, damping : Float32) : Nil
      check
      unless {target, stiffness, damping}.all?(&.finite?) && stiffness >= 0 && damping >= 0
        raise ArgumentError.new("Expected a finite motor target and nonnegative gains")
      end
      raise Error.new("3D joint is stale or belongs to another World") unless joint.world == @world
      unless LibGarnetPhysics3D.joint_motor(@native, joint.id, axis.value, target, stiffness, damping)
        raise ArgumentError.new("3D joint is stale or that axis is locked")
      end
    end

    # Joints removed by their break impulse during the most recent step, in creation order.
    def broken_joints : Array(Joint)
      check
      Array(Joint).new(LibGarnetPhysics3D.broken_count(@native).to_i) do |index|
        Joint.new(@world, LibGarnetPhysics3D.broken(@native, LibC::SizeT.new(index)))
      end
    end

    private def joint(kind, first, second, first_anchor, second_anchor, first_axis, second_axis, range, swing,
                      stiffness, damping, break_impulse, contacts) : Joint
      check(first)
      check(second)
      raise ArgumentError.new("A joint requires two different bodies") if first == second
      unless {first_axis, second_axis}.all? { |axis| axis.all?(&.finite?) && axis.any? { |value| value != 0 } }
        raise ArgumentError.new("Expected nonzero joint axes")
      end
      unless {stiffness, damping}.all? { |gain| gain.finite? && gain >= 0 }
        raise ArgumentError.new("Expected nonnegative joint motor gains")
      end
      if range && !(range.begin.finite? && range.end.finite? && range.begin <= range.end)
        raise ArgumentError.new("Expected an ordered finite joint limit")
      end
      if break_impulse && !(break_impulse.finite? && break_impulse > 0)
        raise ArgumentError.new("Expected a positive joint break impulse")
      end
      spec = LibGarnetPhysics3D::JointSpec.new(kind: kind, anchor1: native(first_anchor), anchor2: native(second_anchor),
        axis1: native(first_axis), axis2: native(second_axis), limited: !range.nil?,
        limit_min: range.try(&.begin) || 0_f32, limit_max: range.try(&.end) || 0_f32, swing: swing,
        stiffness: stiffness, damping: damping, break_impulse: break_impulse || 0_f32, contacts: contacts)
      @next_joint += 1
      raise ArgumentError.new("Could not create 3D joint") unless LibGarnetPhysics3D.joint(@native, @next_joint, first.id, second.id, pointerof(spec))
      Joint.new(@world, @next_joint)
    end

    # Removes *joint*. Raises `Error` for a stale or foreign joint.
    def remove_joint(joint : Joint) : Nil
      check
      unless joint.world == @world && LibGarnetPhysics3D.remove_joint(@native, joint.id)
        raise Error.new("3D joint is stale or belongs to another World")
      end
    end

    # Changes the simulated time each step advances, for slow motion. The
    # value must be positive and finite; very small steps approach a freeze.
    def timestep=(value : Float32) : Float32
      check
      raise ArgumentError.new("Expected a positive finite fixed step") unless value.finite? && value > 0
      LibGarnetPhysics3D.set_step(@native, value)
      @timestep = value
    end

    # Alias of `#timestep=`.
    def seconds=(value : Float32) : Float32
      self.timestep = value
    end

    # Advances one configured timestep without copying poses.
    #
    # Read `#pose`, `#contacts`, `#triggers`, `#impacts`, `#broken_joints`,
    # `#each_contact` or `#each_trigger` afterwards. Prefer this in per-tick
    # systems.
    def advance : Nil
      check
      LibGarnetPhysics3D.step(@native)
      @tick += 1
      @contacts.clear
      @triggers.clear
      native = LibGarnetPhysics3D::Contact.new
      LibGarnetPhysics3D.contact_count(@native).to_i.times do |index|
        LibGarnetPhysics3D.contact(@native, LibC::SizeT.new(index), pointerof(native))
        (native.sensor ? @triggers : @contacts) << contact(native)
      end
    end

    # Advances one configured timestep and returns a `Frame` with copied poses
    # and transitions. Use `#advance` to skip the copy.
    def step : Frame
      advance
      poses = {} of Body => Garnet::Math::Transform3D
      @bodies.each_key do |id|
        body = Body.new(@world, id)
        poses[body] = pose(body)
      end
      Frame.new(tick, poses, @contacts, @triggers, impacts, broken_joints)
    end

    @[Deprecated("Use `step`, which now returns the Frame.")]
    def step_frame : Frame
      step
    end

    # Sets the world-space translation for the next position-based kinematic step.
    def kinematic_target(body : Body, position : Vector) : Nil
      check(body)
      raise ArgumentError.new("Expected a kinematic body") unless @bodies[body.id].kinematic?
      LibGarnetPhysics3D.target(@native, body.id, native(position))
    end

    # Sets translation and orientation for the next position-based kinematic step.
    # The step derives the body's velocity, so it pushes dynamic bodies it sweeps through.
    def kinematic_target(body : Body, position : Vector, orientation : Garnet::Math::Quaternion) : Nil
      check(body)
      raise ArgumentError.new("Expected a kinematic body") unless @bodies[body.id].kinematic?
      pose = native(position, orientation)
      LibGarnetPhysics3D.target_pose(@native, body.id, pointerof(pose))
    end

    # Moves a body to a full pose immediately without sweeping or pushing, for
    # respawning and pooling. `#teleport(body, position)` keeps the rotation.
    def teleport(body : Body, position : Vector, orientation : Garnet::Math::Quaternion) : Nil
      check(body)
      pose = native(position, orientation)
      LibGarnetPhysics3D.teleport_pose(@native, body.id, pointerof(pose))
    end

    # True while the handle refers to a live body of this world. Contacts
    # reported for a step can name bodies removed after that step.
    def alive?(body : Body) : Bool
      !@native.null? && body.world == @world && @bodies.has_key?(body.id)
    end

    def kind(body : Body) : Kind
      check(body)
      @bodies[body.id]
    end

    # Converts a body in place, keeping its pose, colliders, joints and velocity.
    # A kinematic body that becomes dynamic carries its last derived velocity.
    def change_kind(body : Body, kind : Kind) : Nil
      check(body)
      LibGarnetPhysics3D.set_kind(@native, body.id, native_kind(kind))
      @bodies[body.id] = kind
    end

    # Applies an instantaneous impulse at the center of mass, or at a world-space point.
    def apply_impulse(body : Body, impulse : Vector, *, at : Vector? = nil) : Nil
      check(body)
      LibGarnetPhysics3D.apply_impulse(@native, body.id, native(impulse), native(at || Vector.new), !at.nil?)
    end

    def apply_torque_impulse(body : Body, torque : Vector) : Nil
      check(body)
      LibGarnetPhysics3D.apply_torque_impulse(@native, body.id, native(torque))
    end

    def velocity(body : Body) : Vector
      motion(body).linear
    end

    def angular_velocity(body : Body) : Vector
      motion(body).angular
    end

    def angular_velocity(body : Body, velocity : Vector) : Nil
      check(body)
      LibGarnetPhysics3D.angular_velocity(@native, body.id, native(velocity))
    end

    # Linear velocity in units per second and angular velocity in radians per second.
    def motion(body : Body) : Motion
      check(body)
      result = LibGarnetPhysics3D::Motion.new
      raise Error.new("Native 3D body is unavailable") unless LibGarnetPhysics3D.motion(@native, body.id, pointerof(result))
      Motion.new(vector(result.linear), vector(result.angular))
    end

    # Sets the surface and mass of every collider on the body. Density is mass per cubic unit.
    def material(body : Body, *, friction : Float32 = 0.5_f32, restitution : Float32 = 0_f32, density : Float32 = 1_f32) : Nil
      check(body)
      unless friction.finite? && friction >= 0 && restitution.finite? && 0 <= restitution <= 1 && density.finite? && density > 0
        raise ArgumentError.new("Expected nonnegative friction, restitution in 0..1 and positive density")
      end
      LibGarnetPhysics3D.material(@native, body.id, friction, restitution, density)
    end

    # Also report contacts between this body and kinematic or fixed bodies, which the solver skips.
    # Use it to detect a kinematic actor touching other kinematic or static scenery.
    def kinematic_contacts(body : Body, enabled = true) : Nil
      check(body)
      LibGarnetPhysics3D.kinematic_contacts(@native, body.id, enabled)
    end

    # Continuous collision detection keeps fast bodies from tunneling through thin or small colliders.
    def ccd(body : Body, enabled = true) : Nil
      check(body)
      LibGarnetPhysics3D.ccd(@native, body.id, enabled)
    end

    def damping(body : Body, *, linear : Float32 = 0_f32, angular : Float32 = 0_f32) : Nil
      check(body)
      raise ArgumentError.new("Expected nonnegative finite damping") unless {linear, angular}.all? { |v| v.finite? && v >= 0 }
      LibGarnetPhysics3D.damping(@native, body.id, linear, angular)
    end

    def gravity_scale(body : Body, scale : Float32) : Nil
      check(body)
      raise ArgumentError.new("Expected a finite gravity scale") unless scale.finite?
      LibGarnetPhysics3D.gravity_scale(@native, body.id, scale)
    end

    def sleep(body : Body) : Nil
      check(body)
      LibGarnetPhysics3D.sleep(@native, body.id, 1)
    end

    def wake(body : Body) : Nil
      check(body)
      LibGarnetPhysics3D.sleep(@native, body.id, 0)
    end

    def sleeping?(body : Body) : Bool
      check(body)
      LibGarnetPhysics3D.sleeping(@native, body.id)
    end

    # Speeds below which a resting body may fall asleep, in units and radians per second.
    def sleep_threshold(body : Body, *, linear : Float32, angular : Float32) : Nil
      check(body)
      raise ArgumentError.new("Expected nonnegative finite sleep thresholds") unless {linear, angular}.all? { |v| v.finite? && v >= 0 }
      LibGarnetPhysics3D.sleep_threshold(@native, body.id, linear, angular)
    end

    # Reports every touching pair involving this body whose step impulse reaches `impulse`.
    # Pass nil to stop. Read them from `impacts` after each step.
    def impact_threshold(body : Body, impulse : Float32?) : Nil
      check(body)
      if impulse && !(impulse.finite? && impulse >= 0)
        raise ArgumentError.new("Expected a nonnegative impact impulse")
      end
      LibGarnetPhysics3D.impact_threshold(@native, body.id, impulse || -1_f32)
    end

    # Touching pairs from the most recent step that met an impact threshold, ordered by body ids.
    # `began?` is true when the pair first touched in that step.
    def impacts : Array(Contact)
      check
      Array(Contact).new(LibGarnetPhysics3D.impact_count(@native).to_i) do |index|
        native = LibGarnetPhysics3D::Contact.new
        LibGarnetPhysics3D.impact(@native, LibC::SizeT.new(index), pointerof(native))
        contact(native)
      end
    end

    # Contact transitions from the most recent step.
    def contacts : Array(Contact)
      check
      @contacts.dup
    end

    # Sensor transitions from the most recent step. `Contact#first` is the sensor.
    def triggers : Array(Contact)
      check
      @triggers.dup
    end

    # Yields each contact transition from the most recent step without copying.
    def each_contact(& : Contact ->) : Nil
      @contacts.each { |contact| yield contact }
    end

    # Yields each sensor transition from the most recent step without copying.
    def each_trigger(& : Contact ->) : Nil
      @triggers.each { |contact| yield contact }
    end

    # Returns the current pose of *body*.
    def pose(body : Body) : Garnet::Math::Transform3D
      check(body)
      result = LibGarnetPhysics3D::BodyPose.new
      raise Error.new("Native 3D body is unavailable") unless LibGarnetPhysics3D.pose(@native, body.id, pointerof(result))
      q = result.rotation
      Garnet::Math::Transform3D.new(vector(result.position), Garnet::Math::Quaternion.new(q[0], q[1], q[2], q[3]))
    end

    # Returns the current position of *body*.
    def position(body : Body) : Vector
      pose(body).position
    end

    # Moves *body* to *position* (meters) without simulating the path. Its
    # rotation, velocity and handle are kept.
    def teleport(body : Body, position : Vector) : Nil
      check(body)
      raise Error.new("Native 3D body is unavailable") unless LibGarnetPhysics3D.teleport(@native, body.id, native(position))
    end

    # Sets the linear velocity.
    def velocity(body : Body, velocity : Vector) : Nil
      check(body)
      LibGarnetPhysics3D.velocity(@native, body.id, native(velocity))
    end

    # Casts a ray and returns the closest non-sensor hit within *distance*.
    def raycast(from : Vector, direction : Vector, distance : Number, *, exclude : Body? = nil, category : Int = ALL_BITS, mask : Int = ALL_BITS) : Hit?
      cast(from, direction, distance.to_f32, 0_f32, exclude, Physics3D.bits(category), Physics3D.bits(mask))
    end

    # Sweeps a sphere and returns the closest non-sensor hit within *distance*.
    def spherecast(from : Vector, radius : Number, direction : Vector, distance : Number, *, exclude : Body? = nil, category : Int = ALL_BITS, mask : Int = ALL_BITS) : Hit?
      radius = radius.to_f32
      raise ArgumentError.new("Expected a positive finite sphere radius") unless radius.finite? && radius > 0
      cast(from, direction, distance.to_f32, radius, exclude, Physics3D.bits(category), Physics3D.bits(mask))
    end

    # Computes a collision-constrained move from the current body pose and applies it on step.
    def move_character(body : Body, displacement : Vector, *, margin : Number = 0.01_f32, snap : Number = 0.1_f32) : Movement
      margin, snap = margin.to_f32, snap.to_f32
      check(body)
      unless @bodies[body.id].kinematic? && margin.finite? && margin > 0 && snap.finite? && snap >= 0
        raise ArgumentError.new("Character motion requires a kinematic body, positive margin and nonnegative ground snap")
      end
      moved = LibGarnetPhysics3D::Vec3.new
      grounded = LibGarnetPhysics3D.character(@native, body.id, native(displacement), margin, snap, pointerof(moved))
      Movement.new(vector(moved), grounded, read_character_collisions)
    end

    private def read_character_collisions : Array(CharacterCollision)
      count = LibGarnetPhysics3D.character_hit_count(@native).to_i
      return [] of CharacterCollision if count <= 0
      buffer = Array(LibGarnetPhysics3D::CharacterHit).new(count) { LibGarnetPhysics3D::CharacterHit.new }
      read = LibGarnetPhysics3D.character_hits(@native, buffer.to_unsafe, count.to_u64).to_i
      Array(CharacterCollision).new(read) do |idx|
        hit = buffer[idx]
        CharacterCollision.new(Body.new(@world, hit.body), vector(hit.point), vector(hit.normal), hit.toi)
      end
    end

    # Releases the native world. Handles become stale. Repeated calls have no effect.
    def close : Nil
      return if @native.null?
      check
      LibGarnetPhysics3D.destroy(@native)
      @native = Pointer(Void).null
      @bodies.clear
      @contacts.clear
      @triggers.clear
    end

    # Reports whether `#close` has run.
    def closed? : Bool
      @native.null?
    end

    private def check(body : Body? = nil) : Nil
      raise Error.new("3D physics World is closed") if @native.null?
      raise Error.new("3D physics World used outside owner thread") unless Thread.current == @owner
      if body && (body.world != @world || !@bodies.has_key?(body.id))
        raise Error.new("3D body is stale or belongs to another World")
      end
    end

    private def native_kind(kind : BodyKind) : Int32
      case kind
      when .dynamic?   then 1
      when .kinematic? then 2
      else                  0
      end
    end

    private def allocate(kind : BodyKind) : Body
      @next_id += 1
      @bodies[@next_id] = kind
      Body.new(@world, @next_id)
    end

    private def insert(kind, shape, dimensions, at, category : Int, mask : Int, sensor : Bool) : Body
      check
      size, origin = native(dimensions), native(at)
      category, mask = Physics3D.bits(category), Physics3D.bits(mask)
      body = allocate(kind)
      LibGarnetPhysics3D.insert(@native, body.id, native_kind(kind), shape, size, origin, category, mask, sensor)
      body
    end

    private def cast(from, direction, distance, radius, exclude, category : UInt32, mask : UInt32) : Hit?
      check(exclude)
      raise ArgumentError.new("Expected a positive finite cast distance") unless distance.finite? && distance > 0
      output = LibGarnetPhysics3D::Hit.new
      if LibGarnetPhysics3D.cast(@native, native(from), native(direction.normalized), distance, radius, exclude.try(&.id) || 0_u64, category, mask, pointerof(output))
        Hit.new(Body.new(@world, output.body), output.distance, vector(output.point), vector(output.normal)) if @bodies.has_key?(output.body)
      end
    end

    private def contact(native : LibGarnetPhysics3D::Contact) : Contact
      Contact.new(Body.new(@world, native.first), Body.new(@world, native.second), native.began,
        vector(native.point), vector(native.normal), native.impulse,
        first_part: native.first_part, second_part: native.second_part)
    end

    private def native(position : Vector, orientation : Garnet::Math::Quaternion) : LibGarnetPhysics3D::BodyPose
      q = orientation
      rotation = StaticArray[q.x, q.y, q.z, q.w]
      LibGarnetPhysics3D::BodyPose.new(position: native(position), rotation: rotation)
    end

    private def native(value : Vector) : LibGarnetPhysics3D::Vec3
      raise ArgumentError.new("Expected a finite physics vector") unless value.all?(&.finite?)
      LibGarnetPhysics3D::Vec3.new(x: value.x, y: value.y, z: value.z)
    end

    private def vector(value : LibGarnetPhysics3D::Vec3) : Vector
      Vector.new(value.x, value.y, value.z)
    end
  end
end

require "./garnet-physics3d/*"
