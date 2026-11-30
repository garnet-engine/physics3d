module Garnet::Physics3D
  # Camera position and view matrix produced by `CameraArm#update`.
  record CameraPose, position : Vector, view : Garnet::Math::Mat4

  # A collision-aware camera boom. Rotation belongs to the caller.
  class CameraArm
    @length : Float32?
    @distance : Float32
    @radius : Float32
    @clearance : Float32
    @return_speed : Float32

    # Creates an arm of *distance* whose sweep uses a sphere of *radius*,
    # stopping *clearance* short of hits and extending back at *return_speed*
    # (units per second).
    def initialize(distance : Number, radius : Number = 0.2_f32, clearance : Number = 0.02_f32, return_speed : Number = 12_f32)
      @distance, @radius, @clearance, @return_speed = distance.to_f32, radius.to_f32, clearance.to_f32, return_speed.to_f32
      unless {@distance, @radius, @clearance, @return_speed}.all? { |value| value.finite? && value >= 0 }
        raise ArgumentError.new("Expected finite nonnegative camera arm settings")
      end
    end

    # Sweeps from *focus* along *yaw* and *pitch* and returns the camera pose.
    def update(world : World, focus : Vector, *, yaw : Number, pitch : Number, exclude : Body? = nil) : CameraPose
      yaw, pitch = yaw.to_f32, pitch.to_f32
      unless focus.all?(&.finite?) && yaw.finite? && pitch.finite?
        raise ArgumentError.new("Expected a finite camera target and angles")
      end
      pitch = pitch.clamp(-1.569_f32, 1.569_f32)
      horizontal = ::Math.cos(pitch)
      direction = Vector.new(::Math.sin(yaw) * horizontal, ::Math.sin(pitch), ::Math.cos(yaw) * horizontal)
      limit = @distance
      if @distance > 0
        hit = if @radius > 0
                world.spherecast(focus, @radius, direction, @distance, exclude: exclude)
              else
                world.raycast(focus, direction, @distance, exclude: exclude)
              end
        limit = {hit.distance - @clearance, 0_f32}.max if hit
      end
      length = @length = {limit, (@length || limit) + @return_speed * world.timestep}.min
      position = focus + direction * length
      CameraPose.new(position, Garnet::Math::Mat4.look_at(position, position - direction))
    end

    # Forgets the previous boom length so the next update snaps.
    def reset : Nil
      @length = nil
    end
  end

  # Input axes are strafe-right and forward. Systems choose the action bindings and yaw.
  class CharacterMotor
    getter? grounded = false
    getter vertical_speed = 0_f32
    @speed : Float32
    @gravity : Float32
    @jump_height : Float32

    # Creates a motor moving at *speed* units per second, falling under
    # *gravity* and jumping to *jump_height*.
    def initialize(speed : Number, gravity : Number = 9.81_f32, jump_height : Number = 1_f32)
      @speed, @gravity, @jump_height = speed.to_f32, gravity.to_f32, jump_height.to_f32
      unless {@speed, @gravity, @jump_height}.all? { |value| value.finite? && value >= 0 }
        raise ArgumentError.new("Expected finite nonnegative character movement settings")
      end
    end

    # Moves *body* using an input vector: X strafes right and Y moves forward,
    # as returned by `Garnet::Input::Plugin#vec2`.
    def update(world : World, body : Body, input : Garnet::Math::Vec2, *, yaw : Number = 0_f32, jump : Bool = false) : Movement
      update(world, body, input.x, input.y, yaw: yaw, jump: jump)
    end

    # Moves kinematic *body* by one step of input, gravity and jumping.
    def update(world : World, body : Body, strafe : Number, forward : Number, *,
               yaw : Number = 0_f32, jump : Bool = false) : Movement
      strafe, forward, yaw = strafe.to_f32, forward.to_f32, yaw.to_f32
      raise ArgumentError.new("Expected finite movement input") unless {strafe, forward, yaw}.all?(&.finite?)
      length = {::Math.hypot(strafe.to_f64, forward.to_f64), 1.0}.max
      x, z = (strafe / length).to_f32, -(forward / length).to_f32
      sine, cosine = ::Math.sin(yaw), ::Math.cos(yaw)
      if jump && grounded?
        @vertical_speed = ::Math.sqrt(2_f32 * @gravity * @jump_height)
      end
      @vertical_speed -= @gravity * world.timestep
      horizontal = @speed * world.timestep
      vertical = @vertical_speed * world.timestep
      desired = Vector.new((cosine*x + sine*z)*horizontal, vertical, (-sine*x + cosine*z)*horizontal)
      moved = world.move_character(body, desired)
      @grounded = moved.grounded?
      @vertical_speed = 0_f32 if (grounded? && vertical <= 0) || (vertical > 0 && moved.translation.y < vertical - 1e-4_f32)
      moved
    end
  end
end
