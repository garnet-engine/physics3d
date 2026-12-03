module Garnet::Physics3D
  # Configuration for one raycast wheel attached to a vehicle chassis.
  struct WheelConfig
    getter local_anchor : Vector
    getter suspension_rest : Float32
    getter radius : Float32
    getter stiffness : Float32
    getter damping : Float32
    getter grip : Float32
    getter? steerable : Bool
    getter? driven : Bool

    def initialize(
      @local_anchor : Vector,
      @suspension_rest : Float32 = 0.5_f32,
      @radius : Float32 = 0.35_f32,
      @stiffness : Float32 = 35_f32,
      @damping : Float32 = 4.5_f32,
      @grip : Float32 = 6_f32,
      @steerable : Bool = false,
      @driven : Bool = true,
    )
    end
  end

  # Per-step contact and compression telemetry for one wheel.
  record WheelState, grounded : Bool = false, compression : Float32 = 0_f32,
    contact_point : Vector = Vector.zero, contact_normal : Vector = Vector.new(0_f32, 1_f32, 0_f32),
    steer_angle : Float32 = 0_f32

  # Raycast suspension, steering and drive vehicle controller operating on a dynamic chassis `Body`.
  class VehicleController
    getter chassis : Body
    getter wheels : Array(WheelConfig)
    getter states : Array(WheelState)
    property max_steer_angle : Float32
    property engine_force : Float32
    property brake_force : Float32

    def initialize(@chassis : Body, @wheels : Array(WheelConfig), *,
                   @max_steer_angle : Float32 = 0.5_f32,
                   @engine_force : Float32 = 35_f32,
                   @brake_force : Float32 = 40_f32)
      @states = Array(WheelState).new(@wheels.size) { WheelState.new }
    end

    # Applies suspension, lateral tire grip, steering, and drive/brake impulses for one fixed step.
    def step(world : World, dt : Float32, *, throttle : Float32 = 0_f32, steer : Float32 = 0_f32,
             brake : Float32 = 0_f32) : Nil
      pose = world.pose(@chassis)
      motion = world.motion(@chassis)
      rot = pose.orientation
      up = rot.rotate(Vector.new(0_f32, 1_f32, 0_f32)).normalized
      down = up * -1_f32
      chassis_forward = rot.rotate(Vector.new(0_f32, 0_f32, -1_f32)).normalized
      chassis_right = rot.rotate(Vector.new(1_f32, 0_f32, 0_f32)).normalized
      steer_rad = steer.clamp(-1_f32, 1_f32) * @max_steer_angle

      @wheels.each_with_index do |wheel, idx|
        world_anchor = pose.position + rot.rotate(wheel.local_anchor)
        max_len = wheel.suspension_rest + wheel.radius
        hit = world.raycast(world_anchor, down, max_len, exclude: @chassis)
        unless hit
          @states[idx] = WheelState.new(steer_angle: wheel.steerable? ? steer_rad : 0_f32)
          next
        end
        wheel_steer = wheel.steerable? ? steer_rad : 0_f32
        compression = (max_len - hit.distance).clamp(0_f32, wheel.suspension_rest)
        prev_comp = @states[idx].compression
        comp_vel = dt > 0 ? (compression - prev_comp) / dt : 0_f32
        susp_force = {wheel.stiffness * compression + wheel.damping * comp_vel, 0_f32}.max

        cos_s = ::Math.cos(wheel_steer).to_f32
        sin_s = ::Math.sin(wheel_steer).to_f32
        fwd = (chassis_forward * cos_s + chassis_right * sin_s).normalized
        right = (chassis_right * cos_s - chassis_forward * sin_s).normalized

        offset = hit.point - pose.position
        wheel_vel = motion.linear + motion.angular.cross(offset)
        lateral_speed = wheel_vel.dot(right)
        forward_speed = wheel_vel.dot(fwd)

        drive = wheel.driven? ? throttle.clamp(-1_f32, 1_f32) * @engine_force : 0_f32
        brake_dir = forward_speed.abs > 0.05_f32 ? (forward_speed > 0 ? -1_f32 : 1_f32) : 0_f32
        longitudinal = drive + brake_dir * brake.clamp(0_f32, 1_f32) * @brake_force
        lateral = -lateral_speed * wheel.grip

        total_force = up * susp_force + fwd * longitudinal + right * lateral
        world.apply_impulse(@chassis, total_force * dt, at: hit.point)
        @states[idx] = WheelState.new(true, compression, hit.point, hit.normal, wheel_steer)
      end
    end
  end
end
