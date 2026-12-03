require "spec"
require "../src/garnet-physics3d"

describe "Garnet::Physics3D extended shapes, joints, queries, character, vehicle and debug drawing" do
  it "creates cylinder, cone and convex_hull colliders and queries overlaps/sweeps" do
    world = Garnet::Physics3D::World.new
    begin
      cyl = world.cylinder(Garnet::Physics3D::BodyKind::Static, 1_f32, 0.5_f32,
        at: Garnet::Physics3D::Vector.new(0_f32, 1_f32, 0_f32))
      cone = world.cone(Garnet::Physics3D::BodyKind::Static, 1_f32, 0.6_f32,
        at: Garnet::Physics3D::Vector.new(4_f32, 1_f32, 0_f32))
      hull_pts = [
        Garnet::Physics3D::Vector.new(-1_f32, 0_f32, -1_f32),
        Garnet::Physics3D::Vector.new(1_f32, 0_f32, -1_f32),
        Garnet::Physics3D::Vector.new(0_f32, 0_f32, 1_f32),
        Garnet::Physics3D::Vector.new(0_f32, 2_f32, 0_f32),
      ]
      hull = world.convex_hull(Garnet::Physics3D::BodyKind::Static, hull_pts,
        at: Garnet::Physics3D::Vector.new(-4_f32, 0_f32, 0_f32))
      world.step

      box_hit = world.boxcast(Garnet::Physics3D::Vector.new(0_f32, 1_f32, 5_f32),
        Garnet::Physics3D::Vector.new(0.25_f32, 0.25_f32, 0.25_f32),
        Garnet::Physics3D::Vector.new(0_f32, 0_f32, -1_f32), 10_f32)
      box_hit.try(&.body).should eq(cyl)

      cap_hit = world.capsulecast(Garnet::Physics3D::Vector.new(4_f32, 1_f32, 5_f32),
        0.4_f32, 0.25_f32, Garnet::Physics3D::Vector.new(0_f32, 0_f32, -1_f32), 10_f32)
      cap_hit.try(&.body).should eq(cone)

      sphere_hits = world.overlap_sphere(Garnet::Physics3D::Vector.new(-4_f32, 0.5_f32, 0_f32), 1.5_f32)
      sphere_hits.should contain(hull)

      box_hits = world.overlap_box(Garnet::Physics3D::Vector.new(0_f32, 1_f32, 0_f32),
        Garnet::Physics3D::Vector.new(1_f32, 1_f32, 1_f32))
      box_hits.should contain(cyl)

      debug = world.debug_drawing
      debug.bounds.size.should eq(3)
      debug.lines.size.should eq(36) # 3 AABBs * 12 edges
    ensure
      world.close
    end
  end

  it "simulates prismatic and 6-DOF generic joints" do
    world = Garnet::Physics3D::World.new(gravity: Garnet::Physics3D::Vector.new(0_f32, -9.81_f32, 0_f32))
    begin
      anchor = world.box(Garnet::Physics3D::BodyKind::Static, Garnet::Physics3D::Vector.new(0.5_f32, 0.5_f32, 0.5_f32),
        at: Garnet::Physics3D::Vector.zero)
      slider = world.box(Garnet::Physics3D::BodyKind::Dynamic, Garnet::Physics3D::Vector.new(0.4_f32, 0.4_f32, 0.4_f32),
        at: Garnet::Physics3D::Vector.new(1_f32, 0_f32, 0_f32))
      world.prismatic_joint(anchor, slider, limits: {-2_f32, 2_f32})
      world.apply_impulse(slider, Garnet::Physics3D::Vector.new(5_f32, 0_f32, 0_f32))

      gen_body = world.box(Garnet::Physics3D::BodyKind::Dynamic, Garnet::Physics3D::Vector.new(0.3_f32, 0.3_f32, 0.3_f32),
        at: Garnet::Physics3D::Vector.new(0_f32, -2_f32, 0_f32))
      locked = Garnet::Physics3D::JointAxes::LinX | Garnet::Physics3D::JointAxes::LinZ |
               Garnet::Physics3D::JointAxes::AngX | Garnet::Physics3D::JointAxes::AngY |
               Garnet::Physics3D::JointAxes::AngZ
      world.generic_joint(anchor, gen_body, locked, anchor2: Garnet::Physics3D::Vector.new(0_f32, 2_f32, 0_f32))

      20.times { world.step }
      world.position(slider).x.should be > 1.1_f32
      world.position(slider).y.abs.should be < 0.1_f32
      world.position(gen_body).y.should be < -2.1_f32
      world.position(gen_body).x.abs.should be < 0.05_f32
    ensure
      world.close
    end
  end

  it "steps a character up a curb with CharacterSettings autostep and drives a raycast vehicle" do
    world = Garnet::Physics3D::World.new
    begin
      # Ground + small 0.25m step
      world.box(Garnet::Physics3D::BodyKind::Static, Garnet::Physics3D::Vector.new(30_f32, 0.5_f32, 30_f32),
        at: Garnet::Physics3D::Vector.new(0_f32, -0.5_f32, 0_f32))
      world.box(Garnet::Physics3D::BodyKind::Static, Garnet::Physics3D::Vector.new(2_f32, 0.125_f32, 2_f32),
        at: Garnet::Physics3D::Vector.new(3_f32, 0.125_f32, 0_f32))

      player = world.capsule(Garnet::Physics3D::BodyKind::Kinematic, 0.5_f32, 0.3_f32,
        at: Garnet::Physics3D::Vector.new(0_f32, 0.85_f32, 0_f32))
      settings = Garnet::Physics3D::CharacterSettings.new(
        autostep_max_height: 0.4_f32,
        autostep_min_width: 0.2_f32,
        autostep_dynamic: false
      )
      25.times do
        world.move_character(player, Garnet::Physics3D::Vector.new(0.1_f32, -0.05_f32, 0_f32), settings)
        world.step
      end
      world.position(player).y.should be > 1.0_f32

      # Raycast vehicle driving forward (-Z) on ground
      chassis = world.box(Garnet::Physics3D::BodyKind::Dynamic, Garnet::Physics3D::Vector.new(0.9_f32, 0.35_f32, 1.8_f32),
        at: Garnet::Physics3D::Vector.new(0_f32, 0.85_f32, 10_f32))
      wheels = [
        Garnet::Physics3D::WheelConfig.new(Garnet::Physics3D::Vector.new(-0.8_f32, -0.2_f32, -1.2_f32), steerable: true, driven: false),
        Garnet::Physics3D::WheelConfig.new(Garnet::Physics3D::Vector.new(0.8_f32, -0.2_f32, -1.2_f32), steerable: true, driven: false),
        Garnet::Physics3D::WheelConfig.new(Garnet::Physics3D::Vector.new(-0.8_f32, -0.2_f32, 1.2_f32), steerable: false, driven: true),
        Garnet::Physics3D::WheelConfig.new(Garnet::Physics3D::Vector.new(0.8_f32, -0.2_f32, 1.2_f32), steerable: false, driven: true),
      ]
      vehicle = Garnet::Physics3D::VehicleController.new(chassis, wheels)
      30.times do
        vehicle.step(world, 1_f32 / 60_f32, throttle: 1_f32)
        world.step
      end
      vehicle.states.count(&.grounded).should be >= 2
      world.position(chassis).z.should be < 9.5_f32
    ensure
      world.close
    end
  end
end
