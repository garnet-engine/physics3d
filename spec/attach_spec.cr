require "spec"
require "../src/garnet-physics3d"

private alias P = Garnet::Physics3D
private alias V = P::Vector

private def cube(half : Float32, at : V = V.new) : Array(V)
  corners = [] of V
  [-half, half].each do |across|
    [-half, half].each do |high|
      [-half, half].each { |deep| corners << V.new(at.x + across, at.y + high, at.z + deep) }
    end
  end
  corners
end

private def settle(world : P::World, steps = 2) : Array(P::Contact)
  triggers = [] of P::Contact
  steps.times do
    world.advance
    triggers.concat(world.triggers)
  end
  triggers
end

describe "Garnet::Physics3D::World#attach" do
  it "adds posed colliders with their own sensor flag to one body" do
    world = P::World.new(gravity: V.new)
    begin
      body = world.compound(:kinematic, [P::ColliderPart.new(:box, V.new(0.5_f32, 0.5_f32, 0.5_f32))])
      world.attach(body, 1, P::ColliderPart.new(:box, V.new(0.5_f32, 0.5_f32, 0.5_f32), offset: V.new(3_f32, 0_f32, 0_f32)))
      world.attach(body, 2, P::ColliderPart.new(:sphere, V.new(1_f32, 0_f32, 0_f32), offset: V.new(0_f32, 0_f32, 6_f32)), sensor: true)

      # Queries see the solid parts at once, and never the sensor.
      world.raycast(V.new(3_f32, 5_f32, 0_f32), V.new(0_f32, -1_f32, 0_f32), 10_f32).try(&.body).should eq(body)
      world.raycast(V.new(0_f32, 5_f32, 6_f32), V.new(0_f32, -1_f32, 0_f32), 10_f32).should be_nil

      visitor = world.sphere(:kinematic, 0.25_f32, at: V.new(0_f32, 0_f32, 6_f32))
      entered = settle(world).select(&.began?)
      entered.size.should eq(1)
      entered.first.first.should eq(body)
      entered.first.first_part.should eq(2_u32)
      entered.first.second.should eq(visitor)
      entered.first.second_part.should eq(0_u32)

      world.teleport(visitor, V.new(0_f32, 0_f32, 20_f32))
      left = settle(world).select(&.ended?)
      left.map(&.first_part).should eq([2_u32])
    ensure
      world.close
    end
  end

  it "reports which part of a visitor entered a sensor" do
    world = P::World.new(gravity: V.new)
    begin
      zone = world.sphere(:static, 1_f32, sensor: true)
      mover = world.compound(:kinematic, [P::ColliderPart.new(:sphere, V.new(0.2_f32, 0_f32, 0_f32))], at: V.new(10_f32, 0_f32, 0_f32))
      world.attach(mover, 7, P::ColliderPart.new(:sphere, V.new(0.2_f32, 0_f32, 0_f32), offset: V.new(-10_f32, 0_f32, 0_f32)))
      entered = settle(world).select(&.began?)
      entered.size.should eq(1)
      entered.first.first.should eq(zone)
      entered.first.second.should eq(mover)
      entered.first.second_part.should eq(7_u32)
    ensure
      world.close
    end
  end

  it "detects a sensor overlapping another sensor, reporting the lower body first" do
    world = P::World.new(gravity: V.new)
    begin
      zone = world.sphere(:static, 1_f32, sensor: true)
      probe = world.sphere(:kinematic, 0.1_f32, at: V.new(0.5_f32, 0_f32, 0_f32), sensor: true)
      entered = settle(world).select(&.began?)
      entered.size.should eq(1)
      entered.first.first.should eq(zone)
      entered.first.second.should eq(probe)
    ensure
      world.close
    end
  end

  it "adds the parts' mass to a dynamic body" do
    world = P::World.new(gravity: V.new)
    begin
      single = world.compound(:dynamic, [P::ColliderPart.new(:box, V.new(0.5_f32, 0.5_f32, 0.5_f32))])
      double = world.compound(:dynamic, [P::ColliderPart.new(:box, V.new(0.5_f32, 0.5_f32, 0.5_f32))], at: V.new(10_f32, 0_f32, 0_f32))
      world.attach(double, 1, P::ColliderPart.new(:box, V.new(0.5_f32, 0.5_f32, 0.5_f32), offset: V.new(0_f32, 2_f32, 0_f32)))
      world.apply_impulse(single, V.new(1_f32, 0_f32, 0_f32))
      world.apply_impulse(double, V.new(1_f32, 0_f32, 0_f32))
      world.velocity(double).x.should be_close(world.velocity(single).x / 2_f32, 1e-3_f32)
    ensure
      world.close
    end
  end

  it "rejects part 0, triangle meshes and degenerate hulls" do
    world = P::World.new
    begin
      body = world.box(:static, V.new(1_f32, 1_f32, 1_f32))
      box = P::ColliderPart.new(:box, V.new(1_f32, 1_f32, 1_f32))
      expect_raises(ArgumentError, /start at 1/) { world.attach(body, 0, box) }
      mesh = P::ColliderPart.triangle_mesh([V.new, V.new(1_f32, 0_f32, 0_f32), V.new(0_f32, 0_f32, 1_f32)], [0_u32, 1_u32, 2_u32])
      expect_raises(ArgumentError, /only collider part/) { world.attach(body, 1, mesh) }
      line = P::ColliderPart.convex_hull([V.new, V.new(1_f32, 0_f32, 0_f32), V.new(2_f32, 0_f32, 0_f32), V.new(3_f32, 0_f32, 0_f32)])
      expect_raises(ArgumentError, /Degenerate/) { world.attach(body, 1, line) }
    ensure
      world.close
    end
  end
end

describe "Garnet::Physics3D.hull_points" do
  it "keeps only the hull's vertices" do
    points = cube(1_f32) + [V.new, V.new(0.5_f32, 0.2_f32, -0.3_f32), V.new(0_f32, 0.9_f32, 0_f32)]
    hull = P.hull_points(points)
    hull.size.should eq(8)
    cube(1_f32).each { |corner| hull.any? { |point| (point - corner).length < 1e-4_f32 }.should be_true }
  end

  it "returns nothing for too few or collinear points" do
    P.hull_points([V.new, V.new(1_f32, 0_f32, 0_f32), V.new(0_f32, 1_f32, 0_f32)]).should be_empty
    P.hull_points([V.new, V.new(1_f32, 0_f32, 0_f32), V.new(2_f32, 0_f32, 0_f32), V.new(3_f32, 0_f32, 0_f32)]).should be_empty
  end
end

describe "Garnet::Physics3D::World#move_shape" do
  # A capsule 1.8 tall with radius 0.4, standing on y = 0 at x = 0.
  half = 0.5_f32
  radius = 0.4_f32
  center = half + radius
  start = V.new(0_f32, center + 0.02_f32, 0_f32)

  it "stops at a wall taller than the step height" do
    world = P::World.new(gravity: V.new)
    begin
      world.box(:static, V.new(20_f32, 0.5_f32, 20_f32), at: V.new(0_f32, -0.5_f32, 0_f32))
      world.box(:static, V.new(0.5_f32, 2_f32, 5_f32), at: V.new(2_f32, 2_f32, 0_f32))
      settings = P::CharacterSettings.new(autostep_max_height: 0.3_f32, autostep_min_width: 0.1_f32)
      moved = world.move_shape(start, half, radius, V.new(3_f32, 0_f32, 0_f32), settings)
      (start.x + moved.translation.x).should be < 1.5_f32 - radius + 0.05_f32
      (start.x + moved.translation.x).should be > 1.5_f32 - radius - 0.1_f32
    ensure
      world.close
    end
  end

  it "steps onto a ledge lower than the step height, and not onto a higher one" do
    world = P::World.new(gravity: V.new)
    begin
      world.box(:static, V.new(20_f32, 0.5_f32, 20_f32), at: V.new(0_f32, -0.5_f32, 0_f32))
      # A 0.25-high curb from x = 1 onwards.
      world.box(:static, V.new(5_f32, 0.125_f32, 5_f32), at: V.new(6_f32, 0.125_f32, 0_f32))
      walk = ->(settings : P::CharacterSettings) do
        position = start
        20.times { position += world.move_shape(position, half, radius, V.new(0.1_f32, -0.01_f32, 0_f32), settings).translation }
        position
      end
      climbed = walk.call(P::CharacterSettings.new(snap: 0.3_f32, autostep_max_height: 0.3_f32, autostep_min_width: 0.1_f32))
      climbed.x.should be > 1.5_f32
      climbed.y.should be_close(0.25_f32 + center, 0.05_f32)

      stopped = walk.call(P::CharacterSettings.new(snap: 0.3_f32, autostep_max_height: 0.1_f32, autostep_min_width: 0.1_f32))
      stopped.x.should be < 1_f32 - radius + 0.05_f32
      stopped.y.should be_close(center, 0.05_f32)
    ensure
      world.close
    end
  end

  it "snaps down to ground and reports being grounded" do
    world = P::World.new(gravity: V.new)
    begin
      world.box(:static, V.new(20_f32, 0.5_f32, 20_f32), at: V.new(0_f32, -0.5_f32, 0_f32))
      moved = world.move_shape(start, half, radius, V.new(0_f32, -1_f32, 0_f32), P::CharacterSettings.new(snap: 0.2_f32))
      moved.grounded?.should be_true
      (start.y + moved.translation.y).should be_close(center, 0.05_f32)
    ensure
      world.close
    end
  end

  it "ignores the excluded body and sensors" do
    world = P::World.new(gravity: V.new)
    begin
      own = world.box(:static, V.new(0.5_f32, 2_f32, 5_f32), at: V.new(2_f32, 2_f32, 0_f32))
      world.box(:static, V.new(0.5_f32, 2_f32, 5_f32), at: V.new(-2_f32, 2_f32, 0_f32), sensor: true)
      moved = world.move_shape(start, half, radius, V.new(3_f32, 0_f32, 0_f32), exclude: own)
      moved.translation.x.should be_close(3_f32, 1e-3_f32)
      back = world.move_shape(start, half, radius, V.new(-3_f32, 0_f32, 0_f32))
      back.translation.x.should be_close(-3_f32, 1e-3_f32)
    ensure
      world.close
    end
  end
end

describe "Garnet::Physics3D::World#overlap_capsule" do
  it "finds solid bodies the capsule overlaps" do
    world = P::World.new
    begin
      wall = world.box(:static, V.new(0.5_f32, 2_f32, 0.5_f32), at: V.new(1_f32, 2_f32, 0_f32))
      world.box(:static, V.new(0.5_f32, 0.5_f32, 0.5_f32), at: V.new(1_f32, 2_f32, 0_f32), sensor: true)
      world.overlap_capsule(V.new(0.3_f32, 1_f32, 0_f32), 0.5_f32, 0.4_f32).should eq([wall])
      world.overlap_capsule(V.new(-2_f32, 1_f32, 0_f32), 0.5_f32, 0.4_f32).should be_empty
      world.overlap_capsule(V.new(0.3_f32, 1_f32, 0_f32), 0.5_f32, 0.4_f32, exclude: wall).should be_empty
    ensure
      world.close
    end
  end
end
