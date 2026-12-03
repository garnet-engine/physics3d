require "spec"
require "../src/garnet-physics3d"

private alias P = Garnet::Physics3D
private alias V = P::Vector

private def cube_points(half : Float32) : Array(V)
  corners = [] of V
  [-half, half].each do |left|
    [-half, half].each do |low|
      [-half, half].each { |near| corners << V.new(left, low, near) }
    end
  end
  corners
end

describe "Garnet::Physics3D compound parts" do
  it "builds cylinder, cone, convex hull and triangle-mesh parts" do
    world = P::World.new
    begin
      cylinder = world.compound(:static, [P::ColliderPart.new(:cylinder, V.new(1_f32, 0.5_f32, 0_f32))], at: V.new(0_f32, 1_f32, 0_f32))
      cone = world.compound(:static, [P::ColliderPart.new(:cone, V.new(1_f32, 0.5_f32, 0_f32))], at: V.new(4_f32, 1_f32, 0_f32))
      hull = world.compound(:dynamic, [P::ColliderPart.convex_hull(cube_points(0.5_f32))], at: V.new(-4_f32, 3_f32, 0_f32))
      floor = world.compound(:static, [P::ColliderPart.triangle_mesh(
        [V.new(-10_f32, 0_f32, -10_f32), V.new(10_f32, 0_f32, -10_f32), V.new(10_f32, 0_f32, 10_f32), V.new(-10_f32, 0_f32, 10_f32)],
        [0_u32, 2_u32, 1_u32, 0_u32, 3_u32, 2_u32])])

      world.raycast(V.new(0_f32, 1_f32, 5_f32), V.new(0_f32, 0_f32, -1_f32), 10_f32).try(&.body).should eq(cylinder)
      world.raycast(V.new(4_f32, 0.2_f32, 5_f32), V.new(0_f32, 0_f32, -1_f32), 10_f32).try(&.body).should eq(cone)
      world.raycast(V.new(0_f32, 5_f32, 8_f32), V.new(0_f32, -1_f32, 0_f32), 10_f32).try(&.body).should eq(floor)

      120.times { world.step }
      # The hull lands on the triangle mesh with its half-height above it.
      world.position(hull).y.should be_close(0.5_f32, 0.05_f32)
    ensure
      world.close
    end
  end

  it "poses parts with an offset and orientation" do
    world = P::World.new
    begin
      quarter = Garnet::Math::Quaternion.axis_angle(Garnet::Math::Vec3.new(0_f32, 0_f32, 1_f32), (::Math::PI / 2).to_f32)
      # A long X box turned a quarter about Z stands upright at x = 3.
      body = world.compound(:static, [P::ColliderPart.new(:box, V.new(2_f32, 0.1_f32, 0.1_f32), V.new(3_f32, 0_f32, 0_f32), quarter)])
      world.raycast(V.new(3_f32, 1.5_f32, 5_f32), V.new(0_f32, 0_f32, -1_f32), 10_f32).try(&.body).should eq(body)
      world.raycast(V.new(4.5_f32, 0_f32, 5_f32), V.new(0_f32, 0_f32, -1_f32), 10_f32).should be_nil
    ensure
      world.close
    end
  end

  it "rejects invalid parts without adding a body" do
    world = P::World.new
    begin
      mesh = P::ColliderPart.triangle_mesh([V.new, V.new(1_f32, 0_f32, 0_f32), V.new(0_f32, 0_f32, 1_f32)], [0_u32, 1_u32, 2_u32])
      sphere = P::ColliderPart.new(:sphere, V.new(1_f32, 0_f32, 0_f32))
      expect_raises(ArgumentError, /only collider part/) { world.compound(:static, [mesh, sphere]) }
      expect_raises(ArgumentError) { world.compound(:static, [P::ColliderPart.convex_hull([V.new, V.new(1_f32, 0_f32, 0_f32)])]) }
      flat = [V.new, V.new, V.new, V.new]
      expect_raises(ArgumentError, /Degenerate/) { world.compound(:static, [P::ColliderPart.convex_hull(flat)]) }
      expect_raises(ArgumentError) { world.compound(:static, [P::ColliderPart.new(:cylinder, V.new(1_f32, 0_f32, 0_f32))]) }
      world.debug_drawing.bounds.should be_empty
    ensure
      world.close
    end
  end

  it "makes new and teleported bodies visible to queries before a step" do
    world = P::World.new
    begin
      box = world.box(:static, V.new(1_f32, 1_f32, 1_f32), at: V.new(5_f32, 0_f32, 0_f32))
      world.overlap_sphere(V.new(5_f32, 0_f32, 0_f32), 0.5_f32).should eq([box])
      world.teleport(box, V.new(-5_f32, 0_f32, 0_f32), Garnet::Math::Quaternion.new)
      world.overlap_sphere(V.new(5_f32, 0_f32, 0_f32), 0.5_f32).should be_empty
      world.overlap_sphere(V.new(-5_f32, 0_f32, 0_f32), 0.5_f32).should eq([box])
      world.teleport(box, V.new(0_f32, 0_f32, 8_f32))
      world.raycast(V.new(0_f32, 0_f32, 0_f32), V.new(0_f32, 0_f32, 1_f32), 20_f32).try(&.body).should eq(box)
    ensure
      world.close
    end
  end
end

describe "Garnet::Physics3D column queries" do
  it "reports overlaps within the column's height span" do
    world = P::World.new
    begin
      post = world.cylinder(:static, 1_f32, 0.5_f32, at: V.new(0_f32, 1_f32, 0_f32))
      world.column_blocked?(0.8_f32, 0_f32, 0.4_f32).should be_true
      world.column_blocked?(1.0_f32, 0_f32, 0.4_f32).should be_false
      # Above the post's top (y = 2) nothing blocks.
      world.column_blocked?(0_f32, 0_f32, 0.4_f32, bottom: 2.5_f32, top: 4_f32).should be_false
      world.column_blocked?(0_f32, 0_f32, 0.4_f32, exclude: post).should be_false
      world.column_blocked?(0_f32, 0_f32, 0.4_f32, mask: 0).should be_false
    ensure
      world.close
    end
  end

  it "pushes a column out sideways from boxes, rotated boxes and cylinders" do
    world = P::World.new
    begin
      world.box(:static, V.new(1_f32, 0.25_f32, 1_f32), at: V.new(0_f32, 0_f32, 0_f32))
      x, z = world.resolve_column(1.2_f32, 0.3_f32, 0.5_f32)
      x.should be_close(1.5_f32, 0.01_f32)
      z.should be_close(0.3_f32, 0.01_f32)

      world.cylinder(:static, 1_f32, 1_f32, at: V.new(10_f32, 0_f32, 0_f32))
      x, z = world.resolve_column(10_f32, 1.2_f32, 0.5_f32)
      x.should be_close(10_f32, 0.01_f32)
      z.should be_close(1.5_f32, 0.01_f32)

      yaw = Garnet::Math::Quaternion.axis_angle(Garnet::Math::Vec3.new(0_f32, 1_f32, 0_f32), (::Math::PI / 4).to_f32)
      wall = world.box(:static, V.new(2_f32, 1_f32, 0.2_f32), at: V.new(-10_f32, 0_f32, 0_f32))
      world.teleport(wall, V.new(-10_f32, 0_f32, 0_f32), yaw)
      x, z = world.resolve_column(-10_f32 + 0.3_f32, 0.3_f32, 0.4_f32)
      world.column_blocked?(x, z, 0.39_f32).should be_false
      # Pushed along the wall's normal, (1, 0, 1) / sqrt 2 rotated by the yaw.
      (x - (-10_f32 + 0.3_f32)).abs.should be_close((z - 0.3_f32).abs, 0.02_f32)

      far = world.resolve_column(50_f32, 50_f32, 0.5_f32)
      far.should eq({50_f32, 50_f32})
    ensure
      world.close
    end
  end

  it "reports columns deep inside shapes much wider than themselves" do
    world = P::World.new
    begin
      # A wide, squat trunk like Tideweave's scaled tree colliders.
      world.cylinder(:static, 3.087_f32, 9.702_f32, at: V.new(-46_f32, -0.747_f32, -16_f32))
      world.sphere(:static, 9.7_f32, at: V.new(46_f32, 0_f32, 16_f32))
      missed = [] of {Float32, Float32}
      [{-46_f32, -16_f32}, {46_f32, 16_f32}].each do |(center_x, center_z)|
        (-18..18).each do |i|
          (-18..18).each do |j|
            dx, dz = i * 0.5_f32, j * 0.5_f32
            next unless dx * dx + dz * dz < 9_f32 * 9_f32
            missed << {center_x + dx, center_z + dz} unless world.column_blocked?(center_x + dx, center_z + dz, 0.45_f32)
          end
        end
      end
      missed.should be_empty

      # Every interior column is pushed out to the rim.
      stuck = [] of {Float32, Float32}
      (-18..18).each do |i|
        (-18..18).each do |j|
          dx, dz = i * 0.5_f32, j * 0.5_f32
          next unless dx * dx + dz * dz < 9_f32 * 9_f32
          x, z = world.resolve_column(-46_f32 + dx, -16_f32 + dz, 0.45_f32)
          stuck << {dx, dz} if world.column_blocked?(x, z, 0.44_f32)
        end
      end
      stuck.should be_empty
    ensure
      world.close
    end
  end
end
