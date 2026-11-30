require "spec"
require "../src/garnet-physics3d"

alias PhysicsFixture = Garnet::Physics3D
alias PhysicsVector = Garnet::Math::Vec3

describe PhysicsFixture::World do
  it "registers offset compound parts and constrains a body with a fixed joint" do
    v = PhysicsVector
    world = PhysicsFixture::World.new
    anchor = world.box(:static, v.new(0.1_f32, 0.1_f32, 0.1_f32), at: v.new(0_f32, 2_f32, 0_f32))
    body = world.compound(:dynamic, [
      PhysicsFixture::ColliderPart.new(:box, v.new(0.2_f32, 0.2_f32, 0.2_f32), v.new(-1_f32, 0_f32, 0_f32)),
      PhysicsFixture::ColliderPart.new(:sphere, v.new(0.2_f32, 0_f32, 0_f32), v.new(1_f32, 0_f32, 0_f32)),
    ], at: v.new(0_f32, 1_f32, 0_f32))
    joint = world.fixed_joint(anchor, body, first_anchor: v.new(0_f32, -1_f32, 0_f32))
    40.times { world.step }
    world.raycast(v.new(1_f32, 4_f32, 0_f32), v.new(0_f32, -1_f32, 0_f32), 5_f32).not_nil!.body.should eq(body)
    world.position(body).y.should be_close(1_f32, 0.05_f32)
    world.remove_joint(joint)
    25.times { world.step }
    world.position(body).y.should be < 0.5_f32
  ensure
    world.try &.close
  end

  it "reports filtered sensor overlaps and excludes sensors from casts" do
    world = PhysicsFixture::World.new(gravity: PhysicsVector.new)
    zone = world.box(:static, PhysicsVector.new(1_f32, 1_f32, 1_f32), sensor: true, category: 1_u32, mask: 2_u32)
    visitor = world.sphere(:dynamic, 0.3_f32, category: 2_u32, mask: 1_u32)
    world.sphere(:dynamic, 0.3_f32, category: 4_u32, mask: 1_u32)
    world.step
    world.contacts.should be_empty
    world.triggers.map { |event| {event.first, event.second, event.began?} }.should eq([{zone, visitor, true}])
    world.raycast(PhysicsVector.new(0_f32, 2_f32, 0_f32), PhysicsVector.new(0_f32, -1_f32, 0_f32), 4_f32, mask: 2_u32).not_nil!.body.should eq(visitor)
    world.remove(visitor)
    world.step
    world.triggers.map(&.began?).should eq([false])
  ensure
    world.try &.close
  end

  it "assigns layer filters to triangle terrain and heightfields" do
    world = PhysicsFixture::World.new
    vertices = [PhysicsVector.new(-1_f32, 0_f32, -1_f32), PhysicsVector.new(0_f32, 0_f32, 1_f32),
                PhysicsVector.new(1_f32, 0_f32, -1_f32)]
    terrain = world.triangle_mesh(vertices, [0_u32, 1_u32, 2_u32], at: PhysicsVector.new(0_f32, 2_f32, 0_f32), category: 2_u32)
    ground = world.heightfield(2, 2, [0_f32] * 4, PhysicsVector.new(4_f32, 1_f32, 4_f32), category: 4_u32)
    world.step
    start = PhysicsVector.new(0_f32, 4_f32, 0_f32)
    down = PhysicsVector.new(0_f32, -1_f32, 0_f32)
    hit = world.raycast(start, down, 5_f32, mask: 2_u32).not_nil!
    hit.body.should eq(terrain)
    hit.distance.should be_close(2_f32, 1e-3)
    world.raycast(start, down, 5_f32, mask: 4_u32).not_nil!.body.should eq(ground)
    world.raycast(start, down, 5_f32, mask: 8_u32).should be_nil
  ensure
    world.try &.close
  end

  it "keeps a swept chase camera on the near side of an obstacle" do
    world = PhysicsFixture::World.new
    world.box(:static, PhysicsVector.new(3_f32, 3_f32, 0.2_f32), at: PhysicsVector.new(0_f32, 0_f32, 2_f32))
    world.step
    camera = PhysicsFixture::CameraArm.new(distance: 5_f32, radius: 0.2_f32)
    pose = camera.update(world, PhysicsVector.new, yaw: 0_f32, pitch: 0_f32)
    pose.position.z.should be_close(1.58_f32, 0.08_f32)
    pose.view.transform(0_f32, 0_f32, 0_f32)[2].should be < 0_f32
  ensure
    world.try &.close
  end

  it "steps a falling sphere, casts against the published world, and rejects destroyed body handles" do
    world = PhysicsFixture::World.new
    floor = world.box(:static, PhysicsVector.new(5_f32, 0.25_f32, 5_f32), at: PhysicsVector.new(0_f32, -0.25_f32, 0_f32))
    ball = world.sphere(:dynamic, 0.5_f32, at: PhysicsVector.new(0_f32, 3_f32, 0_f32))
    contacts = [] of PhysicsFixture::Contact
    75.times do
      world.step
      contacts.concat(world.contacts)
    end
    world.position(ball).y.should be_close(0.5_f32, 0.025_f32)
    contacts.any? { |contact| contact.began? && {contact.first, contact.second} == {floor, ball} }.should be_true
    hit = world.raycast(PhysicsVector.new(2_f32, 3_f32, 0_f32), PhysicsVector.new(0_f32, -1_f32, 0_f32), 5_f32).not_nil!
    hit.body.should eq(floor)
    hit.distance.should be_close(3_f32, 1e-3)
    world.remove(ball)
    world.step
    world.contacts.any? { |contact| !contact.began? && contact.second == ball }.should be_true
    expect_raises(Garnet::Physics3D::Error, /body/) { world.position(ball) }
  ensure
    world.try &.close
  end

  it "allows lateral capsule motion along a floor and stops it at a wall" do
    world = PhysicsFixture::World.new
    world.box(:static, PhysicsVector.new(5_f32, 0.25_f32, 5_f32), at: PhysicsVector.new(0_f32, -0.25_f32, 0_f32))
    world.box(:static, PhysicsVector.new(0.1_f32, 2_f32, 5_f32), at: PhysicsVector.new(2_f32, 2_f32, 0_f32))
    body = world.capsule(:kinematic, 0.5_f32, 0.25_f32, at: PhysicsVector.new(0_f32, 0.77_f32, 0_f32))
    world.step
    movement = world.move_character(body, PhysicsVector.new(3_f32, -0.2_f32, 0_f32))
    world.step
    movement.grounded?.should be_true
    world.position(body).x.should be_close(1.64_f32, 0.05_f32)
  ensure
    world.try &.close
  end
end
