require "spec"
require "../src/garnet-physics3d"

private alias P = Garnet::Physics3D
private alias V = Garnet::Math::Vector3D
private alias Q = Garnet::Math::Quaternion

private def floor(world)
  world.box(:fixed, V.new(20_f32, 0.25_f32, 20_f32), at: V.new(0_f32, -0.25_f32, 0_f32))
end

private def unit_box(world, kind : P::Kind = P::Kind::Dynamic, at = V.new)
  world.box(kind, V.new(0.5_f32, 0.5_f32, 0.5_f32), at: at)
end

describe "Garnet::Physics3D dynamics" do
  it "swings a revolute hinge within its limits" do
    world = P::World.new
    post = world.box(:fixed, V.new(0.1_f32, 0.1_f32, 0.1_f32), at: V.new(0_f32, 3_f32, 0_f32))
    arm = world.box(:dynamic, V.new(0.5_f32, 0.1_f32, 0.1_f32), at: V.new(0.5_f32, 3_f32, 0_f32))
    world.revolute_joint(post, arm, axis: V.new(0_f32, 0_f32, 1_f32), second_anchor: V.new(-0.5_f32, 0_f32, 0_f32),
      limits: -0.5_f32..0.5_f32)
    120.times { world.step }
    end_point = world.position(arm)
    # The arm hangs at the lower limit instead of swinging down to vertical.
    angle = Math.atan2(end_point.dy - 3_f32, end_point.dx)
    angle.should be_close(-0.5, 0.08)
    world.position(arm).dz.should be_close(0_f32, 0.01_f32)
  ensure
    world.try &.close
  end

  it "springs a spherical joint back toward its rest pose with a motor" do
    world = P::World.new(gravity: V.new)
    socket = world.box(:fixed, V.new(0.1_f32, 0.1_f32, 0.1_f32))
    limb = world.capsule(:dynamic, 0.4_f32, 0.1_f32, at: V.new(0_f32, -0.5_f32, 0_f32))
    joint = world.spherical_joint(socket, limb, second_anchor: V.new(0_f32, 0.5_f32, 0_f32),
      swing: 1.2_f32, stiffness: 40_f32, damping: 6_f32)
    world.apply_impulse(limb, V.new(3_f32, 0_f32, 0_f32))
    10.times { world.step }
    world.position(limb).dx.abs.should be > 0.1_f32
    240.times { world.step }
    world.position(limb).dx.should be_close(0_f32, 0.03_f32)
    world.joint_motor(joint, :swing_z, 0.6_f32, stiffness: 40_f32, damping: 6_f32)
    240.times { world.step }
    world.position(limb).dx.abs.should be > 0.15_f32
    expect_raises(ArgumentError, /locked/) do
      hinge = world.revolute_joint(socket, unit_box(world, at: V.new(2_f32, 0_f32, 0_f32)), axis: V.new(0_f32, 1_f32, 0_f32))
      world.joint_motor(hinge, :swing_y, 0_f32, stiffness: 1_f32, damping: 1_f32)
    end
  ensure
    world.try &.close
  end

  it "breaks a joint whose constraint impulse reaches its threshold and reports it once" do
    world = P::World.new
    hook = world.box(:fixed, V.new(0.1_f32, 0.1_f32, 0.1_f32), at: V.new(0_f32, 4_f32, 0_f32))
    light = unit_box(world, at: V.new(-3_f32, 3_f32, 0_f32))
    heavy = unit_box(world, at: V.new(3_f32, 3_f32, 0_f32))
    world.material(heavy, density: 50_f32)
    holds = world.fixed_joint(world.box(:fixed, V.new(0.1_f32, 0.1_f32, 0.1_f32), at: V.new(-3_f32, 4_f32, 0_f32)), light,
      second_anchor: V.new(0_f32, 1_f32, 0_f32), break_impulse: 2_f32)
    snaps = world.fixed_joint(hook, heavy, first_anchor: V.new(3_f32, 0_f32, 0_f32), second_anchor: V.new(0_f32, 1_f32, 0_f32),
      break_impulse: 2_f32)
    broken = [] of P::Joint
    60.times do
      world.step
      broken.concat(world.broken_joints)
    end
    broken.should eq([snaps])
    world.position(heavy).dy.should be < 1_f32
    world.position(light).dy.should be_close(3_f32, 0.05_f32)
    expect_raises(P::Error, /stale/) { world.remove_joint(snaps) }
    world.remove_joint(holds)
  ensure
    world.try &.close
  end

  it "turns a kinematic body with full pose targets and pushes dynamic bodies it sweeps" do
    world = P::World.new
    floor(world)
    paddle = world.box(:kinematic, V.new(2_f32, 0.5_f32, 0.1_f32), at: V.new(0_f32, 0.5_f32, 0_f32))
    crate = unit_box(world, at: V.new(1.5_f32, 0.5_f32, 1.2_f32))
    yaw = Q.axis_angle(V.new(0_f32, 1_f32, 0_f32), -0.6_f32)
    30.times do |i|
      turn = Q.axis_angle(V.new(0_f32, 1_f32, 0_f32), -0.6_f32 * (i + 1) / 30)
      world.kinematic_target(paddle, V.new(0_f32, 0.5_f32, 0_f32), turn)
      world.step
    end
    q = world.pose(paddle).orientation
    (q.x * yaw.x + q.y * yaw.y + q.z * yaw.z + q.w * yaw.w).abs.should be_close(1_f32, 1e-3_f32)
    world.angular_velocity(paddle).dy.should be < 0_f32
    world.position(crate).dz.should be > 1.4_f32
  ensure
    world.try &.close
  end

  it "converts a kinematic actor into a dynamic body that keeps its pose and falls" do
    world = P::World.new
    actor = unit_box(world, :kinematic, V.new(0_f32, 5_f32, 0_f32))
    world.kinematic_target(actor, V.new(0.2_f32, 5_f32, 0_f32))
    world.step
    world.kind(actor).should eq(P::Kind::Kinematic)
    world.change_kind(actor, :dynamic)
    world.kind(actor).should eq(P::Kind::Dynamic)
    world.velocity(actor).dx.should be_close(12_f32, 0.5_f32)
    30.times { world.step }
    world.position(actor).dy.should be < 4.5_f32
    world.position(actor).dx.should be > 1_f32
    expect_raises(ArgumentError, /kinematic/) { world.kinematic_target(actor, V.new) }
  ensure
    world.try &.close
  end

  it "applies linear, point and torque impulses according to mass" do
    world = P::World.new(gravity: V.new)
    light, heavy = unit_box(world), unit_box(world, at: V.new(5_f32, 0_f32, 0_f32))
    world.material(heavy, density: 4_f32)
    world.apply_impulse(light, V.new(2_f32, 0_f32, 0_f32))
    world.apply_impulse(heavy, V.new(2_f32, 0_f32, 0_f32))
    world.velocity(light).dx.should be_close(2_f32, 1e-3_f32)
    world.velocity(heavy).dx.should be_close(0.5_f32, 1e-3_f32)
    spinner = unit_box(world, at: V.new(-5_f32, 0_f32, 0_f32))
    world.apply_impulse(spinner, V.new(0_f32, 0_f32, 1_f32), at: V.new(-4.5_f32, 0_f32, 0_f32))
    world.angular_velocity(spinner).dy.abs.should be > 0.5_f32
    world.angular_velocity(light, V.new(0_f32, 0_f32, 3_f32))
    world.apply_torque_impulse(heavy, V.new(0_f32, 1_f32, 0_f32))
    world.angular_velocity(light).dz.should be_close(3_f32, 1e-3_f32)
    world.angular_velocity(heavy).dy.should be > 0_f32
  ensure
    world.try &.close
  end

  it "reports contact point, normal and impulse and impacts above a threshold" do
    world = P::World.new
    ground = floor(world)
    soft = world.sphere(:dynamic, 0.5_f32, at: V.new(-3_f32, 0.6_f32, 0_f32))
    hard = world.sphere(:dynamic, 0.5_f32, at: V.new(3_f32, 0.6_f32, 0_f32))
    world.velocity(hard, V.new(0_f32, -20_f32, 0_f32))
    world.impact_threshold(hard, 1_f32)
    world.impact_threshold(soft, 1_f32)
    began = [] of P::Contact
    impacts = [] of P::Contact
    20.times do
      world.step
      began.concat(world.contacts.select(&.began?))
      impacts.concat(world.impacts)
    end
    landing = began.find { |c| c.second == hard }.not_nil!
    landing.first.should eq(ground)
    landing.point.dx.should be_close(3_f32, 0.1_f32)
    # A fast landing reports a point inside the shallow penetration.
    landing.point.dy.should be_close(0_f32, 0.25_f32)
    landing.normal.dy.should be_close(1_f32, 0.05_f32)
    landing.impulse.should be > 1_f32
    impacts.map(&.second).uniq.should eq([hard])
    impacts.first.began?.should be_true
    world.impact_threshold(hard, nil)
    world.velocity(hard, V.new(0_f32, -20_f32, 0_f32))
    world.step
    world.impacts.should be_empty
  ensure
    world.try &.close
  end

  it "reports kinematic contacts only when enabled" do
    world = P::World.new
    walker = unit_box(world, :kinematic)
    jeep = unit_box(world, :kinematic, V.new(3_f32, 0_f32, 0_f32))
    world.kinematic_target(jeep, V.new(0.5_f32, 0_f32, 0_f32))
    world.step
    world.contacts.should be_empty
    world.kinematic_contacts(jeep)
    world.kinematic_target(jeep, V.new(0.6_f32, 0_f32, 0_f32))
    world.step
    hit = world.contacts.find(&.began?).not_nil!
    {hit.first, hit.second}.should eq({walker, jeep})
    hit.impulse.should eq(0_f32)
    hit.normal.dx.should be_close(1_f32, 0.05_f32)
  ensure
    world.try &.close
  end

  it "bounces with restitution and holds still with zero gravity scale" do
    world = P::World.new
    # Rapier averages the two surfaces' restitution by default.
    world.material(floor(world), restitution: 1_f32)
    bouncy = world.sphere(:dynamic, 0.25_f32, at: V.new(-2_f32, 3_f32, 0_f32))
    dull = world.sphere(:dynamic, 0.25_f32, at: V.new(2_f32, 3_f32, 0_f32))
    floating = world.sphere(:dynamic, 0.25_f32, at: V.new(0_f32, 3_f32, 4_f32))
    world.material(bouncy, restitution: 0.9_f32)
    world.material(dull, restitution: 0_f32)
    low = 0_f32
    world.gravity_scale(floating, 0_f32)
    peak = 0_f32
    90.times do |i|
      world.step
      peak = Math.max(peak, world.position(bouncy).dy) if i > 50
      low = Math.max(low, world.position(dull).dy) if i > 50
    end
    peak.should be > 1.5_f32
    low.should be < peak - 0.5_f32
    world.position(floating).dy.should be_close(3_f32, 1e-4_f32)
  ensure
    world.try &.close
  end

  it "keeps a fast small body from tunneling through a thin wall with CCD" do
    world = P::World.new(gravity: V.new)
    world.box(:fixed, V.new(0.05_f32, 3_f32, 3_f32), at: V.new(2_f32, 0_f32, 0_f32))
    plain = world.sphere(:dynamic, 0.05_f32, at: V.new(0_f32, 1_f32, 0_f32))
    guarded = world.sphere(:dynamic, 0.05_f32, at: V.new(0_f32, -1_f32, 0_f32))
    world.ccd(guarded)
    {plain, guarded}.each { |body| world.velocity(body, V.new(400_f32, 0_f32, 0_f32)) }
    5.times { world.step }
    world.position(plain).dx.should be > 2_f32
    world.position(guarded).dx.should be < 2_f32
  ensure
    world.try &.close
  end

  it "damps, sleeps, wakes and teleports bodies" do
    world = P::World.new(gravity: V.new)
    damped, free = unit_box(world), unit_box(world, at: V.new(5_f32, 0_f32, 0_f32))
    world.damping(damped, linear: 5_f32, angular: 5_f32)
    {damped, free}.each { |body| world.velocity(body, V.new(0_f32, 0_f32, 2_f32)) }
    60.times { world.step }
    world.velocity(damped).dz.should be < 0.1_f32
    world.velocity(free).dz.should be_close(2_f32, 1e-3_f32)
    world.sleep(free)
    world.sleeping?(free).should be_true
    world.wake(free)
    world.sleeping?(free).should be_false
    world.sleep_threshold(damped, linear: 0.5_f32, angular: 0.5_f32)
    120.times { world.step }
    world.sleeping?(damped).should be_true
    world.teleport(free, V.new(-8_f32, 2_f32, 0_f32), Q.axis_angle(V.new(0_f32, 1_f32, 0_f32), 1_f32))
    world.position(free).should eq(V.new(-8_f32, 2_f32, 0_f32))
    world.step
    world.position(free).dx.should be_close(-8_f32, 1e-3_f32)
  ensure
    world.try &.close
  end

  it "reports whether a body handle is still alive" do
    world = P::World.new
    body = unit_box(world)
    world.alive?(body).should be_true
    world.remove(body)
    world.alive?(body).should be_false
  ensure
    world.try &.close
  end

  it "copies impacts and broken joints into step frames" do
    world = P::World.new
    floor(world)
    ball = world.sphere(:dynamic, 0.5_f32, at: V.new(0_f32, 0.55_f32, 0_f32))
    world.velocity(ball, V.new(0_f32, -10_f32, 0_f32))
    world.impact_threshold(ball, 0.1_f32)
    hook = world.box(:fixed, V.new(0.1_f32, 0.1_f32, 0.1_f32), at: V.new(3_f32, 3_f32, 0_f32))
    weight = unit_box(world, at: V.new(3_f32, 2_f32, 0_f32))
    world.material(weight, density: 50_f32)
    joint = world.fixed_joint(hook, weight, second_anchor: V.new(0_f32, 1_f32, 0_f32), break_impulse: 0.5_f32)
    frames = Array.new(5) { world.step_frame }
    frames.flat_map(&.impacts).map(&.second).uniq.should eq([ball])
    frames.flat_map(&.broken_joints).should eq([joint])
  ensure
    world.try &.close
  end
end

describe "Garnet::Physics3D step length" do
  it "slows the simulation when the step shrinks" do
    full = P::World.new(1_f32 / 60_f32)
    slow = P::World.new(1_f32 / 60_f32)
    slow.seconds = 1_f32 / 600_f32
    a = unit_box(full, at: V.new(0_f32, 10_f32, 0_f32))
    b = unit_box(slow, at: V.new(0_f32, 10_f32, 0_f32))
    30.times { full.step; slow.step }
    fallen_full = 10_f32 - full.position(a).dy
    fallen_slow = 10_f32 - slow.position(b).dy
    fallen_slow.should be < fallen_full / 50
    slow.seconds.should eq(1_f32 / 600_f32)
    expect_raises(ArgumentError) { slow.seconds = 0_f32 }
    full.close
    slow.close
  end
end
