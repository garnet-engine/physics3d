require "spec"
require "../src/garnet-physics3d"

private alias P3 = Garnet::Physics3D

it "shares the 2D world's step, contact, mask and error shapes" do
  world = P3::World.new
  begin
    world.timestep.should eq(world.seconds)
    P3::World::DEFAULT_GRAVITY.y.should be < 0
    floor = world.box(:static, P3::Vector.new(5_f32, 0.25_f32, 5_f32), at: P3::Vector.new(0_f32, -0.25_f32, 0_f32))
    ball = world.sphere(:dynamic, 0.5, at: P3::Vector.new(0_f32, 1_f32, 0_f32), category: 1, mask: UInt64::MAX)
    began = false
    60.times do
      world.advance
      world.each_contact { |contact| began ||= contact.began? && contact.involves?(floor) && contact.involves?(ball) }
    end
    began.should be_true
    frame = world.step
    frame.tick.should eq(world.tick)
    frame.pose(ball).position.y.should be_close(0.5_f32, 0.05_f32)
    world.remove(ball)
    world.includes?(ball).should be_false
    world.step.contacts.any? { |contact| contact.ended? && contact.kind.end? && contact.involves?(ball) }.should be_true
    expect_raises(P3::Error, "stale") { world.pose(ball) }
    expect_raises(ArgumentError, "UInt32") { world.sphere(:static, 1, category: 1_u64 << 40) }
    P3::Error.new("x").should be_a(Garnet::Error)
  ensure
    world.close
  end
  expect_raises(P3::Error, "closed") { world.not_nil!.advance }
end

it "keeps the deprecated Kind, Fixed and step_frame names" do
  world = P3::World.new
  begin
    body = world.sphere(P3::Kind::Fixed, 1_f32)
    P3::BodyKind::Fixed.should eq(P3::BodyKind::Static)
    world.step_frame.pose(body).position.should eq(P3::Vector.new)
    P3::Contact.new(body, body, true).kind.should eq(P3::ContactKind::Begin)
  ensure
    world.close
  end
end
