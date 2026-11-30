require "spec"
require "../src/garnet-physics3d"

it "keeps numbered step poses and sensor transitions after native removal" do
  world = Garnet::Physics3D::World.new
  sensor = world.sphere(:static, 2_f32, sensor: true)
  visitor = world.sphere(:dynamic, 0.5_f32)
  frame = world.step
  frame.tick.should eq(world.tick)
  frame.triggers.clear
  frame.triggers.first.first.should eq(sensor)
  frame.contacts.should be_empty
  original = world.pose(visitor)
  world.remove(visitor)
  world.step
  world.close
  frame.pose(visitor).should eq(original)
  frame.triggers.first.second.should eq(visitor)
ensure
  world.try &.close
end
