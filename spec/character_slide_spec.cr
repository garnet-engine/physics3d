require "spec"
require "../src/garnet-physics3d"

describe "Garnet::Physics3D character slide collisions" do
  it "reports wall and floor collision bodies and normals from move_character" do
    world = Garnet::Physics3D::World.new
    begin
      floor = world.box(:static, Garnet::Physics3D::Vector.new(10_f32, 0.5_f32, 10_f32),
        at: Garnet::Physics3D::Vector.new(0_f32, -0.5_f32, 0_f32))
      wall = world.box(:static, Garnet::Physics3D::Vector.new(0.5_f32, 3_f32, 10_f32),
        at: Garnet::Physics3D::Vector.new(2_f32, 1.5_f32, 0_f32))
      hero = world.capsule(:kinematic, 0.4_f32, 0.5_f32,
        at: Garnet::Physics3D::Vector.new(0.5_f32, 1.0_f32, 0_f32))

      movement = world.move_character(hero, Garnet::Physics3D::Vector.new(3_f32, -0.5_f32, 0_f32))
      movement.grounded?.should be_true
      movement.collisions.should_not be_empty

      wall_hit = movement.collisions.find { |collision| collision.body == wall }
      wall_hit.should_not be_nil
      if hit = wall_hit
        hit.normal.x.abs.should be > 0.5_f32
        hit.toi.should be >= 0_f32
      end

      floor_hit = movement.collisions.find { |collision| collision.body == floor }
      floor_hit.should_not be_nil
      if hit = floor_hit
        hit.normal.y.abs.should be > 0.5_f32
      end

      settings = Garnet::Physics3D::CharacterSettings.new(margin: 0.01_f32, snap: 0.1_f32)
      ex_move = world.move_character(hero, Garnet::Physics3D::Vector.new(3_f32, -0.5_f32, 0_f32), settings)
      ex_move.collisions.should_not be_empty
    ensure
      world.close
    end
  end
end
