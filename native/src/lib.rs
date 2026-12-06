use rapier3d::control::{CharacterLength, KinematicCharacterController};
use rapier3d::geometry::{Array2, Ray};
use rapier3d::math::{Pose, Vector};
use rapier3d::parry::query::{QueryDispatcher, ShapeCastOptions};
use rapier3d::prelude::*;
use std::collections::{BTreeMap, BTreeSet, HashMap};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Vec3 {
    x: f32,
    y: f32,
    z: f32,
}

impl From<Vec3> for Vector {
    fn from(v: Vec3) -> Self {
        Self::new(v.x, v.y, v.z)
    }
}

impl From<Vector> for Vec3 {
    fn from(v: Vector) -> Self {
        Self {
            x: v.x,
            y: v.y,
            z: v.z,
        }
    }
}

#[repr(C)]
pub struct BodyPose {
    position: Vec3,
    rotation: [f32; 4],
}

#[repr(C)]
pub struct Hit {
    body: u64,
    distance: f32,
    point: Vec3,
    normal: Vec3,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CharacterHit {
    body: u64,
    point: Vec3,
    normal: Vec3,
    toi: f32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Contact {
    first: u64,
    second: u64,
    began: bool,
    sensor: bool,
    point: Vec3,
    normal: Vec3,
    impulse: f32,
    /// The part of `first` (see garnet_physics3d_attach); 0 for its first
    /// collider and for solid contacts, which are reported per body.
    first_part: u32,
    /// The part of `second`, as for `first_part`.
    second_part: u32,
}

/// The body id and part index stored in a collider's user data: the body in
/// the low 64 bits, the part above them.
fn body_of(collider: &Collider) -> u64 {
    collider.user_data as u64
}

fn part_of(collider: &Collider) -> u32 {
    (collider.user_data >> 64) as u32
}

#[derive(Clone, Copy)]
struct ContactData {
    point: Vec3,
    normal: Vec3,
    impulse: f32,
}

const NO_CONTACT: ContactData = ContactData {
    point: Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    },
    normal: Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    },
    impulse: 0.0,
};

#[repr(C)]
pub struct JointSpec {
    kind: i32,
    anchor1: Vec3,
    anchor2: Vec3,
    axis1: Vec3,
    axis2: Vec3,
    limited: bool,
    limit_min: f32,
    limit_max: f32,
    swing: f32,
    stiffness: f32,
    damping: f32,
    break_impulse: f32,
    contacts: bool,
}

#[repr(C)]
pub struct Motion {
    linear: Vec3,
    angular: Vec3,
}

#[repr(C)]
pub struct ColliderPart {
    kind: i32,
    dimensions: Vec3,
    offset: Vec3,
    rotation: [f32; 4],
    points: *const Vec3,
    point_count: usize,
    indices: *const u32,
    index_count: usize,
}

pub struct World {
    bodies: RigidBodySet,
    colliders: ColliderSet,
    handles: HashMap<u64, RigidBodyHandle>,
    impulse_joints: ImpulseJointSet,
    joint_handles: HashMap<u64, (ImpulseJointHandle, u64, u64)>,
    joint_breaks: HashMap<u64, f32>,
    broken: Vec<u64>,
    impact_thresholds: HashMap<u64, f32>,
    contact_data: BTreeMap<(u64, u64), ContactData>,
    impacts: Vec<Contact>,
    multibody_joints: MultibodyJointSet,
    ccd: CCDSolver,
    islands: IslandManager,
    broad: BroadPhaseBvh,
    narrow: NarrowPhase,
    pipeline: PhysicsPipeline,
    settings: IntegrationParameters,
    gravity: Vector,
    /// Touching pairs after the last step: (first body, first part, second
    /// body, second part, sensor). Solid pairs use part 0 and the lower body
    /// id first; sensor pairs put the sensor first.
    contacts: BTreeSet<(u64, u32, u64, u32, bool)>,
    changes: Vec<Contact>,
    character_hits: Vec<CharacterHit>,
}

impl World {
    fn add(&mut self, id: u64, kind: i32, at: Vec3, collider: ColliderBuilder) {
        let builder = match kind {
            1 => RigidBodyBuilder::dynamic(),
            2 => RigidBodyBuilder::kinematic_position_based(),
            _ => RigidBodyBuilder::fixed(),
        };
        let body = self.bodies.insert(builder.translation(at.into()).build());
        self.colliders.insert_with_parent(
            collider.user_data(id.into()).build(),
            body,
            &mut self.bodies,
        );
        self.handles.insert(id, body);
        self.refresh(body);
    }

    /// Moves a body's colliders to its current pose and updates their
    /// broad-phase bounds, so queries see a new or teleported body before the
    /// next step.
    fn refresh(&mut self, body: RigidBodyHandle) {
        let Some(parent) = self.bodies.get(body) else {
            return;
        };
        let pose = *parent.position();
        let attached = parent.colliders().to_vec();
        for handle in attached {
            let Some(collider) = self.colliders.get_mut(handle) else {
                continue;
            };
            if let Some(relative) = collider.position_wrt_parent().copied() {
                collider.set_position(pose * relative);
            }
            let aabb = collider.compute_broad_phase_aabb(&self.settings, &self.bodies);
            self.broad.set_aabb(&self.settings, handle, aabb);
        }
    }

    fn queries(&self, exclude: u64, groups: Option<InteractionGroups>) -> QueryPipeline<'_> {
        let mut filter = QueryFilter::default().exclude_sensors();
        if let Some(groups) = groups {
            filter = filter.groups(groups);
        }
        if let Some(&handle) = self.handles.get(&exclude) {
            filter = filter.exclude_rigid_body(handle);
        }
        self.broad.as_query_pipeline(
            self.narrow.query_dispatcher(),
            &self.bodies,
            &self.colliders,
            filter,
        )
    }
}

fn collision_groups(category: u32, mask: u32) -> InteractionGroups {
    InteractionGroups::new(
        Group::from_bits_retain(category),
        Group::from_bits_retain(mask),
        InteractionTestMode::And,
    )
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_new(gravity: Vec3, seconds: f32) -> *mut World {
    Box::into_raw(Box::new(World {
        bodies: RigidBodySet::new(),
        colliders: ColliderSet::new(),
        handles: HashMap::new(),
        impulse_joints: ImpulseJointSet::new(),
        joint_handles: HashMap::new(),
        joint_breaks: HashMap::new(),
        broken: Vec::new(),
        impact_thresholds: HashMap::new(),
        contact_data: BTreeMap::new(),
        impacts: Vec::new(),
        multibody_joints: MultibodyJointSet::new(),
        ccd: CCDSolver::new(),
        islands: IslandManager::new(),
        broad: BroadPhaseBvh::new(),
        narrow: NarrowPhase::new(),
        pipeline: PhysicsPipeline::new(),
        settings: IntegrationParameters {
            dt: seconds,
            ..Default::default()
        },
        gravity: gravity.into(),
        contacts: BTreeSet::new(),
        changes: Vec::new(),
        character_hits: Vec::new(),
    }))
}

/// # Safety
/// The pointer must be the live, uniquely owned result of garnet_physics3d_new.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_drop(world: *mut World) {
    // The Crystal owner hands back the unique pointer returned by new.
    drop(unsafe { Box::from_raw(world) });
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_insert(
    world: &mut World,
    id: u64,
    kind: i32,
    shape: i32,
    dimensions: Vec3,
    at: Vec3,
    category: u32,
    mask: u32,
    sensor: bool,
) {
    let collider = match shape {
        1 => ColliderBuilder::ball(dimensions.x),
        2 => ColliderBuilder::capsule_y(dimensions.x, dimensions.y),
        3 => ColliderBuilder::cylinder(dimensions.x, dimensions.y),
        4 => ColliderBuilder::cone(dimensions.x, dimensions.y),
        _ => ColliderBuilder::cuboid(dimensions.x, dimensions.y, dimensions.z),
    };
    let mut collider = collider
        .collision_groups(collision_groups(category, mask))
        .sensor(sensor);
    if sensor {
        collider = collider.active_collision_types(ActiveCollisionTypes::all());
    }
    world.add(id, kind, at, collider);
}

/// Builds the shape of one compound part, or `None` for a degenerate hull or
/// an invalid triangle mesh.
///
/// # Safety
/// The part's point and index pointers must address readable arrays of their
/// supplied lengths (or be null with a zero length).
unsafe fn part_shape(part: &ColliderPart) -> Option<SharedShape> {
    let size = part.dimensions;
    let points = || -> Vec<Vector> {
        if part.points.is_null() || part.point_count == 0 {
            return Vec::new();
        }
        // Crystal keeps the arrays alive for the duration of the call.
        unsafe { std::slice::from_raw_parts(part.points, part.point_count) }
            .iter()
            .copied()
            .map(Vector::from)
            .collect()
    };
    Some(match part.kind {
        1 => SharedShape::ball(size.x),
        2 => SharedShape::capsule_y(size.x, size.y),
        3 => SharedShape::cylinder(size.x, size.y),
        4 => SharedShape::cone(size.x, size.y),
        5 => SharedShape::convex_hull(&points())?,
        6 => {
            if part.indices.is_null() || part.index_count == 0 {
                return None;
            }
            let indices = unsafe { std::slice::from_raw_parts(part.indices, part.index_count) };
            let triangles = indices
                .chunks_exact(3)
                .map(|i| [i[0], i[1], i[2]])
                .collect();
            SharedShape::trimesh(points(), triangles).ok()?
        }
        _ => SharedShape::cuboid(size.x, size.y, size.z),
    })
}

/// Creates one body from posed parts. A single part becomes the body's only
/// collider; several parts form a compound, which cannot hold a triangle
/// mesh. Returns false, adding nothing, when a part's shape is invalid.
///
/// # Safety
/// Parts must point to a readable array of count compound shapes, each with
/// readable point and index arrays of its supplied lengths.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_compound(
    world: &mut World,
    id: u64,
    kind: i32,
    parts: *const ColliderPart,
    count: usize,
    at: Vec3,
    category: u32,
    mask: u32,
    sensor: bool,
) -> bool {
    let parts = unsafe { std::slice::from_raw_parts(parts, count) };
    let mut shapes = Vec::with_capacity(parts.len());
    for part in parts {
        let Some(shape) = (unsafe { part_shape(part) }) else {
            return false;
        };
        if parts.len() > 1 && part.kind == 6 {
            return false;
        }
        let pose = Pose::from_parts(part.offset.into(), rotation(part.rotation));
        shapes.push((pose, shape));
    }
    let mut collider = if shapes.len() == 1 {
        let (pose, shape) = shapes.pop().unwrap();
        ColliderBuilder::new(shape).position(pose)
    } else {
        ColliderBuilder::compound(shapes)
    }
    .collision_groups(collision_groups(category, mask))
    .sensor(sensor);
    if sensor {
        collider = collider.active_collision_types(ActiveCollisionTypes::all());
    }
    world.add(id, kind, at, collider);
    true
}

/// Adds one more collider to an existing body: a posed part with its own
/// collision groups, sensor flag and material, numbered *part* in contact
/// and trigger reports. Returns false, adding nothing, for an unknown body,
/// part 0 (the body's first collider), an invalid shape or a triangle mesh.
///
/// # Safety
/// The part's point and index pointers must address readable arrays of their
/// supplied lengths (or be null with a zero length).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_attach(
    world: &mut World,
    id: u64,
    part: u32,
    shape: &ColliderPart,
    category: u32,
    mask: u32,
    sensor: bool,
    friction: f32,
    restitution: f32,
    density: f32,
) -> bool {
    let Some(&handle) = world.handles.get(&id) else {
        return false;
    };
    if part == 0 || shape.kind == 6 {
        return false;
    }
    let Some(built) = (unsafe { part_shape(shape) }) else {
        return false;
    };
    let pose = Pose::from_parts(shape.offset.into(), rotation(shape.rotation));
    let mut collider = ColliderBuilder::new(built)
        .position(pose)
        .collision_groups(collision_groups(category, mask))
        .sensor(sensor)
        .friction(friction)
        .restitution(restitution)
        .density(density)
        .user_data(((part as u128) << 64) | id as u128);
    if sensor {
        collider = collider.active_collision_types(ActiveCollisionTypes::all());
    }
    world
        .colliders
        .insert_with_parent(collider.build(), handle, &mut world.bodies);
    world.refresh(handle);
    true
}

/// Computes the vertices of the convex hull of *points*, writing up to
/// *capacity* of them to *output*. Returns the hull's vertex count (which
/// can exceed *capacity*: call again with room for all), or 0 when the
/// points are degenerate (fewer than four, or all collinear).
///
/// # Safety
/// Points must address count readable Vec3s and output capacity writable ones.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_hull(
    points: *const Vec3,
    count: usize,
    output: *mut Vec3,
    capacity: usize,
) -> usize {
    if points.is_null() || count < 4 {
        return 0;
    }
    let slice = unsafe { std::slice::from_raw_parts(points, count) };
    let pts: Vec<Vector> = slice.iter().copied().map(Vector::from).collect();
    let Some(shape) = SharedShape::convex_hull(&pts) else {
        return 0;
    };
    let Some(hull) = shape.as_convex_polyhedron() else {
        return 0;
    };
    let vertices = hull.points();
    if !output.is_null() {
        let out = unsafe { std::slice::from_raw_parts_mut(output, capacity) };
        for (slot, point) in out.iter_mut().zip(vertices.iter()) {
            *slot = (*point).into();
        }
    }
    vertices.len()
}

/// Moves a free shape (not a body) from *from* by *delta* with Rapier's
/// kinematic character controller, sliding along walls, climbing slopes up
/// to *max_slope_climb* radians, stepping onto ledges up to *step_height*
/// high (at least *step_width* deep), and snapping down to ground within
/// *snap*. Shapes: box (0, half extents), sphere (1, radius in x) or a
/// Y capsule (2, segment half-height in x and radius in y). The *exclude*
/// body and sensors are ignored. Writes the translation actually applied to
/// *output* and returns whether the shape ends on the ground.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_move_shape(
    world: &World,
    shape_kind: i32,
    dimensions: Vec3,
    from: Vec3,
    delta: Vec3,
    exclude: u64,
    category: u32,
    mask: u32,
    margin: f32,
    snap: f32,
    max_slope_climb: f32,
    min_slope_slide: f32,
    step_height: f32,
    step_width: f32,
    output: &mut Vec3,
) -> bool {
    let shape = match shape_kind {
        1 => SharedShape::ball(dimensions.x),
        2 => SharedShape::capsule_y(dimensions.x, dimensions.y),
        _ => SharedShape::cuboid(dimensions.x, dimensions.y, dimensions.z),
    };
    let query = world.queries(exclude, column_groups(category, mask));
    let autostep =
        (step_height > 0.0 && step_width > 0.0).then_some(rapier3d::control::CharacterAutostep {
            max_height: CharacterLength::Absolute(step_height),
            min_width: CharacterLength::Absolute(step_width),
            include_dynamic_bodies: false,
        });
    let mut controller = KinematicCharacterController {
        offset: CharacterLength::Absolute(margin),
        max_slope_climb_angle: max_slope_climb,
        min_slope_slide_angle: min_slope_slide,
        autostep,
        snap_to_ground: None,
        ..Default::default()
    };
    let origin = Pose::from_translation(from.into());
    // Separate lateral and vertical moves so resting contact cannot stall lateral travel.
    let lateral = controller.move_shape(
        world.settings.dt,
        &query,
        shape.as_ref(),
        &origin,
        Vector::new(delta.x, 0.0, delta.z),
        |_| {},
    );
    let mut after = origin;
    after.translation += lateral.translation;
    if snap > 0.0 && delta.y <= 0.0 {
        controller.snap_to_ground = Some(CharacterLength::Absolute(snap));
    }
    let vertical = controller.move_shape(
        world.settings.dt,
        &query,
        shape.as_ref(),
        &after,
        Vector::new(0.0, delta.y, 0.0),
        |_| {},
    );
    *output = (lateral.translation + vertical.translation).into();
    vertical.grounded
}

fn joint_frame(anchor: Vec3, axis: Vec3) -> Pose {
    let axis = Vector::from(axis).normalize_or(Vector::X);
    Pose::from_parts(anchor.into(), Rotation::from_rotation_arc(Vector::X, axis))
}

/// Creates a fixed (0), spherical (1) or revolute (2) joint. Each body's local
/// frame places its X axis along the supplied axis: the twist axis of a
/// spherical joint and the hinge of a revolute joint.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_joint(
    world: &mut World,
    id: u64,
    first: u64,
    second: u64,
    spec: &JointSpec,
) -> bool {
    let (Some(&left), Some(&right)) = (world.handles.get(&first), world.handles.get(&second))
    else {
        return false;
    };
    let locked = match spec.kind {
        1 => JointAxesMask::LOCKED_SPHERICAL_AXES,
        2 => JointAxesMask::LOCKED_REVOLUTE_AXES,
        3 => JointAxesMask::LOCKED_PRISMATIC_AXES,
        4 => JointAxesMask::from_bits_truncate(spec.swing as u8),
        _ => JointAxesMask::LOCKED_FIXED_AXES,
    };
    let mut joint = GenericJointBuilder::new(locked)
        .local_frame1(joint_frame(spec.anchor1, spec.axis1))
        .local_frame2(joint_frame(spec.anchor2, spec.axis2))
        .contacts_enabled(spec.contacts)
        .build();
    let free: &[JointAxis] = match spec.kind {
        1 => &[JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ],
        2 => &[JointAxis::AngX],
        3 => &[JointAxis::LinX],
        4 => &[
            JointAxis::LinX,
            JointAxis::LinY,
            JointAxis::LinZ,
            JointAxis::AngX,
            JointAxis::AngY,
            JointAxis::AngZ,
        ],
        _ => &[],
    };
    if spec.limited && !free.is_empty() {
        let primary = if spec.kind == 3 {
            JointAxis::LinX
        } else {
            JointAxis::AngX
        };
        joint.set_limits(primary, [spec.limit_min, spec.limit_max]);
    }
    if spec.kind == 1 && spec.swing > 0.0 {
        joint.set_limits(JointAxis::AngY, [-spec.swing, spec.swing]);
        joint.set_limits(JointAxis::AngZ, [-spec.swing, spec.swing]);
    }
    if spec.stiffness > 0.0 || spec.damping > 0.0 {
        for &axis in free {
            if !locked.contains(axis.into()) {
                joint.set_motor_position(axis, 0.0, spec.stiffness, spec.damping);
            }
        }
    }
    let handle = world.impulse_joints.insert(left, right, joint, true);
    world.joint_handles.insert(id, (handle, first, second));
    if spec.break_impulse > 0.0 {
        world.joint_breaks.insert(id, spec.break_impulse);
    }
    true
}

/// Drives one free angular axis (0 = twist/hinge, 1 and 2 = swing) toward a target angle.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_joint_motor(
    world: &mut World,
    id: u64,
    axis: i32,
    target: f32,
    stiffness: f32,
    damping: f32,
) -> bool {
    let Some(&(handle, _, _)) = world.joint_handles.get(&id) else {
        return false;
    };
    let Some(joint) = world.impulse_joints.get_mut(handle, true) else {
        return false;
    };
    let axis = match axis {
        1 => JointAxis::AngY,
        2 => JointAxis::AngZ,
        3 => JointAxis::LinX,
        4 => JointAxis::LinY,
        5 => JointAxis::LinZ,
        _ => JointAxis::AngX,
    };
    if joint.data.locked_axes.contains(axis.into()) {
        return false;
    }
    joint
        .data
        .set_motor_position(axis, target, stiffness, damping);
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_broken_count(world: &World) -> usize {
    world.broken.len()
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_broken(world: &World, offset: usize) -> u64 {
    world.broken.get(offset).copied().unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_remove_joint(world: &mut World, id: u64) -> bool {
    if let Some((handle, _, _)) = world.joint_handles.remove(&id) {
        world.joint_breaks.remove(&id);
        return world.impulse_joints.remove(handle, true).is_some();
    }
    false
}

/// # Safety
/// Samples must point to a readable row-major grid of rows times columns floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_heightfield(
    world: &mut World,
    id: u64,
    rows: u32,
    columns: u32,
    samples: *const f32,
    size: Vec3,
    at: Vec3,
    category: u32,
    mask: u32,
) {
    let (rows, columns) = (rows as usize, columns as usize);
    // Crystal passes a validated row-major grid for the duration of this call.
    let samples = unsafe { std::slice::from_raw_parts(samples, rows * columns) };
    let mut column_major = vec![0.0; samples.len()];
    for z in 0..rows {
        for x in 0..columns {
            column_major[z + x * rows] = samples[z * columns + x];
        }
    }
    let collider =
        ColliderBuilder::heightfield(Array2::new(rows, columns, column_major), size.into())
            .collision_groups(collision_groups(category, mask));
    world.add(id, 0, at, collider);
}

/// # Safety
/// The two input pointers must address readable arrays of their supplied lengths.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_triangle_mesh(
    world: &mut World,
    id: u64,
    vertices: *const Vec3,
    vertex_count: usize,
    indices: *const u32,
    index_count: usize,
    at: Vec3,
    category: u32,
    mask: u32,
) -> bool {
    let vertices = unsafe { std::slice::from_raw_parts(vertices, vertex_count) };
    let vertices = vertices.iter().copied().map(Vector::from).collect();
    let indices = unsafe { std::slice::from_raw_parts(indices, index_count) };
    let triangles = indices
        .chunks_exact(3)
        .map(|i| [i[0], i[1], i[2]])
        .collect();
    let Ok(collider) = ColliderBuilder::trimesh(vertices, triangles) else {
        return false;
    };
    world.add(
        id,
        0,
        at,
        collider.collision_groups(collision_groups(category, mask)),
    );
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_remove(world: &mut World, id: u64) {
    if let Some(handle) = world.handles.remove(&id) {
        world.impact_thresholds.remove(&id);
        let breaks = &mut world.joint_breaks;
        world.joint_handles.retain(|joint, &mut (_, a, b)| {
            let keep = a != id && b != id;
            if !keep {
                breaks.remove(joint);
            }
            keep
        });
        world.bodies.remove(
            handle,
            &mut world.islands,
            &mut world.colliders,
            &mut world.impulse_joints,
            &mut world.multibody_joints,
            true,
        );
    }
}

/// Changes the length of each following step, for slow motion. Kinematic
/// targets and velocities are interpreted against the new step.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_set_step(world: &mut World, seconds: f32) {
    world.settings.dt = seconds;
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_step(world: &mut World) {
    world.pipeline.step(
        world.gravity,
        &world.settings,
        &mut world.islands,
        &mut world.broad,
        &mut world.narrow,
        &mut world.bodies,
        &mut world.colliders,
        &mut world.impulse_joints,
        &mut world.multibody_joints,
        &mut world.ccd,
        &(),
        &(),
    );
    world.broken.clear();
    let mut snapped = Vec::new();
    for (&id, &limit) in &world.joint_breaks {
        let Some(&(handle, _, _)) = world.joint_handles.get(&id) else {
            continue;
        };
        if let Some(joint) = world.impulse_joints.get(handle) {
            let i = joint.impulses;
            let linear = (i[0] * i[0] + i[1] * i[1] + i[2] * i[2]).sqrt();
            let angular = (i[3] * i[3] + i[4] * i[4] + i[5] * i[5]).sqrt();
            if linear.max(angular) >= limit {
                snapped.push(id);
            }
        }
    }
    snapped.sort_unstable();
    for id in snapped {
        if let Some((handle, _, _)) = world.joint_handles.remove(&id) {
            world.joint_breaks.remove(&id);
            world.impulse_joints.remove(handle, true);
            world.broken.push(id);
        }
    }
    let mut data = BTreeMap::new();
    let mut current: BTreeSet<_> = BTreeSet::new();
    for pair in world.narrow.contact_pairs() {
        if !pair.has_any_active_contact() {
            continue;
        }
        let (Some(c1), Some(c2)) = (
            world.colliders.get(pair.collider1),
            world.colliders.get(pair.collider2),
        ) else {
            continue;
        };
        let (a, b) = (body_of(c1), body_of(c2));
        let mut impulse = 0.0;
        let mut point = Vector::ZERO;
        let mut normal = Vector::ZERO;
        let mut strongest = -1.0;
        for manifold in &pair.manifolds {
            let total: f32 = manifold.points.iter().map(|p| p.data.impulse).sum();
            impulse += total;
            if total > strongest
                && let Some(contact) = manifold.data.solver_contacts.first()
            {
                strongest = total;
                point = contact.point;
                normal = manifold.data.normal;
            }
        }
        // Report the normal pointing from the lower id toward the higher id.
        if a > b {
            normal = -normal;
        }
        let key = (a.min(b), a.max(b));
        data.insert(
            key,
            ContactData {
                point: point.into(),
                normal: normal.into(),
                impulse,
            },
        );
        current.insert((key.0, 0, key.1, 0, false));
    }
    current.extend(
        world
            .narrow
            .intersection_pairs()
            .filter_map(|(first, second, overlaps)| {
                if !overlaps {
                    return None;
                }
                let first = world.colliders.get(first)?;
                let second = world.colliders.get(second)?;
                let a = (body_of(first), part_of(first));
                let b = (body_of(second), part_of(second));
                // With two sensors, report the pair from the lower body first.
                let (sensor, visitor) = if first.is_sensor() && (!second.is_sensor() || a <= b) {
                    (a, b)
                } else {
                    (b, a)
                };
                Some((sensor.0, sensor.1, visitor.0, visitor.1, true))
            }),
    );
    world.changes.clear();
    world
        .changes
        .extend(world.contacts.difference(&current).map(
            |&(first, first_part, second, second_part, sensor)| {
                let last = if sensor {
                    NO_CONTACT
                } else {
                    world
                        .contact_data
                        .get(&(first, second))
                        .copied()
                        .unwrap_or(NO_CONTACT)
                };
                Contact {
                    first,
                    second,
                    began: false,
                    sensor,
                    point: last.point,
                    normal: last.normal,
                    impulse: 0.0,
                    first_part,
                    second_part,
                }
            },
        ));
    world
        .changes
        .extend(current.difference(&world.contacts).map(
            |&(first, first_part, second, second_part, sensor)| {
                let now = if sensor {
                    NO_CONTACT
                } else {
                    data.get(&(first, second)).copied().unwrap_or(NO_CONTACT)
                };
                Contact {
                    first,
                    second,
                    began: true,
                    sensor,
                    point: now.point,
                    normal: now.normal,
                    impulse: now.impulse,
                    first_part,
                    second_part,
                }
            },
        ));
    world.impacts.clear();
    if !world.impact_thresholds.is_empty() {
        for (&(first, second), now) in &data {
            let limit = [first, second]
                .iter()
                .filter_map(|id| world.impact_thresholds.get(id))
                .copied()
                .reduce(f32::min);
            if limit.is_some_and(|limit| now.impulse >= limit) {
                world.impacts.push(Contact {
                    first,
                    second,
                    began: !world.contacts.contains(&(first, 0, second, 0, false)),
                    sensor: false,
                    point: now.point,
                    normal: now.normal,
                    impulse: now.impulse,
                    first_part: 0,
                    second_part: 0,
                });
            }
        }
    }
    world.contacts = current;
    world.contact_data = data;
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_contact_count(world: &World) -> usize {
    world.changes.len()
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_contact(
    world: &World,
    offset: usize,
    output: &mut Contact,
) -> bool {
    let Some(contact) = world.changes.get(offset) else {
        return false;
    };
    *output = *contact;
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_impact_count(world: &World) -> usize {
    world.impacts.len()
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_impact(
    world: &World,
    offset: usize,
    output: &mut Contact,
) -> bool {
    let Some(contact) = world.impacts.get(offset) else {
        return false;
    };
    *output = *contact;
    true
}

/// Reports every touching pair involving this body whose total impulse reaches the threshold.
/// A negative threshold stops reporting.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_impact_threshold(world: &mut World, id: u64, threshold: f32) {
    if threshold < 0.0 {
        world.impact_thresholds.remove(&id);
    } else if world.handles.contains_key(&id) {
        world.impact_thresholds.insert(id, threshold);
    }
}

fn body_mut(world: &mut World, id: u64) -> Option<&mut RigidBody> {
    let handle = *world.handles.get(&id)?;
    world.bodies.get_mut(handle)
}

fn rotation(q: [f32; 4]) -> Rotation {
    Rotation::from_xyzw(q[0], q[1], q[2], q[3]).normalize()
}

/// Sets both translation and orientation for the next position-based kinematic step.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_target_pose(world: &mut World, id: u64, pose: &BodyPose) {
    if let Some(body) = body_mut(world, id) {
        body.set_next_kinematic_position(Pose::from_parts(
            pose.position.into(),
            rotation(pose.rotation),
        ));
    }
}

/// Moves a body immediately without sweeping, for pooling and respawning.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_teleport_pose(world: &mut World, id: u64, pose: &BodyPose) {
    if let Some(body) = body_mut(world, id) {
        let pose = Pose::from_parts(pose.position.into(), rotation(pose.rotation));
        body.set_position(pose, true);
        if body.is_kinematic() {
            body.set_next_kinematic_position(pose);
        }
        if let Some(&handle) = world.handles.get(&id) {
            world.refresh(handle);
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_set_kind(world: &mut World, id: u64, kind: i32) {
    if let Some(body) = body_mut(world, id) {
        let kind = match kind {
            1 => RigidBodyType::Dynamic,
            2 => RigidBodyType::KinematicPositionBased,
            _ => RigidBodyType::Fixed,
        };
        body.set_body_type(kind, true);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_apply_impulse(
    world: &mut World,
    id: u64,
    impulse: Vec3,
    point: Vec3,
    at_point: bool,
) {
    if let Some(body) = body_mut(world, id) {
        if at_point {
            body.apply_impulse_at_point(impulse.into(), point.into(), true);
        } else {
            body.apply_impulse(impulse.into(), true);
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_apply_torque_impulse(world: &mut World, id: u64, torque: Vec3) {
    if let Some(body) = body_mut(world, id) {
        body.apply_torque_impulse(torque.into(), true);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_angular_velocity(world: &mut World, id: u64, velocity: Vec3) {
    if let Some(body) = body_mut(world, id) {
        body.set_angvel(velocity.into(), true);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_motion(world: &World, id: u64, output: &mut Motion) -> bool {
    let Some(body) = world.handles.get(&id).and_then(|h| world.bodies.get(*h)) else {
        return false;
    };
    *output = Motion {
        linear: body.linvel().into(),
        angular: body.angvel().into(),
    };
    true
}

/// Applies friction, restitution and density to every collider of the body and refreshes its mass.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_material(
    world: &mut World,
    id: u64,
    friction: f32,
    restitution: f32,
    density: f32,
) {
    let Some(&handle) = world.handles.get(&id) else {
        return;
    };
    let colliders: Vec<_> = world.bodies[handle].colliders().to_vec();
    for collider in colliders {
        if let Some(collider) = world.colliders.get_mut(collider) {
            collider.set_friction(friction);
            collider.set_restitution(restitution);
            collider.set_density(density);
        }
    }
    world.bodies[handle].recompute_mass_properties_from_colliders(&world.colliders);
}

/// Also reports contacts against kinematic and fixed bodies, which are skipped by default.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_kinematic_contacts(world: &mut World, id: u64, enabled: bool) {
    let Some(&handle) = world.handles.get(&id) else {
        return;
    };
    let types = if enabled {
        ActiveCollisionTypes::all()
    } else {
        ActiveCollisionTypes::default()
    };
    let colliders: Vec<_> = world.bodies[handle].colliders().to_vec();
    for collider in colliders {
        if let Some(collider) = world.colliders.get_mut(collider)
            && !collider.is_sensor()
        {
            collider.set_active_collision_types(types);
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_ccd(world: &mut World, id: u64, enabled: bool) {
    if let Some(body) = body_mut(world, id) {
        body.enable_ccd(enabled);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_damping(world: &mut World, id: u64, linear: f32, angular: f32) {
    if let Some(body) = body_mut(world, id) {
        body.set_linear_damping(linear);
        body.set_angular_damping(angular);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_gravity_scale(world: &mut World, id: u64, scale: f32) {
    if let Some(body) = body_mut(world, id) {
        body.set_gravity_scale(scale, true);
    }
}

/// Mode 0 wakes the body, 1 puts it to sleep.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_sleep(world: &mut World, id: u64, mode: i32) {
    if let Some(body) = body_mut(world, id) {
        if mode == 1 {
            body.sleep();
        } else {
            body.wake_up(true);
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_sleeping(world: &World, id: u64) -> bool {
    world
        .handles
        .get(&id)
        .and_then(|h| world.bodies.get(*h))
        .is_some_and(|body| body.is_sleeping())
}

/// Velocity thresholds below which the body may fall asleep. The linear one is in units per second.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_sleep_threshold(
    world: &mut World,
    id: u64,
    linear: f32,
    angular: f32,
) {
    let length_unit = world.settings.length_unit;
    if let Some(body) = body_mut(world, id) {
        let activation = body.activation_mut();
        activation.normalized_linear_threshold = linear / length_unit;
        activation.angular_threshold = angular;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_pose(world: &World, id: u64, output: &mut BodyPose) -> bool {
    let Some(body) = world
        .handles
        .get(&id)
        .and_then(|handle| world.bodies.get(*handle))
    else {
        return false;
    };
    *output = BodyPose {
        position: body.translation().into(),
        rotation: body.rotation().to_array(),
    };
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_target(world: &mut World, id: u64, position: Vec3) {
    if let Some(&handle) = world.handles.get(&id) {
        world.bodies[handle].set_next_kinematic_translation(position.into());
    }
}

/// Moves a body to *position* without simulating the path, keeping its
/// rotation and velocity. A kinematic body's pending target moves with it.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_teleport(world: &mut World, id: u64, position: Vec3) -> bool {
    let Some(body) = world
        .handles
        .get(&id)
        .and_then(|handle| world.bodies.get_mut(*handle))
    else {
        return false;
    };
    body.set_translation(position.into(), true);
    if body.is_kinematic() {
        body.set_next_kinematic_translation(position.into());
    }
    if let Some(&handle) = world.handles.get(&id) {
        world.refresh(handle);
    }
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_velocity(world: &mut World, id: u64, velocity: Vec3) {
    if let Some(body) = world
        .handles
        .get(&id)
        .and_then(|handle| world.bodies.get_mut(*handle))
    {
        body.set_linvel(velocity.into(), true);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_cast(
    world: &World,
    from: Vec3,
    direction: Vec3,
    distance: f32,
    radius: f32,
    exclude: u64,
    category: u32,
    mask: u32,
    output: &mut Hit,
) -> bool {
    let groups = if category == u32::MAX && mask == u32::MAX {
        None
    } else {
        Some(collision_groups(category, mask))
    };
    let queries = world.queries(exclude, groups);
    let ray = Ray::new(from.into(), direction.into());
    let (collider, distance, point, normal) = if radius > 0.0 {
        let origin = Pose::from_translation(from.into());
        let shape = SharedShape::ball(radius);
        let options = ShapeCastOptions {
            max_time_of_impact: distance,
            stop_at_penetration: false,
            compute_impact_geometry_on_penetration: true,
            ..Default::default()
        };
        let Some((collider, hit)) =
            queries.cast_shape(&origin, direction.into(), shape.as_ref(), options)
        else {
            return false;
        };
        (collider, hit.time_of_impact, hit.witness1, hit.normal1)
    } else {
        let Some((collider, hit)) = queries.cast_ray_and_get_normal(&ray, distance, true) else {
            return false;
        };
        (
            collider,
            hit.time_of_impact,
            ray.point_at(hit.time_of_impact),
            hit.normal,
        )
    };
    *output = Hit {
        body: body_of(&world.colliders[collider]),
        distance,
        point: point.into(),
        normal: normal.into(),
    };
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_move_character(
    world: &mut World,
    id: u64,
    delta: Vec3,
    margin: f32,
    snap: f32,
    output: &mut Vec3,
) -> bool {
    world.character_hits.clear();
    let Some(&handle) = world.handles.get(&id) else {
        return false;
    };
    let body = &world.bodies[handle];
    let Some(&collider) = body.colliders().first() else {
        return false;
    };
    let shape = world.colliders[collider].shape();
    let origin = body.position();
    let query = world.queries(id, Some(world.colliders[collider].collision_groups()));
    let mut controller = KinematicCharacterController {
        offset: CharacterLength::Absolute(margin),
        snap_to_ground: None,
        ..Default::default()
    };
    let mut hits = Vec::new();
    // Separate lateral and vertical tests so resting contact cannot stall lateral travel.
    let lateral = controller.move_shape(
        world.settings.dt,
        &query,
        shape,
        origin,
        Vector::new(delta.x, 0.0, delta.z),
        |collision| {
            hits.push(CharacterHit {
                body: body_of(&world.colliders[collision.handle]),
                point: collision.hit.witness1.into(),
                normal: collision.hit.normal1.into(),
                toi: collision.hit.time_of_impact,
            });
        },
    );
    let mut after = *origin;
    after.translation += lateral.translation;
    if snap > 0.0 && delta.y <= 0.0 {
        controller.snap_to_ground = Some(CharacterLength::Absolute(snap));
    }
    let vertical = controller.move_shape(
        world.settings.dt,
        &query,
        shape,
        &after,
        Vector::new(0.0, delta.y, 0.0),
        |collision| {
            hits.push(CharacterHit {
                body: body_of(&world.colliders[collision.handle]),
                point: collision.hit.witness1.into(),
                normal: collision.hit.normal1.into(),
                toi: collision.hit.time_of_impact,
            });
        },
    );
    after.translation += vertical.translation;
    *output = (lateral.translation + vertical.translation).into();
    world.bodies[handle].set_next_kinematic_position(after);
    world.character_hits = hits;
    vertical.grounded
}

/// # Safety
/// Points must point to a readable array of count Vec3s.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_convex_hull(
    world: &mut World,
    id: u64,
    kind: i32,
    points: *const Vec3,
    count: usize,
    at: Vec3,
    category: u32,
    mask: u32,
    sensor: bool,
) -> bool {
    if count < 4 {
        return false;
    }
    let slice = unsafe { std::slice::from_raw_parts(points, count) };
    let pts: Vec<Vector> = slice.iter().copied().map(Vector::from).collect();
    let Some(builder) = ColliderBuilder::convex_hull(&pts) else {
        return false;
    };
    let mut collider = builder
        .collision_groups(collision_groups(category, mask))
        .sensor(sensor);
    if sensor {
        collider = collider.active_collision_types(ActiveCollisionTypes::all());
    }
    world.add(id, kind, at, collider);
    true
}

/// Sweeps a box (0), sphere (1) or capsule-Y (2) along direction and returns the closest hit.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_cast_shape(
    world: &World,
    shape_kind: i32,
    dimensions: Vec3,
    from: Vec3,
    direction: Vec3,
    distance: f32,
    exclude: u64,
    category: u32,
    mask: u32,
    output: &mut Hit,
) -> bool {
    let groups = if category == u32::MAX && mask == u32::MAX {
        None
    } else {
        Some(collision_groups(category, mask))
    };
    let queries = world.queries(exclude, groups);
    let shape = match shape_kind {
        1 => SharedShape::ball(dimensions.x),
        2 => SharedShape::capsule_y(dimensions.x, dimensions.y),
        _ => SharedShape::cuboid(dimensions.x, dimensions.y, dimensions.z),
    };
    let origin = Pose::from_translation(from.into());
    let options = ShapeCastOptions {
        max_time_of_impact: distance,
        stop_at_penetration: false,
        compute_impact_geometry_on_penetration: true,
        ..Default::default()
    };
    let Some((collider, hit)) =
        queries.cast_shape(&origin, direction.into(), shape.as_ref(), options)
    else {
        return false;
    };
    *output = Hit {
        body: body_of(&world.colliders[collider]),
        distance: hit.time_of_impact,
        point: hit.witness1.into(),
        normal: hit.normal1.into(),
    };
    true
}

/// # Safety
/// Output must point to a writable array of at least capacity u64s.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_overlap_shape(
    world: &World,
    shape_kind: i32,
    dimensions: Vec3,
    center: Vec3,
    exclude: u64,
    category: u32,
    mask: u32,
    output: *mut u64,
    capacity: usize,
) -> usize {
    let groups = if category == u32::MAX && mask == u32::MAX {
        None
    } else {
        Some(collision_groups(category, mask))
    };
    let queries = world.queries(exclude, groups);
    let shape = match shape_kind {
        1 => SharedShape::ball(dimensions.x),
        2 => SharedShape::capsule_y(dimensions.x, dimensions.y),
        _ => SharedShape::cuboid(dimensions.x, dimensions.y, dimensions.z),
    };
    let pose = Pose::from_translation(center.into());
    let out = unsafe { std::slice::from_raw_parts_mut(output, capacity) };
    let mut found = 0usize;
    for (handle, _) in queries.intersect_shape(pose, shape.as_ref()) {
        let body_id = body_of(&world.colliders[handle]);
        if found < capacity && !out[..found].contains(&body_id) {
            out[found] = body_id;
            found += 1;
        }
    }
    found
}

/// Extended character controller supporting slope climb/slide angles and autostepping.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_move_character_ex(
    world: &mut World,
    id: u64,
    delta: Vec3,
    margin: f32,
    snap: f32,
    max_slope_climb: f32,
    min_slope_slide: f32,
    autostep_height: f32,
    autostep_width: f32,
    autostep_dynamic: bool,
    output: &mut Vec3,
) -> bool {
    world.character_hits.clear();
    let Some(&handle) = world.handles.get(&id) else {
        return false;
    };
    let body = &world.bodies[handle];
    let Some(&collider) = body.colliders().first() else {
        return false;
    };
    let shape = world.colliders[collider].shape();
    let origin = body.position();
    let query = world.queries(id, Some(world.colliders[collider].collision_groups()));
    let autostep = if autostep_height > 0.0 && autostep_width > 0.0 {
        Some(rapier3d::control::CharacterAutostep {
            max_height: CharacterLength::Absolute(autostep_height),
            min_width: CharacterLength::Absolute(autostep_width),
            include_dynamic_bodies: autostep_dynamic,
        })
    } else {
        None
    };
    let mut controller = KinematicCharacterController {
        offset: CharacterLength::Absolute(margin),
        max_slope_climb_angle: max_slope_climb,
        min_slope_slide_angle: min_slope_slide,
        autostep,
        snap_to_ground: None,
        ..Default::default()
    };
    let mut hits = Vec::new();
    let lateral = controller.move_shape(
        world.settings.dt,
        &query,
        shape,
        origin,
        Vector::new(delta.x, 0.0, delta.z),
        |collision| {
            hits.push(CharacterHit {
                body: body_of(&world.colliders[collision.handle]),
                point: collision.hit.witness1.into(),
                normal: collision.hit.normal1.into(),
                toi: collision.hit.time_of_impact,
            });
        },
    );
    let mut after = *origin;
    after.translation += lateral.translation;
    if snap > 0.0 && delta.y <= 0.0 {
        controller.snap_to_ground = Some(CharacterLength::Absolute(snap));
    }
    let vertical = controller.move_shape(
        world.settings.dt,
        &query,
        shape,
        &after,
        Vector::new(0.0, delta.y, 0.0),
        |collision| {
            hits.push(CharacterHit {
                body: body_of(&world.colliders[collision.handle]),
                point: collision.hit.witness1.into(),
                normal: collision.hit.normal1.into(),
                toi: collision.hit.time_of_impact,
            });
        },
    );
    after.translation += vertical.translation;
    *output = (lateral.translation + vertical.translation).into();
    world.bodies[handle].set_next_kinematic_position(after);
    world.character_hits = hits;
    vertical.grounded
}

#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_character_hit_count(world: &World) -> usize {
    world.character_hits.len()
}

/// # Safety
/// Output must point to a writable array of at least capacity CharacterHits.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_character_hits(
    world: &World,
    output: *mut CharacterHit,
    capacity: usize,
) -> usize {
    let count = world.character_hits.len().min(capacity);
    if count > 0 {
        let out = unsafe { std::slice::from_raw_parts_mut(output, count) };
        out.copy_from_slice(&world.character_hits[..count]);
    }
    count
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct DebugAabb {
    body: u64,
    min: Vec3,
    max: Vec3,
}

/// # Safety
/// Output must point to a writable array of at least capacity DebugAabbs.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn garnet_physics3d_debug_aabbs(
    world: &World,
    output: *mut DebugAabb,
    capacity: usize,
) -> usize {
    let out = unsafe { std::slice::from_raw_parts_mut(output, capacity) };
    let mut count = 0usize;
    for (_, collider) in world.colliders.iter() {
        let aabb = collider.compute_aabb();
        if count < capacity {
            out[count] = DebugAabb {
                body: body_of(collider),
                min: aabb.mins.into(),
                max: aabb.maxs.into(),
            };
        }
        count += 1;
    }
    count
}

/// The solid colliders a vertical column overlaps: a Y-axis cylinder of
/// `radius` around `(x, z)` spanning `bottom` to `top`. Each candidate is
/// tested against the column clipped to the candidate's height, which keeps
/// the test precise for very tall columns.
/// Whether the vertical column at `(x, z)` between `bottom` and `top`
/// overlaps `collider`, clipped to the collider's height for precision.
fn column_overlaps(
    dispatcher: &dyn QueryDispatcher,
    collider: &Collider,
    x: f32,
    z: f32,
    radius: f32,
    bottom: f32,
    top: f32,
) -> bool {
    let aabb = collider.compute_aabb();
    let (low, high) = (bottom.max(aabb.mins.y), top.min(aabb.maxs.y));
    if high < low {
        return false;
    }
    let half = ((high - low) * 0.5).max(1.0e-4);
    let column = SharedShape::cylinder(half, radius);
    let pose = Pose::from_translation(Vector::new(x, low + half, z));
    let pos12 = pose.inv_mul(collider.position());
    // GJK can miss a narrow column deep inside a much wider shape, so a
    // column whose axis passes through the shape also overlaps.
    dispatcher.intersection_test(&pos12, column.as_ref(), collider.shape()) == Ok(true)
        || collider
            .shape()
            .contains_point(collider.position(), Vector::new(x, low + half, z))
}

fn column_hits(
    queries: &QueryPipeline<'_>,
    x: f32,
    z: f32,
    radius: f32,
    bottom: f32,
    top: f32,
) -> Vec<ColliderHandle> {
    let bounds = Aabb::new(
        Vector::new(x - radius, bottom, z - radius),
        Vector::new(x + radius, top, z + radius),
    );
    queries
        .intersect_aabb_conservative(bounds)
        .filter(|(_, collider)| {
            column_overlaps(queries.dispatcher, collider, x, z, radius, bottom, top)
        })
        .map(|(handle, _)| handle)
        .collect()
}

/// The X/Z push that separates the column from `collider` when the contact
/// query fails (deep inside a much wider shape): away from the collider's
/// center, as far as bisection finds it still overlapping.
fn column_escape(
    dispatcher: &dyn QueryDispatcher,
    collider: &Collider,
    x: f32,
    z: f32,
    radius: f32,
    bottom: f32,
    top: f32,
    reach: f32,
) -> (f32, f32) {
    let center = collider.compute_aabb().center();
    let (mut ux, mut uz) = (x - center.x, z - center.z);
    let length = (ux * ux + uz * uz).sqrt();
    if length < 1.0e-4 {
        (ux, uz) = (1.0, 0.0);
    } else {
        (ux, uz) = (ux / length, uz / length);
    }
    let (mut inside, mut outside) = (0.0_f32, reach);
    for _ in 0..24 {
        let mid = (inside + outside) * 0.5;
        if column_overlaps(
            dispatcher,
            collider,
            x + ux * mid,
            z + uz * mid,
            radius,
            bottom,
            top,
        ) {
            inside = mid;
        } else {
            outside = mid;
        }
    }
    (ux * outside, uz * outside)
}

fn column_groups(category: u32, mask: u32) -> Option<InteractionGroups> {
    if category == u32::MAX && mask == u32::MAX {
        None
    } else {
        Some(collision_groups(category, mask))
    }
}

/// Reports whether any solid collider overlaps the vertical column at
/// `(x, z)`. Sensors and the `exclude` body are skipped.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_column_blocked(
    world: &World,
    x: f32,
    z: f32,
    radius: f32,
    bottom: f32,
    top: f32,
    exclude: u64,
    category: u32,
    mask: u32,
) -> bool {
    let queries = world.queries(exclude, column_groups(category, mask));
    !column_hits(&queries, x, z, radius, bottom, top).is_empty()
}

/// Pushes the vertical column at `(x, z)` out of the solid colliders it
/// overlaps, moving only in X and Z, for top-down character movement.
/// Each collider is tested against a column taller than the collider, so
/// the separating direction is horizontal for upright shapes. Writes the
/// resolved position to `output` (Y is zero) and returns whether it moved.
#[unsafe(no_mangle)]
pub extern "C" fn garnet_physics3d_column_resolve(
    world: &World,
    x: f32,
    z: f32,
    radius: f32,
    bottom: f32,
    top: f32,
    exclude: u64,
    category: u32,
    mask: u32,
    iterations: u32,
    output: &mut Vec3,
) -> bool {
    let queries = world.queries(exclude, column_groups(category, mask));
    let dispatcher = world.narrow.query_dispatcher();
    let (mut px, mut pz) = (x, z);
    let mut moved_any = false;
    for _ in 0..iterations.max(1) {
        let mut moved = false;
        for handle in column_hits(&queries, px, pz, radius, bottom, top) {
            let collider = &world.colliders[handle];
            let aabb = collider.compute_aabb();
            let extent = aabb.half_extents();
            let pad = 2.0 * (radius + extent.x.max(extent.z)) + 1.0;
            let half = extent.y + pad;
            let center = Pose::from_translation(Vector::new(px, aabb.center().y, pz));
            let column = SharedShape::cylinder(half, radius);
            let pos12 = center.inv_mul(collider.position());
            let (dx, dz) = match dispatcher.contact(&pos12, column.as_ref(), collider.shape(), 0.0)
            {
                Ok(Some(contact)) if contact.dist < 0.0 => {
                    let depth = -contact.dist;
                    // The column is unrotated, so its local normal is a world direction.
                    let (nx, nz) = (contact.normal1.x, contact.normal1.z);
                    let horizontal = (nx * nx + nz * nz).sqrt();
                    if horizontal < 1.0e-3 {
                        (depth, 0.0)
                    } else {
                        let scale = depth / horizontal.max(0.2) / horizontal;
                        (-nx * scale, -nz * scale)
                    }
                }
                _ => column_escape(dispatcher, collider, px, pz, radius, bottom, top, pad),
            };
            px += dx;
            pz += dz;
            moved = true;
        }
        if !moved {
            break;
        }
        moved_any = true;
    }
    *output = Vec3 {
        x: px,
        y: 0.0,
        z: pz,
    };
    moved_any
}
