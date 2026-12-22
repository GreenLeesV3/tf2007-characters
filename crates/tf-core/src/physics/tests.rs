//! Rule tests with the values of research/notes/physics-contacts.md (barrier PO_CrashBarrier_ConcA:
//! 1.1 x 1.3 x 2.7, 300 kg, on the oracle's two-triangle floor at y = 0).

use super::contact::joint_depth;
use super::island::PairRef;
use super::material::pair_friction;
use super::*;

const BARRIER: [f32; 3] = [1.1, 1.3, 2.7];
const H: f32 = 1.0 / 60.0;

fn floor() -> TriangleSoup {
    let e = 4000.0;
    let (a, b, c, d) = ([-e, 0.0, -e], [-e, 0.0, e], [e, 0.0, e], [e, 0.0, -e]);
    // Internal bits on the shared diagonal a-c: edge 2 of the first triangle, edge 0 of the second.
    TriangleSoup { tris: vec![Tri::new([a, b, c], 4), Tri::new([a, c, d], 1)], ..Default::default() }
}

fn barrier(world: &mut World, y: f32) -> BodyId {
    world.add_box(&BoxDesc::prop(BARRIER, 300.0).at([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0, y, 0.0]))
}

/// Mean x deceleration between frames a and b of a slide.
fn slide_decel(v: [f32; 3], friction: Option<f32>, thrown: bool) -> (f64, f64) {
    let mut world = World::new(WorldConfig::default());
    let id = barrier(&mut world, 0.67);
    if let Some(mu) = friction {
        let m = world.add_material(Material { friction: mu, ..Material::default() });
        world.body_mut(id).shape.material = Some(m);
    }
    if thrown {
        world.set_thrown(id);
    }
    world.set_velocity(id, v, [0.0; 3]);
    let ground = floor();
    let mut speeds = Vec::new();
    for _ in 0..120 {
        world.step(H, &ground, &mut GameRules);
        let b = world.body(id);
        speeds.push((f64::from(b.v[0]), f64::from(b.v[2])));
    }
    let (a, b) = (30, 90);
    let dt = f64::from(H) * (b - a) as f64;
    ((speeds[a].0 - speeds[b].0) / dt, (speeds[a].1 - speeds[b].1) / dt)
}

#[test]
fn floor_slide_decelerates_at_mu_g() {
    let g = f64::from(-world::GAME_GRAVITY);
    let (ax, az) = slide_decel([30.0, 0.0, 0.0], None, false);
    assert!((ax - 0.5 * g).abs() < 2e-3, "decel {ax}");
    assert!(az.abs() < 1e-3);
    let (ax, _) = slide_decel([30.0, 0.0, 0.0], None, true);
    assert!((ax - 0.5 * g).abs() < 2e-3, "thrown decel {ax}");
}

#[test]
fn diagonal_slide_decelerates_at_sqrt2_mu_g_per_axis_pyramid() {
    // Pyramid friction on world X/Z: each tangent row is capped at mu lambda_n independently, so
    // the diagonal slide loses mu g on each axis (sqrt 2 mu g in total).
    let g = f64::from(-world::GAME_GRAVITY);
    let (ax, az) = slide_decel([21.2132, 0.0, 21.2132], None, true);
    let total = (ax * ax + az * az).sqrt();
    assert!((total - 2f64.sqrt() * 0.5 * g).abs() < 3e-3, "decel {total}");
}

#[test]
fn friction_is_the_minimum_of_the_two_materials() {
    assert_eq!(pair_friction(0.25, 0.5), 0.25);
    assert_eq!(pair_friction(2.0, 0.5), 0.5);
    let g = f64::from(-world::GAME_GRAVITY);
    let (ax, _) = slide_decel([30.0, 0.0, 0.0], Some(0.25), true);
    assert!((ax - 0.25 * g).abs() < 2e-3, "decel {ax}");
}

#[test]
fn joint_depth_clamp() {
    assert_eq!(joint_depth(-0.001), 0.0);
    assert_eq!(joint_depth(0.005), 0.0);
    assert!((joint_depth(0.015) - 0.005).abs() < 1e-7);
    assert_eq!(joint_depth(0.5), f32::from_bits(0x3c23_d70a));
}

#[test]
fn static_nodes_reuse_emission_slots_and_release_surplus() {
    let mut w = World::new(WorldConfig::default());
    let a = barrier(&mut w, 1.0).0 as usize;
    let b = barrier(&mut w, 10.0).0 as usize;
    w.refresh_static_nodes(a, 3);
    let original = w.static_nodes[a].clone();
    assert_eq!(original.len(), 3);
    assert_ne!(original[0], original[1]);
    w.refresh_static_nodes(a, 1);
    assert_eq!(w.static_nodes[a], original[..1]);
    w.refresh_static_nodes(b, 2);
    assert_eq!(w.static_nodes[b], original[1..]);
    w.refresh_static_nodes(a, 3);
    assert_eq!(w.static_nodes[a][0], original[0]);
    assert!(w.static_nodes[a].iter().all(|id| !w.static_nodes[b].contains(id)));
    w.refresh_static_nodes(b, 0);
    assert!(w.static_nodes[b].is_empty());
    assert_eq!(w.node_pool.len(), 2);
}

#[test]
fn capsule_refresh_keeps_impulses_for_matching_static_nodes() {
    let mut w = World::new(WorldConfig::default());
    let prim = Primitive {
        kind: PrimitiveKind::Capsule { radius: 0.5, half_length: 1.0 },
        local: Some(math::IDENTITY),
        mesh: None,
    };
    let rows = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    let desc = CompoundDesc::level_prop(&[prim], 1.0, 200.0).unwrap().at(rows, [0.0, 0.4, 4.0]);
    let b = w.add_compound(&desc).0 as usize;
    let ground = floor();
    w.contact_build(PairRef::Static(b), &ground, &mut NullListener);
    assert!(!w.static_joints[b].is_empty());
    for j in &mut w.static_joints[b] {
        j.lambda = [3.0, 0.5, -0.5];
    }
    w.contact_build(PairRef::Static(b), &ground, &mut NullListener);
    assert!(!w.static_joints[b].is_empty());
    assert!(w.static_joints[b].iter().all(|j| j.lambda == [3.0, 0.5, -0.5]));
}

#[test]
fn sleeping_island_returns_its_static_nodes() {
    let mut w = World::new(WorldConfig::default());
    let id = barrier(&mut w, 0.6);
    let b = id.0 as usize;
    let ground = floor();
    w.step(H, &ground, &mut NullListener);
    assert_eq!(w.static_nodes[b].len(), 2);
    for _ in 0..240 {
        w.step(H, &ground, &mut NullListener);
        if w.is_asleep(id) {
            break;
        }
    }
    assert!(w.is_asleep(id));
    assert!(w.static_nodes[b].is_empty());
    assert_eq!(w.node_pool.len(), 2);
}

#[test]
fn sleeps_after_fifteen_quiet_frames_at_60_and_120_hz() {
    for thrown in [false, true] {
        let mut world = World::new(WorldConfig { gravity: 0.0, ..WorldConfig::default() });
        let id = barrier(&mut world, 10.0);
        if thrown {
            world.set_thrown(id);
        }
        let mut asleep_at = None;
        for f in 1..=40 {
            world.step(H, &NoGeometry, &mut NullListener);
            if asleep_at.is_none() && world.is_asleep(id) {
                asleep_at = Some(f);
            }
        }
        assert_eq!(asleep_at, Some(15), "thrown {thrown}");
        // An asleep single-body island is no longer stepped.
        world.step(H, &NoGeometry, &mut NullListener);
        assert!(world.log.island_steps.is_empty());
    }
}

#[test]
fn drop_does_not_bounce_and_rests_six_centimetres_deep() {
    let mut world = World::new(WorldConfig::default());
    let id = barrier(&mut world, 3.65);
    let ground = floor();
    let mut first_joint = None;
    let mut asleep = None;
    for f in 1..=300 {
        world.step(H, &ground, &mut GameRules);
        if first_joint.is_none() && !world.static_joints(id).is_empty() {
            first_joint = Some(f);
        }
        if first_joint.is_some_and(|j| f > j) {
            let b = world.body(id);
            assert!(b.com[1] - 0.65 < 0.0, "bounced above the floor at frame {f}");
        }
        if asleep.is_none() && world.is_asleep(id) {
            asleep = Some(f);
        }
    }
    assert_eq!(first_joint, Some(40));
    let rest = world.body(id).com[1] - 0.65;
    assert!((rest + 0.06).abs() < 1e-4, "rest depth {rest}");
    assert!(asleep.is_some_and(|f| (75..=90).contains(&f)), "asleep {asleep:?}");
}

#[test]
fn angular_damping_and_spin_cap() {
    let mut world = World::new(WorldConfig { gravity: 0.0, ..WorldConfig::default() });
    let id = barrier(&mut world, 10.0);
    world.set_velocity(id, [0.0; 3], [0.0, 0.0, 2.0]);
    world.step(H, &NoGeometry, &mut NullListener);
    let iz = world.body(id).inv_inertia[2];
    let expected = 1.0 - 60.0 * H * iz;
    assert!((world.body(id).w[2] / 2.0 - expected).abs() < 1e-6);
    world.set_velocity(id, [0.0; 3], [0.0, 0.0, 20.0]);
    world.step(H, &NoGeometry, &mut NullListener);
    let w = world.body(id).w;
    assert!(((w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt() - 10.0).abs() < 1e-5);
}

#[test]
fn thrown_contact_clears_continuous_flags_but_keeps_half_steps() {
    let mut world = World::new(WorldConfig::default());
    let id = barrier(&mut world, 0.67);
    world.set_thrown(id);
    world.set_velocity(id, [30.0, 0.0, 0.0], [0.0; 3]);
    let ground = floor();
    for _ in 0..10 {
        world.step(H, &ground, &mut GameRules);
    }
    assert_eq!(world.body(id).shape.flags & shape::flags::THROWN, 0);
    assert_eq!(world.log.island_steps.len(), 2);
    assert_eq!(world.island_flags(id) & 4, 4);
}

/// Yaw rows as the harness builds them (R = Ry(yaw), f64 rounded to f32).
fn yaw_rows(yaw: f64) -> [[f32; 3]; 3] {
    let (c, s) = (yaw.cos() as f32, yaw.sin() as f32);
    [[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]]
}

/// The oracle's 45-degree wall x + z = 40 (facing the origin) plus the floor.
fn diagonal_wall() -> TriangleSoup {
    let (a, b, c, d) = ([0.0, -2.0, 40.0], [40.0, -2.0, 0.0], [40.0, 30.0, 0.0], [0.0, 30.0, 40.0]);
    let mut level = floor();
    level.tris.push(Tri::new([a, c, b], 1));
    level.tris.push(Tri::new([a, d, c], 4));
    level
}

#[test]
fn thrown_box_at_75_is_stopped_at_a_diagonal_wall_by_the_time_of_impact_cast() {
    // toi_wall_diag_75: the wall's triangle bounds cover the flight path, so every half step casts
    // against both wall triangles; the crossing half step hits and the island step repeats with
    // the remaining (1 - t) h.
    let mut world = World::new(WorldConfig::default());
    let id = world.add_box(&BoxDesc::prop(BARRIER, 300.0).at(yaw_rows(0.785), [4.2, 6.0, 16.0]));
    world.set_thrown(id);
    world.set_velocity(id, [75.0, 0.0, 0.0], [0.0; 3]);
    let level = diagonal_wall();
    let mut hit = None;
    let mut deepest = 0.0f32;
    for f in 1..=30 {
        world.step(H, &level, &mut GameRules);
        if let Some(c) = world.log.casts.iter().find(|c| c.cast.hit()) {
            assert!(c.static_pair);
            assert!(hit.is_none(), "second hit at frame {f}");
            hit = Some(f);
            // Two half steps, the first split by the hit: three TOI passes, the repeat pass
            // getting (1 - t) h.
            assert_eq!(world.log.toi_calls.len(), 3);
            let h2 = world.log.toi_calls[0];
            assert_eq!(world.log.toi_calls[1], (1.0 - c.cast.t) * h2);
        }
        let b = world.body(id);
        let r = b.shape.rows();
        let p = b.shape.position();
        for sx in [-1.0f32, 1.0] {
            for sz in [-1.0f32, 1.0] {
                let s = |k: usize| p[k] + sx * b.shape.half[0] * r[0][k] + sz * b.shape.half[2] * r[2][k];
                deepest = deepest.max((s(0) + s(2) - 40.0) / std::f32::consts::SQRT_2);
            }
        }
    }
    assert_eq!(hit, Some(15));
    // Without the cast the box would end a half step up to 0.44 m inside; with it the joints
    // only ever see about the slop (0.05) of penetration.
    assert!(deepest < 0.06, "deepest {deepest}");
    assert_eq!(world.stats.toi_unresolved_sweeps, 0);
    assert_eq!(world.stats.toi_casts, 58);
}

#[test]
fn box_box_hit_moves_both_boxes_but_the_static_entry_drops_the_rest_of_the_step() {
    // toi_box_box_75: the thrown box's static-pair entry keeps t = 1 (no triangle in its query
    // box) and sorts first, so the remaining time after the box-box hit is (1 - 1) h = 0.
    let mut world = World::new(WorldConfig::default());
    let id = world.add_box(&BoxDesc::prop(BARRIER, 300.0).at(yaw_rows(0.0), [-12.0, 1.0, 0.0]));
    let rest = barrier(&mut world, 0.59);
    world.set_thrown(id);
    world.set_velocity(id, [75.0, 0.0, 0.0], [0.0; 3]);
    let ground = floor();
    let mut hit = None;
    for f in 1..=20 {
        world.step(H, &ground, &mut GameRules);
        if let Some(c) = world.log.casts.iter().find(|c| c.cast.hit()) {
            assert!(!c.static_pair);
            hit = Some(f);
            assert_eq!(world.log.toi_calls.len(), 2);
        }
    }
    assert_eq!(hit, Some(9));
    assert!(world.body(rest).v[0] > 1.0, "the resting box was hit");
    assert_eq!(world.stats.toi_unresolved_sweeps, 0);
}

#[test]
fn prop_box_setup() {
    let mut world = World::new(WorldConfig::default());
    let id = barrier(&mut world, 1.0);
    let b = world.body(id);
    assert_eq!(b.shape.half, [0.55, 0.65, 1.35]);
    assert!((b.inv_inertia[0] - 0.004454343).abs() < 1e-9);
    assert!((b.inv_inertia[1] - 0.004705882).abs() < 1e-9);
    assert!((b.inv_inertia[2] - 0.0137931).abs() < 1e-8);
    let pole = BoxDesc::prop([0.5, 7.7, 1.8], 200.0);
    assert_eq!(pole.half_extents[0], world::PROP_MIN_HALF);
}

// ---------------- compound (shape list) bodies ----------------

/// The oracle's lamppost-like level body: pole box (0.25, 3, 0.25) at the origin and an arm box
/// (1, 0.15, 0.2) at (0.75, 2.85, 0); record mass 1, PhysObjType Mass 200.
fn lamppost_prims() -> Vec<Primitive> {
    let at = |t: [f32; 3]| {
        let mut m = math::IDENTITY;
        m[12..15].copy_from_slice(&t);
        Some(m)
    };
    vec![
        Primitive { kind: PrimitiveKind::Box { half: [0.25, 3.0, 0.25] }, local: at([0.0, 0.0, 0.0]), mesh: None },
        Primitive { kind: PrimitiveKind::Box { half: [1.0, 0.15, 0.2] }, local: at([0.75, 2.85, 0.0]), mesh: None },
    ]
}

#[test]
fn compound_mass_rules_match_the_native_template() {
    // [EMU] native-rigid-suite compound cases, setup.loaded_template / prepared_template.
    let list = ShapeList::new(
        lamppost_prims()
            .iter()
            .map(|p| {
                let PrimitiveKind::Box { half } = p.kind else { unreachable!() };
                Child { local: p.local, shape: ChildShape::Box(shape::BoxShape::new(half, 7, 0, None)) }
            })
            .collect(),
    );
    assert_eq!((list.lo, list.hi), ([-0.25, -3.0, -0.25], [1.75, 3.0, 0.25]));
    let (com, inertia) = compound::list_mass(&list, 1.0).expect("mass");
    let inv = compound::cofactor_inverse_diag(inertia);
    let close = |a: &[f32], b: &[f32], e: f32| a.iter().zip(b).all(|(x, y)| (x - y).abs() <= e);
    assert!(close(&inv, &[0.331_034_5, 2.823_529, 0.3], 1e-6), "{inv:?}");
    assert!(close(&com, &[0.103_448_3, 0.393_103_4, 0.0], 1e-7), "{com:?}");
    let d = CompoundDesc::level_prop(&lamppost_prims(), 1.0, 200.0).expect("desc");
    assert_eq!(d.mass, 200.0);
    assert_eq!(d.inv_mass, 1.0 / 200.0);
    assert_eq!(d.rigid_flags, body::rigid_flags::DAMP_ANGULAR, "level props have no spin cap");
    assert!(close(&d.inv_inertia, &[0.001_655_172, 0.014_117_65, 0.0015], 1e-8), "{:?}", d.inv_inertia);
    let halves: Vec<[f32; 3]> = d
        .children
        .iter()
        .map(|c| match c.shape {
            ChildShape::Box(b) => b.half,
            _ => unreachable!(),
        })
        .collect();
    assert!(close(&halves[0], &[0.45, 3.2, 0.45], 1e-6) && close(&halves[1], &[1.2, 0.35, 0.4], 1e-6), "{halves:?}");
    assert_eq!((d.shape_flags, d.group), (0x06, 3));
    // A template of 50 kg or more keeps its own mass.
    let heavy = CompoundDesc::level_prop(&lamppost_prims(), 100.0, 200.0).expect("desc");
    assert_eq!(heavy.mass, 100.0);
}

#[test]
fn compound_errors_are_explicit() {
    assert_eq!(CompoundDesc::level_prop(&[], 1.0, 1.0).unwrap_err(), CompoundError::NoPrimitives);
    let single = [Primitive { kind: PrimitiveKind::Box { half: [1.0; 3] }, local: None, mesh: None }];
    assert_eq!(CompoundDesc::level_prop(&single, 1.0, 1.0).unwrap_err(), CompoundError::SinglePrimitiveWithoutMatrix);
    let mut p = lamppost_prims();
    p[1].kind = PrimitiveKind::Mesh { kind: 5 };
    assert!(matches!(CompoundDesc::level_prop(&p, 1.0, 1.0), Err(CompoundError::UnsupportedChild(PrimitiveKind::Mesh { kind: 5 }))));
    // Spheres are built (kind 1).
    p[1].kind = PrimitiveKind::Sphere { radius: 1.0 };
    let d = CompoundDesc::level_prop(&p, 1.0, 1.0).expect("sphere child");
    assert!(matches!(d.children[1].shape, ChildShape::Sphere(s) if s.radius == 1.0 + compound::PROP_TEMPLATE_INFLATE));
}

#[test]
fn compound_drop_rests_on_both_children_and_never_sweeps() {
    let mut world = World::new(WorldConfig::default());
    // Lying flat: pole along -z (pitch -90 degrees), arm towards +x.
    let rows = [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];
    let d = CompoundDesc::level_prop(&lamppost_prims(), 1.0, 200.0).expect("desc").at(rows, [0.0, 1.0, 0.0]);
    let id = world.add_compound(&d);
    world.set_thrown(id);
    world.set_velocity(id, [45.0, 0.0, 0.0], [0.0; 3]);
    let ground = floor();
    let mut owners = std::collections::BTreeSet::new();
    for _ in 0..400 {
        world.step(H, &ground, &mut GameRules);
        for j in world.static_joints(id) {
            if let Owner::Child(_, k) = j.owner_b {
                owners.insert(k);
            }
        }
    }
    let b = world.body(id);
    assert!(b.is_asleep(), "settled");
    assert_eq!(owners.into_iter().collect::<Vec<_>>(), vec![0, 1], "both children touch the floor");
    assert_eq!(world.stats.toi_casts, 0, "a shape list has no sweep (flags 0x06)");
    // Rests ~0.06 m inside the floor like the box props (slop 0.05 + 0.01).
    let lo = b.shape_aabb().0[1];
    assert!(lo < -0.04 && lo > -0.08, "rest depth {lo}");
}

fn identity_rows() -> [[f32; 3]; 3] {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

fn capsule_at(r: f32, len: f32, rows: [[f32; 3]; 3], pos: [f32; 3]) -> CapsuleShape {
    let mut c = CapsuleShape::new(r, len);
    c.set_matrix(&math::matrix_from(rows, pos));
    c
}

#[test]
fn capsule_and_sphere_volumes_follow_the_engine() {
    let c = CapsuleShape::new(0.5, 1.0);
    // 2 (r^2 pi') len + (r^2 pi') r 4/3 with pi' = 3.1415789.
    let a = 0.25 * compound::ENGINE_PI;
    assert_eq!(c.volume(), (a + a) + (a * 0.5) * f32::from_bits(0x3faa_aaab));
    // The sphere volume lacks one factor r: (r r 4 pi') / 3.
    let s = SphereShape::new(2.0);
    assert_eq!(s.volume(), (4.0 * compound::ENGINE_FOUR_PI) * f32::from_bits(0x3eaa_aaab));
    let mut child = SphereShape::new(1.0);
    child.set_matrix(&math::matrix_from(identity_rows(), [1.0, 2.0, 3.0]));
    assert_eq!(child.aabb(), ([0.0, 1.0, 2.0], [2.0, 3.0, 4.0]));
}

#[test]
fn capsule_lying_on_a_triangle_gives_two_clipped_points() {
    // Horizontal capsule (axis along x) 0.1 into the floor triangle.
    let rows = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    let c = capsule_at(0.5, 1.0, rows, [0.0, 0.4, 4.0]);
    let tri = Tri::new([[-8.0, 0.0, -8.0], [-8.0, 0.0, 8.0], [8.0, 0.0, 8.0]], 0);
    let mut cache = [0u8; 32];
    let mut stats = narrow::NarrowStats::default();
    let mut list = Vec::new();
    let mut ctx = narrow::NarrowCtx { stats: &mut stats, edge_cache: &mut cache, meshes: &[], query_mask: 0 };
    narrow::capsule::tri_capsule(&tri, 7, &c, Owner::Child(BodyId(0), 0), &mut list, &mut ctx);
    assert_eq!(list.len(), 2, "{list:?}");
    for p in &list {
        assert_eq!(p.normal, [0.0, -1.0, 0.0], "from the capsule into the triangle");
        assert!((p.depth - 0.1).abs() < 1e-6 && p.point[1].abs() < 1e-6 + 0.1, "{p:?}");
        assert_eq!((p.owner_a, p.owner_b), (Owner::Child(BodyId(0), 0), Owner::Node(7)));
    }
    // Behind the triangle (centre below the plane): no contact (one-sided).
    let below = capsule_at(0.5, 1.0, rows, [0.0, -0.2, 4.0]);
    let mut list = Vec::new();
    narrow::capsule::tri_capsule(&tri, 7, &below, Owner::Child(BodyId(0), 0), &mut list, &mut ctx);
    assert!(list.is_empty());
}

#[test]
fn sphere_pairs_make_one_point_each() {
    let mut a = SphereShape::new(1.0);
    a.set_matrix(&math::matrix_from(identity_rows(), [0.0, 0.0, 0.0]));
    let mut b = SphereShape::new(1.0);
    b.set_matrix(&math::matrix_from(identity_rows(), [1.5, 0.0, 0.0]));
    let mut stats = narrow::NarrowStats::default();
    let mut list = Vec::new();
    narrow::sphere::sphere_sphere(&a, Owner::Shape(BodyId(0)), &b, Owner::Shape(BodyId(1)), &mut list, &mut stats);
    assert_eq!(list.len(), 1);
    assert_eq!((list[0].normal, list[0].depth, list[0].point, list[0].index), ([-1.0, 0.0, 0.0], 0.5, [1.0, 0.0, 0.0], 1));
    // Coincident centres: the native assertion; counted, no point.
    let mut list = Vec::new();
    narrow::sphere::sphere_sphere(&a, Owner::Shape(BodyId(0)), &a, Owner::Shape(BodyId(1)), &mut list, &mut stats);
    assert!(list.is_empty());
    assert_eq!(stats.concentric_spheres, 1);
    // Triangle-sphere: two-sided, point on the triangle, index = the owner word.
    let mut tri = Tri::new([[-8.0, 0.0, -8.0], [-8.0, 0.0, 8.0], [8.0, 0.0, 8.0]], 0);
    tri.owner = 9;
    let mut s = SphereShape::new(0.5);
    s.set_matrix(&math::matrix_from(identity_rows(), [-1.0, -0.25, 1.0]));
    let mut list = Vec::new();
    narrow::sphere::tri_sphere(&tri, &s, Owner::Shape(BodyId(0)), &mut list);
    assert_eq!(list.len(), 1);
    let p = list[0];
    let near = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-5);
    assert!(near(p.point, [-1.0, 0.0, 1.0]) && near(p.normal, [0.0, 1.0, 0.0]), "{p:?}");
    assert!((p.depth - 0.25).abs() < 1e-5 && p.index == 9 && p.owner_a == Owner::Triangle(9), "{p:?}");
}

#[test]
fn box_capsule_face_contact_and_generic_swap() {
    let mut b = shape::BoxShape::new([1.0, 1.0, 1.0], shape::flags::BOX_DEFAULT, 3, None);
    b.set_matrix(&math::IDENTITY);
    // Vertical capsule standing 0.2 into the top face.
    let c = capsule_at(0.5, 1.0, identity_rows(), [0.0, 2.3, 0.0]);
    let mut cache = [0u8; 32];
    let mut stats = narrow::NarrowStats::default();
    let mut ctx = narrow::NarrowCtx { stats: &mut stats, edge_cache: &mut cache, meshes: &[], query_mask: 0 };
    let (ob, oc) = (Owner::Shape(BodyId(0)), Owner::Child(BodyId(1), 0));
    let mut list = Vec::new();
    narrow::generic(narrow::ShapeRef::Box(&b, ob), narrow::ShapeRef::Capsule(&c, oc), &mut list, &mut ctx);
    assert!(!list.is_empty());
    for p in &list {
        assert_eq!(p.normal, [0.0, -1.0, 0.0]);
        assert!((p.depth - 0.2).abs() < 1e-5, "{p:?}");
    }
    // The same pair with the capsule first: identical points, normals negated (0x626570).
    let mut swapped = Vec::new();
    narrow::generic(narrow::ShapeRef::Capsule(&c, oc), narrow::ShapeRef::Box(&b, ob), &mut swapped, &mut ctx);
    assert_eq!(swapped.len(), list.len());
    for (s, p) in swapped.iter().zip(&list) {
        assert_eq!((s.point, s.depth, s.owner_a), (p.point, p.depth, p.owner_a));
        assert_eq!(s.normal, [-p.normal[0], -p.normal[1], -p.normal[2]]);
    }
}

#[test]
fn capsule_prop_settles_on_its_side() {
    // A single capsule child (PO_treeNorMed-like), dropped tilted: lands on the capsule and
    // comes to rest lying, ~slop + 0.01 inside the floor, with joints owned by the child.
    let p = [Primitive {
        kind: PrimitiveKind::from_record(2, [1.2, 3.15, 1.07]).expect("capsule"),
        local: Some(math::IDENTITY),
        mesh: None,
    }];
    let d = CompoundDesc::level_prop(&p, 1.0, 200.0).expect("desc");
    let (s, c) = (1.13f32.sin(), 1.13f32.cos());
    let rows = [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]];
    let d = d.at(rows, [0.0, 3.0, 0.0]);
    let mut world = World::new(WorldConfig::default());
    let id = world.add_compound(&d);
    let ground = floor();
    let mut touched = false;
    for _ in 0..900 {
        world.step(H, &ground, &mut GameRules);
        touched |= world.static_joints(id).iter().any(|j| j.owner_a == Owner::Child(id, 0));
    }
    let b = world.body(id);
    assert!(touched, "capsule child joints");
    let lo = b.shape_aabb().0[1];
    assert!(lo < -0.04 && lo > -0.08, "rest depth {lo}");
    assert!(b.matrix[5].abs() < 0.05, "lies on its side: up row {:?}", &b.matrix[4..7]);
}

/// COLL-12: a box driven into a kinematic character capsule stops on it (no bounce, no friction) and the capsule
/// never moves; the capsule has no static pair, so it does not fall through or rest on the floor.
#[test]
fn box_stops_on_a_kinematic_capsule() {
    let mut world = World::new(WorldConfig::default());
    let robot = world.add_material(Material { friction: 0.0, ..Material::default() });
    let at = [3.0, 2.2, 0.0];
    let cap = world.add_kinematic_capsule(1.0, 1.2, 750.0, 2, robot, at);
    let id = world.add_box(&BoxDesc::prop([0.9, 0.5, 0.9], 300.0).at([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0, 0.52, 0.0]));
    world.set_velocity(id, [8.0, 0.0, 0.0], [0.0; 3]);
    world.wake(id);
    let soup = floor();
    let mut min_gap = f32::MAX;
    for _ in 0..90 {
        world.place_kinematic(cap, at, [0.0; 3]);
        world.step(H, &soup, &mut NullListener);
        let m = world.matrix(id);
        min_gap = min_gap.min(at[0] - m[12]);
    }
    let m = world.matrix(cap);
    assert_eq!([m[12], m[13], m[14]], at, "the capsule is never moved");
    assert!(world.static_joints(cap).is_empty());
    let (v, _) = world.velocity(id);
    // BoxDesc::prop takes full sizes: half width 0.45. At the box's top edge (dy 0.26 below the hemisphere centre)
    // the capsule reaches 0.966, so contact starts at a gap of 1.42; with no time-of-impact cast the 8 m/s box ends
    // at most one step (0.13) deeper, then stops dead (no restitution).
    assert!(min_gap > 1.28 && min_gap < 1.42, "gap {min_gap}");
    assert!(v[0].abs() < 0.1, "vx {}", v[0]);
}

/// VEH-18 V18.1: an AI air form's hull (frozen, group 5, no static pair) placed each step at a moving pose is a moving
/// wall: it shoves a resting prop box out of its way and is never moved itself.
#[test]
fn ai_air_hull_shoves_a_prop() {
    let mut world = World::new(WorldConfig { filter: World::game_filter(), ..WorldConfig::default() });
    let soup = floor();
    let id = barrier(&mut world, 0.67);
    let rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    // Fuselage along +Z at the height of the box, passing through it along x.
    let mut at = [-8.0, 1.0, 0.0];
    let hull = world.add_air_hull(false, rows, at);
    assert!(world.static_joints(hull).is_empty());
    for _ in 0..120 {
        at[0] += 10.0 * H;
        world.place_kinematic_rows(hull, rows, at, [10.0, 0.0, 0.0]);
        world.step(H, &soup, &mut NullListener);
        let m = world.matrix(hull);
        assert_eq!([m[12], m[13], m[14]], at, "the hull stays where it is placed");
    }
    let m = world.matrix(id);
    assert!(m[12] > 2.0, "the box was shoved along x: {}", m[12]);
}

/// Moves body `k`'s broadphase box and its sweep-and-prune proxy.
fn move_box(world: &mut World, k: usize, lo: [f32; 3], hi: [f32; 3]) {
    world.bodies[k].broadphase = (lo, hi);
    world.move_proxy(k);
}

/// VEH-1 (physics-contacts.md "VEH-1 optimus_barrier frame 259"): the proxy moves of the native frame 259 (EMU trace
/// captures/veh1/optimus_barrier_181_420_trace.json). The prop (first in the island body list) moves first: its z
/// min passes the car's stored z max -> END (prop, car); then the car's z max passes the prop's new min -> BEGIN
/// (car, prop). The overlap pass destroys the pair and makes a fresh one (no joints) at the head of the pair list
/// and flags the island; the split rebuilds it with the pair list reversed.
#[test]
fn transient_end_begin_and_split_rebuild_order() {
    let mut world = World::new(WorldConfig::default());
    let ground = floor();
    let prop = barrier(&mut world, 100.0).0 as usize;
    let car = barrier(&mut world, -100.0).0 as usize;
    assert!(world.events.is_empty());
    // Frame 258's boxes: the car's max closes on the prop's min (BEGIN), a pair and one island.
    move_box(&mut world, prop, [-0.5712599754333496, -0.0600663423538208, 15.518547058105469], [0.5837664604187012, 1.2464405298233032, 18.241317749023438]);
    move_box(&mut world, car, [-1.4340920448303223, 0.3761901259422302, 6.721924781799316], [1.4595932960510254, 3.4128847122192383, 15.741326332092285]);
    assert_eq!(world.events.len(), 1);
    assert!(world.events[0].begin);
    world.overlap_pass();
    let isl = world.bodies[prop].island;
    assert_eq!(world.bodies[car].island, isl);
    let old_slot = world.pairs.iter().position(Option::is_some).expect("pair");
    // Frame 259.
    move_box(&mut world, prop, [-0.5713147521018982, -0.060025572776794434, 15.742834091186523], [0.5884389281272888, 1.2466087341308594, 18.467370986938477]);
    move_box(&mut world, car, [-1.435582160949707, 0.37674522399902344, 6.939860820770264], [1.4642813205718994, 3.413001537322998, 15.961212158203125]);
    let ev: Vec<(bool, usize, usize)> = world.events.iter().map(|e| (e.begin, e.a, e.b)).collect();
    assert_eq!(ev, vec![(false, prop, car), (true, car, prop)]);
    let before: Vec<PairRef> = world.islands[isl].pairs.clone();
    world.overlap_pass();
    assert!(world.pairs[old_slot].is_none(), "the old pair is destroyed");
    let new_slot = world.pairs.iter().rposition(Option::is_some).expect("new pair");
    assert_ne!(new_slot, old_slot);
    assert!(world.pairs[new_slot].as_ref().expect("pair").joints.is_empty(), "a fresh pair: no warm start");
    assert!(world.islands[isl].split_pending);
    let mut expect: Vec<PairRef> = before.iter().copied().filter(|&p| p != PairRef::Dyn(old_slot)).collect();
    expect.insert(0, PairRef::Dyn(new_slot));
    assert_eq!(world.islands[isl].pairs, expect, "fresh pair at the head");
    // Frame 260: the split rebuilds the island with its pair list reversed and the bodies from the re-links.
    world.split_islands();
    let rebuilt = world.bodies[prop].island;
    assert_ne!(rebuilt, isl);
    assert!(!world.islands[isl].alive);
    expect.reverse();
    assert_eq!(world.islands[rebuilt].pairs, expect);
    let a = world.pairs[new_slot].as_ref().expect("pair").a;
    let b = world.pairs[new_slot].as_ref().expect("pair").b;
    assert_eq!(world.islands[rebuilt].bodies, vec![b, a], "0x621db0: body A, then body B at the head");
    assert_eq!(world.stats.begin_existing_pair, 0);
    world.step(H, &ground, &mut GameRules);
}

/// Native order of the overlap events of one endpoint move and the tie rule (a min sits before a max at equal values).
#[test]
fn sweep_and_prune_ties_and_order() {
    let mut world = World::new(WorldConfig::default());
    let a = barrier(&mut world, 100.0).0 as usize;
    let b = barrier(&mut world, 200.0).0 as usize;
    let c = barrier(&mut world, 300.0).0 as usize;
    move_box(&mut world, a, [0.0; 3], [1.0; 3]);
    move_box(&mut world, b, [2.0, 0.0, 0.0], [3.0, 1.0, 1.0]);
    move_box(&mut world, c, [4.0, 0.0, 0.0], [5.0, 1.0, 1.0]);
    world.overlap_pass();
    assert!(world.pairs.iter().all(Option::is_none));
    // a's max moves up onto b's min exactly: a max moving up passes an equal min (BEGIN), then past c's min.
    move_box(&mut world, a, [0.0; 3], [4.0, 1.0, 1.0]);
    let ev: Vec<(bool, usize, usize)> = world.events.iter().map(|e| (e.begin, e.a, e.b)).collect();
    assert_eq!(ev, vec![(true, a, b), (true, a, c)]);
    world.overlap_pass();
    // a's max moves back down to b's min exactly: a max moving down stops at an equal min (only c ends).
    move_box(&mut world, a, [0.0; 3], [2.0, 1.0, 1.0]);
    let ev: Vec<(bool, usize, usize)> = world.events.iter().map(|e| (e.begin, e.a, e.b)).collect();
    assert_eq!(ev, vec![(false, c, a)]);
    world.overlap_pass();
    // a's min jumps above its old max (max first): passes b's max (END) only.
    move_box(&mut world, a, [3.5, 0.0, 0.0], [3.8, 1.0, 1.0]);
    let ev: Vec<(bool, usize, usize)> = world.events.iter().map(|e| (e.begin, e.a, e.b)).collect();
    assert_eq!(ev, vec![(false, a, b)]);
}

/// A body added onto another one joins its island at add time (0x622340: proxy insert, overlap pass, static pair):
/// bodies [new, old], pairs [static-new, new pair, static-old].
#[test]
fn add_onto_a_body_joins_its_island() {
    let mut world = World::new(WorldConfig::default());
    let old = barrier(&mut world, 0.67).0 as usize;
    let new = barrier(&mut world, 1.5).0 as usize;
    let isl = world.bodies[old].island;
    assert_eq!(world.bodies[new].island, isl);
    assert_eq!(world.islands[isl].bodies, vec![new, old]);
    let slot = world.pairs.iter().position(Option::is_some).expect("pair");
    let p = world.pairs[slot].as_ref().expect("pair");
    assert_eq!((p.a, p.b), (old, new), "BEGIN (other, new)");
    assert_eq!(world.islands[isl].pairs, vec![PairRef::Static(new), PairRef::Dyn(slot), PairRef::Static(old)]);
}

fn vehicle_at(z: f32) -> vehicle::VehicleState {
    let m = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 5.0, z, 1.0];
    vehicle::VehicleState {
        com: [0.0, 5.0, z],
        quat: [0.0, 0.0, 0.0, 1.0],
        v: [0.0; 3],
        w: [0.0; 3],
        com_offset: [0.0; 3],
        matrix: m,
        mass: 1000.0,
        inv_mass: 1.0e-3,
        inv_inertia: [1.0e-3; 3],
        half_extents: [1.0, 0.5, 2.0],
        friction: 0.25,
        extra_boxes: &[],
        wheels: 4,
        continuous_shape: false,
    }
}

/// The vehicle's parking rows: wheel N-1 first after the init, reversed by each rebuild of its island.
#[test]
fn split_rebuild_flips_the_vehicle_parking_order() {
    let mut world = World::new(WorldConfig::default());
    let id = world.add_vehicle(&vehicle_at(0.0));
    let car = id.0 as usize;
    assert_eq!(world.parking_list(id), vec![3, 2, 1, 0]);
    for expect in [vec![0, 1, 2, 3], vec![3, 2, 1, 0]] {
        let i = world.bodies[car].island;
        world.islands[i].split_pending = true;
        world.split_islands();
        assert_eq!(world.parking_list(id), expect);
        assert_eq!(world.islands[world.bodies[car].island].pairs, vec![PairRef::Static(car)]);
    }
}

/// Two cars make an ordinary pair and share one island whose constraint list holds both cars' parking joints
/// (shape A's island first); a split rebuild reverses the whole list, and a separation gives each car its own
/// list back in wheel N-1 first order ("VEH-1 car vs car oracle" §3).
#[test]
fn two_cars_pair_and_share_the_constraint_list() {
    let mut world = World::new(WorldConfig::default());
    let a = world.add_vehicle(&vehicle_at(0.0));
    let b = world.add_vehicle(&vehicle_at(3.0));
    let (ka, kb) = (a.0 as usize, b.0 as usize);
    assert_eq!(world.vehicle_stats().vehicle_pairs, 1);
    let isl = world.bodies[ka].island;
    assert_eq!(world.bodies[kb].island, isl);
    assert_eq!(world.islands[isl].bodies, vec![kb, ka]);
    let list = |w: &World, i: usize| w.islands[i].constraints.clone();
    let expect: Vec<(usize, usize)> = [kb, ka].iter().flat_map(|&k| (0..4).rev().map(move |w| (k, w))).collect();
    assert_eq!(list(&world, isl), expect);
    world.islands[isl].split_pending = true;
    world.split_islands();
    let isl = world.bodies[ka].island;
    let mut reversed = expect.clone();
    reversed.reverse();
    assert_eq!(list(&world, isl), reversed);
    assert_eq!(world.parking_list(a), vec![0, 1, 2, 3]);
    assert_eq!(world.parking_list(b), vec![0, 1, 2, 3]);
    // Separation: the pair ends, the island splits into one per car, each list re-added at its head.
    let slot = world.pairs.iter().position(Option::is_some).expect("pair");
    let pr = world.pairs[slot].as_ref().expect("pair");
    let (pa, pb) = (pr.a, pr.b);
    world.events.push(super::broadphase::OverlapEvent { begin: false, a: pa, b: pb });
    world.overlap_pass();
    world.split_islands();
    assert_ne!(world.bodies[ka].island, world.bodies[kb].island);
    assert_eq!(world.parking_list(a), vec![3, 2, 1, 0]);
    assert_eq!(world.parking_list(b), vec![3, 2, 1, 0]);
}

#[test]
fn kd_mesh_child_template_rules() {
    // A one-triangle kd mesh as a kind-5 child, its record matrix moved to x = 5: the template's mass centre ignores
    // that matrix (generic point mass at the origin), the inertia box includes it, and the spawned child drops it.
    use tf_formats::nu20::kd_terrain::{KdLeaf, KdNode, KdTerrain, Quad, Surface};
    let terrain = KdTerrain {
        version: 4,
        vertices: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        quads: vec![Quad { v: [0, 1, 2, 2], bounds: 0 }],
        nodes: vec![KdNode { far_max: 0.0, near_min: 0.0, child: 0, axis: 3 }],
        leaves: vec![KdLeaf { min: [0.0; 3], max: [1.0, 0.0, 1.0], first: 0, count: 1 }],
        surfaces: vec![Surface { class: 0, mask: 0 }],
        quad_surface: vec![0],
        edges: vec![0],
    };
    let mut p = lamppost_prims();
    p[1].kind = PrimitiveKind::Mesh { kind: 5 };
    p[1].mesh = Some(0);
    let mut moved = math::IDENTITY;
    moved[12] = 5.0;
    p[1].local = Some(moved);
    let d = CompoundDesc::level_prop_with_meshes(&p, 1.0, 1.0, &[std::sync::Arc::new(terrain)]).expect("mesh child");
    assert_eq!(d.com_offset, [0.0; 3]);
    // The box is the leaves' box with a flat axis padded (bounds pass 0x629ea0), as mesh_box makes it.
    let expected = crate::static_tree::mesh_box(&d.meshes[0], None);
    assert!(matches!(d.children[1].shape, ChildShape::Mesh(m) if m.flags == 0x06 && (m.lo, m.hi) == expected && m.lo[1] < 0.0));
    assert!(d.children[1].local.is_none() && d.children[0].local.is_some());
    assert_eq!(d.meshes.len(), 1);
    // A mesh index outside the table stays an explicit refusal.
    p[1].mesh = Some(3);
    assert!(matches!(CompoundDesc::level_prop_with_meshes(&p, 1.0, 1.0, &[]), Err(CompoundError::UnsupportedChild(_))));
}
