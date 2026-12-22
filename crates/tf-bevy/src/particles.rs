//! Native particles on the LAB host: `misc\general.ptl` types through tf_core::particles,
//! projectile trails queued by shooting.rs, drawn as screen-aligned quads (renderer 0x55e5a0:
//! corner x along minus the camera right, y along camera up) from the atlas
//! `misc\particle_pc.dds`, one mesh per blend class: 0 additive (SRCALPHA, ONE), 2 alpha blend, 3 subtractive
//! (REVSUBTRACT, ZERO, INVSRCALPHA); 7 (glass, HeliHaze only) is simulated but not drawn: the PC glass material binds
//! texture id 0 and live batch 88 shows nothing behind Starscream's nozzles [Observed]. Depth test without write,
//! two-sided. Not reproduced: the alpha test > 2/255, fog lists, draw-list priorities.
use super::{LabCamera, character::Source, shooting::Shooting};
use bevy::asset::RenderAssetUsages;
use bevy::image::{ImageSampler, ImageType};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use crate::TextureFormats;
use tf_core::particles::{System, TypeDef};

#[derive(Resource, Default)]
pub struct Particles {
    pub system: Option<System>,
    pub error: Option<String>,
    /// (blend class, mesh, entity)
    layers: Vec<(u8, Handle<Mesh>, Entity)>,
    pub drawn: usize,
    pub unknown_types: std::collections::BTreeSet<String>,
    /// Point effect starts by type (PhysobjImpact1, PunchFloor1).
    pub point_starts: std::collections::BTreeMap<String, u32>,
}

fn type_def(t: &tf_formats::ptl::ParticleType) -> TypeDef {
    TypeDef {
        name: t.name.clone(),
        emitter: t.emitter,
        blend: t.blend,
        thinning: t.thinning,
        cut_off: t.f(0x38),
        draw_cut_off: t.f(0x3c),
        camera_cut_off: t.f(0x44),
        emitter_vel: t.f(0x48),
        variation: [t.f(0x4c), t.f(0x50), t.f(0x54)],
        start: [t.f(0x58), t.f(0x5c), t.f(0x60)],
        gravity: t.f(0xa0),
        life: t.f(0xa4),
        jibber: [t.jibber_block[1], t.jibber_block[2], t.jibber_block[3], t.jibber_block[4]],
        colour: t.colour,
        alpha: t.alpha,
        width: t.width,
        height: t.height,
        rotation: t.rotation,
        uv: t.uv,
        ghosts: t.ghosts,
        ghost_separation: t.ghost_separation,
        pps: f32::from(t.pps),
        on_time: t.timing[1],
        rand_on: t.timing[2],
        capacity: t.field_14,
        phase: t.timing[0],
        off_time: t.timing[3],
        rand_off: t.timing[4],
        cut_on: t.f(0x34),
        ignore_cut: t.flags_2f0[3] != 0,
        draw_flag: t.draw_flag(),
        drift: [t.f(0x64), t.f(0x68), t.f(0x6c)],
    }
}

/// Draw layer by the native blend code (particles.md 5.3): 0 additive, 3 subtractive (its own blend state), everything
/// else plain alpha. Glass (7) gets no layer: the PC glass material binds texture id 0 (0x572a50 -> null) and live
/// batch 88 (Starscream jet, idle and boost) shows no haze quad [Observed], so the port keeps it simulated, undrawn.
fn class(blend: u8) -> u8 {
    // Probe: TF_PARTICLE_FORCE_BLEND=3 draws every particle on the subtractive layer (no shipped type uses it).
    static FORCE: std::sync::OnceLock<Option<u8>> = std::sync::OnceLock::new();
    if let Some(f) = *FORCE.get_or_init(|| std::env::var("TF_PARTICLE_FORCE_BLEND").ok().and_then(|v| v.parse().ok())) {
        return f;
    }
    match blend {
        0 => 0,
        3 => 3,
        7 => 7,
        _ => 2,
    }
}

#[allow(clippy::too_many_arguments)]
pub fn update(
    mut commands: Commands,
    time: Res<Time>,
    source: Res<Source>,
    mut particles: ResMut<Particles>,
    mut shooting: ResMut<Shooting>,
    mut control: ResMut<super::actor::Control>,
    // The camera's tick transform (not the drawn, blended one: tick.rs); the lab camera has no parent.
    cameras: Query<(&Transform, Option<&Projection>), With<LabCamera>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<crate::native_material::NativeMaterial>>,
    mut images: ResMut<Assets<Image>>,
    device: Res<TextureFormats>,
) {
    if particles.system.is_none() && particles.error.is_none() {
        let loaded = (|| -> Result<(System, Handle<Image>), String> {
            let ptl = source.0.read("misc\\general.ptl").map_err(|e| format!("{e:#}"))?;
            let types = tf_formats::ptl::parse(&ptl)?;
            let dds = source.0.read("misc\\particle_pc.dds").map_err(|e| format!("{e:#}"))?;
            let image = Image::from_buffer(
                &dds,
                ImageType::Extension("dds"),
                device.0,
                true,
                ImageSampler::linear(),
                RenderAssetUsages::RENDER_WORLD,
            )
            .map_err(|e| format!("particle atlas: {e}"))?;
            Ok((System::new(types.iter().map(type_def).collect()), images.add(image)))
        })();
        match loaded {
            Ok((system, atlas)) => {
                for blend in [0u8, 2, 3] {
                    let mut p = crate::native_material::NativeParams::default();
                    p.flags = Vec4::new(1.0, 0.0, 0.0, 0.0);
                    p.flags2 = Vec4::new(0.0, 0.0, 0.0, 1.0);
                    p.layer0_diffuse = Vec4::ONE;
                    p.opacities = Vec4::ONE;
                    let material = materials.add(crate::native_material::NativeMaterial {
                        params: p,
                        base: Some(atlas.clone()),
                        layer1: None,
                        specular: None,
                        normal: None,
                        env: None,
                        alpha_mode: if blend == 0 { AlphaMode::Add } else { AlphaMode::Blend },
                        cull: 2,
                        native_blend: if blend == 3 { 3 } else { 0 },
                    });
                    let mesh = meshes.add(Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default()));
                    let entity = commands
                        .spawn((Mesh3d(mesh.clone()), MeshMaterial3d(material), Transform::default(), Name::new("native particles"), bevy::camera::visibility::NoFrustumCulling, bevy::light::NotShadowCaster))
                        .id();
                    particles.layers.push((blend, mesh, entity));
                }
                particles.system = Some(system);
            }
            Err(e) => particles.error = Some(e),
        }
    }
    let Some(mut system) = particles.system.take() else { return };
    let dt = time.delta_secs();
    let projection = cameras.single().ok().and_then(|(_, p)| p.cloned());
    let camera = cameras.single().map(|(t, _)| GlobalTransform::from(*t));
    let Ok(camera) = camera else {
        particles.system = Some(system);
        return;
    };
    let scale = control.scale_factor().max(1e-6);
    let mirror = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
    let cam_native = mirror(camera.translation() / scale);
    let forward_native = mirror(camera.forward().as_vec3());
    // The render camera for the box gate 0x5684c0 (lab frame, unscaled).
    let (view, near) = match projection {
        Some(Projection::Perspective(p)) => (
            Some(tf_core::visibility::View::perspective(camera.translation() / scale, camera.forward().as_vec3(), camera.right().as_vec3(), camera.up().as_vec3(), p.fov, p.aspect_ratio)),
            p.near / scale,
        ),
        _ => (None, 0.0),
    };
    // Emission before the clock advance (T = the clock before this frame's advance).
    for e in shooting.trail_emits.drain(..) {
        let Some(ty) = system.find(&e.kind) else {
            particles.unknown_types.insert(e.kind);
            continue;
        };
        // Visibility gate 0x5684c0 (REND-6): the camera frustum with the far plane at the type's CutOff, box
        // extents (1, 1, 1); any result but outside passes. Tested in lab space (the z mirror keeps the extents).
        let visible = match view.as_ref() {
            Some(v) => tf_core::visibility::box_frustum(v, mirror(e.position), Vec3::ONE, near, system.pools[ty].def.cut_off)
                != tf_core::visibility::BoxVisibility::Outside,
            None => {
                let d = e.position - cam_native;
                d.length() <= system.pools[ty].def.cut_off && d.dot(forward_native) > 0.0
            }
        };
        system.emit(ty, e.position, e.rate, e.dt, e.rows, visible);
    }
    // Point effects (0x5dce50: PhysobjImpact1 at melee contacts, PunchFloor1 at a SLAM; lab-space
    // points) start a chunk at the point with the identity matrix.
    for fx in std::mem::take(&mut control.particle_starts) {
        match system.find(&fx.name) {
            Some(ty) => {
                let ty = fx.scale.map_or(ty, |s| system.scaled(ty, s));
                // Lab -> native space (z mirrored), as the projectile trails; native Euler frame.
                let rows = fx.frame.unwrap_or_else(|| fx.angles.map_or([Vec3::X, Vec3::Y, Vec3::Z], |a| {
                    let m = tf_core::rotation::from_units(a);
                    [m.x_axis.truncate(), m.y_axis.truncate(), m.z_axis.truncate()]
                }));
                let at = mirror(fx.pos);
                match (fx.key, fx.rate) {
                    (Some(key), _) => system.keyed(ty, at, rows, key),
                    // Per-frame emit 0x5d6ea0 at `rate` per second.
                    (None, Some(rate)) => {
                        system.emit(ty, at, rate, dt, rows, true);
                    }
                    (None, None) => system.start_emitter(ty, at, rows, 1),
                }
                *particles.point_starts.entry(fx.name).or_default() += 1;
            }
            None => {
                particles.unknown_types.insert(fx.name);
            }
        }
    }
    // The emitters' CutOn / CutOff gate measures from the camera position (0x2b675e0).
    system.camera = Some(cam_native);
    system.advance(dt);
    let quads = system.quads(cam_native, forward_native);
    particles.drawn = quads.len();
    shooting.particle_stats = serde_json::json!({
        "drawn": quads.len(),
        "emitted": system.emitted,
        "error": particles.error,
        "unknown_types": particles.unknown_types,
        "point_starts": particles.point_starts,
        "types": system.pools.len(),
        // Continuous emitters: per type, (emitters, live ones, ring capacity, max ring fill).
        "emitters": system.emitters.iter().fold(std::collections::BTreeMap::<String, [usize; 4]>::new(), |mut m, e| {
            let v = m.entry(system.pools[e.ty].def.name.clone()).or_default();
            v[0] += 1;
            v[1] += usize::from(e.alive);
            v[2] = v[2].max(e.capacity);
            v[3] = v[3].max(e.particles.len());
            m
        }),
        "sample": quads.first().map(|q| serde_json::json!({
            "centre_lab": (mirror(q.centre) * scale).to_array(),
            "width": (q.corners[1] - q.corners[0]).length() * scale,
            "argb": format!("{:08x}", q.argb),
            "blend": q.blend,
        })),
        "camera": camera.translation().to_array(),
        "scale": scale,
    });
    particles.system = Some(system);
}

/// PostUpdate, after transform propagation: build the particle meshes for this frame from the drawn
/// camera, with the analytic particle motion evaluated between the last two ticks (tick.rs), so
/// particles move smoothly at any display rate. The simulation (emission, clock) stays in the tick.
pub fn draw(
    particles: Res<Particles>,
    control: Res<super::actor::Control>,
    alpha: Res<super::tick::RenderAlpha>,
    clock: Res<super::tick::GameClock>,
    cameras: Query<&GlobalTransform, With<LabCamera>>,
    mut meshes: ResMut<Assets<Mesh>>,
) {
    let Some(system) = particles.system.as_ref() else { return };
    let Ok(camera) = cameras.single() else { return };
    let scale = control.scale_factor().max(1e-6);
    let mirror = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
    // The particle clock runs on game time (slowed by the kill slow motion).
    let lag = if alpha.enabled { f64::from((1.0 - alpha.value) * clock.slowmo.scale) / super::tick::tick_hz() } else { 0.0 };
    let quads = system.quads_at(system.clock - lag, mirror(camera.translation() / scale), mirror(camera.forward().as_vec3()));
    let right = camera.right().as_vec3();
    let up = camera.up().as_vec3();
    let debug = std::env::var("TF_PARTICLE_DEBUG").is_ok_and(|v| v == "1");
    for (blend, mesh, _) in particles.layers.clone() {
        let (mut positions, mut uvs, mut colors, mut indices) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for q in quads.iter().filter(|q| class(q.blend) == blend) {
            let centre = mirror(q.centre) * scale;
            let base = positions.len() as u32;
            // LAB probe: TF_PARTICLE_DEBUG=1 draws every particle opaque and 8x larger.
            let boost = if debug { 8.0 } else { 1.0 };
            for c in q.corners {
                positions.push((centre + (-right * c.x + up * c.y) * scale * boost).to_array());
            }
            let [u0, v0, u1, v1] = q.uv;
            uvs.extend([[u0, v1], [u1, v1], [u1, v0], [u0, v0]]);
            let a = if debug { q.argb | 0xff00_0000 } else { q.argb };
            let rgba = [(a >> 16) & 0xff, (a >> 8) & 0xff, a & 0xff, a >> 24].map(|v| v as f32 / 255.0);
            colors.extend([rgba; 4]);
            indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
        }
        if indices.is_empty() {
            // An empty vertex buffer gets no slab allocation and the render world then reports
            // a use-after-free on upload: keep one zero-area, fully transparent triangle instead.
            positions.extend([[0.0f32; 3]; 4]);
            uvs.extend([[0.0f32; 2]; 4]);
            colors.extend([[0.0f32; 4]; 4]);
            indices.extend([0u32, 1, 2, 0, 2, 3]);
        }
        if let Some(mut m) = meshes.get_mut(&mesh) {
            m.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
            m.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
            m.insert_attribute(Mesh::ATTRIBUTE_COLOR, colors);
            m.insert_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0f32, 0.0, 1.0]; indices.len() / 6 * 4]);
            m.insert_indices(Indices::U32(indices));
        }
    }
}
