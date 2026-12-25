//! C interface to the characters (include/tf_characters.h, docs/CONTRACT.md): one session per process, every block
//! fixed-size, pointer-free and little-endian, every call returning 0 or a negative error. A panic inside is caught;
//! the session then answers `TF_FAULTED` until `tf_close`.
#![allow(clippy::missing_safety_doc)]
use bevy::image::Image;
use bevy::mesh::{Mesh, VertexAttributeValues};
use bevy::prelude::{Mat4, Quat, Transform, Vec2, Vec3, Vec4};
use std::cell::RefCell;
use std::panic::{AssertUnwindSafe, catch_unwind};
use tf_bevy::host::{HitKind, Target, Triangle};
use tf_bevy::session::{Blend, Body, Config, Draw, Owner, Session};
use tf_bevy::sides::{Choice, Foe, Form, Order};
use tf_bevy::{Game, Library};

pub const TF_MAGIC: u32 = 0x3143_4654; // "TFC1"
pub const TF_MAJOR: u32 = 1;
pub const TF_MINOR: u32 = 3;

pub const TF_OK: i32 = 0;
/// A null pointer, a wrong block size, a bad number or an unknown name.
pub const TF_BAD_ARGUMENT: i32 = -1;
/// No game loaded or no session open.
pub const TF_NOT_OPEN: i32 = -2;
/// Another session, or another thread's.
pub const TF_BUSY: i32 = -3;
/// The install, a file of it or a character could not be loaded.
pub const TF_LOAD_FAILED: i32 = -4;
/// The caller's array is too small: nothing was written.
pub const TF_TOO_SMALL: i32 = -5;
/// The id names nothing (any more).
pub const TF_NOT_FOUND: i32 = -6;
/// A caught crash: only `tf_error` and `tf_close` still work.
pub const TF_FAULTED: i32 = -7;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TfContract {
    pub magic: u32,
    pub major: u32,
    pub minor: u32,
    pub open_size: u32,
    pub input_size: u32,
    pub triangle_size: u32,
    pub target_size: u32,
    pub hit_size: u32,
    pub state_size: u32,
    pub camera_size: u32,
    pub draw_size: u32,
    pub vertex_size: u32,
    pub mesh_size: u32,
    pub texture_size: u32,
    pub bone_size: u32,
    /// Units per metre (1) and the axes: right-handed, +Y up.
    pub units_per_metre: f32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfOpen {
    pub size: u32,
    /// Bit 0: play the original's sounds. Bit 1: no poses between ticks.
    pub flags: u32,
    /// 0 = the original's 30.
    pub tick_hz: f32,
    pub heading: f32,
    pub position: [f32; 3],
    pub reserved: u32,
    pub character: [u8; 64],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfInput {
    pub buttons: u32,
    pub left: [f32; 2],
    pub right: [f32; 2],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfTriangle {
    pub vertices: [[f32; 3]; 3],
    /// Terrain class; bit 31: solid from both sides.
    pub class: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfTarget {
    pub id: u32,
    /// Bit 0: lockable. Bit 1: solid.
    pub flags: u32,
    pub position: [f32; 3],
    pub radius: f32,
    pub half_height: f32,
    pub reserved: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfHit {
    pub target: u32,
    /// 0 melee, 1 area, 2 shot.
    pub kind: u32,
    pub damage: f32,
    pub point: [f32; 3],
    pub from: [f32; 3],
    pub impact: [u8; 48],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfState {
    /// 0 robot, 1 transforming, 2 car, 3 helicopter, 4 jet.
    pub body: u32,
    pub native_state: u32,
    /// Bit 0 dead, 1 holding an object, 2 aim valid, 3 a host target locked.
    pub flags: u32,
    pub weapon_slot: u32,
    pub position: [f32; 3],
    pub centre: [f32; 3],
    pub rotation: [f32; 4],
    pub velocity: [f32; 3],
    pub aim: [f32; 3],
    pub health: f32,
    pub max_health: f32,
    pub nitro: f32,
    pub locked: u32,
    pub hits_taken: u32,
    pub reserved: u32,
    pub phase: [u8; 32],
    pub character: [u8; 64],
    pub model: [u8; 64],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfCamera {
    pub position: [f32; 3],
    /// x, y, z, w; looks along its -Z.
    pub rotation: [f32; 4],
    /// Vertical, radians (0 in `tf_set_camera`: ignored).
    pub fov: f32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfDraw {
    pub id: u64,
    pub mesh: u32,
    pub mesh_revision: u32,
    pub first_matrix: u32,
    pub matrix_count: u32,
    /// Bit 0: skinned.
    pub flags: u32,
    /// 0 opaque, 1 mask, 2 alpha, 3 add, 4 multiply, 5 subtract.
    pub blend: u32,
    pub cutoff: f32,
    pub cull: u32,
    /// Base, layer 1, specular, normal, environment cube; 0 = none.
    pub textures: [u32; 5],
    /// 0 nobody's (a prop, a projectile, an effect), 1 the player's, 2 + index an AI Transformer's.
    pub owner: u32,
    /// The 18 vectors of the original shader (docs/CONTRACT.md).
    pub params: [[f32; 4]; 18],
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct TfVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub tangent: [f32; 4],
    pub uv: [f32; 2],
    pub color: [f32; 4],
    pub joints: [u16; 4],
    pub weights: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfMesh {
    pub vertex_count: u32,
    pub index_count: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfTexture {
    pub width: u32,
    pub height: u32,
    /// 6 for a cube.
    pub layers: u32,
    pub mips: u32,
    /// The DXGI_FORMAT number; 0 = another format, see the byte count.
    pub dxgi_format: u32,
    pub byte_count: u32,
    /// Outside 0..1: 0 repeat, 1 clamp to the edge, 2 mirror.
    pub address_u: u32,
    pub address_v: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfBone {
    /// -1 = root.
    pub parent: i32,
    pub matrix: [[f32; 4]; 4],
    pub name: [u8; 60],
}

const _: () = {
    assert!(size_of::<TfContract>() == 64);
    assert!(size_of::<TfOpen>() == 96);
    assert!(size_of::<TfInput>() == 20);
    assert!(size_of::<TfTriangle>() == 40);
    assert!(size_of::<TfTarget>() == 32);
    assert!(size_of::<TfHit>() == 84);
    assert!(size_of::<TfState>() == 264);
    assert!(size_of::<TfCamera>() == 32);
    assert!(size_of::<TfDraw>() == 352);
    assert!(size_of::<TfVertex>() == 88);
    assert!(size_of::<TfMesh>() == 8);
    assert!(size_of::<TfTexture>() == 32);
    assert!(size_of::<TfBone>() == 128);
};

#[derive(Default)]
struct Slot {
    game: Option<Game>,
    session: Option<Session>,
    names: Vec<String>,
    /// The frame `tf_draw_counts` captured.
    draws: Vec<Draw>,
    hits: Vec<tf_bevy::host::Hit>,
    faulted: bool,
    error: String,
}

thread_local! {
    static SLOT: RefCell<Slot> = RefCell::new(Slot::default());
}

struct Fail(i32, String);
type Answer = Result<i32, Fail>;

fn fail<T>(code: i32, why: impl Into<String>) -> Result<T, Fail> {
    Err(Fail(code, why.into()))
}

fn guard(f: impl FnOnce(&mut Slot) -> Answer) -> i32 {
    SLOT.with(|slot| {
        let Ok(mut slot) = slot.try_borrow_mut() else { return TF_BUSY };
        if slot.faulted {
            return TF_FAULTED;
        }
        match catch_unwind(AssertUnwindSafe(|| f(&mut slot))) {
            Ok(Ok(v)) => v,
            Ok(Err(Fail(code, why))) => {
                slot.error = why;
                code
            }
            Err(panic) => {
                let why = panic.downcast_ref::<String>().cloned().or_else(|| panic.downcast_ref::<&str>().map(|s| s.to_string()));
                slot.error = format!("crashed: {}", why.unwrap_or_default());
                slot.faulted = true;
                TF_FAULTED
            }
        }
    })
}

fn with(f: impl FnOnce(&mut Session) -> Answer) -> i32 {
    guard(|slot| match slot.session.as_mut() {
        Some(s) => f(s),
        None => fail(TF_NOT_OPEN, "no session is open on this thread"),
    })
}

unsafe fn text(p: *const u8) -> Result<Option<String>, Fail> {
    if p.is_null() {
        return Ok(None);
    }
    match unsafe { std::ffi::CStr::from_ptr(p.cast()) }.to_str() {
        Ok(s) => Ok(Some(s.to_string())),
        Err(_) => fail(TF_BAD_ARGUMENT, "the text is not UTF-8"),
    }
}

unsafe fn list<'a, T>(p: *const T, count: u32) -> Result<&'a [T], Fail> {
    if count == 0 {
        return Ok(&[]);
    }
    if p.is_null() || !p.is_aligned() {
        return fail(TF_BAD_ARGUMENT, "null or misaligned array");
    }
    Ok(unsafe { std::slice::from_raw_parts(p, count as usize) })
}

unsafe fn put<T>(out: *mut T, value: T) -> Result<(), Fail> {
    if out.is_null() || !out.is_aligned() {
        return fail(TF_BAD_ARGUMENT, "null or misaligned output");
    }
    unsafe { out.write(value) };
    Ok(())
}

/// Copies a list out whole or not at all, and answers its length.
unsafe fn put_all<T: Copy>(out: *mut T, cap: u32, values: &[T]) -> Answer {
    if values.len() > cap as usize {
        return fail(TF_TOO_SMALL, format!("{} entries do not fit {cap}", values.len()));
    }
    if !values.is_empty() {
        if out.is_null() || !out.is_aligned() {
            return fail(TF_BAD_ARGUMENT, "null or misaligned output");
        }
        unsafe { std::ptr::copy_nonoverlapping(values.as_ptr(), out, values.len()) };
    }
    Ok(values.len() as i32)
}

fn name<const N: usize>(s: &str) -> [u8; N] {
    let mut out = [0; N];
    let mut n = s.len().min(N - 1);
    while !s.is_char_boundary(n) {
        n -= 1;
    }
    out[..n].copy_from_slice(&s.as_bytes()[..n]);
    out
}

fn finite(v: &[f32]) -> Result<(), Fail> {
    if v.iter().all(|x| x.is_finite()) { Ok(()) } else { fail(TF_BAD_ARGUMENT, "a number is not finite") }
}

fn loaded<T>(r: anyhow::Result<T>) -> Result<T, Fail> {
    r.or_else(|e| fail(TF_LOAD_FAILED, format!("{e:#}")))
}

/// The versions and block sizes of this library. Compare them before anything else.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_contract(out: *mut TfContract) -> i32 {
    let c = TfContract {
        magic: TF_MAGIC,
        major: TF_MAJOR,
        minor: TF_MINOR,
        open_size: size_of::<TfOpen>() as u32,
        input_size: size_of::<TfInput>() as u32,
        triangle_size: size_of::<TfTriangle>() as u32,
        target_size: size_of::<TfTarget>() as u32,
        hit_size: size_of::<TfHit>() as u32,
        state_size: size_of::<TfState>() as u32,
        camera_size: size_of::<TfCamera>() as u32,
        draw_size: size_of::<TfDraw>() as u32,
        vertex_size: size_of::<TfVertex>() as u32,
        mesh_size: size_of::<TfMesh>() as u32,
        texture_size: size_of::<TfTexture>() as u32,
        bone_size: size_of::<TfBone>() as u32,
        units_per_metre: 1.0,
    };
    if unsafe { put(out, c) }.is_ok() { TF_OK } else { TF_BAD_ARGUMENT }
}

/// The last error on this thread as text; answers its length.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_error(out: *mut u8, cap: u32) -> i32 {
    SLOT.with(|slot| {
        let Ok(slot) = slot.try_borrow() else { return TF_BUSY };
        if out.is_null() || cap == 0 {
            return TF_BAD_ARGUMENT;
        }
        let mut n = slot.error.len().min(cap as usize - 1);
        while !slot.error.is_char_boundary(n) {
            n -= 1;
        }
        unsafe {
            std::ptr::copy_nonoverlapping(slot.error.as_ptr(), out, n);
            out.add(n).write(0);
        }
        n as i32
    })
}

/// Opens and verifies the user's install (null: `TF_GAME_DIR`, else the default folder) and answers the number of
/// characters. `cache_dir` (null: a temporary folder) keeps the derived indexes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_load(install: *const u8, cache_dir: *const u8) -> i32 {
    guard(|slot| {
        let (install, cache) = unsafe { (text(install)?, text(cache_dir)?) };
        if let Some(dir) = cache {
            tf_bevy::set_cache_dir(dir);
        }
        let game = loaded(Game::open(install.map(Into::into)))?;
        slot.names = game.names().map(str::to_string).collect();
        slot.game = Some(game);
        Ok(slot.names.len() as i32)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_character_name(index: u32, out: *mut u8, cap: u32) -> i32 {
    guard(|slot| {
        let Some(n) = slot.names.get(index as usize) else { return fail(TF_NOT_FOUND, format!("no character {index}")) };
        let mut bytes = n.as_bytes().to_vec();
        bytes.push(0);
        unsafe { put_all(out, cap, &bytes) }.map(|n| n - 1)
    })
}

/// Puts a character in play on flat ground at y = 0.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_open(open: *const TfOpen) -> i32 {
    guard(|slot| {
        let o = unsafe { list(open, 1) }?[0];
        if o.size as usize != size_of::<TfOpen>() {
            return fail(TF_BAD_ARGUMENT, format!("TfOpen of {} bytes, expected {}", o.size, size_of::<TfOpen>()));
        }
        finite(&[o.tick_hz, o.heading, o.position[0], o.position[1], o.position[2]])?;
        if slot.session.is_some() {
            return fail(TF_BUSY, "a session is already open");
        }
        let Some(game) = slot.game.as_ref() else { return fail(TF_NOT_OPEN, "tf_load first") };
        let game = Game { source: game.source.clone(), library: game.library.clone() };
        let end = o.character.iter().position(|b| *b == 0).unwrap_or(o.character.len());
        let Ok(character) = std::str::from_utf8(&o.character[..end]) else { return fail(TF_BAD_ARGUMENT, "the character name is not UTF-8") };
        let config = Config {
            character: character.into(),
            position: Vec3::from_array(o.position),
            heading: o.heading,
            tick_hz: if o.tick_hz == 0.0 { tf_bevy::tick::PLAY_HZ } else { f64::from(o.tick_hz) },
            interpolate: o.flags & 2 == 0,
            audio: o.flags & 1 != 0,
        };
        slot.session = Some(loaded(Session::open(game, config))?);
        Ok(TF_OK)
    })
}

/// Ends the session, also a faulted one. The loaded game stays loaded.
#[unsafe(no_mangle)]
pub extern "C" fn tf_close() -> i32 {
    SLOT.with(|slot| {
        let Ok(mut slot) = slot.try_borrow_mut() else { return TF_BUSY };
        slot.draws.clear();
        slot.hits.clear();
        let session = slot.session.take();
        // A faulted world may crash again while it is dropped.
        let dropped = catch_unwind(AssertUnwindSafe(|| drop(session)));
        slot.faulted = false;
        if dropped.is_ok() { TF_OK } else { TF_FAULTED }
    })
}

/// Replaces the static world. Triangles are counter-clockwise from their solid outside.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_set_world(triangles: *const TfTriangle, count: u32) -> i32 {
    with(|s| {
        let mut out = Vec::with_capacity(count as usize);
        for t in unsafe { list(triangles, count) }? {
            finite(t.vertices.as_flattened())?;
            let vertices = t.vertices.map(Vec3::from_array);
            let class = (t.class & 0xff) as u8;
            out.push(Triangle { vertices, class });
            if t.class >> 31 != 0 {
                out.push(Triangle { vertices: [vertices[0], vertices[2], vertices[1]], class });
            }
        }
        s.set_world(&out);
        Ok(TF_OK)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_set_input(input: *const TfInput) -> i32 {
    with(|s| {
        let i = unsafe { list(input, 1) }?[0];
        s.set_input(i.buttons as u16, Vec2::from_array(i.left), Vec2::from_array(i.right));
        Ok(TF_OK)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_set_targets(targets: *const TfTarget, count: u32) -> i32 {
    with(|s| {
        let mut out = Vec::with_capacity(count as usize);
        for t in unsafe { list(targets, count) }? {
            finite(&[t.position[0], t.position[1], t.position[2], t.radius, t.half_height])?;
            if t.radius <= 0.0 {
                return fail(TF_BAD_ARGUMENT, format!("target {} has no radius", t.id));
            }
            out.push(Target {
                id: t.id,
                position: Vec3::from_array(t.position),
                radius: t.radius,
                half_height: t.half_height.max(t.radius),
                lockable: t.flags & 1 != 0,
                solid: t.flags & 2 != 0,
            });
        }
        s.set_targets(out);
        Ok(TF_OK)
    })
}

/// The host's camera for the stick directions and the aim; null: the original's camera again.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_set_camera(camera: *const TfCamera) -> i32 {
    with(|s| {
        if camera.is_null() {
            s.set_camera(None);
            return Ok(TF_OK);
        }
        let c = unsafe { list(camera, 1) }?[0];
        finite(&c.position)?;
        finite(&c.rotation)?;
        let rotation = Quat::from_array(c.rotation);
        if rotation.length_squared() < 1e-6 {
            return fail(TF_BAD_ARGUMENT, "the camera rotation is zero");
        }
        s.set_camera(Some(Transform::from_translation(Vec3::from_array(c.position)).with_rotation(rotation.normalize())));
        Ok(TF_OK)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn tf_teleport(x: f32, y: f32, z: f32, heading: f32) -> i32 {
    with(|s| {
        finite(&[x, y, z, heading])?;
        s.teleport(Vec3::new(x, y, z), heading);
        Ok(TF_OK)
    })
}

/// A place, turn and speed of the host's.
unsafe fn place(position: *const f32, rotation: *const f32, velocity: *const f32) -> Result<(Vec3, Quat, Vec3), Fail> {
    let (p, r, v) = unsafe { (list(position, 3)?, list(rotation, 4)?, list(velocity, 3)?) };
    finite(p)?;
    finite(r)?;
    finite(v)?;
    let r = Quat::from_slice(r);
    if r.length_squared() < 1e-6 { return Err(Fail(TF_BAD_ARGUMENT, "the rotation is zero".into())) }
    Ok((Vec3::from_slice(p), r.normalize(), Vec3::from_slice(v)))
}

/// The ground car at a place, turn and speed of the host's (position: the ground under it).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_carry_vehicle(position: *const f32, rotation: *const f32, velocity: *const f32) -> i32 {
    with(|s| {
        let (p, r, v) = unsafe { place(position, rotation, velocity) }?;
        let done = s.app().world_mut().resource_mut::<tf_bevy::actor::Control>().carry_vehicle(p, r, v);
        if done { Ok(TF_OK) } else { fail(TF_BAD_ARGUMENT, "he is not in his vehicle form") }
    })
}

/// Another character in the same place with full health.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_change_character(character: *const u8) -> i32 {
    with(|s| {
        let Some(n) = (unsafe { text(character) })? else { return fail(TF_BAD_ARGUMENT, "no name") };
        if s.app().world().resource::<Library>().find(&n).is_none() {
            return fail(TF_NOT_FOUND, format!("no character {n}"));
        }
        loaded(s.change_character(&n))?;
        Ok(TF_OK)
    })
}

/// Hits the player with one of the original's impacts from a point.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_damage_player(impact: *const u8, x: f32, y: f32, z: f32) -> i32 {
    with(|s| {
        finite(&[x, y, z])?;
        let Some(n) = (unsafe { text(impact) })? else { return fail(TF_BAD_ARGUMENT, "no impact name") };
        s.damage_player(&n, Vec3::new(x, y, z)).map_err(|e| Fail(TF_NOT_FOUND, e.to_string()))?;
        Ok(TF_OK)
    })
}

/// A point of the host's, or none for null.
unsafe fn maybe(point: *const f32) -> Result<Option<Vec3>, Fail> {
    if point.is_null() {
        return Ok(None);
    }
    let p = unsafe { point.cast::<[f32; 3]>().read_unaligned() };
    finite(&p)?;
    Ok(Some(Vec3::from_array(p)))
}

const TF_RULE_TRANSFORM_IN_AIR: u32 = 1;
const TF_RULE_UNSTICK: u32 = 2;
const TF_RULE_LIMIT_FALL: u32 = 4;
const TF_RULE_FULL_SWING: u32 = 8;
const TF_RULE_PLAIN_BOSSES: u32 = 16;

/// What he does that the original does not: the sum of the `TF_RULE_` bits. A new session has `TF_RULE_UNSTICK` and
/// `TF_RULE_LIMIT_FALL`.
#[unsafe(no_mangle)]
pub extern "C" fn tf_set_rules(rules: u32) -> i32 {
    with(|s| {
        if rules & !(TF_RULE_TRANSFORM_IN_AIR | TF_RULE_UNSTICK | TF_RULE_LIMIT_FALL | TF_RULE_FULL_SWING | TF_RULE_PLAIN_BOSSES) != 0 {
            return fail(TF_BAD_ARGUMENT, "an unknown rule");
        }
        s.set_rules(tf_bevy::host::Rules {
            transform_in_air: rules & TF_RULE_TRANSFORM_IN_AIR != 0,
            unstick: rules & TF_RULE_UNSTICK != 0,
            limit_fall: rules & TF_RULE_LIMIT_FALL != 0,
            full_swing: rules & TF_RULE_FULL_SWING != 0,
            plain_bosses: rules & TF_RULE_PLAIN_BOSSES != 0,
        });
        Ok(TF_OK)
    })
}

/// What the host's crosshair is on, until the next call; null: the original's own ray. `solid`: shots end there.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_set_aim(point: *const f32, solid: u32) -> i32 {
    with(|s| {
        s.set_aim(unsafe { maybe(point)? }, solid != 0);
        Ok(TF_OK)
    })
}

/// The host decides whom he keeps his aim on (`lock`) and whom his blows go for (`strike`), until the next call;
/// null: nobody. `on` 0: the original's own lock-on.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_set_focus(on: u32, lock: *const f32, strike: *const f32) -> i32 {
    with(|s| {
        let (lock, strike) = unsafe { (maybe(lock)?, maybe(strike)?) };
        s.set_focus(tf_bevy::host::Focus { on: on != 0, lock, strike });
        Ok(TF_OK)
    })
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfBlast {
    pub slot: u32,
    pub at: [f32; 3],
    pub radius: f32,
}

/// Where the player's shots went off since the last call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_take_blasts(out: *mut TfBlast, cap: u32) -> i32 {
    with(|s| {
        let blocks: Vec<TfBlast> = s.take_blasts().iter().take(cap as usize).map(blast).collect();
        unsafe { put_all(out, cap, &blocks) }
    })
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfLoad {
    /// What he has in his hands; meaningless while `held` is 0.
    pub id: u32,
    /// 0 nothing, 1 held, but his hands' place is not known yet, 2 held at `grip`.
    pub held: u32,
    /// Seen from his feet and heading, column by column.
    pub grip: [f32; 16],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfReleased {
    pub id: u32,
    pub thrown: u32,
}

/// What he takes at the next grab press, until the next call. `kind`: 0 nothing, 1 a block, 2 a pole, 3 something small.
/// `half`: half its greatest length.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_set_offer(kind: u32, id: u32, at: *const f32, half: f32) -> i32 {
    with(|s| {
        use tf_bevy::host::Kind;
        let kind = match kind {
            0 => None,
            1 => Some(Kind::Block),
            2 => Some(Kind::Pole),
            3 => Some(Kind::Small),
            _ => return fail(TF_BAD_ARGUMENT, "no such kind of thing to pick up"),
        };
        finite(&[half])?;
        let at = unsafe { maybe(at)? };
        s.set_offer(kind.zip(at).map(|(kind, at)| tf_bevy::host::Offer { id, kind, at, half }));
        Ok(TF_OK)
    })
}

/// What he has in his hands.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_load_held(out: *mut TfLoad) -> i32 {
    with(|s| {
        let l = s.load();
        let grip = l.and_then(|l| l.1);
        unsafe { put(out, TfLoad { id: l.map_or(0, |l| l.0), held: l.map_or(0, |_| 1 + u32::from(grip.is_some())), grip: grip.unwrap_or_default().to_cols_array() })? };
        Ok(TF_OK)
    })
}

/// What he let go of since the last call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_take_released(out: *mut TfReleased, cap: u32) -> i32 {
    with(|s| {
        let blocks: Vec<TfReleased> = s.take_released().iter().take(cap as usize).map(|r| TfReleased { id: r.0, thrown: u32::from(r.1) }).collect();
        unsafe { put_all(out, cap, &blocks) }
    })
}

/// What he held is no longer there.
#[unsafe(no_mangle)]
pub extern "C" fn tf_lose_load() -> i32 {
    with(|s| {
        s.lose_load();
        Ok(TF_OK)
    })
}

/// How loud everything is, 0 to 1. At 0 nothing new begins. May be called from any thread, with or without a session.
#[unsafe(no_mangle)]
pub extern "C" fn tf_set_volume(volume: f32) -> i32 {
    if !volume.is_finite() {
        return TF_BAD_ARGUMENT;
    }
    tf_bevy::audio::set_volume(volume);
    TF_OK
}

/// What was asked to be heard so far, as JSON with its NUL; answers its length, copies what fits.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_sounds(out: *mut u8, cap: u32) -> i32 {
    with(|s| {
        let mut text = s.sounds().to_string().into_bytes();
        text.push(0);
        if !out.is_null() && text.len() <= cap as usize {
            unsafe { std::ptr::copy_nonoverlapping(text.as_ptr(), out, text.len()) };
        }
        Ok(text.len() as i32)
    })
}

/// Gives the player health back, up to the full.
#[unsafe(no_mangle)]
pub extern "C" fn tf_heal(amount: f32) -> i32 {
    with(|s| {
        finite(&[amount])?;
        s.heal(amount);
        Ok(TF_OK)
    })
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TfShot {
    pub slot: u32,
    pub muzzle: [f32; 3],
    pub direction: [f32; 3],
    pub weapon: [u8; 48],
}

fn shot(h: &tf_bevy::host::Fired) -> TfShot {
    TfShot { slot: u32::from(h.slot), muzzle: h.muzzle.to_array(), direction: h.direction.to_array(), weapon: name(&h.weapon) }
}
fn blast(b: &tf_bevy::host::Blast) -> TfBlast {
    TfBlast { slot: u32::from(b.slot), at: b.at.to_array(), radius: b.radius }
}
fn hit(h: &tf_bevy::host::Hit) -> TfHit {
    TfHit {
        target: h.target,
        kind: match h.kind {
            HitKind::Melee => 0,
            HitKind::Area => 1,
            HitKind::Shot => 2,
        },
        damage: h.damage,
        point: h.point.to_array(),
        from: h.from.to_array(),
        impact: name(&h.impact),
    }
}

/// The player's own shots since the last call. More than `cap`: the oldest ones, the rest is dropped.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_take_shots(out: *mut TfShot, cap: u32) -> i32 {
    with(|s| {
        let blocks: Vec<TfShot> = s
            .take_shots()
            .iter()
            .take(cap as usize)
            .map(shot)
            .collect();
        unsafe { put_all(out, cap, &blocks) }
    })
}

/// An AI Transformer with the original's fighting script; answers its index.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_spawn_ai(character: *const u8, x: f32, y: f32, z: f32) -> i32 {
    with(|s| {
        finite(&[x, y, z])?;
        let Some(n) = (unsafe { text(character) })? else { return fail(TF_BAD_ARGUMENT, "no name") };
        s.spawn_ai(&n, Vec3::new(x, y, z)).map(|i| i as i32).map_err(|e| Fail(TF_NOT_FOUND, e.to_string()))
    })
}

/// Takes an AI Transformer out of the world; a later one may get its index.
#[unsafe(no_mangle)]
pub extern "C" fn tf_remove_ai(index: u32) -> i32 {
    with(|s| if s.remove_ai(index as usize) { Ok(TF_OK) } else { fail(TF_NOT_FOUND, format!("no AI actor {index}")) })
}

/// An answer of the session's about one AI Transformer.
fn told<T>(r: anyhow::Result<T>) -> Result<T, Fail> {
    r.map_err(|e| Fail(TF_NOT_FOUND, e.to_string()))
}

/// On the player's side (1) or on the other (0, as in the original).
#[unsafe(no_mangle)]
pub extern "C" fn tf_ai_side(index: u32, ally: u32) -> i32 {
    with(|s| told(s.set_ai_side(index as usize, ally != 0)).map(|()| TF_OK))
}

/// Whom it fights: `TF_FOE_`, and for an AI Transformer or a host target its index or id.
#[unsafe(no_mangle)]
pub extern "C" fn tf_ai_set_foe(index: u32, foe: u32, id: u32) -> i32 {
    with(|s| {
        let choice = match foe {
            0 => Choice::Nearest,
            1 => Choice::Host(Foe::Nobody),
            2 => Choice::Host(Foe::Player),
            3 => Choice::Host(Foe::Ai(id as usize)),
            4 => Choice::Host(Foe::Host(id)),
            _ => return fail(TF_BAD_ARGUMENT, format!("no foe {foe}")),
        };
        told(s.set_ai_foe(index as usize, choice)).map(|()| TF_OK)
    })
}

/// Whom it fights now: answers `TF_FOE_` (never `TF_FOE_NEAREST`), and the index or id in `id` if that is not null.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_ai_foe(index: u32, id: *mut u32) -> i32 {
    with(|s| {
        let (foe, which) = match told(s.ai_foe(index as usize))? {
            Foe::Nobody => (1, 0),
            Foe::Player => (2, 0),
            Foe::Ai(i) => (3, i as u32),
            Foe::Host(id) => (4, id),
        };
        if !id.is_null() { unsafe { put(id, which) }? }
        Ok(foe)
    })
}

/// What it does until the next order: `TF_ORDER_`. `to` only for `TF_ORDER_GO`; `near`: how close it comes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_ai_order(index: u32, order: u32, to: *const f32, near: f32) -> i32 {
    with(|s| {
        finite(&[near])?;
        let near = near.max(0.0);
        let order = match (order, unsafe { maybe(to) }?) {
            (0, _) => Order::Fight,
            (1, _) => Order::Wait,
            (2, Some(to)) => Order::Go { to, near },
            (2, None) => return fail(TF_BAD_ARGUMENT, "go where"),
            (3, _) => Order::Follow { near },
            (n, _) => return fail(TF_BAD_ARGUMENT, format!("no order {n}")),
        };
        told(s.order_ai(index as usize, order)).map(|()| TF_OK)
    })
}

/// The form it takes as soon as it can: 0 as it likes, 1 robot, 2 vehicle.
#[unsafe(no_mangle)]
pub extern "C" fn tf_ai_form(index: u32, form: u32) -> i32 {
    with(|s| {
        let form = match form {
            0 => Form::Free,
            1 => Form::Robot,
            2 => Form::Vehicle,
            _ => return fail(TF_BAD_ARGUMENT, format!("no form {form}")),
        };
        told(s.set_ai_form(index as usize, form)).map(|()| TF_OK)
    })
}

/// `tf_damage_player` for an AI Transformer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_ai_damage(index: u32, impact: *const u8, x: f32, y: f32, z: f32) -> i32 {
    with(|s| {
        finite(&[x, y, z])?;
        let Some(n) = (unsafe { text(impact) })? else { return fail(TF_BAD_ARGUMENT, "no impact name") };
        told(s.damage_ai(index as usize, &n, Vec3::new(x, y, z))).map(|()| TF_OK)
    })
}

/// `tf_heal` for an AI Transformer.
#[unsafe(no_mangle)]
pub extern "C" fn tf_ai_heal(index: u32, amount: f32) -> i32 {
    with(|s| {
        finite(&[amount])?;
        told(s.heal_ai(index as usize, amount)).map(|()| TF_OK)
    })
}

/// `tf_teleport` for an AI Transformer.
#[unsafe(no_mangle)]
pub extern "C" fn tf_ai_teleport(index: u32, x: f32, y: f32, z: f32, heading: f32) -> i32 {
    with(|s| {
        finite(&[x, y, z, heading])?;
        told(s.teleport_ai(index as usize, Vec3::new(x, y, z), heading)).map(|()| TF_OK)
    })
}

/// `tf_carry_vehicle` for an AI Transformer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_ai_carry_vehicle(index: u32, position: *const f32, rotation: *const f32, velocity: *const f32) -> i32 {
    with(|s| {
        let (p, r, v) = unsafe { place(position, rotation, velocity) }?;
        if told(s.carry_ai(index as usize, p, r, v))? { Ok(TF_OK) } else { fail(TF_BAD_ARGUMENT, "it is not in its vehicle form") }
    })
}

/// Copies the oldest of `all` that fit and the index each is from; the rest is dropped.
unsafe fn from_ai<T, B: Copy>(all: Vec<(usize, T)>, block: impl Fn(&T) -> B, by: *mut u32, out: *mut B, cap: u32) -> Answer {
    let (who, blocks): (Vec<u32>, Vec<B>) = all.iter().take(cap as usize).map(|(i, t)| (*i as u32, block(t))).unzip();
    unsafe { put_all(by, cap, &who) }?;
    unsafe { put_all(out, cap, &blocks) }
}

/// What the AI Transformers did to the host's targets since the last call; `by`: the index of the one it was.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_take_ai_hits(by: *mut u32, out: *mut TfHit, cap: u32) -> i32 {
    with(|s| unsafe { from_ai(s.take_ai_hits(), hit, by, out, cap) })
}

/// Their shots.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_take_ai_shots(by: *mut u32, out: *mut TfShot, cap: u32) -> i32 {
    with(|s| unsafe { from_ai(s.take_ai_shots(), shot, by, out, cap) })
}

/// Where those went off.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_take_ai_blasts(by: *mut u32, out: *mut TfBlast, cap: u32) -> i32 {
    with(|s| unsafe { from_ai(s.take_ai_blasts(), blast, by, out, cap) })
}

/// The state block of an AI Transformer; `locked`: the host target it fights.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_ai_state(index: u32, out: *mut TfState) -> i32 {
    with(|s| {
        let Some(t) = s.ai_state(index as usize) else { return fail(TF_NOT_FOUND, format!("no AI actor {index}")) };
        unsafe { put(out, state_block(&t)) }.map(|()| TF_OK)
    })
}

/// A throwable object: `block`, `pole`, `small` or one of the original's names.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_spawn_prop(prop: *const u8, x: f32, y: f32, z: f32) -> i32 {
    with(|s| {
        finite(&[x, y, z])?;
        let Some(n) = (unsafe { text(prop) })? else { return fail(TF_BAD_ARGUMENT, "no name") };
        s.spawn_prop(&n, Vec3::new(x, y, z));
        Ok(TF_OK)
    })
}

/// One host frame of `dt` seconds; answers the simulation ticks it ran.
#[unsafe(no_mangle)]
pub extern "C" fn tf_advance(dt: f32) -> i32 {
    with(|s| {
        finite(&[dt])?;
        let ticks = s.advance(dt);
        match s.error() {
            Some(e) => fail(TF_LOAD_FAILED, e),
            None => Ok(ticks as i32),
        }
    })
}

fn state_block(t: &tf_bevy::session::State) -> TfState {
let body = match t.body {
        Body::Robot => 0,
        Body::Transforming => 1,
        Body::Car => 2,
        Body::Helicopter => 3,
        Body::Jet => 4,
    };
    let flags = u32::from(t.dead) | u32::from(t.holding) << 1 | u32::from(t.aim.is_some()) << 2 | u32::from(t.locked.is_some()) << 3;
    TfState {
        body,
        native_state: t.native_state.into(),
        flags,
        weapon_slot: t.weapon_slot.into(),
        position: t.position.to_array(),
        centre: t.centre.to_array(),
        rotation: t.rotation.to_array(),
        velocity: t.velocity.to_array(),
        aim: t.aim.unwrap_or_default().to_array(),
        health: t.health,
        max_health: t.max_health,
        nitro: t.nitro,
        locked: t.locked.unwrap_or(0),
        hits_taken: t.hits_taken,
        reserved: 0,
        phase: name(&t.phase),
        character: name(&t.character),
        model: name(&t.model),
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_state(out: *mut TfState) -> i32 {
    with(|s| {
        let block = state_block(&s.state());
        unsafe { put(out, block) }.map(|()| TF_OK)
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_camera(out: *mut TfCamera) -> i32 {
    with(|s| {
        let c = s.camera();
        let block = TfCamera { position: c.transform.translation.to_array(), rotation: c.transform.rotation.to_array(), fov: c.fov };
        unsafe { put(out, block) }.map(|()| TF_OK)
    })
}

/// The player's hits on the host's targets, oldest first; the ones that do not fit stay for the next call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_take_hits(out: *mut TfHit, cap: u32) -> i32 {
    guard(|slot| {
        let Some(s) = slot.session.as_mut() else { return fail(TF_NOT_OPEN, "no session is open on this thread") };
        slot.hits.append(&mut s.take_hits());
        let n = slot.hits.len().min(cap as usize);
        let blocks: Vec<TfHit> = slot.hits[..n].iter().map(hit).collect();
        let n = unsafe { put_all(out, cap, &blocks) }?;
        slot.hits.drain(..n as usize);
        Ok(n)
    })
}

/// Captures this frame's draws and gives their number and the number of matrices they use.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_draw_counts(draws: *mut u32, matrices: *mut u32) -> i32 {
    guard(|slot| {
        let Some(s) = slot.session.as_mut() else { return fail(TF_NOT_OPEN, "no session is open on this thread") };
        slot.draws = s.draws();
        unsafe {
            put(draws, slot.draws.len() as u32)?;
            put(matrices, slot.draws.iter().map(|d| d.matrices.len() as u32).sum())?;
        }
        Ok(TF_OK)
    })
}

/// The draws captured by `tf_draw_counts` and their column-major matrices.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_draws(out: *mut TfDraw, cap: u32, matrices: *mut [f32; 16], matrix_cap: u32) -> i32 {
    guard(|slot| {
        let mut all: Vec<[f32; 16]> = Vec::new();
        let mut blocks = Vec::with_capacity(slot.draws.len());
        for d in &slot.draws {
            let p = &d.material.params;
            let v = |v: Vec4| v.to_array();
            let (l, c) = (p.light_dir, p.light_color);
            let (blend, cutoff) = match d.material.blend {
                Blend::Opaque => (0, 0.0),
                Blend::Mask(c) => (1, c),
                Blend::Alpha => (2, 0.0),
                Blend::Add => (3, 0.0),
                Blend::Multiply => (4, 0.0),
                Blend::Subtract => (5, 0.0),
            };
            blocks.push(TfDraw {
                id: d.id,
                mesh: d.mesh,
                mesh_revision: d.mesh_revision,
                first_matrix: all.len() as u32,
                matrix_count: d.matrices.len() as u32,
                flags: d.skinned.into(),
                blend,
                cutoff,
                cull: d.material.cull.into(),
                textures: d.material.textures,
                owner: match d.owner {
                    Owner::Shared => 0,
                    Owner::Player => 1,
                    Owner::Ai(i) => 2 + i as u32,
                },
                params: [
                    v(p.flags), v(p.flags2), v(p.layer0_diffuse), v(p.layer1_diffuse), v(p.opacities), v(p.specular_params), v(p.envmap_params), v(p.surface),
                    v(p.specular_color), v(p.ambient), v(p.glow), v(p.scene_ambient), v(l[0]), v(l[1]), v(l[2]), v(c[0]), v(c[1]), v(c[2]),
                ],
            });
            all.extend(d.matrices.iter().map(Mat4::to_cols_array));
        }
        if all.len() > matrix_cap as usize {
            return fail(TF_TOO_SMALL, format!("{} matrices do not fit {matrix_cap}", all.len()));
        }
        let n = unsafe { put_all(out, cap, &blocks) }?;
        unsafe { put_all(matrices, matrix_cap, &all) }?;
        Ok(n)
    })
}

fn vertices(mesh: &Mesh) -> Vec<TfVertex> {
    use VertexAttributeValues as V;
    let two = |a| match mesh.attribute(a) { Some(V::Float32x2(v)) => Some(v.as_slice()), _ => None };
    let three = |a| match mesh.attribute(a) { Some(V::Float32x3(v)) => Some(v.as_slice()), _ => None };
    let four = |a| match mesh.attribute(a) { Some(V::Float32x4(v)) => Some(v.as_slice()), _ => None };
    let position = three(Mesh::ATTRIBUTE_POSITION).unwrap_or(&[]);
    let normal = three(Mesh::ATTRIBUTE_NORMAL);
    let tangent = four(Mesh::ATTRIBUTE_TANGENT);
    let uv = two(Mesh::ATTRIBUTE_UV_0);
    let color = four(Mesh::ATTRIBUTE_COLOR);
    let weights = four(Mesh::ATTRIBUTE_JOINT_WEIGHT);
    let joints = match mesh.attribute(Mesh::ATTRIBUTE_JOINT_INDEX) { Some(V::Uint16x4(v)) => Some(v), _ => None };
    (0..position.len())
        .map(|i| TfVertex {
            position: position[i],
            normal: normal.and_then(|v| v.get(i)).copied().unwrap_or_default(),
            tangent: tangent.and_then(|v| v.get(i)).copied().unwrap_or_default(),
            uv: uv.and_then(|v| v.get(i)).copied().unwrap_or_default(),
            color: color.and_then(|v| v.get(i)).copied().unwrap_or([0.5; 4]),
            joints: joints.and_then(|v| v.get(i)).copied().unwrap_or_default(),
            weights: weights.and_then(|v| v.get(i)).copied().unwrap_or_default(),
        })
        .collect()
}

fn indices(mesh: &Mesh) -> Vec<u32> {
    match mesh.indices() {
        Some(i) => i.iter().map(|i| i as u32).collect(),
        None => (0..mesh.count_vertices() as u32).collect(),
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_mesh_info(id: u32, out: *mut TfMesh) -> i32 {
    with(|s| {
        let Some(m) = s.mesh(id) else { return fail(TF_NOT_FOUND, format!("no mesh {id}")) };
        let info = TfMesh { vertex_count: m.count_vertices() as u32, index_count: m.indices().map_or(m.count_vertices(), |i| i.len()) as u32 };
        unsafe { put(out, info) }.map(|()| TF_OK)
    })
}

/// A triangle list; front faces are counter-clockwise.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_mesh(id: u32, out: *mut TfVertex, vertex_cap: u32, index: *mut u32, index_cap: u32) -> i32 {
    with(|s| {
        let Some(m) = s.mesh(id) else { return fail(TF_NOT_FOUND, format!("no mesh {id}")) };
        let i = indices(m);
        if i.len() > index_cap as usize {
            return fail(TF_TOO_SMALL, format!("{} indices do not fit {index_cap}", i.len()));
        }
        unsafe {
            put_all(out, vertex_cap, &vertices(m))?;
            put_all(index, index_cap, &i)?;
        }
        Ok(TF_OK)
    })
}

fn address(image: &Image) -> [u32; 2] {
    use bevy::image::{ImageAddressMode as A, ImageSampler};
    match &image.sampler {
        ImageSampler::Descriptor(d) => [d.address_mode_u, d.address_mode_v].map(|m| match m {
            A::Repeat => 0,
            A::MirrorRepeat => 2,
            _ => 1,
        }),
        ImageSampler::Default => [1, 1],
    }
}

fn dxgi(image: &Image) -> u32 {
    use bevy::render::render_resource::TextureFormat as F;
    match image.texture_descriptor.format {
        F::Rgba8Unorm => 28,
        F::Rgba8UnormSrgb => 29,
        F::Bc1RgbaUnorm => 71,
        F::Bc1RgbaUnormSrgb => 72,
        F::Bc2RgbaUnorm => 74,
        F::Bc2RgbaUnormSrgb => 75,
        F::Bc3RgbaUnorm => 77,
        F::Bc3RgbaUnormSrgb => 78,
        F::Bgra8Unorm => 87,
        F::Bgra8UnormSrgb => 91,
        _ => 0,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_texture_info(id: u32, out: *mut TfTexture) -> i32 {
    with(|s| {
        let Some(i) = s.texture(id) else { return fail(TF_NOT_FOUND, format!("no texture {id}")) };
        let d = &i.texture_descriptor;
        let [address_u, address_v] = address(i);
        let info = TfTexture {
            width: d.size.width,
            height: d.size.height,
            layers: d.size.depth_or_array_layers,
            mips: d.mip_level_count,
            dxgi_format: dxgi(i),
            byte_count: i.data.as_ref().map_or(0, Vec::len) as u32,
            address_u,
            address_v,
        };
        unsafe { put(out, info) }.map(|()| TF_OK)
    })
}

/// The texture's bytes: every layer with its mip chain, largest first, rows tightly packed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_texture(id: u32, out: *mut u8, cap: u32) -> i32 {
    with(|s| {
        let Some(i) = s.texture(id) else { return fail(TF_NOT_FOUND, format!("no texture {id}")) };
        unsafe { put_all(out, cap, i.data.as_deref().unwrap_or(&[])) }
    })
}

/// The player's skeleton as drawn; answers the bone count (`cap` 0: only the count).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn tf_bones(out: *mut TfBone, cap: u32) -> i32 {
    with(|s| {
        let bones: Vec<TfBone> = s
            .bones()
            .into_iter()
            .map(|(n, parent, m)| TfBone { parent: parent.map_or(-1, |p| p as i32), matrix: m.to_cols_array_2d(), name: name(&n) })
            .collect();
        if cap == 0 {
            return Ok(bones.len() as i32);
        }
        unsafe { put_all(out, cap, &bones) }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calls_without_a_session_answer_an_error() {
        let mut c = std::mem::MaybeUninit::<TfContract>::zeroed();
        assert_eq!(unsafe { tf_contract(c.as_mut_ptr()) }, TF_OK);
        let c = unsafe { c.assume_init() };
        assert_eq!((c.magic, c.draw_size), (TF_MAGIC, 352));
        assert_eq!(unsafe { tf_contract(std::ptr::null_mut()) }, TF_BAD_ARGUMENT);
        assert_eq!(tf_advance(0.03), TF_NOT_OPEN);
        let mut text = [0u8; 64];
        assert!(unsafe { tf_error(text.as_mut_ptr(), 64) } > 0);
        assert_eq!(tf_close(), TF_OK);
    }

    #[test]
    fn a_crash_is_caught_and_locks_the_session_until_close() {
        assert_eq!(guard(|_| panic!("boom")), TF_FAULTED);
        assert_eq!(tf_advance(0.03), TF_FAULTED);
        let mut text = [0u8; 64];
        let n = unsafe { tf_error(text.as_mut_ptr(), 64) } as usize;
        assert_eq!(&text[..n], b"crashed: boom");
        assert_eq!(tf_close(), TF_OK);
        assert_eq!(tf_advance(0.03), TF_NOT_OPEN);
    }

    #[test]
    fn names_are_cut_at_a_character_and_end_in_zero() {
        assert_eq!(name::<4>("abcdef"), *b"abc\0");
        assert_eq!(name::<4>("ab\u{e9}"), *b"ab\0\0");
    }
}
