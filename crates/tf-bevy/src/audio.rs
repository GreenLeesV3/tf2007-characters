//! Lab sound playback (private audio.md, character-sounds.md): the Audio_ng.cfg bank resolved by
//! tf_core::audio, the install's 16-bit PCM WAVs decoded by tf_formats::wav into a custom Bevy audio
//! source. Requests come from clip PLAYSFX events, the GENERAL FLOORIMPACT / WALLIMPACT handlers and
//! the actor (class table, SETSOUND slots, specials, hit sounds). Autotests play muted unless
//! TF_AUDIO=1 (the decode and sink path still runs).
//!
//! Listener (0x511bf0): the camera's orientation at 5 units (LISTENEROFFSET) from the player's feet
//! toward the camera; the far cull and the linear roll-off measure from it. DirectSound only pans
//! (head-relative 3D buffers, roll-off factor 0, no Doppler): one-shots take their pan at the start
//! and keep it, loops update it on every refresh. The pan law itself is [INFERRED] (azimuth in the
//! listener's horizontal plane, the far channel attenuated by cos(|sin az| pi / 2)); TF_AUDIO_PAN=0
//! plays centred.
use super::{actor::Control, character::{Preview, Source}, LabCamera, Library};
use bevy::audio::{AddAudioSource, AudioSinkPlayback, ChannelCount, Decodable, PlaybackMode, PlaybackSettings, SampleRate, Volume};
use bevy::prelude::*;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;

/// LISTENEROFFSET default ([0x6bed30]).
pub const LISTENER_OFFSET: f32 = 5.0;

/// The host's volume, 0 to 1, for everything that sounds. While it is 0 nothing new begins that would be heard later.
static MASTER: AtomicU32 = AtomicU32::new(0x3f80_0000);

pub fn set_volume(volume: f32) {
    MASTER.store(volume.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
}
pub fn volume() -> f32 {
    f32::from_bits(MASTER.load(Ordering::Relaxed))
}

/// Per-voice stereo gains (left, right), shared with the playing decoder.
#[derive(Debug, Default)]
pub struct PanGains {
    l: AtomicU32,
    r: AtomicU32,
}

impl PanGains {
    fn new((l, r): (f32, f32)) -> Arc<Self> {
        Arc::new(Self { l: AtomicU32::new(l.to_bits()), r: AtomicU32::new(r.to_bits()) })
    }
    fn set(&self, (l, r): (f32, f32)) {
        self.l.store(l.to_bits(), Ordering::Relaxed);
        self.r.store(r.to_bits(), Ordering::Relaxed);
    }
    fn get(&self) -> (f32, f32) {
        (f32::from_bits(self.l.load(Ordering::Relaxed)), f32::from_bits(self.r.load(Ordering::Relaxed)))
    }
}

/// Decoded PCM (interleaved, -1..1) for one voice; mono and stereo files go out as stereo with the
/// voice's pan gains.
#[derive(Asset, TypePath, Clone)]
pub struct Pcm {
    data: Arc<[f32]>,
    channels: u16,
    rate: u32,
    pan: Option<Arc<PanGains>>,
}

pub struct PcmDecoder {
    data: Arc<[f32]>,
    pos: usize,
    src_channels: u16,
    out_index: u16,
    channels: ChannelCount,
    rate: SampleRate,
    pan: Option<Arc<PanGains>>,
    /// The host's volume as heard: it follows the wanted one within a few milliseconds, so that nothing clicks.
    master: f32,
}

/// Output tap (AUD-5): samples the audio device's mixer pulled from every voice (muted sinks are still pulled, at
/// volume 0) and the peak |sample| before the sink volume, so a sweep can show that real, non-silent PCM reaches the
/// output stream without recording system audio.
pub static OUTPUT_PULLED: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
pub static OUTPUT_PEAK: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// (samples pulled, peak |sample|) so far.
pub fn output_tap() -> (u64, f32) {
    use std::sync::atomic::Ordering::Relaxed;
    (OUTPUT_PULLED.load(Relaxed), f32::from_bits(OUTPUT_PEAK.load(Relaxed)))
}

impl Iterator for PcmDecoder {
    type Item = bevy::audio::Sample;
    fn next(&mut self) -> Option<Self::Item> {
        self.master += (volume() - self.master) * 0.002;
        let v = self.next_sample().map(|x| x * self.master);
        if let Some(x) = v {
            use std::sync::atomic::Ordering::Relaxed;
            OUTPUT_PULLED.fetch_add(1, Relaxed);
            // |x| as f32 bits orders like the value for non-negative floats.
            OUTPUT_PEAK.fetch_max(x.abs().to_bits(), Relaxed);
        }
        v
    }
}

impl PcmDecoder {
    fn next_sample(&mut self) -> Option<bevy::audio::Sample> {
        match (&self.pan, self.src_channels) {
            (Some(g), 1) => {
                let s = *self.data.get(self.pos)?;
                let (l, r) = g.get();
                let v = if self.out_index == 0 { s * l } else { s * r };
                self.out_index ^= 1;
                if self.out_index == 0 {
                    self.pos += 1;
                }
                Some(v)
            }
            (Some(g), 2) => {
                let s = *self.data.get(self.pos)?;
                let (l, r) = g.get();
                let v = if self.pos % 2 == 0 { s * l } else { s * r };
                self.pos += 1;
                Some(v)
            }
            _ => {
                let v = self.data.get(self.pos).copied();
                self.pos += 1;
                v
            }
        }
    }
}

impl bevy::audio::Source for PcmDecoder {
    fn current_span_len(&self) -> Option<usize> {
        let left = self.data.len().saturating_sub(self.pos);
        Some(if self.pan.is_some() && self.src_channels == 1 { (left * 2).saturating_sub(usize::from(self.out_index)) } else { left })
    }
    fn channels(&self) -> ChannelCount {
        self.channels
    }
    fn sample_rate(&self) -> SampleRate {
        self.rate
    }
    fn total_duration(&self) -> Option<std::time::Duration> {
        let frames = self.data.len() as f64 / f64::from(self.src_channels.max(1));
        Some(std::time::Duration::from_secs_f64(frames / f64::from(self.rate.get())))
    }
}

impl Decodable for Pcm {
    type Decoder = PcmDecoder;
    fn decoder(&self) -> Self::Decoder {
        let src = self.channels.max(1);
        let out = if self.pan.is_some() && src == 1 { 2 } else { src };
        PcmDecoder {
            data: self.data.clone(),
            pos: 0,
            src_channels: src,
            out_index: 0,
            channels: ChannelCount::new(out).unwrap(),
            rate: SampleRate::new(self.rate.max(1)).unwrap(),
            pan: self.pan.clone(),
            master: volume(),
        }
    }
}

/// A playing one-shot voice (0-31 of 0x54f4c0); despawned when it ends, which frees the voice.
#[derive(Component)]
pub struct OneShotVoice;

pub fn plugin(app: &mut App) {
    app.add_audio_source::<Pcm>();
}

#[derive(Debug, Clone, Default)]
pub struct SoundStats {
    pub requested: u32,
    pub resolved: u32,
    pub culled: u32,
    pub played: u32,
    pub loops_not_started: u32,
    pub loops_started: u32,
    pub loops_stopped: u32,
    /// Requests dropped because every voice of their range was busy (0x54f4c0 returns -1; no stealing).
    pub one_shots_full: u32,
    pub loops_full: u32,
    pub unknown: BTreeSet<String>,
    pub by_name: BTreeMap<String, u32>,
    pub load_errors: BTreeSet<String>,
    /// Booster events refreshed (Afterburner keyed emitters).
    pub boosters: u32,
    /// FLOORIMPACT footsteps played / dropped (ray miss or hit 1.0+ from the POI).
    pub footsteps: u32,
    pub footstep_drops: u32,
    /// WALLIMPACT climb sounds played / held by the every-other-frame limiter / no wall ray hit.
    pub climb_sounds: u32,
    pub climb_limited: u32,
    pub climb_no_wall: u32,
    pub poi_missing: u32,
}

/// One loop voice: its entity, last refresh time, base gain, fade level (mB), start rate (its
/// sign freezes the pitch), the file's own rate and its pan gains.
pub struct Voice {
    entity: Entity,
    refreshed: f32,
    gain: f32,
    fade_mb: f32,
    rate: i32,
    file_rate: u32,
    pan: Arc<PanGains>,
}

/// A loop request for this tick (re-requested every frame while wanted).
#[derive(Debug, Clone, PartialEq)]
pub struct LoopRequest {
    pub name: String,
    /// Stable emitter id (the native position pointer: actor, vehicle body).
    pub emitter: String,
    pub position: Vec3,
    pub volume_scale: f32,
    pub pitch_scale: f32,
    /// SFX enum value instead of a sample name (vehicle slots).
    pub sfx: Option<u8>,
}

#[derive(Resource, Default)]
pub struct Sound {
    bank: Option<tf_core::audio::Bank>,
    /// SFX enum (name table + sample rows read from the verified executable by content).
    sfx: Option<(Vec<String>, Vec<Option<String>>)>,
    lcg: tf_core::audio::Lcg,
    /// Decoded files: (samples, channels, file rate).
    cache: HashMap<String, Option<(Arc<[f32]>, u16, u32)>>,
    pub enabled: bool,
    /// Live loop voices keyed by (sample, emitter) and voices fading out after their timeout.
    voices: HashMap<(String, String), Voice>,
    fading: Vec<Voice>,
    /// The player's listener (position, camera rotation), shared by the AI actors' pipelines.
    listener: Option<(Vec3, Quat)>,
    /// Frame counter (the player's updates) and the climb sound stamp 0x70f688.
    frame: u32,
    climb_stamp: Option<u32>,
    pub stats: SoundStats,
    pub error: Option<String>,
}

impl Sound {
    pub fn new(enabled: bool) -> Self {
        Self { enabled, ..Self::default() }
    }

    pub fn dump(&self) -> serde_json::Value {
        let s = &self.stats;
        // Sorted: the voice map's iteration order is not stable between runs.
        let mut live = self.voices.keys().map(|(n, e)| format!("{n} @ {e}")).collect::<Vec<_>>();
        live.sort();
        serde_json::json!({
            "enabled": self.enabled, "samples": self.bank.as_ref().map(|b| b.samples.len()),
            "requested": s.requested, "resolved": s.resolved, "culled": s.culled, "played": s.played,
            "loops_not_started": s.loops_not_started, "loops_started": s.loops_started, "loops_stopped": s.loops_stopped, "one_shots_full": s.one_shots_full, "loops_full": s.loops_full, "loops_live": live, "loops_fading": self.fading.len(), "unknown": s.unknown, "by_name": s.by_name,
            "load_errors": s.load_errors, "error": self.error,
            "footsteps": s.footsteps, "footstep_drops": s.footstep_drops, "climb_sounds": s.climb_sounds, "climb_limited": s.climb_limited, "climb_no_wall": s.climb_no_wall, "poi_missing": s.poi_missing,
            "listener": self.listener.map(|(p, _)| p.to_array()),
            "output": output_tap_json(),
            "scope": "Audio_ng.cfg bank + 0x5bd930 resolution, linear roll-off + dB table, frequency formula (TF_AUDIO_RATE_QUIRK=0 disables the 22 kHz truncation), refresh/timeout/fade loop voices, offset listener, pan law INFERRED",
        })
    }
}

/// Stereo gains for an emitter in listener space [INFERRED law]: x = right, z = forward; the channel
/// away from the source is attenuated by cos(|sin az| pi / 2), the near one stays at 1.
fn pan_gains(position: Vec3, listener: Vec3, rotation: Quat, on: bool) -> (f32, f32) {
    if !on {
        return (1.0, 1.0);
    }
    let d = position - listener;
    let x = d.dot(rotation * Vec3::X);
    let z = d.dot(rotation * Vec3::NEG_Z);
    let h = (x * x + z * z).sqrt();
    if h < 1e-4 {
        return (1.0, 1.0);
    }
    let s = x / h;
    let far = (s.abs() * std::f32::consts::FRAC_PI_2).cos();
    if s > 0.0 { (far, 1.0) } else { (1.0, far) }
}

#[allow(clippy::too_many_arguments)]
pub fn update(
    mut commands: Commands,
    mut sound: ResMut<Sound>,
    source: Res<Source>,
    lib: Res<Library>,
    preview: Res<Preview>,
    attachments: Res<super::attachments::Attachments>,
    mut control: ResMut<Control>,
    cameras: Query<&Transform, With<LabCamera>>,
    mut pcms: ResMut<Assets<Pcm>>,
    mut sinks: Query<&mut bevy::audio::AudioSink>,
    one_shot_voices: Query<(), With<OneShotVoice>>,
    time: Res<Time>,
) {
    if sound.bank.is_none() && sound.error.is_none() {
        match source.0.read(r"audio\Audio_ng.cfg") {
            Ok(b) => sound.bank = Some(tf_core::audio::Bank::new(&tf_formats::audio_cfg::parse(&String::from_utf8_lossy(&b)))),
            Err(e) => sound.error = Some(format!("{e:#}")),
        }
        match source.0.enum_names("SFX_EXPLOSION1", "SFX_EXPLOSION2", 217).and_then(|n| source.0.sfx_samples(217).map(|s| (n, s))) {
            Ok(t) => sound.sfx = Some(t),
            Err(e) => sound.error = Some(format!("SFX enum: {e:#}")),
        }
    }
    // Listener 0x511bf0 from the player's update (the AI actors' pipelines reuse it).
    let scale = control.scale_factor().max(1e-6);
    if !control.ai {
        sound.frame = sound.frame.wrapping_add(1);
        let (camera, rotation) = cameras.single().map_or((Vec3::ZERO, Quat::IDENTITY), |c| (c.translation / scale, c.rotation));
        let position = if control.enabled && LISTENER_OFFSET != 0.0 {
            control.position + (camera - control.position).normalize_or_zero() * LISTENER_OFFSET
        } else {
            camera
        };
        sound.listener = Some((position, rotation));
    }
    let (listener, listener_rotation) = sound.listener.unwrap_or((Vec3::ZERO, Quat::IDENTITY));
    let pan_on = std::env::var("TF_AUDIO_PAN").map_or(true, |v| v != "0");
    // Contact hits: a pending request whose serial a victim accepted as fresh plays its fist / foot
    // row at centre 0 once and PhysobjImpact1 at each fresh centre (attacker category != 16);
    // requests wait one frame for the AI victims' late report.
    let fresh = std::mem::take(&mut control.fresh_hits);
    let category = control.victim.as_ref().map_or(0, |v| v.category);
    let mut pending = std::mem::take(&mut control.hit_sound_pending);
    pending.retain(|serial, (row, centre, age)| {
        let mut centres: Vec<Vec3> = fresh.iter().filter(|(s, _)| s == serial).map(|(_, c)| *c).collect();
        if centres.is_empty() {
            *age += 1;
            return *age <= 1;
        }
        if let Some(row) = row {
            control.sfx_index_requests.push((*row, *centre, 1.0));
            control.hit_sounds += 1;
        }
        if category != 16 {
            centres.dedup();
            control.particle_starts.extend(centres.into_iter().map(|c| super::actor::Fx::burst("PhysobjImpact1", c)));
        }
        false
    });
    control.hit_sound_pending = pending;
    // Class sounds at 0x445460 = A+0x920, the body centre (live 2026-10-19), explicit emitters for the rest.
    let at = control.body_centre();
    let mut requests: Vec<(String, Vec3, f32)> = std::mem::take(&mut control.sound_requests).into_iter().map(|n| (n, at, 1.0)).collect();
    requests.extend(std::mem::take(&mut control.sound_requests_at).into_iter().map(|(n, p)| (n, p, 1.0)));
    // SFX enum -> sample row (0x420c10; enum 0xd9 = none, absent rows silent).
    for (index, position, volume) in std::mem::take(&mut control.sfx_index_requests) {
        if let Some(name) = sound.sfx.as_ref().and_then(|(names, _)| names.get(usize::from(index)).cloned()) {
            control.sfx_requests.push((name, position, volume));
        }
    }
    for (sfx, position, volume) in std::mem::take(&mut control.sfx_requests) {
        // Enum 0xd9 (SFX_NONE) plays nothing.
        if sfx.eq_ignore_ascii_case("SFX_NONE") {
            continue;
        }
        let sample = sound.sfx.as_ref().and_then(|(names, samples)| {
            let i = names.iter().position(|n| n.eq_ignore_ascii_case(&sfx))?;
            samples.get(i).cloned().flatten()
        });
        match sample {
            Some(s) => requests.push((s, position, volume)),
            None => {
                sound.stats.unknown.insert(sfx);
            }
        }
    }
    if control.enabled {
        requests.extend(preview.sound_events.iter().map(|n| (n.clone(), control.position, 1.0)));
        // GENERAL FLOORIMPACT (0x44931e) -> walk / run, WALLIMPACT (0x449512) -> climb.
        if preview.entry_index.is_some() {
            let rotation = Quat::from_rotation_y(control.heading);
            let origin = control.position;
            let poi_world = |name: &str| -> Option<Vec3> {
                let logical = super::selected(&lib)
                    .directives
                    .iter()
                    .find(|r| r.directive.key.eq_ignore_ascii_case("DEFINEPOI") && r.directive.arguments.first().is_some_and(|v| v.eq_ignore_ascii_case(name)))
                    .and_then(|r| r.directive.arguments.get(1))?
                    .parse::<usize>()
                    .ok()?;
                preview.poi_position(logical).ok().map(|l| origin + rotation * l)
            };
            for (e, i, live) in preview.event_commands(false) {
                let c = &preview.entries[e].commands[i];
                if !live {
                    continue;
                }
                let a = &c.arguments;
                let general = if c.key.eq_ignore_ascii_case("ACTIVATEPOIONCE") { 2 } else { 3 };
                if !a.get(general).is_some_and(|g| g.eq_ignore_ascii_case("GENERAL")) {
                    continue;
                }
                let kind = a.get(general + 1).map(|k| k.to_ascii_uppercase()).unwrap_or_default();
                if kind == "BOOSTER" {
                    // Booster 0x44919c (Starscream, effect-table.md 4): the POI's world frame turned about
                    // its local Z by +90 deg (param 1, left) / -90 deg (else, right), a keyed Afterburner
                    // (row 0x24) emitter per actor and side, refreshed every live tick of the window.
                    let param = a.get(general + 2).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(0.0);
                    let logical = super::selected(&lib)
                        .directives
                        .iter()
                        .find(|r| r.directive.key.eq_ignore_ascii_case("DEFINEPOI") && r.directive.arguments.first().is_some_and(|v| a.first().is_some_and(|n| v.eq_ignore_ascii_case(n))))
                        .and_then(|r| r.directive.arguments.get(1))
                        .and_then(|v| v.parse::<usize>().ok());
                    if let Some(m) = logical.and_then(|l| preview.poi_matrix(l).ok()) {
                        let at = origin + rotation * m.transform_point3(Vec3::ZERO);
                        let axis = |k: usize| rotation * m.col(k).truncate();
                        let flip = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
                        let mut f = tf_core::shield::Frame { rows: [flip(axis(0)), flip(axis(1)), -flip(axis(2))], t: Vec3::ZERO };
                        tf_core::shield::rot_z(&mut f, if param == 1.0 { 0x4000 } else { 0xc000 });
                        let side = if param == 1.0 { 1 } else { 2 };
                        let key = ((control.actor_index as u64) << 8) | side;
                        control.particle_starts.push(super::actor::Fx::keyed("Afterburner", at, f.rows, key));
                        sound.stats.boosters += 1;
                    }
                    continue;
                }
                if kind != "FLOORIMPACT" && kind != "WALLIMPACT" {
                    continue;
                }
                let Some(poi) = a.first().and_then(|n| poi_world(n)) else {
                    sound.stats.poi_missing += 1;
                    continue;
                };
                if kind == "FLOORIMPACT" {
                    // Actor-tick extras 0x46cab4 while the slot is live: the camera shake (second
                    // number x A+0x4cc; another actor's needs FORCECAMSHAKE), independent of the ray.
                    let number = a.get(general + 3).and_then(|v| tf_core::anim_config::number(v).ok()).unwrap_or(0.0);
                    let force = a.iter().skip(general + 2).any(|v| v.eq_ignore_ascii_case("FORCECAMSHAKE"));
                    control.shake(tf_core::camera_shake::Kind::Floor { number, force });
                    // Ray 5.0 down from the POI + 1.0 up; nothing on a miss or when the hit is 1.0 or
                    // more from the POI. Walk when the walk group is primary, else run (carry / strafe
                    // walks use run). Emitter: the floor hit point.
                    match super::actors::course_ray_distance(poi + Vec3::Y, Vec3::NEG_Y, 5.0) {
                        Some(t) if (t - 1.0).abs() < 1.0 => {
                            let hit = poi + Vec3::Y * (1.0 - t);
                            // Footstep effect A+0x1ac8 = FootImpact (0x407620) at the hit (0x5dce80),
                            // then the physics thump 0x4f2b30(hit, 10, size 2.5 when the horizontal body
                            // speed 0x4379c0 > 10 else 1.0) for the props host.
                            // Scale 0.5 x A+0x508 (size factor by size class, 0x47189b) through the
                            // scaled-variant start 0x5dce80 / 0x5d6b50.
                            let class = control.victim.as_ref().map_or(0, |v| v.size_class);
                            let size = match class { 2 => 1.25, 3 => 1.5, 4 => 1.75, 5 => 2.0, _ => 1.0 };
                            control.particle_starts.push(super::actor::Fx::burst("FootImpact", hit).scaled(0.5 * size));
                            // Footprint decal 0x46cafc: the event size (SMALL 0.5, MEDIUM 1, LARGE 2, NONE 0, or a number)
                            // when > 0, at the ground hit. [The native lays it on a ray miss too, at a stale point: not
                            // reproduced; INFERRED quirk.]
                            let print = match a.get(general + 2).map(|v| v.to_ascii_uppercase()) {
                                Some(v) if v == "SMALL" => 0.5,
                                Some(v) if v == "MEDIUM" => 1.0,
                                Some(v) if v == "LARGE" => 2.0,
                                Some(v) if v == "NONE" => 0.0,
                                Some(v) => tf_core::anim_config::number(&v).unwrap_or(0.0),
                                None => 0.0,
                            };
                            if print > 0.0 {
                                control.decal_requests.push((hit, print));
                            }
                            let speed = control.mover.map_or(0.0, |m| m.body_velocity.with_y(0.0).length());
                            control.thumps.push((hit, 10.0, if speed > 10.0 { 2.5 } else { 1.0 }));
                            let base = if preview.clip_name.eq_ignore_ascii_case("walk") { tf_core::audio::class::WALK } else { tf_core::audio::class::RUN };
                            requests.push((control.class_name(base).to_string(), hit, 1.0));
                            sound.stats.footsteps += 1;
                        }
                        _ => sound.stats.footstep_drops += 1,
                    }
                } else {
                    // On the wall (A+0x62b & 1); the DOWN bit (A+0x62c & 0x100000) plays only the
                    // slide effect; ray from the POI along the actor's forward axis, 5 (10 for SIZE
                    // Large); at most one climb sound every other frame across all actors.
                    if !control.wall.on_wall {
                        continue;
                    }
                    let forward = rotation * Vec3::Z;
                    let len = if control.size_large { 10.0 } else { 5.0 };
                    let Some(t) = super::actors::course_ray_distance(poi, forward, len) else {
                        sound.stats.climb_no_wall += 1;
                        continue;
                    };
                    // Effects at the wall hit (0x407620 slots): sliding down (DOWN bit) plays only
                    // A+0x1b10 = WallClimbSlide (0x5d6ea0); otherwise A+0x1b0c = WallClimbImpact
                    // (0x5dce50), then the climb sound.
                    if control.climb.as_ref().is_some_and(|c| c.bits & tf_core::climb::bits::DOWN != 0) {
                        control.particle_starts.push(super::actor::Fx::rate("WallClimbSlide", poi + forward * t, 60.0));
                        continue;
                    }
                    // Burst frame RotZ(0x4000) then RotY(heading + 0x4000) [Observed, actor-particle-slots.md "REND-10
                    // slot leftovers"]: rows X = world up, Y = -(RotY row 0) (out of the wall), Z = RotY row 2.
                    let yaw = i32::from(control.heading_units.wrapping_add(0x8000)) + 0x4000;
                    let ry = tf_core::rotation::from_units([0, yaw, 0]);
                    let frame = [Vec3::Y, -ry.x_axis.truncate(), ry.z_axis.truncate()];
                    control.particle_starts.push(super::actor::Fx { frame: Some(frame), ..super::actor::Fx::burst("WallClimbImpact", poi + forward * t) });
                    let frame = sound.frame;
                    let stamp = *sound.climb_stamp.get_or_insert(frame.wrapping_sub(1));
                    if stamp >= frame {
                        sound.stats.climb_limited += 1;
                        continue;
                    }
                    sound.climb_stamp = Some(frame.wrapping_add(1));
                    requests.push((control.class_name(tf_core::audio::class::CLIMB).to_string(), poi + forward * t, 1.0));
                    sound.stats.climb_sounds += 1;
                }
            }
        }
        for part in attachments.parts.iter().filter(|p| p.active) {
            requests.extend(part.preview.sound_events.iter().map(|n| (n.clone(), control.position, 1.0)));
        }
    }
    let mut loop_requests = std::mem::take(&mut control.loops_wanted);
    if (control.host_drives && control.car.is_some()) || control.host_flies > 0 {
        loop_requests.retain(|r| r.emitter != "vehicle");
    }
    let silent = volume() <= 0.0;
    if silent {
        requests.clear();
        loop_requests.clear();
    }
    let now = time.elapsed_secs();
    let dt = time.delta_secs();
    let quirk = std::env::var("TF_AUDIO_RATE_QUIRK").map_or(true, |v| v != "0");
    let Sound { bank, lcg, cache, enabled, stats, voices, fading, sfx: sfx_table, .. } = &mut *sound;
    let Some(bank) = bank.as_mut() else { return };
    let load = |r: &tf_core::audio::Resolved, stats: &mut SoundStats, cache: &mut HashMap<String, Option<(Arc<[f32]>, u16, u32)>>| -> Option<(Arc<[f32]>, u16, u32)> {
        cache
            .entry(r.fname.to_ascii_lowercase())
            .or_insert_with(|| {
                let path = format!("{}.wav", r.fname);
                match source.0.read(&path).map_err(|e| format!("{e:#}")).and_then(|b| tf_formats::wav::parse(&b)) {
                    Ok(w) => {
                        let data: Arc<[f32]> = w.samples.iter().map(|s| f32::from(*s) / 32768.0).collect::<Vec<_>>().into();
                        Some((data, w.channels, w.sample_rate))
                    }
                    Err(e) => {
                        stats.load_errors.insert(format!("{path}: {e}"));
                        None
                    }
                }
            })
            .clone()
    };
    // Volume chain tail: x linear roll-off, then the dB table with 6 dB headroom.
    let gain = |r: &tf_core::audio::Resolved, position: Vec3| {
        let v = (r.volume as f32 * tf_core::audio::rolloff((position - listener).length(), r.near, r.far)) as i32;
        tf_core::audio::volume_gain(v)
    };
    // One-shots (voices 0-31): pan fixed at the start. Busy voices = the playing ones plus this call's starts.
    let mut one_shots_busy = one_shot_voices.iter().count();
    // LAB probe TF_AUDIO_VOICE_CAP=n: both ranges n voices (default the native 32 / 32).
    let cap = |native: usize| std::env::var("TF_AUDIO_VOICE_CAP").ok().and_then(|v| v.parse().ok()).unwrap_or(native);
    for (name, position, volume_scale) in requests {
        stats.requested += 1;
        let Some(id) = bank.lookup(&name) else {
            // Native: -1, silent. Counted here.
            stats.unknown.insert(name);
            continue;
        };
        let Some(r) = bank.resolve(id, Some(position), listener, volume_scale, 1.0, 1.0, lcg) else {
            stats.culled += 1;
            continue;
        };
        stats.resolved += 1;
        *stats.by_name.entry(r.name.clone()).or_default() += 1;
        if r.looping {
            // A LOOP sample only plays through an owner that refreshes it (loop voices 32-63).
            stats.loops_not_started += 1;
            continue;
        }
        if one_shots_busy >= cap(tf_core::audio::ONE_SHOT_VOICES) {
            stats.one_shots_full += 1;
            continue;
        }
        let Some((data, channels, file_rate)) = load(&r, stats, cache) else { continue };
        let pan = PanGains::new(pan_gains(position, listener, listener_rotation, pan_on));
        one_shots_busy += 1;
        commands.spawn((
            OneShotVoice,
            AudioPlayer::<Pcm>(pcms.add(Pcm { data, channels, rate: file_rate, pan: Some(pan) })),
            PlaybackSettings {
                mode: PlaybackMode::Despawn,
                volume: Volume::Linear(gain(&r, position)),
                speed: tf_core::audio::frequency(r.rate_units, file_rate, quirk) / file_rate.max(1) as f32,
                // Autotests run the full decode/sink path silently.
                muted: !*enabled,
                ..PlaybackSettings::DESPAWN
            },
            Name::new(format!("sound {}", r.name)),
        ));
        stats.played += 1;
    }
    // Loops: keyed by (sample, emitter); started or refreshed by each request (0x550060).
    for mut req in loop_requests {
        if let Some(e) = req.sfx {
            match sfx_table.as_ref().and_then(|(_, rows)| rows.get(usize::from(e)).cloned().flatten()) {
                Some(n) => req.name = n,
                None => continue,
            }
        }
        let Some(id) = bank.lookup(&req.name) else {
            stats.unknown.insert(req.name);
            continue;
        };
        let Some(r) = bank.resolve(id, Some(req.position), listener, req.volume_scale, req.pitch_scale, 1.0, lcg) else {
            // Beyond far: not refreshed (fades by timeout).
            continue;
        };
        let g = gain(&r, req.position);
        if g <= 0.0 {
            continue;
        }
        let gains = pan_gains(req.position, listener, listener_rotation, pan_on);
        let key = (req.name.clone(), req.emitter.clone());
        let live = voices.get(&key).is_some_and(|v| now - v.refreshed <= tf_core::audio::LOOP_TIMEOUT);
        if live {
            let v = voices.get_mut(&key).unwrap();
            v.refreshed = now;
            v.gain = g;
            v.fade_mb = 0.0;
            v.pan.set(gains);
            if let Ok(mut sink) = sinks.get_mut(v.entity) {
                sink.set_volume(Volume::Linear(g));
                // 0x54f920: no frequency update when both the stored and the new rate are negative.
                if !(v.rate < 0 && r.rate_units < 0) {
                    sink.set_speed(tf_core::audio::frequency(r.rate_units, v.file_rate, quirk) / v.file_rate.max(1) as f32);
                }
            }
            continue;
        }
        // A fading voice still holds its buffer, so it still takes one of the 32 loop voices.
        if voices.len() + fading.len() >= cap(tf_core::audio::LOOP_VOICES) {
            stats.loops_full += 1;
            continue;
        }
        let Some((data, channels, file_rate)) = load(&r, stats, cache) else { continue };
        let pan = PanGains::new(gains);
        let entity = commands
            .spawn((
                AudioPlayer::<Pcm>(pcms.add(Pcm { data, channels, rate: file_rate, pan: Some(pan.clone()) })),
                PlaybackSettings {
                    mode: PlaybackMode::Loop,
                    volume: Volume::Linear(g),
                    speed: tf_core::audio::frequency(r.rate_units, file_rate, quirk) / file_rate.max(1) as f32,
                    muted: !*enabled,
                    ..PlaybackSettings::LOOP
                },
                Name::new(format!("loop {} @ {}", r.name, req.emitter)),
            ))
            .id();
        // A timed-out voice under the same key keeps fading on its own.
        if let Some(old) = voices.remove(&key) {
            fading.push(old);
        }
        voices.insert(key, Voice { entity, refreshed: now, gain: g, fade_mb: 0.0, rate: r.rate_units, file_rate, pan });
        stats.loops_started += 1;
        *stats.by_name.entry(r.name.clone()).or_default() += 1;
    }
    // Reaper 0x5505c0: loops not refreshed for 133 ms fade at -35 dB/s and stop below -70 dB.
    let stale: Vec<(String, String)> = voices.iter().filter(|(_, v)| now - v.refreshed > tf_core::audio::LOOP_TIMEOUT).map(|(k, _)| k.clone()).collect();
    for k in stale {
        if let Some(v) = voices.remove(&k) {
            fading.push(v);
        }
    }
    let mut keep = Vec::new();
    for mut v in std::mem::take(fading) {
        v.fade_mb += tf_core::audio::LOOP_FADE_MB_PER_S * dt;
        if v.fade_mb < tf_core::audio::LOOP_STOP_MB {
            commands.entity(v.entity).despawn();
            stats.loops_stopped += 1;
            continue;
        }
        if let Ok(mut sink) = sinks.get_mut(v.entity) {
            sink.set_volume(Volume::Linear(v.gain * 10f32.powf(v.fade_mb / 2000.0)));
        }
        keep.push(v);
    }
    *fading = keep;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pan_sides() {
        let rot = Quat::IDENTITY; // right = +X, forward = -Z
        assert_eq!(pan_gains(Vec3::new(0.0, 0.0, -5.0), Vec3::ZERO, rot, true), (1.0, 1.0));
        let (l, r) = pan_gains(Vec3::new(5.0, 0.0, 0.0), Vec3::ZERO, rot, true);
        assert!(l.abs() < 1e-6 && r == 1.0);
        let (l, r) = pan_gains(Vec3::new(-5.0, 0.0, 0.0), Vec3::ZERO, rot, true);
        assert!(l == 1.0 && r.abs() < 1e-6);
        assert_eq!(pan_gains(Vec3::new(5.0, 0.0, 0.0), Vec3::ZERO, rot, false), (1.0, 1.0));
    }
}

/// The output tap as the dump's `"output"` object.
fn output_tap_json() -> serde_json::Value {
    let (pulled, peak) = output_tap();
    serde_json::json!({"pulled": pulled, "peak": peak})
}
