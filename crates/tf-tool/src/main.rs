use anyhow::{Result, bail, ensure};
use std::{env, fs, path::PathBuf};
use tf_source::GameSource;
mod ai2_audit;
mod nav_replay;
mod nav_tick_replay;
mod nav_multi_replay;
mod boss_oracle;
mod category_oracle;
mod recoil_oracle;
mod damage_helpers_oracle;
mod hit_pipeline_oracle;
mod air_avoid_replay;
mod sweep_triangle_replay;
mod static_sweep_replay;
mod bombrun_replay;
mod camera_replay;
mod pose_replay;
mod qsample_replay;
mod bindings;
mod collision_vectors;
mod flight_suite;
mod inspect;
mod weapons_audit;
mod oracle;
mod prop_census;
mod terrain_census;
mod terrain_match;
mod terrain_height;
mod climb_walls;
mod terrain_replay;
mod rig_survey;
mod rigid_suite;
mod scp_audit;
mod solver_suite;
mod traversal_vectors;
mod kd_dump;
mod vehicle_suite;
mod weapons_suite;
mod winding;

fn main() -> Result<()> {
    let args: Vec<String> = env::args().skip(1).collect();
    let install = env::var("TF_GAME_DIR").unwrap_or_else(|_| tf_source::DEFAULT_INSTALL.into());
    let source = GameSource::open(install)?;
    match args.first().map(String::as_str).unwrap_or("census") {
        "rig-survey" => rig_survey::run(&source, &args[1..])?,
        "scp-audit" => scp_audit::run(&source)?,
        "ai2-audit" => ai2_audit::run(&source)?,
        "ai2-dump" => {
            // Parsed path networks of one .ai2 (by path suffix) as JSON, for research route planning.
            let want = args.get(1).ok_or_else(|| anyhow::anyhow!("Missing .ai2 path suffix"))?.to_ascii_lowercase();
            let out = args.get(2).ok_or_else(|| anyhow::anyhow!("Missing output path"))?;
            let path = source.unique_entries().map(|e| e.entry.path.clone()).find(|p| p.to_ascii_lowercase().ends_with(&want)).ok_or_else(|| anyhow::anyhow!("No .ai2 ending with {want}"))?;
            let a = tf_formats::ai2::parse(&source.read(&path)?)?;
            fs::write(out, serde_json::to_vec(&a)?)?;
            println!("AI2 {path}: {} networks, {} nodes", a.networks.len(), a.networks.iter().map(|n| n.nodes.len()).sum::<usize>());
        }
        "audio-audit" => {
            // audio.md 1-2: Audio_ng.cfg catalogue + every referenced WAV decoded from the install.
            let bytes = source.read(r"audio\Audio_ng.cfg")?;
            let cat = tf_formats::audio_cfg::parse(&String::from_utf8_lossy(&bytes));
            let bank = tf_core::audio::Bank::new(&cat);
            let mut files = std::collections::BTreeMap::new();
            let (mut missing, mut errors) = (Vec::new(), Vec::new());
            for s in &cat.samples {
                let path = format!("{}.wav", s.fname);
                if files.contains_key(&path.to_ascii_lowercase()) {
                    continue;
                }
                match source.read(&path) {
                    Ok(b) => match tf_formats::wav::parse(&b) {
                        Ok(w) => {
                            files.insert(path.to_ascii_lowercase(), serde_json::json!({"rate": w.sample_rate, "channels": w.channels, "frames": w.frames(), "loops": w.loops.len()}));
                        }
                        Err(e) => errors.push(format!("{path}: {e}")),
                    },
                    Err(_) => missing.push(path),
                }
            }
            let report = serde_json::json!({
                "samples": cat.samples.len(), "groups": cat.groups.len(), "bank_groups": bank.group_count(),
                "loop": cat.samples.iter().filter(|s| s.looping).count(), "global": cat.samples.iter().filter(|s| s.global).count(),
                "nofade": cat.samples.iter().filter(|s| s.nofade).count(), "negative_pitch": cat.samples.iter().filter(|s| s.pitch < 0).count(),
                "files_decoded": files.len(), "missing_files": missing, "decode_errors": errors,
                "unresolved_group_members": bank.unresolved_group_members,
            });
            let out = args.get(1).ok_or_else(|| anyhow::anyhow!("Missing audio report path"))?;
            std::fs::write(out, serde_json::to_vec_pretty(&report)?)?;
            println!("AUDIO samples={} groups={} files={} missing={} errors={}", cat.samples.len(), cat.groups.len(), report["files_decoded"], report["missing_files"].as_array().map_or(0, Vec::len), report["decode_errors"].as_array().map_or(0, Vec::len));
        }
        "weapons-audit" => weapons_audit::audit(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing weapons report path"))?,
        )?,
        "audit-winding" => winding::audit(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing winding report path"))?,
        )?,
        "inspect-model" => inspect::model(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing model path"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing private output directory"))?,
        )?,
        "vehicle-dress" => {
            use tf_core::vehicle_dress::{Detail, for_vehicle};
            let level = args.get(1).map(String::as_str).unwrap_or("city");
            let detail = if args.get(2).is_some_and(|d| d.eq_ignore_ascii_case("low")) { Detail::Low } else { Detail::High };
            let names = ["BumbleBeeCar", "BumbleBee07Car", "BarricadeCar", "OptimusPrimeCar", "G1OptimusPrimeCar",
                "JazzCar", "IronhideVeh", "BoneCrusherCar", "DroneDefaultCar", "DroneForkliftCar", "DroneCementCar",
                "DroneArmouredCarCar", "DronePickupTruckCar", "DroneTowTruckCar"];
            let (scenes, missing) = tf_source::scenes::scene_paths(&source, level, detail)?;
            println!("{level} {detail:?}: scenes {scenes:?} missing {missing:?}");
            for name in names {
                let dress = for_vehicle(name).ok_or_else(|| anyhow::anyhow!("no dress for {name}"))?;
                let Some(skin) = dress.wheel_skin else { continue };
                match tf_source::scenes::resolve_skin(&source, level, skin, detail)? {
                    Some(r) => {
                        let o = &r.object;
                        let verts: usize = o.meshes.iter().map(|m| m.positions.len()).sum();
                        println!("{name:22} {skin:18} -> {} in {} [{}]: {} meshes {} verts {} textures bbox {:?}..{:?} unsupported {:?}",
                            r.model_name, r.scene, o.special_index, o.meshes.len(), verts, o.textures.len(), o.bbox_min, o.bbox_max, o.unsupported);
                    }
                    None => println!("{name:22} {skin:18} -> UNRESOLVED in {level}"),
                }
            }
        }
        "compare-collision-vectors" => collision_vectors::compare(
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing native collision report directory"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing collision comparison report"))?,
        )?,
        "flight-suite" => flight_suite::run(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native flight suite JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing flight suite report path"))?,
        )?,
        "weapons-suite" => weapons_suite::run(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native weapons suite JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing weapons suite report path"))?,
        )?,
        "vehicle-prop-suite" => vehicle_suite::run_props(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native vehicle prop suite JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing report path"))?,
        )?,
        "hit-pipeline-oracle" => hit_pipeline_oracle::run(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native hit pipeline oracle JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing hit pipeline report path"))?,
        )?,
        "damage-helpers-oracle" => damage_helpers_oracle::run(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native damage helpers oracle JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing damage helpers report path"))?,
        )?,
        "recoil-schedule-oracle" => recoil_oracle::run(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native recoil schedule oracle JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing recoil schedule report path"))?,
        )?,
        "category-filter-oracle" => category_oracle::run(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native category filter oracle JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing category filter report path"))?,
        )?,
        "boss-filter-oracle" => boss_oracle::run(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native boss filter oracle JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing report path"))?,
        )?,
        "vehicle-ram-suite" => vehicle_suite::run_ram(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native vehicle ram suite JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing report path"))?,
        )?,
        "vehicle-car-suite" => vehicle_suite::run_cars(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native vehicle car suite JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing report path"))?,
        )?,
        "vehicle-suite" => vehicle_suite::run(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native vehicle suite JSON"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing vehicle suite report path"))?,
        )?,
        "qsample-replay" => qsample_replay::run(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing frida_qsample.js capture"))?,
            args.get(2).map_or(r"chars\bumblebee\", String::as_str),
        )?,
        "nav-locate-replay" => nav_multi_replay::run_locate(args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native-nav-locate-oracle.json"))?)?,
        "nav-multi-replay" => nav_multi_replay::run(args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native-nav-multi-oracle.json"))?)?,
        "nav-tick-replay" => nav_tick_replay::run(args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native-nav-tick-oracle.json"))?)?,
        "nav-replay" => nav_replay::run(args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native-nav-oracle.json"))?)?,
        "air-avoid-replay" => air_avoid_replay::run(args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native-air-avoid.json"))?)?,
        "sweep-triangle-replay" => sweep_triangle_replay::run(args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native-sweep-triangle.json"))?)?,
        "static-sweep-replay" => static_sweep_replay::run(args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native-static-sweep.json"))?, args.get(2).map(String::as_str))?,
        "camera-replay" => camera_replay::run(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native-camera-oracle.json"))?,
            args.get(2).map(String::as_str),
        )?,
        "pose-replay" => pose_replay::run(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing frida_pose.js capture"))?,
            args.get(2).map_or(r"chars\bumblebee\robot_pc.ghg", String::as_str),
        )?,
        "rtl-rig" => {
            // `rtl-rig <level> <x,y,z> [scene]`: the light rig tf_core::light_rig gathers at a native point from
            // levels\<level>\<scene>_360.rtl (compare with research/scripts/live_rtl.py, A+0xdd0).
            let level = args.get(1).ok_or_else(|| anyhow::anyhow!("Missing level folder"))?;
            let at: Vec<f32> = args.get(2).map_or("0,0,0", String::as_str).split(',').filter_map(|v| v.trim().parse().ok()).collect();
            anyhow::ensure!(at.len() == 3, "position must be x,y,z");
            let scene = args.get(3).cloned().unwrap_or_else(|| level.clone());
            let path = format!("levels\\{level}\\{scene}_360.rtl");
            let rtl = tf_formats::rtl::parse(&source.read(&path)?).map_err(anyhow::Error::msg)?;
            let rig = tf_core::light_rig::gather(&rtl.lights, [at[0], at[1], at[2]]);
            let (ambient, colours) = rig.uploaded();
            println!("{}", serde_json::to_string_pretty(&serde_json::json!({
                "file": path, "records": rtl.lights.len(),
                "dir_lights": rig.lights.map(|s| s.map(|x| x.0)), "dir_weights": rig.lights.map(|s| s.map_or(0.0, |x| x.1)),
                "amb_lights": rig.ambients.map(|s| s.map(|x| x.0)), "amb_weights": rig.ambients.map(|s| s.map_or(0.0, |x| x.1)),
                "colours": rig.colours, "dirs": rig.directions, "ambient": rig.ambient, "overflow": rig.overflow,
                "uploaded": {"scene_ambient": ambient, "light_colours": colours},
            }))?);
        }
        "bombrun-replay" => bombrun_replay::run(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing live_bombrun.py capture"))?,
            args.get(2).map_or("3,2", String::as_str),
            args.get(3).map_or("autocityboss", String::as_str),
        )?,
        "terrain-masked" => terrain_match::masked(&source, args.get(1).ok_or_else(|| anyhow::anyhow!("Missing scene"))?)?,
        "terrain-push" => terrain_replay::push(&source, args.get(1).ok_or_else(|| anyhow::anyhow!("Missing scene"))?, &args[2..])?,
        "terrain-replay" => terrain_replay::run(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing live JSONL"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing scene"))?,
            args.get(3).map(String::as_str),
        )?,
        "terrain-match" => terrain_match::run(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing live JSONL"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing scene list"))?,
            args.get(3).map(String::as_str),
        )?,
        "terrain-census" => terrain_census::run(&source, args.get(1).map(String::as_str))?,
        // `splines LEVEL [NAME_PREFIX]`: list levels\<level>\spline.dat (name, points, first / last point; native frame).
        "splines" => {
            let level = args.get(1).ok_or_else(|| anyhow::anyhow!("Missing level"))?;
            let data = source.read(&format!("levels\\{level}\\spline.dat"))?;
            let splines = tf_formats::spline_dat::parse(&data).map_err(|e| anyhow::anyhow!(e))?;
            let prefix = args.get(2).map(|s| s.to_ascii_lowercase()).unwrap_or_default();
            for s in splines.iter().filter(|s| s.name.to_ascii_lowercase().starts_with(&prefix)) {
                println!("{} n={} first={:?} last={:?}", s.name, s.points.len(), s.points.first(), s.points.last());
            }
        }
        "climb-walls" => climb_walls::run(&source, args.get(1).ok_or_else(|| anyhow::anyhow!("Missing scene"))?, &args[2.min(args.len())..])?,
        "terrain-height" => terrain_height::run(&source, args.get(1).ok_or_else(|| anyhow::anyhow!("Missing scene"))?, &args[2.min(args.len())..])?,
        "kd-dump" => kd_dump::run(
            &source,
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing scene"))?,
            args.get(2).ok_or_else(|| anyhow::anyhow!("Missing special name"))?,
            args.get(3).map(String::as_str),
        )?,
        "prop-census" => prop_census::run(
            &source,
            args.get(1).map_or("city", String::as_str),
            args.get(2).map(String::as_str),
        )?,
        "rigid-suite" => rigid_suite::run(
            args.get(1).ok_or_else(|| anyhow::anyhow!("Missing native rigid suite JSON"))?,
            args.get(2).map(String::as_str),
        )?,
        "solver-suite" => solver_suite::run(
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing native collision suite JSON"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing solver suite report path"))?,
        )?,
        "compare-traversal-vectors" => traversal_vectors::compare(
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing traversal vector path"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing traversal comparison report"))?,
        )?,
        "compare-clock-vectors" => oracle::clock(
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing private clock vector path"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing clock report path"))?,
        )?,
        "compare-initial-vectors" => oracle::initial(
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing private initial-context vector path"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing initial-context report path"))?,
        )?,
        "compare-blend-vectors" => oracle::blend(
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing private blend vector path"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing blend report path"))?,
        )?,
        "compare-facing-vectors" => oracle::facing(
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing private facing vector path"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing facing report path"))?,
        )?,
        "compare-hierarchy-vectors" => oracle::hierarchy(
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing private hierarchy vector path"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing hierarchy report path"))?,
        )?,
        "compare-rotation-vectors" => oracle::rotation(
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing private rotation vector path"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing private sine table path"))?,
            args.get(3)
                .ok_or_else(|| anyhow::anyhow!("Missing rotation report path"))?,
        )?,
        "compare-animation-vectors" => oracle::compare(
            &source,
            args.get(1)
                .ok_or_else(|| anyhow::anyhow!("Missing private vector JSON path"))?,
            args.get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing comparison report path"))?,
        )?,
        "audit-bindings" => bindings::audit(&source, args.get(1).map(String::as_str))?,
        "scan-identities" => {
            let input = args.get(1).ok_or_else(|| {
                anyhow::anyhow!(
                    "scan-identities requires a JSON array of 16-byte hex IDs and report path"
                )
            })?;
            let output = args
                .get(2)
                .ok_or_else(|| anyhow::anyhow!("Missing report path"))?;
            let ids: Vec<String> = serde_json::from_slice(&fs::read(input)?)?;
            ensure!(
                !ids.is_empty() && ids.len() <= 1024,
                "Invalid identity count"
            );
            let mut needles = vec![Vec::new(); 256];
            for id in &ids {
                ensure!(
                    id.len() == 32 && id.is_ascii(),
                    "Expected 16-byte hex identity"
                );
                let bytes: Vec<u8> = (0..32)
                    .step_by(2)
                    .map(|i| u8::from_str_radix(&id[i..i + 2], 16))
                    .collect::<Result<_, _>>()?;
                needles[bytes[0] as usize].push((id, bytes));
            }
            let mut matches = Vec::new();
            let mut files = 0;
            let mut total_bytes = 0u64;
            for entry in &source.entries {
                let data = source.read_entry(entry)?;
                files += 1;
                total_bytes += data.len() as u64;
                for (offset, window) in data.windows(16).enumerate() {
                    for (id, needle) in &needles[window[0] as usize] {
                        if window == needle {
                            matches.push(serde_json::json!({"id":id,"archive":entry.archive,"path":entry.entry.path,"offset":offset,"file_bytes":data.len()}));
                        }
                    }
                }
            }
            fs::write(
                output,
                serde_json::to_vec_pretty(
                    &serde_json::json!({"files":files,"bytes":total_bytes,"ids":ids,"matches":matches}),
                )?,
            )?;
            println!(
                "Scanned {files} files / {total_bytes} bytes; {} matches",
                matches.len()
            );
        }
        "audit-assets" => {
            let mut models = 0;
            let mut meshes = 0;
            let mut triangles = 0;
            let mut bones = 0;
            let mut poi_records = 0;
            let mut logical_pois = 0;
            let mut absent_pois = 0;
            let mut render_states = std::collections::BTreeMap::<String, usize>::new();
            let mut clips = 0;
            let mut frames = 0;
            let mut scalar_samples = 0;
            let mut errors = Vec::new();
            let mut sampler_modes = std::collections::BTreeMap::<String, usize>::new();
            for e in &source.entries {
                if e.entry.path.ends_with(".ghg") {
                    let result = source.read_entry(e).and_then(|bytes| {
                        tf_formats::nu20::parse(&bytes).map_err(anyhow::Error::msg)
                    });
                    match result {
                        Ok(model) => {
                            for material in &model.materials {
                                *render_states
                                    .entry(format!(
                                        "blend={} test={} ref={} depth={} cull={}",
                                        material.alpha_mode,
                                        material.alpha_test,
                                        material.alpha_ref,
                                        (material.render_flags >> 14) & 3,
                                        material.cull_mode
                                    ))
                                    .or_default() += 1;
                                *sampler_modes
                                    .entry(format!("{},{}", material.address_u, material.address_v))
                                    .or_default() += 1;
                            }
                            models += 1;
                            poi_records += model.pois.len();
                            logical_pois += model.poi_map.len();
                            absent_pois += model.poi_map.iter().filter(|p| p.is_none()).count();
                            meshes += model.meshes.len();
                            bones += model.bones.len();
                            triangles += model
                                .meshes
                                .iter()
                                .map(|m| m.indices.len() / 3)
                                .sum::<usize>();
                        }
                        Err(error) => {
                            errors.push(format!("{}:{}: {error:#}", e.archive, e.entry.path))
                        }
                    }
                } else if e.entry.path.ends_with(".an3") {
                    let result = source.read_entry(e).and_then(|bytes| {
                        tf_formats::an3::parse(&bytes).map_err(anyhow::Error::msg)
                    });
                    match result {
                        Ok(clip) => {
                            clips += 1;
                            for frame in 0..clip.frame_count {
                                match clip.sample(frame as f32) {
                                    Ok(pose) => {
                                        frames += 1;
                                        scalar_samples += pose.len() * 9;
                                    }
                                    Err(error) => {
                                        errors.push(format!(
                                            "{}:{} frame {frame}: {error}",
                                            e.archive, e.entry.path
                                        ));
                                        break;
                                    }
                                }
                            }
                        }
                        Err(error) => {
                            errors.push(format!("{}:{}: {error:#}", e.archive, e.entry.path))
                        }
                    }
                }
            }
            let report = serde_json::json!({"models":models,"meshes":meshes,"triangles":triangles,"bones":bones,"poi_records":poi_records,"logical_pois":logical_pois,"absent_pois":absent_pois,"render_states":render_states,"clips":clips,"frames":frames,"scalar_samples":scalar_samples,"sampler_modes":sampler_modes,"errors":errors,"evidence":"Decoded format invariants only; visual and behavioral parity are separate checks"});
            if let Some(path) = args.get(1) {
                fs::write(path, serde_json::to_vec_pretty(&report)?)?;
            }
            println!(
                "{models} models / {meshes} meshes / {triangles} triangles / {bones} bones; {clips} clips / {frames} frames / {scalar_samples} scalar samples; {} errors",
                errors.len()
            );
            for error in &errors {
                eprintln!("{error}");
            }
            ensure!(
                models > 0 && clips > 0 && errors.is_empty(),
                "Asset audit failed"
            );
        }
        "catalog" => {
            let catalog = tf_source::catalog::inspect(&source)?;
            if let Some(path) = args.get(1) {
                fs::write(path, serde_json::to_vec_pretty(&catalog)?)?;
            }
            println!(
                "{} configs scanned; {} character definitions; {} shared/other configs; {} errors",
                catalog.scanned_configs,
                catalog.characters.len(),
                catalog.configs_without_character,
                catalog.errors.len()
            );
            for error in &catalog.errors {
                eprintln!("{error}");
            }
            ensure!(catalog.errors.is_empty(), "Character include audit failed");
        }
        "census" => {
            let report = serde_json::json!({"executable_sha256":tf_source::EXE_SHA256,"archives":source.archives,"total_entries":source.entries.len(),"unique_paths":source.unique_entries().count(),"entries":source.entries});
            if let Some(path) = args.get(1) {
                fs::write(path, serde_json::to_vec_pretty(&report)?)?;
                println!("Wrote {path}");
            } else {
                println!(
                    "{} archive entries; {} unique paths; filename hashes and ranges verified",
                    source.entries.len(),
                    source.unique_entries().count()
                );
            }
        }
        "list" => {
            let filter = args.get(1).map(|s| s.to_lowercase()).unwrap_or_default();
            let mut count = 0;
            for e in source
                .unique_entries()
                .filter(|e| e.entry.path.contains(&filter))
            {
                println!(
                    "{}\t{}\t{}\t{}",
                    e.archive, e.entry.stored, e.entry.decoded, e.entry.path
                );
                count += 1;
            }
            ensure!(count > 0, "No matches");
            eprintln!("{count} matches");
        }
        "clip-nodes" => {
            // clip-nodes PATH [NODE...]: per original frame (one-based, as native callers pass) the
            // translation, rotation and scale channels of the given nodes (default 0, the root tracker).
            let path = args.get(1).ok_or_else(|| anyhow::anyhow!("clip-nodes requires a clip path"))?;
            let clip = tf_formats::an3::parse(&source.read(path)?).map_err(anyhow::Error::msg)?;
            let nodes: Vec<usize> = if args.len() > 2 { args[2..].iter().map(|n| n.parse()).collect::<Result<_, _>>()? } else { vec![0] };
            println!("{path}: {} nodes, {} stored / {} original frames, first {}", clip.node_count, clip.frame_count, clip.original_frame_count, clip.first_frame);
            for f in 1..=clip.original_frame_count + usize::from(clip.first_frame) {
                let rows = clip.sample_source_frame(f as f32).map_err(anyhow::Error::msg)?;
                let cols: Vec<String> = nodes.iter().filter_map(|&n| rows.get(n)).map(|r| format!("t({:.3},{:.3},{:.3}) r({:.3},{:.3},{:.3}) s({:.3},{:.3},{:.3})", r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8])).collect();
                println!("{f:3} {}", cols.join("  "));
            }
        }
        "read" => {
            let path = args
                .get(1)
                .ok_or_else(|| anyhow::anyhow!("read requires a virtual path"))?;
            let data = source.read(path)?;
            if let Some(output) = args.get(2) {
                let output = PathBuf::from(output);
                ensure!(!output.exists(), "Refusing to overwrite output");
                fs::write(output, data)?;
            } else {
                println!("{}", std::str::from_utf8(&data)?);
            }
        }
        "validate" => {
            let mut ok = 0;
            let mut errors = Vec::new();
            let mut decoded = 0u64;
            for e in &source.entries {
                match source.read_entry(e) {
                    Ok(bytes) => {
                        ok += 1;
                        decoded += bytes.len() as u64;
                    }
                    Err(error) => errors.push(format!("{}:{}: {error:#}", e.archive, e.entry.path)),
                }
            }
            println!(
                "Decoded {ok}/{} entries, {decoded} bytes, {} errors",
                source.entries.len(),
                errors.len()
            );
            for error in &errors {
                eprintln!("{error}");
            }
            ensure!(
                ok == source.entries.len() && ok > 0,
                "Full-dataset validation failed"
            );
        }
        other => bail!(
            "Unknown command {other}; use census [report], catalog [report], audit-assets [report], scan-identities <ids.json> <report>, list [filter], read <path> [output], validate"
        ),
    }
    Ok(())
}
