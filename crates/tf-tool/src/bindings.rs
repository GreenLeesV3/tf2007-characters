//! Configuration-referenced pose audit; source resolution is distinct from parity.
use anyhow::{Context, Result, ensure};
use serde_json::{Value, json};
use std::{collections::BTreeMap, fs};
use tf_source::GameSource;

/// Evaluate start/mid/end poses for every declared Transformer animation binding.
/// Keeps one model and one clip at a time; the report retains metadata only.
pub fn audit(source: &GameSource, output: Option<&str>) -> Result<()> {
    let catalog = tf_source::catalog::inspect(source)?;
    let excluded_humans = catalog.characters.iter().filter(|c| c.is_human()).count();
    let mut errors: Vec<Value> = catalog
        .errors
        .iter()
        .map(|e| json!({"stage":"catalog","error":e}))
        .collect();
    let mut characters = Vec::new();
    let mut models_passed = 0usize;
    let mut declared_entries = 0usize;
    let mut parsed_entries = 0usize;
    let mut checked_bindings = 0usize;
    let mut pose_samples = 0usize;
    let mut composed_nodes = 0usize;
    let mut missing_models = 0usize;
    let mut missing_clips = 0usize;
    let mut noload_entries = 0usize;
    let mut event_only_entries = 0usize;
    let mut blocked_bindings = 0usize;
    let mut prefix_bindings = 0usize;
    let mut identity_tail_bindings = 0usize;

    for character in catalog.characters.iter().filter(|c| !c.is_human()) {
        declared_entries += character
            .directives
            .iter()
            .filter(|r| r.directive.key.eq_ignore_ascii_case("ANIMENTRY"))
            .count();
        let mut character_report = json!({
            "config":character.config,"name":character.name,
            "status":"unchecked","bindings":[],
        });
        let declarations =
            match tf_core::anim_config::parse(character.directives.iter().map(|r| &r.directive)) {
                Ok(entries) => entries,
                Err(error) => {
                    errors.push(
                        json!({"stage":"animation_config","config":character.config,"error":error}),
                    );
                    character_report["status"] = json!("configuration_error");
                    characters.push(character_report);
                    continue;
                }
            };
        parsed_entries += declarations.len();
        let path = (|| -> Result<String> {
            let directory = character.directory.as_deref().context("Missing PATH")?;
            let object = character
                .object
                .as_deref()
                .context("Missing OBJECT")?
                .to_ascii_lowercase();
            let stem = object.strip_suffix(".ghg").context("OBJECT is not GHG")?;
            tf_formats::normalize_path(&format!("{directory}\\{stem}_pc.ghg"))
        })();
        let model_path = match path {
            Ok(path) => path,
            Err(error) => {
                errors.push(json!({"stage":"model_binding","config":character.config,"error":format!("{error:#}")}));
                character_report["status"] = json!("model_binding_error");
                blocked_bindings += declarations.len();
                characters.push(character_report);
                continue;
            }
        };
        character_report["model_path"] = json!(model_path);
        let model_location = match source.lookup(&model_path) {
            Ok(location) => Some(location),
            Err(error) => {
                missing_models += 1;
                character_report["model_resolution"] =
                    json!({"status":"missing","detail":format!("{error:#}")});
                None
            }
        };
        let model = model_location.and_then(|location| {
            character_report["model_archive"] = json!(location.archive);
            match source.read_entry(location).and_then(|bytes| {
                tf_formats::nu20::parse(&bytes).map_err(anyhow::Error::msg)
            }) {
                Ok(model) => {
                    models_passed += 1;
                    character_report["model_resolution"] = json!({"status":"parsed","bones":model.bones.len(),"layers":model.layers});
                    Some(model)
                }
                Err(error) => {
                    errors.push(json!({"stage":"model_parse","config":character.config,"path":model_path,"error":format!("{error:#}")}));
                    character_report["model_resolution"] = json!({"status":"parser_error"});
                    None
                }
            }
        });
        let local_bind: Vec<_> = model
            .as_ref()
            .map(|m| m.bones.iter().map(|b| b.bind_local).collect())
            .unwrap_or_default();
        let records: Vec<_> = model
            .as_ref()
            .map(|m| m.bones.iter().map(|b| b.record_matrix).collect())
            .unwrap_or_default();
        let parents: Vec<_> = model
            .as_ref()
            .map(|m| m.bones.iter().map(|b| b.parent).collect())
            .unwrap_or_default();
        let mut bindings = Vec::with_capacity(declarations.len());
        for (declaration_index, entry) in declarations.iter().enumerate() {
            let mut binding = json!({
                "declaration_index":declaration_index,"group":entry.group,"name":entry.name,
                "file":entry.file,"rate":entry.rate,"blend":entry.blend,"hold":entry.hold,
                "track_root":entry.track_root,
                "layer_windows":entry.layers,"source_command_count":entry.commands.len(),
            });
            let Some(file) = entry.file.as_deref() else {
                event_only_entries += 1;
                binding["status"] = json!("native_event_only_entry_no_skeletal_clip");
                bindings.push(binding);
                continue;
            };
            if file.eq_ignore_ascii_case("NOLOAD") {
                noload_entries += 1;
                binding["status"] = json!("noload_declaration_not_evaluated");
                bindings.push(binding);
                continue;
            }
            let clip_path = match tf_formats::normalize_path(&format!(
                "{}\\{}",
                character.directory.as_deref().unwrap_or(""),
                file,
            )) {
                Ok(path) => path,
                Err(error) => {
                    errors.push(json!({"stage":"clip_binding","config":character.config,"entry":declaration_index,"error":format!("{error:#}")}));
                    binding["status"] = json!("invalid_path");
                    bindings.push(binding);
                    continue;
                }
            };
            binding["clip_path"] = json!(clip_path);
            let location = match source.lookup(&clip_path) {
                Ok(location) => location,
                Err(error) => {
                    missing_clips += 1;
                    binding["status"] = json!("missing_source_clip_not_evaluated");
                    binding["detail"] = json!(format!("{error:#}"));
                    bindings.push(binding);
                    continue;
                }
            };
            binding["clip_archive"] = json!(location.archive);
            let clip = match source
                .read_entry(location)
                .and_then(|bytes| tf_formats::an3::parse(&bytes).map_err(anyhow::Error::msg))
            {
                Ok(clip) => clip,
                Err(error) => {
                    errors.push(json!({"stage":"clip_parse","config":character.config,"path":clip_path,"entry":declaration_index,"error":format!("{error:#}")}));
                    binding["status"] = json!("clip_parser_error");
                    bindings.push(binding);
                    continue;
                }
            };
            let mut flag_counts = BTreeMap::<String, usize>::new();
            for flag in &clip.node_flags {
                *flag_counts.entry(format!("{flag:#04x}")).or_default() += 1;
            }
            binding["clip"] = json!({
                "nodes":clip.node_count,"stored_frames":clip.frame_count,
                "original_frames":clip.original_frame_count,"first_frame":clip.first_frame,
                "flags":flag_counts,
            });
            let Some(model) = &model else {
                blocked_bindings += 1;
                binding["status"] = json!("clip_parsed_pose_blocked_by_model");
                bindings.push(binding);
                continue;
            };
            let processed = model.bones.len().min(clip.node_count);
            let tail = model.bones.len() - processed;
            binding["processed_nodes"] = json!(processed);
            binding["ignored_clip_nodes"] = json!(clip.node_count - processed);
            binding["trailing_identity_model_nodes"] = json!(tail);
            let end = clip.original_frame_count as f32 + f32::from(clip.first_frame) - 1.0;
            let mut snapshots = Vec::with_capacity(3);
            let mut failed = false;
            for (label, frame) in [("start", 0.0), ("mid", end * 0.5), ("end", end)] {
                let result = clip.sample_source_frame(frame).and_then(|samples| {
                    tf_core::pose::compose_pose(
                        &local_bind,
                        &records,
                        &parents,
                        &clip.node_flags,
                        &samples,
                    )
                });
                match result {
                    Ok(pose) => {
                        let finite = pose.local.iter().chain(&pose.world).all(|m| m.is_finite())
                            && pose.cumulative_scale.iter().all(|v| v.is_finite());
                        if !finite
                            || pose.processed_nodes != processed
                            || pose.trailing_identity_nodes != tail
                        {
                            failed = true;
                            errors.push(json!({"stage":"pose_invariant","config":character.config,"path":clip_path,"entry":declaration_index,"sample":label,"frame":frame}));
                            continue;
                        }
                        pose_samples += 1;
                        composed_nodes += processed;
                        let max_world_abs = pose
                            .world
                            .iter()
                            .flat_map(|m| m.to_cols_array())
                            .map(f32::abs)
                            .fold(0.0_f32, f32::max);
                        let max_scale_abs = pose
                            .cumulative_scale
                            .iter()
                            .flat_map(|v| v.to_array())
                            .map(f32::abs)
                            .fold(0.0_f32, f32::max);
                        snapshots.push(json!({"sample":label,"source_frame":frame,"finite":true,
                            "model_matrices":pose.world.len(),"processed_nodes":pose.processed_nodes,
                            "max_abs_world_matrix_component":max_world_abs,"max_abs_cumulative_scale":max_scale_abs}));
                    }
                    Err(error) => {
                        failed = true;
                        errors.push(json!({"stage":"pose","config":character.config,"path":clip_path,"entry":declaration_index,"sample":label,"frame":frame,"error":error}));
                    }
                }
            }
            binding["samples"] = json!(snapshots);
            binding["status"] = if failed {
                json!("pose_error")
            } else {
                checked_bindings += 1;
                if model.bones.len() != clip.node_count {
                    prefix_bindings += 1;
                }
                if tail > 0 {
                    identity_tail_bindings += 1;
                }
                json!("three_affine_samples_passed_not_runtime_parity")
            };
            bindings.push(binding);
        }
        character_report["bindings"] = json!(bindings);
        character_report["status"] = json!("audited_see_individual_binding_status");
        characters.push(character_report);
    }
    let summary = json!({
        "transformer_definitions":characters.len(),"excluded_human_definitions":excluded_humans,
        "models_parsed":models_passed,"declared_entries":declared_entries,"parsed_entries":parsed_entries,
        "bindings_with_three_finite_samples":checked_bindings,"pose_samples":pose_samples,
        "composed_node_samples":composed_nodes,"unequal_count_bindings_checked":prefix_bindings,
        "identity_tail_bindings_checked":identity_tail_bindings,
        "missing_source_models":missing_models,"missing_source_clips":missing_clips,
        "noload_declarations_not_evaluated":noload_entries,"bindings_blocked_by_model":blocked_bindings,
        "native_event_only_entries":event_only_entries,
        "parser_or_pose_errors":errors.len(),
        "all_declared_bindings_evaluated":declared_entries==checked_bindings && errors.is_empty(),
    });
    let report = json!({
        "evidence":"Three finite affine samples per resolved binding; no original-runtime oracle, no claim of animation, controller or gameplay parity. Missing clips and NOLOAD declarations remain explicitly unevaluated.",
        "source_policy":"Hi overrides Lo by project policy; no invented asset substitutions or bone-name remaps",
        "summary":summary,"characters":characters,"errors":errors,
    });
    if let Some(path) = output {
        fs::write(path, serde_json::to_vec_pretty(&report)?)?;
    }
    println!(
        "{} Transformer definitions; {checked_bindings}/{declared_entries} bindings checked at three times; {pose_samples} finite poses; {missing_clips} missing clips; {noload_entries} NOLOAD; {} errors",
        characters.len(),
        errors.len()
    );
    for error in &errors {
        eprintln!("{error}");
    }
    ensure!(
        characters.len() == 138,
        "Expected the verified 138-definition Transformer scope, got {}",
        characters.len()
    );
    ensure!(
        models_passed > 0 && checked_bindings > 0 && pose_samples >= checked_bindings * 3,
        "Binding audit checked no meaningful poses"
    );
    ensure!(
        errors.is_empty(),
        "Animation binding parser/pose audit failed; see report"
    );
    Ok(())
}
