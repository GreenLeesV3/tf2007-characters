// Gamma-space HUD composite (CAM-12, research/notes/hud-live.md "Blending space").
// The original draws the HUD straight into a D3D9 back buffer without sRGB conversion, so every blend
// happens on the stored (gamma-encoded) byte values. The port draws the HUD into its own layer whose
// blending also runs on raw gamma values (premultiplied colour C, coverage A); here that layer goes over
// the scene in gamma space: out = C + scene_gamma * (1 - A).
#import bevy_core_pipeline::fullscreen_vertex_shader::FullscreenVertexOutput
#import bevy_render::color_operations::{linear_to_srgb, srgb_to_linear}

@group(0) @binding(0) var scene: texture_2d<f32>;
@group(0) @binding(1) var hud: texture_2d<f32>;

@fragment
fn fragment(in: FullscreenVertexOutput) -> @location(0) vec4<f32> {
    let p = vec2<i32>(floor(in.position.xy));
    let s = textureLoad(scene, p, 0);
    let dims = vec2<i32>(textureDimensions(hud));
    let h = textureLoad(hud, min(p, dims - vec2<i32>(1)), 0);
    // The layer is an sRGB image holding the gamma bytes C: sampling decodes them, re-encode to get C.
    let c = linear_to_srgb(clamp(h.rgb, vec3(0.0), vec3(1.0)));
    let g = linear_to_srgb(clamp(s.rgb, vec3(0.0), vec3(1.0)));
    let out = clamp(c + g * (1.0 - h.a), vec3(0.0), vec3(1.0));
    return vec4(srgb_to_linear(out), s.a);
}
