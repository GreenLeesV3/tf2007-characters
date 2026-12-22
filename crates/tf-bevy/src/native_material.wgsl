// Character material following the native uber-shader math (private material-shading.md
// section 3), written independently in WGSL. The three lights and scene ambient come in
// `params` (native_material.rs: tf_core::light_rig from the level's .rtl at the player's position, x 0.5).
#import bevy_pbr::forward_io::VertexOutput
#import bevy_pbr::mesh_view_bindings::view

struct NativeParams {
    // x has base texture, y layer-1 multiply, z reflectivity map, w normal map
    flags: vec4<f32>,
    // x cube env, y phong (else lambert), z fresnel, w lighting disabled
    flags2: vec4<f32>,
    layer0_diffuse: vec4<f32>,
    layer1_diffuse: vec4<f32>,
    // layer_kOpacities
    opacities: vec4<f32>,
    // power, intensity, fresnel min, fresnel exponent
    specular_params: vec4<f32>,
    // diffuse-light weight, env intensity, hdr-alpha weight, -
    envmap_params: vec4<f32>,
    // bump scale, bitangent flip, handedness of the mirrored lab frame, -
    surface: vec4<f32>,
    specular_color: vec4<f32>,
    ambient: vec4<f32>,
    glow: vec4<f32>,
    scene_ambient: vec4<f32>,
    // directions point FROM the surface TO the light; .w diffuse multiplier
    light_dir: array<vec4<f32>, 3>,
    // rgb colour; .a specular multiplier
    light_color: array<vec4<f32>, 3>,
}

@group(#{MATERIAL_BIND_GROUP}) @binding(0) var<uniform> params: NativeParams;
@group(#{MATERIAL_BIND_GROUP}) @binding(1) var base_texture: texture_2d<f32>;
@group(#{MATERIAL_BIND_GROUP}) @binding(2) var base_sampler: sampler;
@group(#{MATERIAL_BIND_GROUP}) @binding(3) var layer1_texture: texture_2d<f32>;
@group(#{MATERIAL_BIND_GROUP}) @binding(4) var layer1_sampler: sampler;
@group(#{MATERIAL_BIND_GROUP}) @binding(5) var specular_texture: texture_2d<f32>;
@group(#{MATERIAL_BIND_GROUP}) @binding(6) var specular_sampler: sampler;
@group(#{MATERIAL_BIND_GROUP}) @binding(7) var normal_texture: texture_2d<f32>;
@group(#{MATERIAL_BIND_GROUP}) @binding(8) var normal_sampler: sampler;
@group(#{MATERIAL_BIND_GROUP}) @binding(9) var env_texture: texture_cube<f32>;
@group(#{MATERIAL_BIND_GROUP}) @binding(10) var env_sampler: sampler;

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
#ifdef VERTEX_UVS_A
    let uv = in.uv;
#else
    let uv = vec2<f32>(0.0);
#endif
#ifdef VERTEX_COLORS
    // The compiled in-game shaders double the vertex colour (vs: colour = saturate(kTint x vertex colour), kTint
    // (1,1,1,1); ps: add_pp r, v0, v0), so the shipped 0x7f vertex colour is 0.996: x2 modulate [Observed live,
    // REND-3, scripts/frida_pistolps.js].
    let vc = 2.0 * saturate(in.color);
#else
    let vc = vec4<f32>(1.0);
#endif
    // Layer 0.
    var c: vec4<f32>;
    if params.flags.x > 0.5 {
        c = textureSample(base_texture, base_sampler, uv);
        c.a *= params.layer0_diffuse.a * params.opacities.x;
        c *= vc;
    } else {
        c = params.layer0_diffuse * vc;
        c.a *= params.opacities.x;
    }
    // Layer 1, MULTIPLY (the only op characters use).
    if params.flags.y > 0.5 {
        var c1 = textureSample(layer1_texture, layer1_sampler, uv);
        c1.a *= params.layer1_diffuse.a;
        c1 = vec4<f32>(c1.rgb * vc.rgb, c1.a * params.opacities.y);
        c = vec4<f32>(c.rgb * (c1.rgb * c1.a + 1.0 - c1.a), c.a);
    }
    var n = normalize(in.world_normal);
#ifdef VERTEX_TANGENTS
    if params.flags.w > 0.5 {
        // Swizzled DXT5 normal: x from alpha, y from green, z from blue.
        let s = textureSample(normal_texture, normal_sampler, uv);
        var t = vec3<f32>(s.a, s.g, s.b) * 2.0 - 1.0;
        t = vec3<f32>(t.xy * params.surface.x, t.z);
        t = normalize(t);
        // Native T = flip * T0 (T0 = -packed tangent, negated on upload); B = flip * cross(T, N)
        // = cross(T0, N), whose sign flips in the Z-mirrored lab frame (surface.z = -1).
        let t0 = normalize(in.world_tangent.xyz);
        let tangent = params.surface.y * t0;
        let bitangent = params.surface.z * cross(t0, n);
        n = normalize(t.x * tangent + t.y * bitangent + t.z * n);
    }
#endif
    let eye = normalize(view.world_position - in.world_position.xyz);
    var diffuse = params.ambient.rgb + params.scene_ambient.rgb;
    var specular = vec3<f32>(0.0);
    for (var i = 0; i < 3; i++) {
        let l = normalize(params.light_dir[i].xyz);
        diffuse += max(0.0, dot(l, n)) * params.light_color[i].rgb * params.light_dir[i].w;
        if params.flags2.y > 0.5 {
            let r = reflect(-l, n);
            specular += params.light_color[i].rgb
                * pow(max(0.0, dot(eye, r)), params.specular_params.x) * params.light_color[i].a;
        }
    }
    diffuse = mix(diffuse, vec3<f32>(1.0), params.glow.rgb);
    specular *= params.specular_params.y;
    if params.flags2.w > 0.5 {
        diffuse = vec3<f32>(1.0);
        specular = vec3<f32>(0.0);
    }
    var reflectivity = params.specular_color.rgb;
    if params.flags.z > 0.5 {
        reflectivity = textureSample(specular_texture, specular_sampler, uv).rgb;
    }
    var fresnel = 1.0;
    if params.flags2.z > 0.5 {
        fresnel = mix(params.specular_params.z, 1.0, pow(1.0 - max(dot(n, eye), 0.0), params.specular_params.w));
    }
    var out = vec4<f32>(c.rgb * diffuse + specular * reflectivity * fresnel, c.a);
    if params.flags2.x > 0.5 {
        // Lab frame mirrors native Z; mirror the lookup back into the native cube frame.
        var dir = reflect(-eye, n);
        dir.z = -dir.z;
        var e = textureSample(env_texture, env_sampler, dir);
        e = e * mix(e.a * params.envmap_params.z, 1.0, fresnel);
        // Spec step 8 uses the raw reflectivity R; Fresnel is already folded into e.
        out = vec4<f32>(out.rgb + reflectivity * params.envmap_params.y * e.rgb
            * ((1.0 - params.envmap_params.x) + diffuse * params.envmap_params.x), out.a);
    }
#ifdef BLEND_PREMULTIPLIED_ALPHA
    // Only AlphaMode::Add maps here (native blend code 2 = SRCALPHA, ONE): Bevy blends
    // premultiplied (ONE, 1 - src alpha), so premultiply and zero the alpha.
    return vec4<f32>(out.rgb * out.a, 0.0);
#else
    return out;
#endif
}
