//! Gamma-space HUD layer (CAM-12; research/notes/hud-live.md "Blending space").
//!
//! The original draws the HUD into a D3D9 back buffer with no sRGB conversion, so the texture x vertex
//! colour modulate and every SRCALPHA / INVSRCALPHA blend run on the stored gamma byte values. Bevy UI on
//! the sRGB swapchain blends in linear light instead, which made translucent layers up to ~15 / 255
//! brighter over dark backgrounds (ammo bar R: gamma 145 = live 146, linear 151 = port 150).
//!
//! Here the HUD renders through its own camera (order -1) whose main texture is `Rgba8Unorm`
//! (`CompositingSpace::Srgb`): the HUD textures are loaded as non-sRGB and the tints passed as raw
//! numbers, so the UI shader's modulate and the hardware blend operate on gamma values, as natively. The
//! layer keeps premultiplied colour C and coverage A (cleared to transparent). A post-process pass on the
//! 3D camera, after tonemapping, puts it over the scene in gamma space: out = C + scene_gamma (1 - A),
//! which equals drawing the HUD quads one by one onto the gamma back buffer. Lab panels stay on the 3D
//! camera (Bevy's default UI camera is the window camera). `TF_HUD_GAMMA=0` restores the linear path.
use bevy::asset::embedded_asset;
use bevy::camera::{CompositingSpace, RenderTarget};
use bevy::core_pipeline::tonemapping::{tonemapping, DebandDither, Tonemapping};
use bevy::core_pipeline::{Core3d, Core3dSystems, FullscreenShader};
use bevy::prelude::*;
use bevy::render::extract_component::{ExtractComponent, ExtractComponentPlugin};
use bevy::render::extract_resource::{ExtractResource, ExtractResourcePlugin};
use bevy::render::render_asset::RenderAssets;
use bevy::render::render_resource::binding_types::texture_2d;
use bevy::render::render_resource::{
    BindGroupEntries, BindGroupLayoutDescriptor, BindGroupLayoutEntries, CachedRenderPipelineId, ColorTargetState, ColorWrites,
    Extent3d, FragmentState, Operations, PipelineCache, RenderPassColorAttachment, RenderPassDescriptor, RenderPipelineDescriptor,
    ShaderStages, TextureFormat, TextureSampleType,
};
use bevy::render::renderer::{RenderContext, RenderDevice, ViewQuery};
use bevy::render::texture::GpuImage;
use bevy::render::view::{ExtractedView, ViewTarget};
use bevy::render::{Render, RenderApp, RenderStartup, RenderSystems};
use bevy::window::PrimaryWindow;
use std::collections::HashMap;

/// The HUD layer: its image, its camera and whether gamma compositing is on.
#[derive(Resource, Clone, ExtractResource)]
pub struct HudLayer {
    pub image: Handle<Image>,
    pub camera: Option<Entity>,
    pub gamma: bool,
}

/// Marks the 3D camera that receives the HUD layer.
#[derive(Component, Clone, Copy, Default, ExtractComponent)]
pub struct HudComposite;

pub fn gamma_enabled() -> bool {
    std::env::var("TF_HUD_GAMMA").map_or(true, |v| v != "0")
}

pub struct HudLayerPlugin;
impl Plugin for HudLayerPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "hud_composite.wgsl");
        let gamma = gamma_enabled();
        let image = app.world_mut().resource_mut::<Assets<Image>>().add(layer_image(UVec2::ONE));
        app.insert_resource(HudLayer { image, camera: None, gamma })
            .add_plugins((ExtractResourcePlugin::<HudLayer>::default(), ExtractComponentPlugin::<HudComposite>::default()))
            .add_systems(Update, (spawn_camera, resize).chain());
        let Some(render_app) = app.get_sub_app_mut(RenderApp) else { return };
        render_app
            .add_systems(RenderStartup, init_pipeline)
            .add_systems(Render, prepare_pipelines.in_set(RenderSystems::Prepare))
            .add_systems(Core3d, composite.in_set(Core3dSystems::PostProcess).after(tonemapping));
    }
}

/// sRGB storage so the layer's gamma bytes C survive the camera's final copy unchanged (the copy decodes
/// the `Rgba8Unorm` main texture, the store re-encodes).
fn layer_image(size: UVec2) -> Image {
    Image::new_target_texture(size.x.max(1), size.y.max(1), TextureFormat::Rgba8UnormSrgb, None)
}

fn spawn_camera(
    mut commands: Commands,
    mut layer: ResMut<HudLayer>,
    windows: Query<&Window, With<PrimaryWindow>>,
    mut images: ResMut<Assets<Image>>,
    cameras: Query<Entity, (With<Camera3d>, Without<HudComposite>)>,
) {
    if !layer.gamma || layer.camera.is_some() {
        return;
    }
    let Ok(window) = windows.single() else { return };
    let size = window.physical_size();
    if let Some(mut img) = images.get_mut(&layer.image) {
        img.resize(Extent3d { width: size.x.max(1), height: size.y.max(1), depth_or_array_layers: 1 });
    }
    let camera = commands
        .spawn((
            Camera2d,
            Camera { order: -1, clear_color: ClearColorConfig::Custom(Color::NONE), ..default() },
            RenderTarget::Image(layer.image.clone().into()),
            CompositingSpace::Srgb,
            Tonemapping::None,
            DebandDither::Disabled,
            Msaa::Off,
        ))
        .id();
    layer.camera = Some(camera);
    for e in &cameras {
        commands.entity(e).insert(HudComposite);
    }
}

fn resize(layer: Res<HudLayer>, windows: Query<&Window, With<PrimaryWindow>>, mut images: ResMut<Assets<Image>>) {
    if !layer.gamma {
        return;
    }
    let Ok(window) = windows.single() else { return };
    let size = window.physical_size();
    let current = images.get(&layer.image).map(|i| i.size());
    if current.is_some_and(|c| c != size) && size.x > 0 && size.y > 0 {
        if let Some(mut img) = images.get_mut(&layer.image) {
            img.resize(Extent3d { width: size.x, height: size.y, depth_or_array_layers: 1 });
        }
    }
}

/// A colour for a HUD node: raw gamma numbers on the gamma layer, sRGB-encoded otherwise.
pub fn colour(gamma: bool, c: [f32; 4]) -> Color {
    if gamma {
        Color::linear_rgba(c[0], c[1], c[2], c[3])
    } else {
        Color::srgba(c[0], c[1], c[2], c[3])
    }
}

#[derive(Resource)]
struct CompositePipeline {
    layout: BindGroupLayoutDescriptor,
    descriptor: RenderPipelineDescriptor,
    ids: HashMap<TextureFormat, CachedRenderPipelineId>,
}

fn init_pipeline(mut commands: Commands, asset_server: Res<AssetServer>, fullscreen: Res<FullscreenShader>) {
    let layout = BindGroupLayoutDescriptor::new(
        "hud_composite_layout",
        &BindGroupLayoutEntries::sequential(
            ShaderStages::FRAGMENT,
            (texture_2d(TextureSampleType::Float { filterable: false }), texture_2d(TextureSampleType::Float { filterable: false })),
        ),
    );
    let descriptor = RenderPipelineDescriptor {
        label: Some("hud_composite_pipeline".into()),
        layout: vec![layout.clone()],
        vertex: fullscreen.to_vertex_state(),
        fragment: Some(FragmentState {
            shader: asset_server.load("embedded://tf_bevy/hud_composite.wgsl"),
            targets: vec![Some(ColorTargetState { format: TextureFormat::Rgba8UnormSrgb, blend: None, write_mask: ColorWrites::ALL })],
            ..default()
        }),
        ..default()
    };
    commands.insert_resource(CompositePipeline { layout, descriptor, ids: HashMap::new() });
}

#[derive(Component)]
struct CompositePipelineId(CachedRenderPipelineId);

fn prepare_pipelines(
    mut commands: Commands,
    cache: Res<PipelineCache>,
    pipeline: Option<ResMut<CompositePipeline>>,
    views: Query<(Entity, &ExtractedView), With<HudComposite>>,
) {
    let Some(mut pipeline) = pipeline else { return };
    for (entity, view) in &views {
        let format = view.target_format;
        let id = match pipeline.ids.get(&format) {
            Some(id) => *id,
            None => {
                let mut d = pipeline.descriptor.clone();
                if let Some(t) = d.fragment.as_mut().and_then(|f| f.targets.first_mut()).and_then(Option::as_mut) {
                    t.format = format;
                }
                let id = cache.queue_render_pipeline(d);
                pipeline.ids.insert(format, id);
                id
            }
        };
        commands.entity(entity).insert(CompositePipelineId(id));
    }
}

fn composite(
    view: ViewQuery<(&ViewTarget, &CompositePipelineId), With<HudComposite>>,
    cache: Res<PipelineCache>,
    pipeline: Option<Res<CompositePipeline>>,
    layer: Option<Res<HudLayer>>,
    images: Res<RenderAssets<GpuImage>>,
    device: Res<RenderDevice>,
    mut ctx: RenderContext,
) {
    let (target, id) = view.into_inner();
    let (Some(pipeline), Some(layer)) = (pipeline, layer) else { return };
    if !layer.gamma {
        return;
    }
    let (Some(render), Some(hud)) = (cache.get_render_pipeline(id.0), images.get(&layer.image)) else { return };
    let post = target.post_process_write();
    let bind = device.create_bind_group(
        "hud_composite_bind_group",
        &cache.get_bind_group_layout(&pipeline.layout),
        &BindGroupEntries::sequential((post.source, &hud.texture_view)),
    );
    let desc = RenderPassDescriptor {
        label: Some("hud_composite_pass"),
        color_attachments: &[Some(RenderPassColorAttachment { view: post.destination, depth_slice: None, resolve_target: None, ops: Operations::default() })],
        depth_stencil_attachment: None,
        timestamp_writes: None,
        occlusion_query_set: None,
        multiview_mask: None,
    };
    let mut pass = ctx.command_encoder().begin_render_pass(&desc);
    pass.set_pipeline(render);
    pass.set_bind_group(0, &bind, &[]);
    pass.draw(0..3, 0..1);
}
