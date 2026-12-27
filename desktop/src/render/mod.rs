//! Offscreen wgpu renderer shared with egui's render state.

pub mod atlas;
pub mod c1_model;
pub mod scene;

use std::mem::size_of;
use std::sync::mpsc;

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec2, Vec3};
use eframe::egui;
use image::codecs::jpeg::JpegEncoder;
use image::ExtendedColorType;

use crate::render::atlas::Atlas;
use crate::types::{Arena, Frame};
use scene::{color_linear, hex_linear, Vertex};

pub const FPV_W: u32 = 720;
pub const FPV_H: u32 = 540;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Globals {
    view_proj: [[f32; 4]; 4],
    light_view_proj: [[f32; 4]; 4],
    light_dir: [f32; 4],
    light_dir2: [f32; 4],
    fog_color: [f32; 4],
    camera_pos: [f32; 4],
    fog: [f32; 4],
}

const SHADOW_SIZE: u32 = 2048;
const GLOBAL_MSAA_SAMPLES: u32 = 4;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CameraMode {
    #[default]
    FreeOrbit,
    TopOrtho,
    FollowChase,
    FollowTop,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CameraPreset {
    Overview,
    Top,
    FogZone,
    Crosswalk,
    HintBoard,
    ParkingCorridor,
}

#[derive(Clone, Copy, Debug)]
pub struct TopViewState {
    pub center: Vec2,
    pub zoom: f32,
}

impl TopViewState {
    pub fn initial(arena_w: f32, arena_h: f32) -> Self {
        Self {
            center: Vec2::new(arena_w * 0.5, arena_h * 0.5),
            zoom: 1.0,
        }
    }

    pub fn pan(&mut self, dx_px: f32, dy_px: f32, view_h_px: f32, half_h_world: f32) {
        let scale = (2.0 * half_h_world) / view_h_px.max(64.0);
        self.center.x = (self.center.x - dx_px * scale).clamp(-0.6, 3.8);
        self.center.y = (self.center.y - dy_px * scale).clamp(-0.6, 3.0);
    }

    pub fn zoom_by(&mut self, notches: f32) {
        self.zoom = (self.zoom * (-notches * 0.10).exp()).clamp(0.35, 2.5);
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RenderOverlays {
    pub show_route: bool,
    pub show_trail: bool,
    pub show_tof: bool,
    pub show_zones: bool,
    pub show_obb: bool,
}

impl Default for RenderOverlays {
    fn default() -> Self {
        Self {
            show_route: true,
            show_trail: true,
            show_tof: true,
            show_zones: false,
            show_obb: false,
        }
    }
}

#[derive(Clone, Copy)]
pub struct OrbitCamera {
    pub target: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
}

impl OrbitCamera {
    pub fn initial(arena_w: f32, arena_h: f32) -> Self {
        Self {
            target: Vec3::new(arena_w * 0.5, 0.0, arena_h * 0.5),
            yaw: 0.0,
            pitch: 0.86,
            distance: 3.62,
        }
    }

    pub fn from_preset(preset: CameraPreset, arena_w: f32, arena_h: f32) -> Self {
        let z = |y2d: f32| arena_h - y2d;
        match preset {
            CameraPreset::Overview | CameraPreset::Top => Self::initial(arena_w, arena_h),
            CameraPreset::FogZone => Self {
                target: Vec3::new(1.55, 0.06, z(2.18)),
                yaw: -0.32,
                pitch: 0.56,
                distance: 1.85,
            },
            CameraPreset::Crosswalk => Self {
                target: Vec3::new(0.28, 0.06, z(1.22)),
                yaw: 0.65,
                pitch: 0.52,
                distance: 1.45,
            },
            CameraPreset::HintBoard => Self {
                target: Vec3::new(0.92, 0.12, z(0.16)),
                yaw: 0.30,
                pitch: 0.42,
                distance: 1.35,
            },
            CameraPreset::ParkingCorridor => Self {
                target: Vec3::new(1.25, 0.06, z(1.56)),
                yaw: 0.45,
                pitch: 0.68,
                distance: 1.95,
            },
        }
    }

    pub fn eye(&self) -> Vec3 {
        let cp = self.pitch.cos();
        self.target
            + Vec3::new(
                self.distance * cp * self.yaw.sin(),
                self.distance * self.pitch.sin(),
                self.distance * cp * self.yaw.cos(),
            )
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx * 0.008;
        self.pitch = (self.pitch + dy * 0.006).clamp(0.12, 1.5);
    }

    pub fn pan(&mut self, dx: f32, dy: f32) {
        let scale = self.distance * 0.0018;
        let forward_xz = Vec3::new(-self.yaw.sin(), 0.0, -self.yaw.cos());
        let right_xz = Vec3::new(self.yaw.cos(), 0.0, -self.yaw.sin());
        let next = self.target - right_xz * (dx * scale) + forward_xz * (dy * scale);
        self.target = Vec3::new(next.x.clamp(-0.8, 4.0), next.y.clamp(0.0, 0.6), next.z.clamp(-0.8, 3.2));
    }

    pub fn zoom(&mut self, scroll: f32) {
        self.distance = (self.distance * (-scroll * 0.08).exp()).clamp(0.9, 9.0);
    }
}

struct Target {
    color: wgpu::Texture,
    view: wgpu::TextureView,
    msaa_color_view: Option<wgpu::TextureView>,
    depth_view: wgpu::TextureView,
    texture_id: egui::TextureId,
    width: u32,
    height: u32,
}

struct DynamicMesh {
    vb: wgpu::Buffer,
    ib: wgpu::Buffer,
    capacity: (u64, u64),
    index_count: u32,
}

impl DynamicMesh {
    fn new(device: &wgpu::Device) -> Self {
        let capacity = (1024 * 1024, 256 * 1024);
        Self {
            vb: dynamic_buffer(device, "dynamic vertices", capacity.0, wgpu::BufferUsages::VERTEX),
            ib: dynamic_buffer(device, "dynamic indices", capacity.1, wgpu::BufferUsages::INDEX),
            capacity,
            index_count: 0,
        }
    }

    fn upload(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, mesh: &scene::Mesh) {
        self.index_count = 0;
        let vb_bytes: &[u8] = bytemuck::cast_slice(&mesh.vertices);
        let ib_bytes: &[u8] = bytemuck::cast_slice(&mesh.indices);
        if vb_bytes.is_empty() || ib_bytes.is_empty() {
            return;
        }
        if vb_bytes.len() as u64 > self.capacity.0 || ib_bytes.len() as u64 > self.capacity.1 {
            self.capacity.0 = self.capacity.0.max(vb_bytes.len() as u64 * 2);
            self.capacity.1 = self.capacity.1.max(ib_bytes.len() as u64 * 2);
            self.vb = dynamic_buffer(device, "dynamic vertices", self.capacity.0, wgpu::BufferUsages::VERTEX);
            self.ib = dynamic_buffer(device, "dynamic indices", self.capacity.1, wgpu::BufferUsages::INDEX);
        }
        queue.write_buffer(&self.vb, 0, vb_bytes);
        queue.write_buffer(&self.ib, 0, ib_bytes);
        self.index_count = mesh.indices.len() as u32;
    }

    fn draw<'a>(&'a self, pass: &mut wgpu::RenderPass<'a>) {
        if self.index_count == 0 {
            return;
        }
        pass.set_vertex_buffer(0, self.vb.slice(..));
        pass.set_index_buffer(self.ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.index_count, 0, 0..1);
    }
}

fn dynamic_buffer(device: &wgpu::Device, label: &str, size: u64, usage: wgpu::BufferUsages) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size,
        usage: usage | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

fn append_mesh(target: &mut scene::Mesh, extra: &scene::Mesh) {
    let offset = target.vertices.len() as u32;
    target.vertices.extend_from_slice(&extra.vertices);
    target.indices.extend(extra.indices.iter().map(|i| i + offset));
}

pub struct Renderer {
    rs: egui_wgpu::RenderState,
    pipeline: wgpu::RenderPipeline,
    global_pipeline: wgpu::RenderPipeline,
    fog_pipeline: wgpu::RenderPipeline,
    fog_global_pipeline: wgpu::RenderPipeline,
    shadow_pipeline: wgpu::RenderPipeline,
    shadow_view: wgpu::TextureView,
    shadow_bind_group: wgpu::BindGroup,
    uniforms: [wgpu::Buffer; 2],
    bind_groups: [wgpu::BindGroup; 2],
    static_vb: wgpu::Buffer,
    static_ib: wgpu::Buffer,
    static_index_count: u32,
    signs_vb: wgpu::Buffer,
    signs_ib: wgpu::Buffer,
    signs_index_count: u32,
    qr_posts_vb: wgpu::Buffer,
    qr_posts_ib: wgpu::Buffer,
    qr_posts_index_count: u32,
    route_vb: wgpu::Buffer,
    route_ib: wgpu::Buffer,
    route_index_count: u32,
    zones_vb: wgpu::Buffer,
    zones_ib: wgpu::Buffer,
    zones_index_count: u32,
    trail_points: Vec<(f32, f32)>,
    fog_vb: wgpu::Buffer,
    fog_ib: wgpu::Buffer,
    fog_index_count: u32,
    billboards: Vec<scene::BillboardSpec>,
    atlas_texture: wgpu::Texture,
    atlas_bind_group: wgpu::BindGroup,
    dynamic_global: DynamicMesh,
    overlays_global: DynamicMesh,
    dynamic_fpv: DynamicMesh,
    global: Target,
    fpv: Target,
    fpv_staging: wgpu::Buffer,
    fpv_staging_padded_row: u32,
    fpv_aspect: f32,
}

impl Drop for Renderer {
    fn drop(&mut self) {
        let mut egui_renderer = self.rs.renderer.write();
        egui_renderer.free_texture(&self.global.texture_id);
        egui_renderer.free_texture(&self.fpv.texture_id);
    }
}

fn vertex_layout() -> wgpu::VertexBufferLayout<'static> {
    const ATTRS: [wgpu::VertexAttribute; 4] =
        wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x4, 3 => Float32x2];
    wgpu::VertexBufferLayout {
        array_stride: size_of::<Vertex>() as wgpu::BufferAddress,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &ATTRS,
    }
}

impl Renderer {
    pub fn new(
        rs: &egui_wgpu::RenderState,
        static_mesh: &scene::Mesh,
        fpv: (u32, u32),
        atlas: &Atlas,
        signs_mesh: &scene::Mesh,
        billboards: &[scene::BillboardSpec],
        fog_mesh: &scene::Mesh,
        route_mesh: &scene::Mesh,
    ) -> Self {
        let device = &rs.device;
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scene shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });
        let bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("scene globals"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let shadow_res_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("shadow map resources"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                    count: None,
                },
            ],
        });
        let atlas_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("atlas resources"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("scene pipeline layout"),
            bind_group_layouts: &[&bind_group_layout, &shadow_res_layout, &atlas_layout],
            push_constant_ranges: &[],
        });
        let shadow_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow pipeline layout"),
            bind_group_layouts: &[&bind_group_layout],
            push_constant_ranges: &[],
        });
        let pipeline = create_scene_pipeline(
            device,
            &pipeline_layout,
            &shader,
            "scene pipeline",
            "vs_main",
            Some("fs_main"),
            true,
            wgpu::DepthBiasState::default(),
            1,
        );
        let global_pipeline = create_scene_pipeline(
            device,
            &pipeline_layout,
            &shader,
            "global scene pipeline msaa",
            "vs_main",
            Some("fs_main"),
            true,
            wgpu::DepthBiasState::default(),
            GLOBAL_MSAA_SAMPLES,
        );
        let fog_pipeline = create_scene_pipeline(
            device,
            &pipeline_layout,
            &shader,
            "fog pipeline",
            "vs_fog",
            Some("fs_fog"),
            false,
            wgpu::DepthBiasState::default(),
            1,
        );
        let fog_global_pipeline = create_scene_pipeline(
            device,
            &pipeline_layout,
            &shader,
            "global fog pipeline msaa",
            "vs_fog",
            Some("fs_fog"),
            false,
            wgpu::DepthBiasState::default(),
            GLOBAL_MSAA_SAMPLES,
        );
        let shadow_pipeline = create_scene_pipeline(
            device,
            &shadow_pipeline_layout,
            &shader,
            "shadow pipeline",
            "vs_shadow",
            None,
            true,
            wgpu::DepthBiasState { constant: 2, slope_scale: 2.0, clamp: 0.0 },
            1,
        );

        let shadow_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("shadow map"),
            size: wgpu::Extent3d { width: SHADOW_SIZE, height: SHADOW_SIZE, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let shadow_view = shadow_texture.create_view(&wgpu::TextureViewDescriptor::default());
        let shadow_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("shadow comparison sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });
        let shadow_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("shadow resources"),
            layout: &shadow_res_layout,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&shadow_view) },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&shadow_sampler) },
            ],
        });

        let uniforms = std::array::from_fn(|i| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(if i == 0 { "global globals" } else { "fpv globals" }),
                size: size_of::<Globals>() as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        });
        let bind_groups = std::array::from_fn(|i| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("scene globals bind group"),
                layout: &bind_group_layout,
                entries: &[wgpu::BindGroupEntry {
                    binding: 0,
                    resource: uniforms[i].as_entire_binding(),
                }],
            })
        });

        let atlas_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("procedural atlas"),
            size: wgpu::Extent3d { width: atlas.width, height: atlas.height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        rs.queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &atlas_texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &atlas.pixels,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(atlas.width * 4),
                rows_per_image: Some(atlas.height),
            },
            wgpu::Extent3d { width: atlas.width, height: atlas.height, depth_or_array_layers: 1 },
        );
        let atlas_view = atlas_texture.create_view(&wgpu::TextureViewDescriptor::default());
        let atlas_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("atlas sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let atlas_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("atlas resources"),
            layout: &atlas_layout,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&atlas_view) },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&atlas_sampler) },
            ],
        });

        let static_vb = create_buffer_init(device, "static vertices", bytemuck::cast_slice(&static_mesh.vertices), wgpu::BufferUsages::VERTEX);
        let static_ib = create_buffer_init(device, "static indices", bytemuck::cast_slice(&static_mesh.indices), wgpu::BufferUsages::INDEX);
        let dynamic_global = DynamicMesh::new(device);
        let overlays_global = DynamicMesh::new(device);
        let dynamic_fpv = DynamicMesh::new(device);
        let signs_vb = create_buffer_init(device, "sign vertices", bytemuck::cast_slice(&signs_mesh.vertices), wgpu::BufferUsages::VERTEX);
        let signs_ib = create_buffer_init(device, "sign indices", bytemuck::cast_slice(&signs_mesh.indices), wgpu::BufferUsages::INDEX);
        let fog_vb = create_buffer_init(device, "fog vertices", bytemuck::cast_slice(&fog_mesh.vertices), wgpu::BufferUsages::VERTEX);
        let fog_ib = create_buffer_init(device, "fog indices", bytemuck::cast_slice(&fog_mesh.indices), wgpu::BufferUsages::INDEX);
        let route_vb = create_buffer_init(device, "route vertices", bytemuck::cast_slice(&route_mesh.vertices), wgpu::BufferUsages::VERTEX);
        let route_ib = create_buffer_init(device, "route indices", bytemuck::cast_slice(&route_mesh.indices), wgpu::BufferUsages::INDEX);
        let zones_vb = create_buffer_init(device, "zone vertices", &[], wgpu::BufferUsages::VERTEX);
        let zones_ib = create_buffer_init(device, "zone indices", &[], wgpu::BufferUsages::INDEX);
        let qr_posts_vb = create_buffer_init(device, "qr post vertices", &[], wgpu::BufferUsages::VERTEX);
        let qr_posts_ib = create_buffer_init(device, "qr post indices", &[], wgpu::BufferUsages::INDEX);
        let fpv_bytes_per_row = fpv.0 * 4;
        let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let fpv_staging_padded_row = fpv_bytes_per_row.div_ceil(align) * align;
        let fpv_staging = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("fpv staging readback"),
            size: (fpv_staging_padded_row * fpv.1) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });

        Self {
            rs: rs.clone(),
            pipeline,
            global_pipeline,
            fog_pipeline,
            fog_global_pipeline,
            shadow_pipeline,
            shadow_view,
            shadow_bind_group,
            uniforms,
            bind_groups,
            static_vb,
            static_ib,
            static_index_count: static_mesh.indices.len() as u32,
            signs_vb,
            signs_ib,
            signs_index_count: signs_mesh.indices.len() as u32,
            qr_posts_vb,
            qr_posts_ib,
            qr_posts_index_count: 0,
            fog_vb,
            fog_ib,
            fog_index_count: fog_mesh.indices.len() as u32,
            route_vb,
            route_ib,
            route_index_count: route_mesh.indices.len() as u32,
            zones_vb,
            zones_ib,
            zones_index_count: 0,
            trail_points: Vec::new(),
            billboards: billboards.to_vec(),
            atlas_texture,
            atlas_bind_group,
            dynamic_global,
            overlays_global,
            dynamic_fpv,
            global: make_target(rs, 800, 500, GLOBAL_MSAA_SAMPLES),
            fpv: make_target(rs, fpv.0, fpv.1, 1),
            fpv_staging,
            fpv_staging_padded_row,
            fpv_aspect: fpv.0 as f32 / fpv.1 as f32,
        }
    }

    /// Updates the procedural texture atlas in place without recreating pipelines or clearing trails.
    pub fn update_atlas(&mut self, atlas: &Atlas) {
        self.rs.queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &self.atlas_texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &atlas.pixels,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(atlas.width * 4),
                rows_per_image: Some(atlas.height),
            },
            wgpu::Extent3d { width: atlas.width, height: atlas.height, depth_or_array_layers: 1 },
        );
    }

    /// Replaces the planned demo-route line mesh without rebuilding the renderer.
    pub fn update_route(&mut self, route_mesh: &scene::Mesh) {
        let device = &self.rs.device;
        self.route_vb = create_buffer_init(device, "route vertices", bytemuck::cast_slice(&route_mesh.vertices), wgpu::BufferUsages::VERTEX);
        self.route_ib = create_buffer_init(device, "route indices", bytemuck::cast_slice(&route_mesh.indices), wgpu::BufferUsages::INDEX);
        self.route_index_count = route_mesh.indices.len() as u32;
    }

    /// Replaces the optional zone/stop-box ground overlay mesh.
    pub fn update_zones(&mut self, zones_mesh: &scene::Mesh) {
        let device = &self.rs.device;
        self.zones_vb = create_buffer_init(device, "zone vertices", bytemuck::cast_slice(&zones_mesh.vertices), wgpu::BufferUsages::VERTEX);
        self.zones_ib = create_buffer_init(device, "zone indices", bytemuck::cast_slice(&zones_mesh.indices), wgpu::BufferUsages::INDEX);
        self.zones_index_count = zones_mesh.indices.len() as u32;
    }

    /// Replaces dynamic sign boards, QR posts and FPV billboard definitions in place.
    pub fn update_signs(
        &mut self,
        signs_mesh: &scene::Mesh,
        qr_posts_mesh: &scene::Mesh,
        billboards: &[scene::BillboardSpec],
    ) {
        let device = &self.rs.device;
        self.signs_vb = create_buffer_init(device, "sign vertices", bytemuck::cast_slice(&signs_mesh.vertices), wgpu::BufferUsages::VERTEX);
        self.signs_ib = create_buffer_init(device, "sign indices", bytemuck::cast_slice(&signs_mesh.indices), wgpu::BufferUsages::INDEX);
        self.signs_index_count = signs_mesh.indices.len() as u32;
        self.qr_posts_vb = create_buffer_init(device, "qr post vertices", bytemuck::cast_slice(&qr_posts_mesh.vertices), wgpu::BufferUsages::VERTEX);
        self.qr_posts_ib = create_buffer_init(device, "qr post indices", bytemuck::cast_slice(&qr_posts_mesh.indices), wgpu::BufferUsages::INDEX);
        self.qr_posts_index_count = qr_posts_mesh.indices.len() as u32;
        self.billboards = billboards.to_vec();
    }

    pub fn clear_trail(&mut self) {
        self.trail_points.clear();
    }

    pub fn global_texture(&self) -> egui::TextureId {
        self.global.texture_id
    }

    pub fn fpv_texture(&self) -> egui::TextureId {
        self.fpv.texture_id
    }

    fn ensure_global_size(&mut self, width: u32, height: u32) {
        if self.global.width == width && self.global.height == height {
            return;
        }
        {
            let mut egui_renderer = self.rs.renderer.write();
            egui_renderer.free_texture(&self.global.texture_id);
        }
        self.global = make_target(&self.rs, width, height, GLOBAL_MSAA_SAMPLES);
    }

    pub fn render(
        &mut self,
        global_size: (u32, u32),
        top_view: bool,
        camera: &OrbitCamera,
        arena: &Arena,
        arena_h: f32,
        frame: Option<&Frame>,
    ) {
        let mode = if top_view { CameraMode::TopOrtho } else { CameraMode::FreeOrbit };
        let top_state = TopViewState::initial(
            if arena.inner_width_m > 0.1 { arena.inner_width_m as f32 } else { 3.2 },
            if arena.inner_height_m > 0.1 { arena.inner_height_m as f32 } else { 2.4 },
        );
        self.render_with_options(
            global_size,
            mode,
            camera,
            &top_state,
            RenderOverlays::default(),
            arena,
            arena_h,
            frame,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_with_options(
        &mut self,
        global_size: (u32, u32),
        mode: CameraMode,
        camera: &OrbitCamera,
        top_state: &TopViewState,
        overlays: RenderOverlays,
        arena: &Arena,
        arena_h: f32,
        frame: Option<&Frame>,
    ) {
        let gsize = (global_size.0.max(64), global_size.1.max(64));
        self.ensure_global_size(gsize.0, gsize.1);

        let device = &self.rs.device;
        let queue = &self.rs.queue;

        // Global view includes the car + optional overlays; FPV excludes the car model and
        // billboards signs toward the FPV camera, matching the Three.js render layers.
        match frame {
            Some(frame) => {
                if frame.step == 0 {
                    self.trail_points.clear();
                }
                let p = (frame.x_m as f32, frame.y_m as f32);
                let moved = self
                    .trail_points
                    .last()
                    .map(|l| (l.0 - p.0).powi(2) + (l.1 - p.1).powi(2) > 0.00025)
                    .unwrap_or(true);
                if moved {
                    self.trail_points.push(p);
                    if self.trail_points.len() > 3000 {
                        self.trail_points.remove(0);
                    }
                }

                let global_actors = scene::build_dynamic(frame, arena_h, true);
                self.dynamic_global.upload(device, queue, &global_actors);

                let mut global_overlays = scene::Mesh::with_height(arena_h);
                if overlays.show_trail {
                    append_mesh(&mut global_overlays, &scene::build_trail(&self.trail_points, arena_h));
                }
                if overlays.show_tof {
                    append_mesh(&mut global_overlays, &scene::build_tof_fan(frame, arena_h));
                }
                if overlays.show_obb {
                    append_mesh(&mut global_overlays, &scene::build_vehicle_obb(frame, arena_h));
                }
                self.overlays_global.upload(device, queue, &global_overlays);

                let mut fpv_actors = scene::build_dynamic(frame, arena_h, false);
                let (_, fpv_eye, _, _) = fpv_camera(frame);
                let billboard_mesh = scene::build_billboards(&self.billboards, arena_h, fpv_eye.to_array());
                append_mesh(&mut fpv_actors, &billboard_mesh);
                self.dynamic_fpv.upload(device, queue, &fpv_actors);
            }
            None => {
                self.dynamic_global.index_count = 0;
                self.overlays_global.index_count = 0;
                self.dynamic_fpv.index_count = 0;
            }
        }

        let arena_w = if arena.inner_width_m > 0.1 { arena.inner_width_m as f32 } else { 3.2 };
        let arena_h_2d = if arena.inner_height_m > 0.1 { arena.inner_height_m as f32 } else { 2.4 };
        let aspect = gsize.0 as f32 / gsize.1 as f32;
        let (g_view_proj, g_eye) = match mode {
            CameraMode::TopOrtho => {
                let half_h = (1.80_f32 / aspect).max(1.38) * top_state.zoom;
                let half_w = half_h * aspect;
                let cx = top_state.center.x;
                let cz = top_state.center.y;
                let eye = Vec3::new(cx, 6.0, cz);
                let view = Mat4::look_at_rh(eye, Vec3::new(cx, 0.0, cz), Vec3::new(0.0, 0.0, -1.0));
                let proj = Mat4::orthographic_rh(-half_w, half_w, -half_h, half_h, 0.1, 20.0);
                (proj * view, eye)
            }
            CameraMode::FollowTop => {
                let (cx, cz) = match frame {
                    Some(f) => (f.x_3d as f32, f.z_3d as f32),
                    None => (arena_w * 0.5, arena_h_2d * 0.5),
                };
                let half_h = 0.78 * top_state.zoom;
                let half_w = half_h * aspect;
                let eye = Vec3::new(cx, 4.5, cz);
                let view = Mat4::look_at_rh(eye, Vec3::new(cx, 0.0, cz), Vec3::new(0.0, 0.0, -1.0));
                let proj = Mat4::orthographic_rh(-half_w, half_w, -half_h, half_h, 0.1, 20.0);
                (proj * view, eye)
            }
            CameraMode::FollowChase => {
                let (target, eye) = match frame {
                    Some(f) => {
                        let fx = f.yaw_rad.cos() as f32;
                        let fz = -f.yaw_rad.sin() as f32;
                        let dist = (camera.distance * 0.34).clamp(0.65, 2.2);
                        let tgt = Vec3::new(f.x_3d as f32 + fx * 0.25, 0.06, f.z_3d as f32 + fz * 0.25);
                        let eye = Vec3::new(
                            f.x_3d as f32 - fx * dist,
                            0.38 + dist * 0.36,
                            f.z_3d as f32 - fz * dist,
                        );
                        (tgt, eye)
                    }
                    None => (camera.target, camera.eye()),
                };
                let view = Mat4::look_at_rh(eye, target, Vec3::Y);
                let proj = Mat4::perspective_rh(48_f32.to_radians(), aspect, 0.05, 40.0);
                (proj * view, eye)
            }
            CameraMode::FreeOrbit => {
                // Pull the camera back on narrow panes so the whole 3.2 m arena stays in frame.
                let mut view_camera = *camera;
                view_camera.distance *= (1.17 / aspect).max(1.0);
                let eye = view_camera.eye();
                let view = Mat4::look_at_rh(eye, view_camera.target, Vec3::Y);
                let proj = Mat4::perspective_rh(46_f32.to_radians(), aspect, 0.05, 40.0);
                (proj * view, eye)
            }
        };

        let fog_visible = frame.map(|f| f.fog_enabled).unwrap_or(true);
        let sky = hex_or(arena.sky_color.as_str(), (30, 41, 59));
        let fpv_clear = wgpu::Color {
            r: sky[0] as f64,
            g: sky[1] as f64,
            b: sky[2] as f64,
            a: 1.0,
        };
        let g_bg = color_linear(11, 12, 15);
        let global_clear = wgpu::Color {
            r: g_bg[0] as f64,
            g: g_bg[1] as f64,
            b: g_bg[2] as f64,
            a: 1.0,
        };
        // Lighting rig mirrored from the Three.js scene: key directional light + fill + hemisphere.
        let light_pos = Vec3::new(1.8, 3.8, 1.4);
        let light_target = Vec3::new(1.6, 0.0, 1.2);
        let key_dir = (light_pos - light_target).normalize();
        let fill_dir = Vec3::new(1.0, 3.0, -1.5).normalize();
        let light_view = Mat4::look_at_rh(light_pos, light_target, Vec3::Y);
        let light_proj = Mat4::orthographic_rh(-2.2, 2.2, -2.0, 2.0, 0.5, 10.0);
        let light_vp = light_proj * light_view;
        let light_dir = [key_dir.x, key_dir.y, key_dir.z, 0.0];
        let light_dir2 = [fill_dir.x, fill_dir.y, fill_dir.z, 0.0];

        // 1. Shadow depth pass (own submit so uniform writes never race the main passes).
        queue.write_buffer(
            &self.uniforms[0],
            0,
            bytemuck::bytes_of(&Globals {
                view_proj: light_vp.to_cols_array_2d(),
                light_view_proj: light_vp.to_cols_array_2d(),
                light_dir,
                light_dir2,
                fog_color: color_linear(238, 244, 248),
                camera_pos: [0.0, 0.0, 0.0, 1.0],
                fog: [0.0, 0.0, 0.0, 0.0],
            }),
        );
        {
            let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("shadow encoder"),
            });
            {
                let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("shadow pass"),
                    color_attachments: &[],
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view: &self.shadow_view,
                        depth_ops: Some(wgpu::Operations {
                            load: wgpu::LoadOp::Clear(1.0),
                            store: wgpu::StoreOp::Store,
                        }),
                        stencil_ops: None,
                    }),
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                self.draw_shadow(&mut pass, false);
            }
            queue.submit(Some(encoder.finish()));
        }

        // 2. Main passes.
        queue.write_buffer(
            &self.uniforms[0],
            0,
            bytemuck::bytes_of(&Globals {
                view_proj: g_view_proj.to_cols_array_2d(),
                light_view_proj: light_vp.to_cols_array_2d(),
                light_dir,
                light_dir2,
                fog_color: color_linear(238, 244, 248),
                camera_pos: [g_eye.x, g_eye.y, g_eye.z, 1.0],
                fog: [0.0, 0.0, 1.0, 0.0],
            }),
        );

        let (fpv_vp, fpv_eye, fog_density, fog_color) = match frame {
            Some(f) => fpv_camera(f),
            None => {
                let eye = Vec3::new(arena_w * 0.5, 1.4, arena_h_2d + 0.6);
                let view = Mat4::look_at_rh(eye, Vec3::new(arena_w * 0.5, 0.0, arena_h_2d * 0.5), Vec3::Y);
                let proj = Mat4::perspective_rh(68_f32.to_radians(), self.fpv_aspect, 0.03, 15.0);
                (proj * view, eye, 0.0, color_linear(238, 244, 248))
            }
        };
        queue.write_buffer(
            &self.uniforms[1],
            0,
            bytemuck::bytes_of(&Globals {
                view_proj: fpv_vp.to_cols_array_2d(),
                light_view_proj: light_vp.to_cols_array_2d(),
                light_dir,
                light_dir2,
                fog_color,
                camera_pos: [fpv_eye.x, fpv_eye.y, fpv_eye.z, 1.0],
                fog: [fog_density, if fog_density > 0.0 { 1.0 } else { 0.0 }, 0.0, 0.0],
            }),
        );

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("scene encoder"),
        });
        {
            let (g_color_view, g_resolve_target) = match self.global.msaa_color_view.as_ref() {
                Some(msaa_view) => (msaa_view, Some(&self.global.view)),
                None => (&self.global.view, None),
            };
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("global viewport"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: g_color_view,
                    resolve_target: g_resolve_target,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(global_clear),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.global.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            self.draw(&mut pass, 0, fog_visible, overlays);
        }
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("fpv viewport"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.fpv.view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(fpv_clear),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.fpv.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            self.draw(&mut pass, 1, fog_visible, overlays);
        }
        queue.submit(Some(encoder.finish()));
    }

    /// Lightweight offscreen FPV-only render for headless closed-loop evaluation.
    /// Skips transforming/uploading the 53k-vert global C1 car mesh and the 4x MSAA global viewport.
    pub fn render_fpv_only(&mut self, arena: &Arena, arena_h: f32, frame: &Frame) {
        let device = &self.rs.device;
        let queue = &self.rs.queue;

        let mut fpv_actors = scene::build_dynamic(frame, arena_h, false);
        let (fpv_vp, fpv_eye, fog_density, fog_color) = fpv_camera(frame);
        let billboard_mesh = scene::build_billboards(&self.billboards, arena_h, fpv_eye.to_array());
        append_mesh(&mut fpv_actors, &billboard_mesh);
        self.dynamic_fpv.upload(device, queue, &fpv_actors);

        let fog_visible = frame.fog_enabled;
        let sky = hex_or(arena.sky_color.as_str(), (30, 41, 59));
        let fpv_clear = wgpu::Color {
            r: sky[0] as f64,
            g: sky[1] as f64,
            b: sky[2] as f64,
            a: 1.0,
        };
        let light_pos = Vec3::new(1.8, 3.8, 1.4);
        let light_target = Vec3::new(1.6, 0.0, 1.2);
        let key_dir = (light_pos - light_target).normalize();
        let fill_dir = Vec3::new(1.0, 3.0, -1.5).normalize();
        let light_view = Mat4::look_at_rh(light_pos, light_target, Vec3::Y);
        let light_proj = Mat4::orthographic_rh(-2.2, 2.2, -2.0, 2.0, 0.5, 10.0);
        let light_vp = light_proj * light_view;
        let light_dir = [key_dir.x, key_dir.y, key_dir.z, 0.0];
        let light_dir2 = [fill_dir.x, fill_dir.y, fill_dir.z, 0.0];

        queue.write_buffer(
            &self.uniforms[0],
            0,
            bytemuck::bytes_of(&Globals {
                view_proj: light_vp.to_cols_array_2d(),
                light_view_proj: light_vp.to_cols_array_2d(),
                light_dir,
                light_dir2,
                fog_color: color_linear(238, 244, 248),
                camera_pos: [0.0, 0.0, 0.0, 1.0],
                fog: [0.0, 0.0, 0.0, 0.0],
            }),
        );
        {
            let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("fpv shadow encoder"),
            });
            {
                let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("fpv shadow pass"),
                    color_attachments: &[],
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view: &self.shadow_view,
                        depth_ops: Some(wgpu::Operations {
                            load: wgpu::LoadOp::Clear(1.0),
                            store: wgpu::StoreOp::Store,
                        }),
                        stencil_ops: None,
                    }),
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                self.draw_shadow(&mut pass, true);
            }
            queue.submit(Some(encoder.finish()));
        }

        queue.write_buffer(
            &self.uniforms[1],
            0,
            bytemuck::bytes_of(&Globals {
                view_proj: fpv_vp.to_cols_array_2d(),
                light_view_proj: light_vp.to_cols_array_2d(),
                light_dir,
                light_dir2,
                fog_color,
                camera_pos: [fpv_eye.x, fpv_eye.y, fpv_eye.z, 1.0],
                fog: [fog_density, if fog_density > 0.0 { 1.0 } else { 0.0 }, 0.0, 0.0],
            }),
        );
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("fpv only encoder"),
        });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("fpv viewport"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.fpv.view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(fpv_clear),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.fpv.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            self.draw(&mut pass, 1, fog_visible, RenderOverlays::default());
        }
        queue.submit(Some(encoder.finish()));
    }

    fn draw_shadow<'a>(&'a self, pass: &mut wgpu::RenderPass<'a>, use_fpv_dynamic: bool) {
        pass.set_pipeline(&self.shadow_pipeline);
        pass.set_bind_group(0, &self.bind_groups[0], &[]);
        pass.set_vertex_buffer(0, self.static_vb.slice(..));
        pass.set_index_buffer(self.static_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.static_index_count, 0, 0..1);
        pass.set_vertex_buffer(0, self.signs_vb.slice(..));
        pass.set_index_buffer(self.signs_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.signs_index_count, 0, 0..1);
        if self.qr_posts_index_count > 0 {
            pass.set_vertex_buffer(0, self.qr_posts_vb.slice(..));
            pass.set_index_buffer(self.qr_posts_ib.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..self.qr_posts_index_count, 0, 0..1);
        }
        if use_fpv_dynamic {
            self.dynamic_fpv.draw(pass);
        } else {
            self.dynamic_global.draw(pass);
        }
    }

    fn draw<'a>(&'a self, pass: &mut wgpu::RenderPass<'a>, swap: usize, fog_visible: bool, overlays: RenderOverlays) {
        pass.set_pipeline(if swap == 0 { &self.global_pipeline } else { &self.pipeline });
        pass.set_bind_group(0, &self.bind_groups[swap], &[]);
        pass.set_bind_group(1, &self.shadow_bind_group, &[]);
        pass.set_bind_group(2, &self.atlas_bind_group, &[]);
        pass.set_vertex_buffer(0, self.static_vb.slice(..));
        pass.set_index_buffer(self.static_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.static_index_count, 0, 0..1);
        if swap == 0 {
            pass.set_vertex_buffer(0, self.signs_vb.slice(..));
            pass.set_index_buffer(self.signs_ib.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..self.signs_index_count, 0, 0..1);
            if self.qr_posts_index_count > 0 {
                pass.set_vertex_buffer(0, self.qr_posts_vb.slice(..));
                pass.set_index_buffer(self.qr_posts_ib.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..self.qr_posts_index_count, 0, 0..1);
            }
            if overlays.show_zones && self.zones_index_count > 0 {
                pass.set_vertex_buffer(0, self.zones_vb.slice(..));
                pass.set_index_buffer(self.zones_ib.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..self.zones_index_count, 0, 0..1);
            }
            if overlays.show_route && self.route_index_count > 0 {
                pass.set_vertex_buffer(0, self.route_vb.slice(..));
                pass.set_index_buffer(self.route_ib.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..self.route_index_count, 0, 0..1);
            }
            self.dynamic_global.draw(pass);
            self.overlays_global.draw(pass);
        } else {
            if self.qr_posts_index_count > 0 {
                pass.set_vertex_buffer(0, self.qr_posts_vb.slice(..));
                pass.set_index_buffer(self.qr_posts_ib.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..self.qr_posts_index_count, 0, 0..1);
            }
            self.dynamic_fpv.draw(pass);
        }
        if fog_visible && self.fog_index_count > 0 {
            // Translucent fog curtains after opaque geometry, without depth writes.
            pass.set_pipeline(if swap == 0 { &self.fog_global_pipeline } else { &self.fog_pipeline });
            pass.set_bind_group(0, &self.bind_groups[swap], &[]);
            pass.set_bind_group(1, &self.shadow_bind_group, &[]);
            pass.set_bind_group(2, &self.atlas_bind_group, &[]);
            pass.set_vertex_buffer(0, self.fog_vb.slice(..));
            pass.set_index_buffer(self.fog_ib.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..self.fog_index_count, 0, 0..1);
        }
    }

    /// GPU readback of the 720x540 FPV view encoded as JPEG (used as A-board camera input).
    pub fn capture_fpv_jpeg(&self) -> Option<Vec<u8>> {
        self.capture_target_jpeg(&self.fpv, 72, 0.0)
    }

    /// FPV JPEG as uploaded to the virtual A-board camera. Mirrors the legacy upload path
    /// which composited the DOM fog overlay onto the canvas before encoding.
    pub fn capture_fpv_upload_jpeg(&self, fog_enabled: bool, fog_alpha: f32) -> Option<Vec<u8>> {
        let overlay = if fog_enabled { (fog_alpha * 0.60).min(0.58) } else { 0.0 };
        self.capture_target_jpeg(&self.fpv, 72, overlay)
    }

    /// Reuses the pre-allocated staging buffer to read back tight RGBA8 pixels from FPV.
    pub fn capture_fpv_raw(&self) -> Option<(Vec<u8>, u32, u32)> {
        let device = &self.rs.device;
        let queue = &self.rs.queue;
        let width = self.fpv.width;
        let height = self.fpv.height;
        let bytes_per_row = width * 4;
        let padded_row = self.fpv_staging_padded_row;
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("fpv staging readback encoder"),
        });
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &self.fpv.color,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &self.fpv_staging,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_row),
                    rows_per_image: Some(height),
                },
            },
            wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
        );
        queue.submit(Some(encoder.finish()));

        let slice = self.fpv_staging.slice(..);
        let (tx, rx) = mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |res| {
            let _ = tx.send(res);
        });
        let _ = device.poll(wgpu::Maintain::Wait);
        rx.recv().ok()?.ok()?;
        let data = slice.get_mapped_range();
        let mut rgba = Vec::with_capacity((bytes_per_row * height) as usize);
        for row in 0..height as usize {
            let start = row * padded_row as usize;
            rgba.extend_from_slice(&data[start..start + bytes_per_row as usize]);
        }
        drop(data);
        self.fpv_staging.unmap();
        Some((rgba, width, height))
    }

    /// Readback of the main viewport, used by headless visual regression checks and snapshots.
    pub fn capture_global_jpeg(&self) -> Option<Vec<u8>> {
        self.capture_target_jpeg(&self.global, 88, 0.0)
    }

    fn capture_target_jpeg(&self, target: &Target, quality: u8, overlay: f32) -> Option<Vec<u8>> {
        let device = &self.rs.device;
        let queue = &self.rs.queue;
        let width = target.width;
        let height = target.height;
        let bytes_per_row = width * 4;
        let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let padded_row = bytes_per_row.div_ceil(align) * align;
        let buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("viewport readback"),
            size: (padded_row * height) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("viewport readback encoder"),
        });
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &target.color,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &buffer,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_row),
                    rows_per_image: Some(height),
                },
            },
            wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
        );
        queue.submit(Some(encoder.finish()));

        let slice = buffer.slice(..);
        let (tx, rx) = mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |res| {
            let _ = tx.send(res);
        });
        let _ = device.poll(wgpu::Maintain::Wait);
        rx.recv().ok()?.ok()?;
        let data = slice.get_mapped_range();
        let mut rgb = Vec::with_capacity((width * height * 3) as usize);
        for row in 0..height as usize {
            let start = row * padded_row as usize;
            let line = &data[start..start + bytes_per_row as usize];
            for px in line.chunks_exact(4) {
                if overlay > 0.005 {
                    let a = overlay;
                    let blend = |src: u8, veil: f32| ((src as f32) * (1.0 - a) + veil * a).round() as u8;
                    rgb.push(blend(px[0], 241.0));
                    rgb.push(blend(px[1], 246.0));
                    rgb.push(blend(px[2], 250.0));
                } else {
                    rgb.extend_from_slice(&px[..3]);
                }
            }
        }
        drop(data);
        buffer.unmap();
        let mut jpeg = Vec::new();
        let mut enc = JpegEncoder::new_with_quality(&mut jpeg, quality);
        enc.encode(&rgb, width, height, ExtendedColorType::Rgb8).ok()?;
        Some(jpeg)
    }
}

fn make_target(rs: &egui_wgpu::RenderState, width: u32, height: u32, sample_count: u32) -> Target {
    let device = &rs.device;
    let color = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("viewport color"),
        size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8UnormSrgb,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT
            | wgpu::TextureUsages::TEXTURE_BINDING
            | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = color.create_view(&wgpu::TextureViewDescriptor::default());
    let msaa_color_view = if sample_count > 1 {
        let msaa_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("viewport color msaa"),
            size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        Some(msaa_tex.create_view(&wgpu::TextureViewDescriptor::default()))
    } else {
        None
    };
    let depth = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("viewport depth"),
        size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Depth32Float,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    });
    let depth_view = depth.create_view(&wgpu::TextureViewDescriptor::default());
    let texture_id = rs
        .renderer
        .write()
        .register_native_texture(device, &view, wgpu::FilterMode::Linear);
    Target { color, view, msaa_color_view, depth_view, texture_id, width, height }
}

fn create_buffer_init(
    device: &wgpu::Device,
    label: &str,
    contents: &[u8],
    usage: wgpu::BufferUsages,
) -> wgpu::Buffer {
    use wgpu::util::DeviceExt;
    if contents.is_empty() {
        // wgpu rejects zero-sized buffers; unused meshes still need a valid binding.
        return device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: 4,
            usage,
            mapped_at_creation: false,
        });
    }
    device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some(label),
        contents,
        usage,
    })
}

#[allow(clippy::too_many_arguments)]
fn create_scene_pipeline(
    device: &wgpu::Device,
    layout: &wgpu::PipelineLayout,
    shader: &wgpu::ShaderModule,
    label: &str,
    vs_entry: &str,
    fs_entry: Option<&str>,
    depth_write: bool,
    depth_bias: wgpu::DepthBiasState,
    sample_count: u32,
) -> wgpu::RenderPipeline {
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(label),
        layout: Some(layout),
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some(vs_entry),
            compilation_options: Default::default(),
            buffers: &[vertex_layout()],
        },
        fragment: fs_entry.map(|entry| wgpu::FragmentState {
            module: shader,
            entry_point: Some(entry),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format: wgpu::TextureFormat::Rgba8UnormSrgb,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            strip_index_format: None,
            front_face: wgpu::FrontFace::Ccw,
            cull_mode: None,
            unclipped_depth: false,
            polygon_mode: wgpu::PolygonMode::Fill,
            conservative: false,
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: wgpu::TextureFormat::Depth32Float,
            depth_write_enabled: depth_write,
            depth_compare: wgpu::CompareFunction::Less,
            stencil: wgpu::StencilState::default(),
            bias: depth_bias,
        }),
        multisample: wgpu::MultisampleState {
            count: sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        },
        multiview: None,
        cache: None,
    })
}

fn hex_or(hex: &str, fallback: (u8, u8, u8)) -> [f32; 4] {
    if hex.trim_start_matches('#').len() >= 6 {
        hex_linear(hex)
    } else {
        color_linear(fallback.0, fallback.1, fallback.2)
    }
}

fn fpv_camera(frame: &Frame) -> (Mat4, Vec3, f32, [f32; 4]) {
    let fx = frame.yaw_rad.cos() as f32;
    let fz = -frame.yaw_rad.sin() as f32;
    let cam_x = frame.x_3d as f32 + 0.145 * fx;
    let cam_z = frame.z_3d as f32 + 0.145 * fz;
    let cam_y = 0.105 + frame.bump_heave_m as f32;
    let pitch = (-1.0_f32 + frame.bump_pitch_deg as f32).to_radians();
    let roll = (frame.bump_roll_deg as f32).to_radians();
    let look_dist = 1.4_f32;
    let look_y = cam_y + look_dist * pitch.tan();
    let eye = Vec3::new(cam_x, cam_y, cam_z);
    let target = Vec3::new(cam_x + look_dist * fx, look_y, cam_z + look_dist * fz);
    let up = Vec3::new(-fz * roll.sin(), roll.cos(), fx * roll.sin());
    let view = Mat4::look_at_rh(eye, target, up);
    let proj = Mat4::perspective_rh(68_f32.to_radians(), FPV_W as f32 / FPV_H as f32, 0.03, 15.0);
    let fog_density = if frame.fog_enabled && frame.fog_alpha > 0.02 {
        0.35 + frame.fog_alpha as f32 * 2.7
    } else {
        0.0
    };
    (proj * view, eye, fog_density, color_linear(238, 244, 248))
}

#[cfg(test)]
mod tests {
    use super::*;


    #[test]
    fn shadow_projection_covers_arena_and_car() {
        let light_pos = Vec3::new(1.8, 3.8, 1.4);
        let target = Vec3::new(1.6, 0.0, 1.2);
        let view = Mat4::look_at_rh(light_pos, target, Vec3::Y);
        let proj = Mat4::orthographic_rh(-2.2, 2.2, -2.0, 2.0, 0.5, 10.0);
        let vp = proj * view;
        for point in [
            Vec3::new(1.0, 0.0, 1.2),
            Vec3::new(1.0, 0.0, 1.21),
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(3.2, 0.0, 2.4),
            Vec3::new(1.0, 0.07, 1.2),
        ] {
            let clip = vp * point.extend(1.0);
            let ndc = clip.truncate() / clip.w;
            println!("point {point:?} -> ndc {ndc:?}");
            assert!(ndc.x > -1.0 && ndc.x < 1.0);
            assert!(ndc.y > -1.0 && ndc.y < 1.0);
            assert!(ndc.z > 0.0 && ndc.z < 1.0);
        }
    }

    #[test]
    fn orbit_camera_keeps_distance_and_clamps_zoom() {
        let mut cam = OrbitCamera::initial(3.2, 2.4);
        let initial = cam.eye().distance(cam.target);
        assert!((initial - cam.distance).abs() < 1e-4);
        cam.zoom(-1000.0);
        assert!(cam.distance >= 9.0 - 1e-4);
        cam.zoom(1000.0);
        assert!((cam.distance - 0.9).abs() < 1e-4);
        cam.orbit(100.0, 100.0);
        assert!(cam.pitch <= 1.5 && cam.pitch >= 0.12);
    }

    #[test]
    fn camera_pan_top_state_and_presets_stay_bounded() {
        let mut cam = OrbitCamera::initial(3.2, 2.4);
        let before = cam.target;
        cam.pan(120.0, -60.0);
        assert_ne!(cam.target, before);
        cam.pan(1e6, 1e6);
        assert!(cam.target.x >= -0.8 && cam.target.x <= 4.0);
        assert!(cam.target.z >= -0.8 && cam.target.z <= 3.2);

        let fog = OrbitCamera::from_preset(CameraPreset::FogZone, 3.2, 2.4);
        assert!(fog.distance < cam.distance);

        let mut top = TopViewState::initial(3.2, 2.4);
        top.zoom_by(100.0);
        assert!((top.zoom - 0.35).abs() < 1e-4);
        top.zoom_by(-100.0);
        assert!((top.zoom - 2.5).abs() < 1e-4);
        top.pan(50.0, -40.0, 600.0, 1.5);
        assert_ne!(top.center, Vec2::new(1.6, 1.2));
    }
}
