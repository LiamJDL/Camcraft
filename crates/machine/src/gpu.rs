//! The machine view's drawing: every body of the scene and the tool path, lit, into an off-screen picture (4x
//! multisampled, resolved to sRGB) that the window shows or a PNG keeps.
//! Provenance: our own; the wgpu render-to-texture pattern of its public examples, a look-at camera and a perspective
//! projection as in any graphics text.

use std::borrow::Cow;
use std::num::NonZeroU64;

use wgpu::util::DeviceExt;

use crate::mesh::{cross, dot, norm, sub, Xf, V};
use crate::scene::Scene;

const SHADER: &str = r"
struct Globals { view_proj: mat4x4<f32>, eye: vec4<f32> };
struct Obj { model: mat4x4<f32>, color: vec4<f32> };
@group(0) @binding(0) var<uniform> g: Globals;
@group(1) @binding(0) var<uniform> o: Obj;

struct MeshOut { @builtin(position) pos: vec4<f32>, @location(0) n: vec3<f32>, @location(1) w: vec3<f32> };
@vertex fn vs_mesh(@location(0) p: vec3<f32>, @location(1) n: vec3<f32>) -> MeshOut {
  var out: MeshOut;
  let wp = o.model * vec4<f32>(p, 1.0);
  out.pos = g.view_proj * wp;
  out.n = (o.model * vec4<f32>(n, 0.0)).xyz;
  out.w = wp.xyz;
  return out;
}
@fragment fn fs_mesh(i: MeshOut) -> @location(0) vec4<f32> {
  let n = normalize(i.n);
  let v = normalize(g.eye.xyz - i.w);
  let key = normalize(v + vec3<f32>(0.25, 0.15, 0.6));
  let d = abs(dot(n, key));
  let rim = 0.06 * pow(1.0 - abs(dot(n, v)), 2.0);
  return vec4<f32>(o.color.rgb * (0.28 + 0.72 * d) + vec3<f32>(rim), o.color.a);
}
struct LineOut { @builtin(position) pos: vec4<f32>, @location(0) c: vec4<f32> };
@vertex fn vs_line(@location(0) p: vec3<f32>, @location(1) c: vec4<f32>) -> LineOut {
  var out: LineOut;
  out.pos = g.view_proj * (o.model * vec4<f32>(p, 1.0));
  out.c = c * o.color;
  return out;
}
@fragment fn fs_line(i: LineOut) -> @location(0) vec4<f32> { return i.c; }
";

pub type M4 = [[f32; 4]; 4];
const MSAA: u32 = 4;
const COLOR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const STRIDE: u64 = 256;

pub fn m4_of(x: &Xf) -> M4 {
    let r = &x.r;
    [
        [r[0][0] as f32, r[1][0] as f32, r[2][0] as f32, 0.0],
        [r[0][1] as f32, r[1][1] as f32, r[2][1] as f32, 0.0],
        [r[0][2] as f32, r[1][2] as f32, r[2][2] as f32, 0.0],
        [x.t[0] as f32, x.t[1] as f32, x.t[2] as f32, 1.0],
    ]
}

fn m4_mul(a: &M4, b: &M4) -> M4 {
    let mut c = [[0.0f32; 4]; 4];
    for j in 0..4 {
        for i in 0..4 {
            c[j][i] = (0..4).map(|k| a[k][i] * b[j][k]).sum();
        }
    }
    c
}

/// A colour given as seen on screen, made linear for the sRGB target.
pub fn lin(c: [f32; 4]) -> [f32; 4] {
    [c[0].powf(2.2), c[1].powf(2.2), c[2].powf(2.2), c[3]]
}

/// An orbit camera round `target`, Z up: `yaw` from +X toward +Y, `pitch` up from level, radians; `dist` in mm.
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub target: V,
    pub yaw: f64,
    pub pitch: f64,
    pub dist: f64,
}

impl Default for Camera {
    fn default() -> Self {
        Camera { target: [0.0, 0.0, 80.0], yaw: -1.15, pitch: 0.42, dist: 1700.0 }
    }
}

impl Camera {
    #[must_use]
    pub fn eye(&self) -> V {
        let (cp, sp) = (self.pitch.cos(), self.pitch.sin());
        [self.target[0] + self.dist * cp * self.yaw.cos(), self.target[1] + self.dist * cp * self.yaw.sin(), self.target[2] + self.dist * sp]
    }

    fn view_proj(&self, aspect: f64) -> M4 {
        let e = self.eye();
        let f = sub(self.target, e);
        let f = [f[0] / norm(f), f[1] / norm(f), f[2] / norm(f)];
        let s = cross(f, [0.0, 0.0, 1.0]);
        let s = [s[0] / norm(s), s[1] / norm(s), s[2] / norm(s)];
        let u = cross(s, f);
        let c = |x: f64| x as f32;
        let view: M4 = [
            [c(s[0]), c(u[0]), c(-f[0]), 0.0],
            [c(s[1]), c(u[1]), c(-f[1]), 0.0],
            [c(s[2]), c(u[2]), c(-f[2]), 0.0],
            [c(-dot(s, e)), c(-dot(u, e)), c(dot(f, e)), 1.0],
        ];
        let (near, far) = ((self.dist * 0.02).max(1.0), self.dist * 10.0 + 6000.0);
        let fy = 1.0 / (15f64.to_radians()).tan();
        let proj: M4 = [
            [c(fy / aspect), 0.0, 0.0, 0.0],
            [0.0, c(fy), 0.0, 0.0],
            [0.0, 0.0, c(far / (near - far)), -1.0],
            [0.0, 0.0, c(near * far / (near - far)), 0.0],
        ];
        m4_mul(&proj, &view)
    }

    pub fn orbit(&mut self, dx: f64, dy: f64) {
        self.yaw -= dx * 0.008;
        self.pitch = (self.pitch + dy * 0.008).clamp(-1.5, 1.5);
    }

    pub fn pan(&mut self, dx: f64, dy: f64) {
        let e = self.eye();
        let f = sub(self.target, e);
        let s = cross(f, [0.0, 0.0, 1.0]);
        let s = [s[0] / norm(s), s[1] / norm(s), s[2] / norm(s)];
        let u = cross(s, [f[0] / norm(f), f[1] / norm(f), f[2] / norm(f)]);
        let k = self.dist * 0.0012;
        for i in 0..3 {
            self.target[i] += (-s[i] * dx + u[i] * dy) * k;
        }
    }
}

pub enum What {
    Body(usize),
    /// Vertices `from..to` of the tool path.
    Trace(u32, u32),
}

pub struct Draw {
    pub what: What,
    pub model: M4,
    pub color: [f32; 4],
}

struct Target {
    size: [u32; 2],
    color: wgpu::Texture,
    color_view: wgpu::TextureView,
    /// The same picture read as plain bytes: egui takes a texture's values as already gamma-encoded.
    shown: wgpu::TextureView,
    msaa: wgpu::TextureView,
    depth: wgpu::TextureView,
}

pub struct Gpu {
    pub(crate) device: wgpu::Device,
    queue: wgpu::Queue,
    mesh: wgpu::RenderPipeline,
    clear: wgpu::RenderPipeline,
    lines: wgpu::RenderPipeline,
    globals: wgpu::Buffer,
    globals_bg: wgpu::BindGroup,
    obj_layout: wgpu::BindGroupLayout,
    objs: wgpu::Buffer,
    objs_bg: wgpu::BindGroup,
    objs_cap: u64,
    bodies: Vec<(wgpu::Buffer, u32)>,
    trace: Option<(wgpu::Buffer, u32)>,
    target: Option<Target>,
}

/// A body's triangles as a vertex buffer (position, flat normal) and its vertex count.
fn body_buffer(device: &wgpu::Device, tris: &[crate::mesh::Tri]) -> (wgpu::Buffer, u32) {
    let mut v = Vec::with_capacity(tris.len() * 18);
    for t in tris {
        let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
        let l = norm(n).max(1e-30);
        for p in t {
            v.extend([p[0] as f32, p[1] as f32, p[2] as f32, (n[0] / l) as f32, (n[1] / l) as f32, (n[2] / l) as f32]);
        }
    }
    let buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: None, contents: &f32_bytes(&v), usage: wgpu::BufferUsages::VERTEX });
    (buf, u32::try_from(tris.len() * 3).unwrap_or(u32::MAX))
}

fn f32_bytes(v: &[f32]) -> Vec<u8> {
    v.iter().flat_map(|x| x.to_le_bytes()).collect()
}

impl Gpu {
    pub fn new(device: wgpu::Device, queue: wgpu::Queue, scene: &Scene, trace: &[f32]) -> Gpu {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("machine"), source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(SHADER)) });
        let layout = |dynamic: bool| {
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: None,
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: dynamic, min_binding_size: NonZeroU64::new(80) },
                    count: None,
                }],
            })
        };
        let (glob_layout, obj_layout) = (layout(false), layout(true));
        let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&glob_layout), Some(&obj_layout)], immediate_size: 0 });
        let pipe = |vs: &str, fs: &str, attrs: &[wgpu::VertexAttribute], stride: u64, topo: wgpu::PrimitiveTopology, write: bool, blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: None,
                layout: Some(&pl),
                vertex: wgpu::VertexState {
                    module: &module,
                    entry_point: Some(vs),
                    buffers: &[Some(wgpu::VertexBufferLayout { array_stride: stride, step_mode: wgpu::VertexStepMode::Vertex, attributes: attrs })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                primitive: wgpu::PrimitiveState { topology: topo, ..wgpu::PrimitiveState::default() },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH,
                    depth_write_enabled: Some(write),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState { count: MSAA, mask: !0, alpha_to_coverage_enabled: false },
                fragment: Some(wgpu::FragmentState {
                    module: &module,
                    entry_point: Some(fs),
                    targets: &[Some(wgpu::ColorTargetState { format: COLOR, blend, write_mask: wgpu::ColorWrites::ALL })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let mesh_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3];
        let line_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x4];
        let tri = wgpu::PrimitiveTopology::TriangleList;
        let mesh = pipe("vs_mesh", "fs_mesh", &mesh_attrs, 24, tri, true, None);
        let clear = pipe("vs_mesh", "fs_mesh", &mesh_attrs, 24, tri, false, Some(wgpu::BlendState::ALPHA_BLENDING));
        let lines = pipe("vs_line", "fs_line", &line_attrs, 28, wgpu::PrimitiveTopology::LineList, true, None);
        let globals = device.create_buffer(&wgpu::BufferDescriptor { label: None, size: STRIDE, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        let bind = |layout: &wgpu::BindGroupLayout, buf: &wgpu::Buffer| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: None,
                layout,
                entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding { buffer: buf, offset: 0, size: NonZeroU64::new(80) }) }],
            })
        };
        let globals_bg = bind(&glob_layout, &globals);
        let objs_cap = scene.bodies.len() as u64 + 8;
        let objs = device.create_buffer(&wgpu::BufferDescriptor { label: None, size: objs_cap * STRIDE, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        let objs_bg = bind(&obj_layout, &objs);
        let bodies = scene.bodies.iter().map(|b| body_buffer(&device, &b.bvh.tris)).collect();
        let trace = (!trace.is_empty()).then(|| {
            (device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: None, contents: &f32_bytes(trace), usage: wgpu::BufferUsages::VERTEX }), (trace.len() / 7) as u32)
        });
        Gpu { device, queue, mesh, clear, lines, globals, globals_bg, obj_layout, objs, objs_bg, objs_cap, bodies, trace, target: None }
    }

    /// Draws body `b` with these triangles from now on (the stock as it is cut).
    pub fn set_body(&mut self, b: usize, tris: &[crate::mesh::Tri]) {
        if b < self.bodies.len() {
            self.bodies[b] = body_buffer(&self.device, tris);
        }
    }

    fn ensure_target(&mut self, size: [u32; 2]) -> bool {
        if self.target.as_ref().is_some_and(|t| t.size == size) {
            return false;
        }
        let tex = |format, samples, usage, view_formats: &[wgpu::TextureFormat]| {
            self.device.create_texture(&wgpu::TextureDescriptor {
                label: None,
                size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: samples,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage,
                view_formats,
            })
        };
        let plain = wgpu::TextureFormat::Rgba8Unorm;
        let color = tex(COLOR, 1, wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC, &[plain]);
        let msaa = tex(COLOR, MSAA, wgpu::TextureUsages::RENDER_ATTACHMENT, &[]);
        let depth = tex(DEPTH, MSAA, wgpu::TextureUsages::RENDER_ATTACHMENT, &[]);
        let v = |t: &wgpu::Texture| t.create_view(&wgpu::TextureViewDescriptor::default());
        let shown = color.create_view(&wgpu::TextureViewDescriptor { format: Some(plain), ..Default::default() });
        self.target = Some(Target { size, color_view: v(&color), shown, msaa: v(&msaa), depth: v(&depth), color });
        true
    }

    /// Draws into the target, sized `size` pixels; true when the target was made anew.
    pub fn render(&mut self, size: [u32; 2], cam: &Camera, draws: &[Draw]) -> bool {
        let size = [size[0].clamp(16, 8192), size[1].clamp(16, 8192)];
        let fresh = self.ensure_target(size);
        if draws.len() as u64 > self.objs_cap {
            self.objs_cap = draws.len() as u64 * 2;
            self.objs = self.device.create_buffer(&wgpu::BufferDescriptor { label: None, size: self.objs_cap * STRIDE, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
            self.objs_bg = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: None,
                layout: &self.obj_layout,
                entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding { buffer: &self.objs, offset: 0, size: NonZeroU64::new(80) }) }],
            });
        }
        let vp = cam.view_proj(f64::from(size[0]) / f64::from(size[1]));
        let e = cam.eye();
        let mut g: Vec<f32> = vp.iter().flatten().copied().collect();
        g.extend([e[0] as f32, e[1] as f32, e[2] as f32, 1.0]);
        self.queue.write_buffer(&self.globals, 0, &f32_bytes(&g));
        let mut objs = vec![0u8; draws.len() * STRIDE as usize];
        for (i, d) in draws.iter().enumerate() {
            let mut v: Vec<f32> = d.model.iter().flatten().copied().collect();
            v.extend(d.color);
            let b = f32_bytes(&v);
            objs[i * STRIDE as usize..i * STRIDE as usize + b.len()].copy_from_slice(&b);
        }
        if !objs.is_empty() {
            self.queue.write_buffer(&self.objs, 0, &objs);
        }
        let Some(t) = self.target.as_ref() else { return fresh };
        let mut enc = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: None });
        {
            let bg = lin([0.16, 0.17, 0.19, 1.0]);
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: None,
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &t.msaa,
                    depth_slice: None,
                    resolve_target: Some(&t.color_view),
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color { r: f64::from(bg[0]), g: f64::from(bg[1]), b: f64::from(bg[2]), a: 1.0 }), store: wgpu::StoreOp::Discard },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &t.depth,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Discard }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_bind_group(0, &self.globals_bg, &[]);
            for pass_no in 0..2 {
                for (i, d) in draws.iter().enumerate() {
                    let off = (i as u64 * STRIDE) as u32;
                    let clear = d.color[3] < 0.999;
                    match d.what {
                        What::Body(b) if clear == (pass_no == 1) => {
                            let (buf, n) = &self.bodies[b];
                            pass.set_pipeline(if clear { &self.clear } else { &self.mesh });
                            pass.set_bind_group(1, &self.objs_bg, &[off]);
                            pass.set_vertex_buffer(0, buf.slice(..));
                            pass.draw(0..*n, 0..1);
                        }
                        What::Trace(from, to) if pass_no == 0 => {
                            if let Some((buf, n)) = &self.trace {
                                let to = to.min(*n);
                                if from < to {
                                    pass.set_pipeline(&self.lines);
                                    pass.set_bind_group(1, &self.objs_bg, &[off]);
                                    pass.set_vertex_buffer(0, buf.slice(..));
                                    pass.draw(from..to, 0..1);
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        self.queue.submit([enc.finish()]);
        fresh
    }

    /// The last drawing, once there is one, as egui shows a texture (gamma-encoded bytes).
    #[must_use]
    pub fn shown_view(&self) -> Option<&wgpu::TextureView> {
        self.target.as_ref().map(|t| &t.shown)
    }

    /// The target's pixels, RGBA in sRGB, row by row.
    pub fn pixels(&self) -> Result<(u32, u32, Vec<u8>), String> {
        let t = self.target.as_ref().ok_or("nothing drawn")?;
        let [w, h] = t.size;
        let row = (w * 4).div_ceil(256) * 256;
        let buf = self.device.create_buffer(&wgpu::BufferDescriptor { label: None, size: u64::from(row * h), usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ, mapped_at_creation: false });
        let mut enc = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: None });
        enc.copy_texture_to_buffer(
            t.color.as_image_copy(),
            wgpu::TexelCopyBufferInfo { buffer: &buf, layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: None } },
            wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        );
        let sub = self.queue.submit([enc.finish()]);
        let (tx, rx) = std::sync::mpsc::channel();
        buf.slice(..).map_async(wgpu::MapMode::Read, move |r| drop(tx.send(r)));
        self.device.poll(wgpu::PollType::Wait { submission_index: Some(sub), timeout: Some(std::time::Duration::from_secs(30)) }).map_err(|e| format!("gpu: {e:?}"))?;
        rx.recv().map_err(|e| e.to_string())?.map_err(|e| format!("gpu: {e:?}"))?;
        let data = buf.slice(..).get_mapped_range().map_err(|e| format!("gpu: {e:?}"))?;
        let px = data.chunks_exact(row as usize).flat_map(|r| r[..(w * 4) as usize].iter().copied()).collect();
        Ok((w, h, px))
    }
}
