struct Globals {
    view_proj: mat4x4<f32>,
    light_view_proj: mat4x4<f32>,
    light_dir: vec4<f32>,
    light_dir2: vec4<f32>,
    fog_color: vec4<f32>,
    camera_pos: vec4<f32>,
    fog: vec4<f32>,
};

@group(0) @binding(0) var<uniform> g: Globals;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) uv: vec2<f32>,
};

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) shadow_pos: vec4<f32>,
    @location(4) uv: vec2<f32>,
};

@vertex
fn vs_main(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip = g.view_proj * vec4<f32>(in.pos, 1.0);
    out.world_pos = in.pos;
    out.normal = in.normal;
    out.color = in.color;
    out.shadow_pos = g.light_view_proj * vec4<f32>(in.pos, 1.0);
    out.uv = in.uv;
    return out;
}

@vertex
fn vs_shadow(in: VsIn) -> @builtin(position) vec4<f32> {
    return g.view_proj * vec4<f32>(in.pos, 1.0);
}

@group(1) @binding(0) var shadow_tex: texture_depth_2d;
@group(1) @binding(1) var shadow_sampler: sampler_comparison;
@group(2) @binding(0) var atlas_tex: texture_2d<f32>;
@group(2) @binding(1) var atlas_sampler: sampler;

fn sample_shadow(shadow_pos: vec4<f32>) -> f32 {
    let ndc = shadow_pos.xyz / shadow_pos.w;
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || ndc.z < 0.0 || ndc.z > 1.0) {
        return 1.0;
    }
    let texel = 1.0 / 2048.0;
    var sum = 0.0;
    for (var y = -1; y <= 1; y = y + 1) {
        for (var x = -1; x <= 1; x = x + 1) {
            let offset = vec2<f32>(f32(x), f32(y)) * texel * 0.8;
            sum = sum + textureSampleCompare(shadow_tex, shadow_sampler, uv + offset, ndc.z - 0.0012);
        }
    }
    return sum / 9.0;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let n = normalize(in.normal);
    // Hemisphere light (white sky, slate ground), directional key with PCF shadow and a fill light.
    let hemi_mix = clamp(n.y * 0.5 + 0.5, 0.0, 1.0);
    let hemi = mix(vec3<f32>(0.063, 0.091, 0.145), vec3<f32>(1.0), hemi_mix) * 0.60;
    let key = max(dot(n, normalize(g.light_dir.xyz)), 0.0) * 0.35;
    let visibility = sample_shadow(in.shadow_pos);
    let key_shadowed = key * mix(0.25, 1.0, visibility);
    let fill = max(dot(n, normalize(g.light_dir2.xyz)), 0.0) * 0.15;
    let surface = textureSample(atlas_tex, atlas_sampler, in.uv);
    // Subtle Blinn-Phong specular gated strictly on g.fog.z (enabled in Global pass only).
    var spec = 0.0;
    if (g.fog.z > 0.5) {
        let view_dir = normalize(g.camera_pos.xyz - in.world_pos);
        let half_v = normalize(normalize(g.light_dir.xyz) + view_dir);
        spec = pow(max(dot(n, half_v), 0.0), 36.0) * 0.14 * mix(0.2, 1.0, visibility);
    }
    var color = in.color.rgb * surface.rgb * (hemi + key_shadowed + fill) + vec3<f32>(spec);
    if (g.fog.y > 0.5) {
        let dist = length(in.world_pos - g.camera_pos.xyz);
        let fd = g.fog.x * dist;
        let amount = clamp(1.0 - exp(-fd * fd), 0.0, 1.0);
        color = mix(color, g.fog_color.rgb, amount);
    }
    return vec4<f32>(color, in.color.a * surface.a);
}


struct FogOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) color: vec4<f32>,
    @location(2) uv: vec2<f32>,
};

@vertex
fn vs_fog(in: VsIn) -> FogOut {
    var out: FogOut;
    out.clip = g.view_proj * vec4<f32>(in.pos, 1.0);
    out.world_pos = in.pos;
    out.color = in.color;
    out.uv = in.uv;
    return out;
}

@fragment
fn fs_fog(in: FogOut) -> @location(0) vec4<f32> {
    let surface = textureSample(atlas_tex, atlas_sampler, in.uv);
    var color = in.color.rgb * surface.rgb;
    let alpha = in.color.a * surface.a;
    if (g.fog.y > 0.5) {
        let dist = length(in.world_pos - g.camera_pos.xyz);
        let fd = g.fog.x * dist;
        let amount = clamp(1.0 - exp(-fd * fd), 0.0, 1.0);
        color = mix(color, g.fog_color.rgb, amount);
    }
    return vec4<f32>(color, alpha);
}
