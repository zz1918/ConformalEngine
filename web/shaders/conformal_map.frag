#version 300 es
precision highp float;
precision highp sampler2DArray;

in vec2 v_ndc;
out vec4 fragColor;

uniform vec2 u_resolution;
uniform vec2 u_ship_z0;
uniform float u_heading;
uniform float u_zoom;
uniform float u_time;
uniform float u_N;
uniform float u_halo;
uniform float u_stride;
uniform int u_show_wind;
uniform int u_show_contours;
uniform int u_show_fog;
uniform vec3 u_ship_sphere;
uniform vec3 u_target_sphere;

uniform sampler2DArray u_sdf_tex;
uniform sampler2DArray u_topo_tex;
uniform sampler2DArray u_wind_u_tex;
uniform sampler2DArray u_wind_v_tex;

vec2 cmul(vec2 a, vec2 b) {
    return vec2(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x);
}

vec2 cdiv(vec2 a, vec2 b) {
    float denom = max(dot(b, b), 1e-8);
    return vec2(a.x * b.x + a.y * b.y, a.y * b.x - a.x * b.y) / denom;
}

vec3 stereoToSphere(vec2 z) {
    float r2 = dot(z, z);
    float inv = 1.0 / (1.0 + r2);
    return normalize(vec3(2.0 * z.x * inv, (1.0 - r2) * inv, 2.0 * z.y * inv));
}

void faceAxes(int face_id, out vec3 n, out vec3 right_ax, out vec3 up_ax) {
    if (face_id == 0) {
        n = vec3(1.0, 0.0, 0.0); right_ax = vec3(0.0, 0.0, -1.0); up_ax = vec3(0.0, 1.0, 0.0);
    } else if (face_id == 1) {
        n = vec3(-1.0, 0.0, 0.0); right_ax = vec3(0.0, 0.0, 1.0); up_ax = vec3(0.0, 1.0, 0.0);
    } else if (face_id == 2) {
        n = vec3(0.0, 1.0, 0.0); right_ax = vec3(1.0, 0.0, 0.0); up_ax = vec3(0.0, 0.0, 1.0);
    } else if (face_id == 3) {
        n = vec3(0.0, -1.0, 0.0); right_ax = vec3(1.0, 0.0, 0.0); up_ax = vec3(0.0, 0.0, -1.0);
    } else if (face_id == 4) {
        n = vec3(0.0, 0.0, 1.0); right_ax = vec3(1.0, 0.0, 0.0); up_ax = vec3(0.0, 1.0, 0.0);
    } else {
        n = vec3(0.0, 0.0, -1.0); right_ax = vec3(-1.0, 0.0, 0.0); up_ax = vec3(0.0, 1.0, 0.0);
    }
}

int dominantFace(vec3 p) {
    vec3 ap = abs(p);
    if (ap.x >= ap.y && ap.x >= ap.z) return (p.x >= 0.0) ? 0 : 1;
    if (ap.y >= ap.x && ap.y >= ap.z) return (p.y >= 0.0) ? 2 : 3;
    return (p.z >= 0.0) ? 4 : 5;
}

vec2 sphereToFaceUV(int face_id, vec3 p) {
    vec3 n, right_ax, up_ax;
    faceAxes(face_id, n, right_ax, up_ax);
    float denom = max(1.0 + dot(p, n), 1e-5);
    vec3 tangent = p * (1.0 / denom) - n;
    return vec2(dot(tangent, right_ax), dot(tangent, up_ax));
}

vec2 chartToTexCoord(vec2 uv) {
    vec2 idx = 0.5 * (uv + 1.0) * (u_N - 1.0) + u_halo + 0.5;
    return idx / u_stride;
}

void main() {
    float aspect = u_resolution.x / max(u_resolution.y, 1.0);
    vec2 w = vec2(v_ndc.x * aspect, v_ndc.y);

    // Inverse Mobius: q = zoom * exp(-i * heading) * w; z = (q + z0) / (1 - conj(z0) * q)
    vec2 rot = vec2(cos(-u_heading), sin(-u_heading));
    vec2 q = cmul(rot, w) / max(u_zoom, 0.05);
    vec2 z0_conj = vec2(u_ship_z0.x, -u_ship_z0.y);
    vec2 z = cdiv(q + u_ship_z0, vec2(1.0, 0.0) - cmul(z0_conj, q));

    vec3 p = stereoToSphere(z);
    int face_id = dominantFace(p);
    vec2 uv = sphereToFaceUV(face_id, p);
    vec2 tc = chartToTexCoord(uv);
    float layer = float(face_id);

    float sdf = texture(u_sdf_tex, vec3(tc, layer)).r;
    float topo = texture(u_topo_tex, vec3(tc, layer)).r;
    float wu = texture(u_wind_u_tex, vec3(tc, layer)).r;
    float wv = texture(u_wind_v_tex, vec3(tc, layer)).r;

    // Ocean bathymetry vs land hypsometry
    vec3 deep_ocean = vec3(0.06, 0.14, 0.26);
    vec3 shallow_ocean = vec3(0.14, 0.34, 0.46);
    vec3 lowland = vec3(0.68, 0.63, 0.48);
    vec3 highland = vec3(0.45, 0.37, 0.25);
    vec3 peak = vec3(0.86, 0.84, 0.78);

    float ocean_t = clamp((topo + 4500.0) / 4500.0, 0.0, 1.0);
    vec3 ocean_col = mix(deep_ocean, shallow_ocean, ocean_t);

    float land_t = clamp(topo / 3200.0, 0.0, 1.0);
    vec3 land_col = mix(lowland, highland, smoothstep(0.0, 0.65, land_t));
    land_col = mix(land_col, peak, smoothstep(0.65, 1.0, land_t));

    // Crisp coastline from narrow-band SDF (meters)
    float land_mask = smoothstep(-12000.0, 12000.0, sdf);
    vec3 col = mix(ocean_col, land_col, land_mask);

    // Coastal ink outline
    float coast_line = 1.0 - smoothstep(0.0, 18000.0, abs(sdf));
    col = mix(col, vec3(0.16, 0.12, 0.08), coast_line * 0.75);

    // Optional elevation contours
    if (u_show_contours == 1) {
        float contour = abs(fract(topo / 600.0) - 0.5);
        float contour_line = 1.0 - smoothstep(0.02, 0.08, contour);
        col = mix(col, vec3(0.22, 0.19, 0.14), contour_line * 0.25);
    }

    // Optional wind speed & animated streamlines
    if (u_show_wind == 1) {
        float speed = length(vec2(wu, wv));
        vec2 dir = (speed > 0.05) ? normalize(vec2(wu, wv)) : vec2(1.0, 0.0);
        float phase = dot(uv * 28.0, dir) - u_time * (0.4 + 0.04 * speed);
        float streak = smoothstep(0.72, 0.98, sin(phase));
        float cross_phase = sin(dot(uv * 28.0, vec2(-dir.y, dir.x)));
        float wind_vis = streak * smoothstep(0.2, 0.9, abs(cross_phase)) * clamp(speed / 18.0, 0.0, 1.0);
        col = mix(col, vec3(0.88, 0.95, 1.0), wind_vis * 0.45);
    }

    // Subtle spherical lat/lon graticule
    float lat = asin(clamp(p.y, -1.0, 1.0)) * 57.2957795;
    float lon = atan(p.z, p.x) * 57.2957795;
    float g_lat = abs(fract(lat / 15.0) - 0.5);
    float g_lon = abs(fract(lon / 15.0) - 0.5);
    float grat = max(1.0 - smoothstep(0.008, 0.025, g_lat),
                     1.0 - smoothstep(0.008, 0.025, g_lon));
    col = mix(col, vec3(0.82, 0.76, 0.62), grat * 0.14);

    // Fog-of-war uncharted parchment tint outside discovered horizon
    float ship_dist = acos(clamp(dot(p, normalize(u_ship_sphere)), -1.0, 1.0));
    if (u_show_fog == 1) {
        float fog = smoothstep(0.14, 0.24, ship_dist);
        vec3 parchment = vec3(0.24, 0.20, 0.15);
        col = mix(col, parchment, fog * 0.72);
    }

    // Target beacon & ship marker in conformal chart space
    float target_dist = acos(clamp(dot(p, normalize(u_target_sphere)), -1.0, 1.0));
    float target_ring = (1.0 - smoothstep(0.006, 0.014, abs(target_dist - 0.025)))
                      + (1.0 - smoothstep(0.005, 0.012, target_dist));
    col = mix(col, vec3(0.95, 0.78, 0.25), clamp(target_ring, 0.0, 1.0));

    float ship_dot = 1.0 - smoothstep(0.006, 0.013, ship_dist);
    col = mix(col, vec3(0.96, 0.28, 0.22), ship_dot);

    fragColor = vec4(col, 1.0);
}
