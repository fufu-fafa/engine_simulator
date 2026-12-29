#pragma once
// GLSL 4.10 sources. kCommon is prepended to every stage.
namespace gfx::glsl {

inline const char* kCommon = R"(#version 410 core
layout(std140) uniform Frame {
    mat4 uViewProj, uPrevViewProj, uInvViewProj, uView, uProj, uShadow;
    vec4 uCam;            // xyz position, w time
    vec4 uSun;            // xyz direction to light, w intensity
    vec4 uClip;           // section plane: dot(p, xyz) > w is removed
    vec4 uRes;            // render size, 1/size
    vec4 uJitter;         // current.xy, frame index, exposure
    vec4 uMode;           // x view mode, y section on, z shadow texel, w ambient
    vec4 uFire[10];       // combustion lights: position, power
    vec4 uFireCol;
    vec4 uRange;          // false-colour range lo, hi, gas temperature exaggeration, unused
};
const float PI = 3.14159265;
float sq(float x) { return x * x; }
vec2 octEnc(vec3 n) { n /= abs(n.x) + abs(n.y) + abs(n.z); vec2 e = n.z >= 0.0 ? n.xy : (1.0 - abs(n.yx)) * vec2(n.x >= 0.0 ? 1.0 : -1.0, n.y >= 0.0 ? 1.0 : -1.0); return e; }
vec3 octDec(vec2 e) { vec3 n = vec3(e, 1.0 - abs(e.x) - abs(e.y)); if (n.z < 0.0) n.xy = (1.0 - abs(n.yx)) * vec2(n.x >= 0.0 ? 1.0 : -1.0, n.y >= 0.0 ? 1.0 : -1.0); return normalize(n); }
float ign(vec2 p) { return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715)))); }   // interleaved gradient noise
// Spectral radiance of a black body near 610, 550 and 465 nm, scaled so 1000 K is just visible in the studio.
vec3 blackbody(float T) { T = max(T, 300.0); return 2.6e9 * vec3(exp(-23587.0 / T), 1.55 * exp(-26160.0 / T), 3.4 * exp(-30942.0 / T)); }
vec3 heatMap(float t) {   // perceptual dark-violet to yellow-white ramp
    t = clamp(t, 0.0, 1.0);
    vec3 a = vec3(0.012, 0.012, 0.055), b = vec3(0.17, 0.025, 0.32), c = vec3(0.62, 0.06, 0.18), d = vec3(0.96, 0.30, 0.03), e = vec3(1.0, 0.80, 0.25);
    float x = t * 4.0;
    return x < 1.0 ? mix(a, b, x) : x < 2.0 ? mix(b, c, x - 1.0) : x < 3.0 ? mix(c, d, x - 2.0) : mix(d, e, x - 3.0);
}
vec3 diverge(float t) {   // blue (rarefaction) - neutral - red (compression)
    t = clamp(t, -1.0, 1.0);
    vec3 n = vec3(0.10, 0.10, 0.11);
    return t < 0.0 ? mix(n, mix(vec3(0.02, 0.22, 0.85), vec3(0.25, 0.80, 1.0), -t), pow(-t, 0.7)) : mix(n, mix(vec3(0.85, 0.05, 0.02), vec3(1.0, 0.62, 0.18), t), pow(t, 0.7));
}
)";

// ---- Scene geometry -----------------------------------------------------------------------------------------
inline const char* kSceneVS = R"(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNor;
layout(location = 2) in vec2 aUV;
layout(location = 3) in float aField;
layout(location = 4) in vec4 aTag;     // material, data row, ambient occlusion, spare (normalised bytes)
uniform samplerBuffer uInst;
uniform int uBase;
uniform mat4 uPassVP;                  // view-projection of this pass (camera or shadow)
uniform int uUseClip;
out vec3 vPos; out vec3 vObj; out vec3 vNor; out vec2 vUV; out vec4 vPrev; out vec4 vCur;
out float vField; flat out vec3 vTag; flat out vec4 vParam;
out float gl_ClipDistance[1];
invariant gl_Position;
void main() {
    int b = (uBase + gl_InstanceID) * 7;
    vec4 r0 = texelFetch(uInst, b), r1 = texelFetch(uInst, b + 1), r2 = texelFetch(uInst, b + 2);
    vec4 q0 = texelFetch(uInst, b + 3), q1 = texelFetch(uInst, b + 4), q2 = texelFetch(uInst, b + 5);
    vParam = texelFetch(uInst, b + 6);  // x: spring squash, y: texture scroll, z: tint, w: explode fade
    vec3 p = aPos;
    if (vParam.x > 0.0) p.y *= vParam.x;
    vec4 o = vec4(p, 1.0);
    vPos = vec3(dot(r0, o), dot(r1, o), dot(r2, o));
    vec3 prev = vec3(dot(q0, o), dot(q1, o), dot(q2, o));
    vNor = vec3(dot(r0.xyz, aNor), dot(r1.xyz, aNor), dot(r2.xyz, aNor));
    vObj = aPos; vUV = aUV + vec2(vParam.y, 0.0); vField = aField;
    vTag = floor(aTag.xyz * 255.0 + 0.5);
    gl_Position = uPassVP * vec4(vPos, 1.0);
    vCur = uViewProj * vec4(vPos, 1.0);
    vPrev = uPrevViewProj * vec4(prev, 1.0);
    gl_ClipDistance[0] = uUseClip != 0 ? uClip.w - dot(vPos, uClip.xyz) : 1.0;
}
)";

inline const char* kSurface = R"(
uniform sampler2D uField;              // rows: 1 gas (p, T, u, wall T), 2 lumped (T, ...), 3 gas extras (peak wall T, burned, fuel, burn rate)
uniform sampler3D uNoise;
uniform sampler2DArray uRad;           // radiator coolant temperature, right / left / oil cooler
vec4 fetchField(float row, float x) {
    float i = floor(x), f = x - i;
    return mix(texelFetch(uField, ivec2(int(i), int(row)), 0), texelFetch(uField, ivec2(int(i) + 1, int(row)), 0), f);
}
struct Surf { vec3 alb; float metal, rough, ao; vec3 n; vec3 emi; float coat; };

vec3 temper(float T) {   // oxide interference colours of steel and titanium after a peak temperature, K
    float x = clamp((T - 560.0) / 420.0, 0.0, 1.0);
    vec3 straw = vec3(1.0, 0.82, 0.52), purple = vec3(0.62, 0.38, 0.62), blue = vec3(0.36, 0.48, 0.82), grey = vec3(0.60, 0.60, 0.63);
    vec3 c = x < 0.3 ? mix(vec3(1.0), straw, x / 0.3) : x < 0.52 ? mix(straw, purple, (x - 0.3) / 0.22) : x < 0.75 ? mix(purple, blue, (x - 0.52) / 0.23) : mix(blue, grey, (x - 0.75) / 0.25);
    return c;
}

Surf surface(int mat, float row, float fx, vec3 o, vec3 n, vec2 uv, vec3 world, float ao, vec4 param) {
    Surf s; s.ao = ao; s.emi = vec3(0.0); s.metal = 1.0; s.coat = 0.0; s.n = n;
    vec3 n1 = texture(uNoise, o * 9.0).rgb - 0.5, n2 = texture(uNoise, o * 47.0).rgb - 0.5, n3 = texture(uNoise, o * 190.0).rgb - 0.5;
    float bump = 0.0; vec3 bn = n3; float grime = n1.r + 0.5 * n2.g;
    if (mat == 0)      { s.alb = vec3(0.60, 0.61, 0.62); s.rough = 0.50 + 0.10 * grime; bump = 0.17; bn = n3; }               // sand cast aluminium
    else if (mat == 1) { s.alb = vec3(0.78, 0.79, 0.80); s.rough = 0.25 + 0.04 * n2.r; bump = 0.022; bn = vec3(n3.x, n2.y, n3.z); }        // machined
    else if (mat == 2) { s.alb = vec3(0.58, 0.58, 0.59); s.rough = 0.27 + 0.08 * n2.r; bump = 0.03; }                                       // steel
    else if (mat == 3) { s.alb = vec3(0.20, 0.20, 0.215); s.rough = 0.40 + 0.10 * n2.r; bump = 0.05; }                                      // black oxide
    else if (mat == 4) { s.alb = vec3(0.56, 0.52, 0.48); s.rough = 0.30 + 0.10 * n1.g; bump = 0.05; bn = n2; }                              // titanium
    else if (mat == 5) { s.alb = vec3(0.63, 0.625, 0.62); s.rough = 0.25 + 0.05 * n1.g + 0.03 * n2.r; bump = 0.02; }                         // stainless
    else if (mat == 6) { s.alb = vec3(0.030, 0.032, 0.036); s.metal = 0.0; s.rough = 0.52; bump = 0.62; bn = texture(uNoise, o * 120.0).rgb - 0.5; s.coat = 0.35; }   // crinkle-coated magnesium
    else if (mat == 7) { s.alb = vec3(0.205, 0.215, 0.232); s.metal = 0.50; s.rough = 0.40 + 0.03 * n1.r; bump = 0.05; bn = n3; s.coat = 0.5; }       // satin resin
    else if (mat == 8) { s.alb = vec3(0.018); s.metal = 0.0; s.rough = 0.68 + 0.10 * n2.r; bump = 0.10; }                                   // rubber
    else if (mat == 9) { s.alb = vec3(0.026, 0.027, 0.029); s.metal = 0.0; s.rough = 0.42; bump = 0.06; }                                    // moulded plastic
    else if (mat == 10) { s.alb = vec3(0.78, 0.60, 0.30); s.rough = 0.30; bump = 0.03; }
    else if (mat == 11) { s.alb = vec3(0.70, 0.70, 0.71); s.rough = 0.33 + 0.1 * n2.r; bump = 0.04; }
    else if (mat == 12) { vec2 g = abs(fract(o.xz * 420.0) - 0.5); float c = smoothstep(0.30, 0.42, max(g.x, g.y)); s.alb = mix(vec3(0.03), vec3(0.42, 0.37, 0.30), c); s.metal = 0.0; s.rough = 0.8; }
    else if (mat == 13) {                                                                                                                    // radiator core: louvred fins between flat tubes
        float tube = smoothstep(0.30, 0.36, abs(fract(uv.y * 34.0) - 0.5)), fin = abs(fract(uv.x * 210.0 + 0.5 * step(0.5, fract(uv.y * 17.0))) - 0.5) * 2.0;
        s.alb = mix(vec3(0.10, 0.10, 0.105) + 0.30 * fin, vec3(0.55, 0.56, 0.58), tube); s.rough = mix(0.55, 0.32, tube); s.ao *= mix(0.35 + 0.5 * fin, 1.0, tube);
        s.n = normalize(n + vec3(0.0, 0.0, 0.0) + (fin - 0.5) * (1.0 - tube) * 0.5 * normalize(cross(n, vec3(0.0, 1.0, 0.0)) + 1e-4));
    }
    else if (mat == 14) { vec2 q = vec2(uv.x * 420.0, uv.y * 26.0); vec2 w = fract(vec2(q.x + q.y, q.x - q.y) * 0.5); float h = max(smoothstep(0.1, 0.5, w.x) * smoothstep(0.9, 0.5, w.x), smoothstep(0.1, 0.5, w.y) * smoothstep(0.9, 0.5, w.y)); s.alb = vec3(0.58) * (0.35 + 0.65 * h); s.rough = 0.34; s.ao *= 0.5 + 0.5 * h; bump = 0.25; }
    else if (mat == 15) { s.alb = vec3(0.36, 0.35, 0.34); s.rough = 0.32; bump = 0.03; }
    else if (mat == 16) { s.alb = vec3(0.36, 0.40, 0.50); s.rough = 0.26; bump = 0.02; }
    else if (mat == 17) { s.alb = vec3(0.52, 0.018, 0.014); s.metal = 0.0; s.rough = 0.34; bump = 0.03; s.coat = 0.6; }
    else if (mat == 18) { s.alb = vec3(0.90, 0.64, 0.26); s.rough = 0.28; bump = 0.35; bn = n2; }
    else if (mat == 19) { s.alb = vec3(0.86, 0.48, 0.34); s.rough = 0.30; bump = 0.03; }
    else if (mat == 20) {                                                                                                                    // sealed concrete floor
        float a = texture(uNoise, vec3(world.xz * 0.35, 0.3)).r, b = texture(uNoise, vec3(world.xz * 2.1, 0.7)).g, c = texture(uNoise, vec3(world.xz * 11.0, 0.1)).b;
        s.alb = vec3(0.0135, 0.0140, 0.0155) * (0.88 + 0.16 * a + 0.12 * b); s.metal = 0.0; s.rough = 0.22 + 0.08 * b + 0.05 * c; s.coat = 0.0;
        vec2 j = abs(fract(world.xz / 2.4 + 0.5) - 0.5) * 2.4; float jt = 1.0 - smoothstep(0.004, 0.008, min(j.x, j.y)); s.alb *= 1.0 - 0.5 * jt; s.rough = mix(s.rough, 0.6, jt);
        bump = 0.012; bn = vec3(b, 0.0, c) - 0.5;
    }
    else if (mat == 21) { vec2 q = o.xz * 330.0 + o.y * 330.0; float t = mod(floor(q.x) + floor(q.y), 4.0); float w = t < 2.0 ? fract(q.x) : fract(q.y); s.alb = vec3(0.022) * (0.6 + 0.8 * w); s.metal = 0.0; s.rough = 0.34; s.coat = 0.9; }
    else if (mat == 22) { s.alb = vec3(0.10, 0.10, 0.11); s.metal = 0.0; s.rough = 0.7; bump = 0.1; }
    else if (mat == 24) { s.alb = vec3(0.020, 0.095, 0.42); s.metal = 0.0; s.rough = 0.34; bump = 0.03; s.coat = 0.6; }
    else               { float rib = abs(fract(uv.x * 0.0 + uv.y * 6.0) - 0.5); float tooth = step(0.5, fract(uv.x * 180.0)); s.alb = vec3(0.020 + 0.010 * tooth); s.metal = 0.0; s.rough = 0.62; bump = 0.05; }
    s.rough = clamp(s.rough, 0.08, 1.0);
    s.n = normalize(s.n + bn * bump);

    float mode = uMode.x;
    vec4 f = row > 0.5 ? fetchField(row, fx) : vec4(0.0);
    if (mat == 13) { float T = texture(uRad, vec3(uv.x, uv.y, param.z)).r; f = vec4(T, T, 0.0, T); row = 2.0; }
    float Tw = row > 1.5 ? f.x : f.w;
    if (row > 0.5 && (mat == 4 || mat == 5)) { float pk = row < 1.5 ? texelFetch(uField, ivec2(int(fx), 3), 0).x : Tw; s.alb *= mix(vec3(1.0), temper(pk), 0.85); }
    if (row > 0.5) s.emi += blackbody(Tw);
    if (mode > 0.5) {
        vec3 c = vec3(0.0); float on = row > 0.5 ? 1.0 : 0.0;
        if (mode < 1.5) c = heatMap((Tw - uRange.x) / (uRange.y - uRange.x));
        else if (mode < 2.5) { on *= step(row, 1.5); c = diverge((f.x - uRange.x) / uRange.y); }
        else if (mode < 3.5) { on *= step(row, 1.5); c = heatMap((f.y - uRange.x) / (uRange.y - uRange.x)); }
        else {                                                                       // flow speed with moving streaks
            on *= step(row, 1.5);
            float sp = abs(f.z), k = fract(uv.x * 22.0 - uCam.w * 0.0 - param.y);
            c = heatMap(sp / uRange.y);
        }
        vec3 dim = vec3(dot(s.alb, vec3(0.3, 0.6, 0.1))) * 0.30;
        float nv = clamp(dot(s.n, normalize(uCam.xyz - world)), 0.0, 1.0);
        s.alb = mix(dim, vec3(0.0), on); s.metal = mix(s.metal * 0.4, 0.0, on); s.rough = mix(max(s.rough, 0.5), 1.0, on);
        s.emi = c * on * mix(0.42, 1.0, smoothstep(0.0, 0.85, nv)); s.coat = 0.0;
    }
    return s;
}
)";

inline const char* kGBufFS = R"(
in vec3 vPos; in vec3 vObj; in vec3 vNor; in vec2 vUV; in vec4 vPrev; in vec4 vCur; in float vField; flat in vec3 vTag; flat in vec4 vParam;
layout(location = 0) out vec4 o0; layout(location = 1) out vec4 o1; layout(location = 2) out vec4 o2; layout(location = 3) out vec2 o3;
void main() {
    vec3 n = normalize(vNor);
    if (!gl_FrontFacing) n = -n;
    Surf s = surface(int(vTag.x), vTag.y, vField, vObj, n, vUV, vPos, vTag.z / 255.0, vParam);
    o0 = vec4(sqrt(clamp(s.alb, 0.0, 1.0)), s.metal);
    o1 = vec4(octEnc(s.n), s.rough, s.ao);
    o2 = vec4(s.emi, vTag.x == 20.0 ? 2.0 : s.coat);
    o3 = (vCur.xy / vCur.w - uJitter.xy) - vPrev.xy / vPrev.w;
}
)";

inline const char* kDepthFS = R"(
void main() {}
)";

// Section faces: a quad lying in the cutting plane, drawn where the stencil says it is inside solid material.
inline const char* kCapVS = R"(
uniform vec3 uCapO, uCapU, uCapV;
out vec3 vPos; out vec4 vCur;
void main() {
    vec2 c = vec2((gl_VertexID & 1) * 2 - 1, (gl_VertexID >> 1) * 2 - 1);
    vPos = uCapO + uCapU * c.x + uCapV * c.y;
    vCur = uViewProj * vec4(vPos, 1.0);
    gl_Position = vCur;
}
)";
inline const char* kCapFS = R"(
in vec3 vPos; in vec4 vCur;
uniform vec4 uCapColor;      // rgb, hatch direction
uniform vec4 uBore[10];      // foot point of each bore axis (x, y, z) and wall temperature
uniform vec4 uBoreDir[2];    // bank directions, w: coolant temperature
uniform vec4 uCapMat;        // metal, rough, hatch strength, thermal model on
layout(location = 0) out vec4 o0; layout(location = 1) out vec4 o1; layout(location = 2) out vec4 o2; layout(location = 3) out vec2 o3;
void main() {
    vec3 n = uClip.xyz;
    vec3 a = normalize(abs(n.y) < 0.9 ? cross(n, vec3(0, 1, 0)) : cross(n, vec3(1, 0, 0))), b = cross(n, a);
    vec2 q = vec2(dot(vPos, a), dot(vPos, b));
    float h = fract((q.x + uCapColor.w * q.y) * 150.0), w = fwidth((q.x + uCapColor.w * q.y) * 150.0);
    float line = 1.0 - smoothstep(0.10, 0.10 + 1.5 * w, abs(h - 0.5));
    line *= 1.0 - smoothstep(0.35, 0.9, w);
    vec3 alb = uCapColor.rgb * (1.0 - uCapMat.z * line);
    vec3 emi = vec3(0.0);
    if (uMode.x > 0.5) {
        alb = vec3(0.05); 
        if (uMode.x < 1.5 && uCapMat.w > 0.5) {      // conduction-like fall-off from each hot bore to the coolant jacket
            float T = uBoreDir[0].w, wgt = 0.0;
            for (int i = 0; i < 10; ++i) {
                vec3 d = vPos - uBore[i].xyz, u = uBoreDir[i & 1].xyz; float ax = dot(d, u);
                float r = length(d - u * ax);
                float k = exp(-max(r - 0.044, 0.0) / 0.012) * smoothstep(0.05, 0.12, ax);
                T = max(T, mix(uBoreDir[0].w, uBore[i].w, k));
            }
            emi = heatMap((T - uRange.x) / (uRange.y - uRange.x));
        }
    }
    o0 = vec4(sqrt(alb), uCapMat.x); o1 = vec4(octEnc(n), uCapMat.y, 1.0); o2 = vec4(emi, 0.4);
    vec4 pv = uPrevViewProj * vec4(vPos, 1.0);
    o3 = (vCur.xy / vCur.w - uJitter.xy) - pv.xy / pv.w;
}
)";

// ---- Full-screen helpers --------------------------------------------------------------------------------------
inline const char* kQuadVS = R"(
out vec2 vUV;
void main() { vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2); vUV = p; gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0); }
)";

// Studio: dark room, large overhead softbox, two strip lights, warm rim and a faint horizon.
inline const char* kEnvFn = R"(
float boxLight(vec3 d, vec3 c, vec3 u, vec3 v, float su, float sv, float soft) {
    float t = dot(d, c); if (t <= 0.0) return 0.0;
    vec3 p = d / t; vec2 q = vec2(dot(p, u) / su, dot(p, v) / sv);
    vec2 e = smoothstep(vec2(1.0 + soft), vec2(1.0 - soft), abs(q));
    return e.x * e.y;
}
vec3 studio(vec3 d) {
    vec3 c = mix(vec3(0.115, 0.118, 0.125), vec3(0.34, 0.355, 0.38), smoothstep(-0.45, 0.70, d.y));
    c += vec3(0.16, 0.17, 0.19) * exp(-sq((d.y - 0.10) * 4.0));
    c += vec3(7.4, 7.5, 7.7) * boxLight(d, vec3(0, 1, 0), vec3(1, 0, 0), vec3(0, 0, 1), 1.30, 0.40, 0.14);
    vec3 a = normalize(vec3(0.35, 0.42, 1.0)), au = normalize(cross(vec3(0, 1, 0), a)), av = cross(a, au);
    c += vec3(4.6, 4.8, 5.2) * boxLight(d, a, au, av, 1.05, 0.22, 0.16);
    vec3 b = normalize(vec3(-0.55, 0.32, -1.0)), bu = normalize(cross(vec3(0, 1, 0), b)), bv = cross(b, bu);
    c += vec3(4.8, 4.2, 3.6) * boxLight(d, b, bu, bv, 0.90, 0.20, 0.16);
    vec3 e = normalize(vec3(1.0, 0.22, 0.12)), eu = normalize(cross(vec3(0, 1, 0), e)), ev = cross(e, eu);
    c += vec3(3.0, 3.1, 3.3) * boxLight(d, e, eu, ev, 0.20, 0.75, 0.16);
    vec3 g = normalize(vec3(-1.0, 0.25, 0.30)), gu = normalize(cross(vec3(0, 1, 0), g)), gv = cross(g, gu);
    c += vec3(2.4, 2.5, 2.7) * boxLight(d, g, gu, gv, 0.20, 0.70, 0.16);
    return c;
}
)";
inline const char* kEnvFS = R"(
in vec2 vUV; out vec4 o; uniform int uFace; uniform float uRough; uniform samplerCube uSrc; uniform int uPass;
vec3 faceDir(int f, vec2 uv) { vec2 p = uv * 2.0 - 1.0; vec3 d;
    if (f == 0) d = vec3(1, -p.y, -p.x); else if (f == 1) d = vec3(-1, -p.y, p.x); else if (f == 2) d = vec3(p.x, 1, p.y); else if (f == 3) d = vec3(p.x, -1, -p.y); else if (f == 4) d = vec3(p.x, -p.y, 1); else d = vec3(-p.x, -p.y, -1);
    return normalize(d); }
float rad2(uint b) { b = (b << 16) | (b >> 16); b = ((b & 0x55555555u) << 1) | ((b & 0xAAAAAAAAu) >> 1); b = ((b & 0x33333333u) << 2) | ((b & 0xCCCCCCCCu) >> 2); b = ((b & 0x0F0F0F0Fu) << 4) | ((b & 0xF0F0F0F0u) >> 4); b = ((b & 0x00FF00FFu) << 8) | ((b & 0xFF00FF00u) >> 8); return float(b) * 2.3283064365386963e-10; }
void main() {
    vec3 n = faceDir(uFace, vUV);
    if (uPass == 0) { o = vec4(studio(n), 1.0); return; }
    vec3 t = normalize(abs(n.y) < 0.99 ? cross(vec3(0, 1, 0), n) : vec3(1, 0, 0)), b = cross(n, t), s = vec3(0.0); float w = 0.0;
    int N = uPass == 1 ? 256 : 1024;
    for (int i = 0; i < N; ++i) {
        vec2 x = vec2((float(i) + 0.5) / float(N), rad2(uint(i))); float ph = 2.0 * PI * x.x;
        if (uPass == 1) {      // GGX prefilter
            float a = uRough * uRough, ct = sqrt((1.0 - x.y) / (1.0 + (a * a - 1.0) * x.y)), st = sqrt(1.0 - ct * ct);
            vec3 h = t * (st * cos(ph)) + b * (st * sin(ph)) + n * ct, l = reflect(-n, h); float nl = dot(n, l);
            if (nl > 0.0) { s += min(textureLod(uSrc, l, uRough * 3.0).rgb, vec3(12.0)) * nl; w += nl; }
        } else {               // cosine-weighted irradiance
            float st = sqrt(x.y); vec3 l = t * (st * cos(ph)) + b * (st * sin(ph)) + n * sqrt(1.0 - x.y);
            s += textureLod(uSrc, l, 3.0).rgb; w += 1.0;
        }
    }
    o = vec4(s / w, 1.0);
}
)";

inline const char* kSsaoFS = R"(
in vec2 vUV; out float o; uniform sampler2D uDepth; uniform sampler2D uG1;
vec3 wpos(vec2 uv, float d) { vec4 p = uInvViewProj * vec4(vec3(uv, d) * 2.0 - 1.0, 1.0); return p.xyz / p.w; }
void main() {
    float d = textureLod(uDepth, vUV, 0.0).r; if (d >= 1.0) { o = 1.0; return; }
    vec3 p = wpos(vUV, d), n = octDec(textureLod(uG1, vUV, 0.0).xy);
    float dist = length(uCam.xyz - p), R = clamp(dist * 0.045, 0.010, 0.11);
    float ph = 2.0 * PI * ign(gl_FragCoord.xy + 5.588238 * mod(uJitter.z, 64.0)), occ = 0.0;
    vec3 t = normalize(abs(n.y) < 0.95 ? cross(vec3(0, 1, 0), n) : cross(vec3(1, 0, 0), n)), b = cross(n, t);
    const int N = 12;
    for (int i = 0; i < N; ++i) {
        float u = (float(i) + 0.5) / float(N), a = ph + float(i) * 2.39996, st = sqrt(u) * 0.97; float rr = R * mix(0.15, 1.0, fract(float(i) * 0.618034 + ph));
        vec3 q = p + (t * (cos(a) * st) + b * (sin(a) * st) + n * (sqrt(1.0 - st * st) + 0.06)) * rr;
        vec4 c = uViewProj * vec4(q, 1.0); vec2 uv = c.xy / c.w * 0.5 + 0.5; float z = c.z / c.w * 0.5 + 0.5;
        float s = textureLod(uDepth, uv, 0.0).r;
        if (s < z) { vec3 hp = wpos(uv, s); float g = length(hp - p); occ += smoothstep(1.0, 0.35, g / (R * 1.4)); }
    }
    o = 1.0 - occ / float(N);
}
)";
inline const char* kAoBlurFS = R"(
in vec2 vUV; out float o; uniform sampler2D uAO; uniform sampler2D uDepth;
float lin(float d) { return uProj[3][2] / (d * 2.0 - 1.0 + uProj[2][2]); }
void main() {
    vec2 px = 1.0 / vec2(textureSize(uAO, 0)); float z0 = lin(textureLod(uDepth, vUV, 0.0).r), s = 0.0, w = 0.0;
    for (int y = -2; y <= 1; ++y) for (int x = -2; x <= 1; ++x) {
        vec2 uv = vUV + (vec2(x, y) + 0.5) * px; float z = lin(textureLod(uDepth, uv, 0.0).r);
        float k = exp(-abs(z - z0) / (0.015 * abs(z0) + 1e-4)); s += textureLod(uAO, uv, 0.0).r * k; w += k;
    }
    o = s / max(w, 1e-4);
}
)";

inline const char* kLightFn = R"(
uniform samplerCube uEnv, uIrr; uniform sampler2DShadow uShadowMap;
float ggxD(float nh, float a) { float d = nh * nh * (a * a - 1.0) + 1.0; return a * a / (PI * d * d); }
float smithV(float nl, float nv, float a) { float k = a * 0.5; return 0.25 / ((nl * (1.0 - k) + k) * (nv * (1.0 - k) + k)); }
vec3 envBrdf(vec3 f0, float r, float nv) { vec4 c = r * vec4(-1.0, -0.0275, -0.572, 0.022) + vec4(1.0, 0.0425, 1.04, -0.04); float a = min(c.x * c.x, exp2(-9.28 * nv)) * c.x + c.y; vec2 ab = vec2(-1.04, 1.04) * a + c.zw; return f0 * ab.x + ab.y; }
vec3 lobe(vec3 n, vec3 v, vec3 l, vec3 alb, vec3 f0, float metal, float rough) {
    float nl = max(dot(n, l), 0.0); if (nl <= 0.0) return vec3(0.0);
    vec3 h = normalize(l + v); float nv = max(dot(n, v), 1e-3), nh = max(dot(n, h), 0.0), vh = max(dot(v, h), 0.0), a = max(rough * rough, 0.004);
    vec3 F = f0 + (1.0 - f0) * pow(1.0 - vh, 5.0);
    return (alb * (1.0 - metal) * (1.0 - F) / PI + min(ggxD(nh, a) * smithV(nl, nv, a), 60.0) * F) * nl;
}
float shadowAt(vec3 p, vec3 n, float noise) {
    vec4 s = uShadow * vec4(p + n * 0.0035, 1.0); vec3 q = s.xyz / s.w * 0.5 + 0.5; if (q.z >= 1.0 || any(lessThan(q.xy, vec2(0.0))) || any(greaterThan(q.xy, vec2(1.0)))) return 1.0;
    float r = 0.0, ph = noise * 2.0 * PI;
    for (int i = 0; i < 10; ++i) { float a = ph + float(i) * 2.39996, d = sqrt((float(i) + 0.5) / 10.0) * 5.0 * uMode.z; r += texture(uShadowMap, vec3(q.xy + vec2(cos(a), sin(a)) * d, q.z - 0.00035)); }
    return r / 10.0;
}
vec3 shade(vec3 p, vec3 n, vec3 alb, float metal, float rough, float ao, float coat, float noise) {
    vec3 v = normalize(uCam.xyz - p), f0 = mix(vec3(0.04), alb, metal), r = reflect(-v, n);
    float nv = clamp(dot(n, v), 0.0, 1.0);
    float so = clamp(pow(nv + ao, exp2(-16.0 * rough - 1.0)) - 1.0 + ao, 0.0, 1.0);
    vec3 F = envBrdf(f0, rough, nv), c;
    vec3 floorTint = mix(vec3(1.0), vec3(0.30), smoothstep(0.05, -0.55, r.y));
    c = texture(uIrr, n).rgb * alb * (1.0 - metal) * ao * uMode.w;
    c += textureLod(uEnv, r, rough * 6.0).rgb * F * so * floorTint * uMode.w;
    if (coat > 0.0) { float fc = (0.04 + 0.96 * pow(1.0 - nv, 5.0)) * coat; c = c * (1.0 - fc) + textureLod(uEnv, r, 0.9).rgb * fc * so * uMode.w; }
    float sh = shadowAt(p, n, noise);
    c += lobe(n, v, uSun.xyz, alb, f0, metal, max(rough, 0.18)) * uSun.w * vec3(1.0, 0.965, 0.92) * sh * mix(1.0, ao, 0.5);
    for (int i = 0; i < 10; ++i) if (uFire[i].w > 0.0) {
        vec3 d = uFire[i].xyz - p; float d2 = dot(d, d) + 4e-4;
        if (d2 < 0.09) c += lobe(n, v, d / sqrt(d2), alb, f0, metal, max(rough, 0.35)) * uFireCol.rgb * uFire[i].w / d2 * sq(1.0 - d2 / 0.09);
    }
    return c;
}
)";

inline const char* kLightFS = R"(
in vec2 vUV; out vec4 o; uniform sampler2D uDepth, uG0, uG1, uG2, uAO, uRefl;
vec3 wpos(vec2 uv, float d) { vec4 p = uInvViewProj * vec4(vec3(uv, d) * 2.0 - 1.0, 1.0); return p.xyz / p.w; }
vec3 background(vec3 d) { return studio(vec3(d.x, clamp(d.y, -0.1, 0.12), d.z)) * 0.55; }
void main() {
    float z = textureLod(uDepth, vUV, 0.0).r; float noise = ign(gl_FragCoord.xy + 5.588238 * mod(uJitter.z, 64.0));
    if (z >= 1.0) { vec3 d = normalize(wpos(vUV, 1.0) - uCam.xyz); o = vec4(mix(vec3(0.016, 0.017, 0.020), vec3(0.030, 0.032, 0.037), smoothstep(-0.1, 0.5, d.y)), 1.0); return; }
    vec3 p = wpos(vUV, z); vec4 a = textureLod(uG0, vUV, 0.0), b = textureLod(uG1, vUV, 0.0), e = textureLod(uG2, vUV, 0.0);
    vec3 alb = a.rgb * a.rgb, n = octDec(b.xy); float ao = b.w * textureLod(uAO, vUV, 0.0).r; bool isFloor = e.w > 1.5;
    bool flat_ = uMode.x > 0.5 && dot(alb, vec3(1.0)) < 0.001 && !isFloor;      // false-coloured surface: no studio light on top
    vec3 c = flat_ ? e.rgb * mix(0.75, 1.0, ao) : shade(p, n, alb, a.w, b.z, ao, isFloor ? 0.0 : e.w, noise) * (isFloor ? vec3(0.16, 0.165, 0.18) : vec3(1.0)) + e.rgb;
    if (isFloor) {            // the machine mirrored in the sealed floor, from the reflection pass
        float F = 0.04 + 0.96 * pow(1.0 - max(dot(normalize(uCam.xyz - p), n), 0.0), 5.0);
        c += textureLod(uRefl, vUV, 0.0).rgb * (F * 1.5 + 0.045) * (1.0 - 0.5 * b.z);
        float far = smoothstep(2.6, 9.0, length(p.xz - vec2(-1.0, 0.0))); c = mix(c, vec3(0.016, 0.017, 0.020), far);
    }
    o = vec4(c, 1.0);
}
)";

// Reflections in the floor, at half resolution: march the mirrored ray through the depth buffer. Alpha carries the
// distance to the hit (0 = miss, -1 = not floor) so the blur can widen with it, as it does on a real satin finish.
inline const char* kReflFS = R"(
in vec2 vUV; out vec4 o; uniform sampler2D uDepth, uG1, uG2, uPrevColor;
vec3 wpos(vec2 uv, float d) { vec4 p = uInvViewProj * vec4(vec3(uv, d) * 2.0 - 1.0, 1.0); return p.xyz / p.w; }
vec3 toScreen(vec3 q) { vec4 c = uViewProj * vec4(q, 1.0); return c.w > 0.0 ? c.xyz / c.w * 0.5 + 0.5 : vec3(-1.0); }
void main() {
    o = vec4(0.0, 0.0, 0.0, -1.0);
    float z = textureLod(uDepth, vUV, 0.0).r; if (z >= 1.0 || textureLod(uG2, vUV, 0.0).w < 1.5) return;
    o.a = 0.0;
    vec3 p = wpos(vUV, z), r = reflect(normalize(p - uCam.xyz), vec3(0, 1, 0));
    float st = 0.026, t = 0.010 + st * ign(gl_FragCoord.xy + 5.588238 * mod(uJitter.z, 64.0));
    for (int i = 0; i < 46; ++i) {
        vec3 q = p + r * t, s = toScreen(q);
        if (any(lessThan(s.xy, vec2(0.0))) || any(greaterThan(s.xy, vec2(1.0)))) return;
        float sz = textureLod(uDepth, s.xy, 0.0).r, thick = st * 2.0 + 0.03;
        if (sz < s.z && length(wpos(s.xy, sz) - q) < thick) {
            float lo = t - st, hi = t;
            for (int k = 0; k < 4; ++k) { float m = 0.5 * (lo + hi); vec3 sm = toScreen(p + r * m); if (textureLod(uDepth, sm.xy, 0.0).r < sm.z) { hi = m; s = sm; } else lo = m; }
            vec4 pc = uPrevViewProj * vec4(p + r * hi, 1.0);
            vec2 ed = smoothstep(vec2(0.0), vec2(0.08), s.xy) * smoothstep(vec2(1.0), vec2(0.92), s.xy);
            // The floor sees undersides. A surface that faces away from the ray is showing the camera its lit top, so
            // only its own glow counts; the unlit side is nearly black.
            float face = smoothstep(0.02, 0.45, -dot(octDec(textureLod(uG1, s.xy, 0.0).xy), r));
            vec3 glow = min(textureLod(uG2, s.xy, 0.0).rgb, vec3(8.0)), seen = min(textureLod(uPrevColor, pc.xy / pc.w * 0.5 + 0.5, 0.0).rgb, vec3(8.0));
            o = vec4(mix(glow, seen, face) * ed.x * ed.y, hi);
            return;
        }
        t += st; st *= 1.065;
    }
}
)";
// Every sample spreads over a radius that grows with its own distance, stretched downwards like any glossy floor.
inline const char* kReflBlurFS = R"(
in vec2 vUV; out vec4 o; uniform sampler2D uRefl; uniform vec2 uAxis;
void main() {
    vec2 px = uAxis / vec2(textureSize(uRefl, 0)); float unit = float(textureSize(uRefl, 0).y) / 720.0, reach = uAxis.y > 0.5 ? 1.7 : 1.0;
    vec3 s = vec3(0.0); float w = 0.0, d = 0.0, dw = 0.0;
    for (int i = -7; i <= 7; ++i) {
        float k = float(i) * 1.25 * reach * unit; vec4 c = textureLod(uRefl, vUV + px * k, 0.0); if (c.a < 0.0) continue;
        float sig = reach * unit * (c.a > 0.0 ? clamp(1.0 + 7.0 * c.a, 1.0, 5.0) : 2.5), g = exp(-0.5 * k * k / (sig * sig)) / sig;
        s += c.rgb * g; w += g; if (c.a > 0.0) { d += c.a * g; dw += g; }
    }
    // Pixels off the floor are filled from their neighbours too, so edges stay clean when this is enlarged
    o = vec4(s / max(w, 1e-5), textureLod(uRefl, vUV, 0.0).a < 0.0 ? -1.0 : dw > 0.0 ? d / dw : 0.0);
}
)";

// Casings in x-ray view: only the outermost surface, mostly visible at grazing angles.
inline const char* kGlassFS = R"(
in vec3 vPos; in vec3 vObj; in vec3 vNor; in vec2 vUV; in vec4 vPrev; in vec4 vCur; in float vField; flat in vec3 vTag; flat in vec4 vParam;
out vec4 o; uniform float uGlass;
void main() {
    vec3 n = normalize(vNor); if (!gl_FrontFacing) n = -n; vec3 v = normalize(uCam.xyz - vPos);
    float nv = clamp(dot(n, v), 0.0, 1.0), rim = pow(1.0 - nv, 2.6);
    vec3 env = textureLod(uEnv, reflect(-v, n), 1.6).rgb;
    vec3 tint = vec3(0.42, 0.60, 0.78);
    float a = mix(0.055, 0.72, rim) * uGlass;
    vec3 c = tint * (0.16 + 0.60 * rim) + env * (0.05 + 0.22 * rim);
    if (uMode.x > 0.5 && uMode.x < 1.5 && vTag.y > 0.5) { vec4 f = fetchField(vTag.y, vField); float T = vTag.y > 1.5 ? f.x : f.w; c = heatMap((T - uRange.x) / (uRange.y - uRange.x)); a = mix(0.10, 0.55, rim) * uGlass; }
    o = vec4(c * a, a);
}
)";

// Flame kernel and burned gas inside a cylinder, ray-marched in the bore's own frame.
inline const char* kFlameVS = R"(
layout(location = 0) in vec3 aPos;
uniform mat4 uModel; uniform vec4 uCylDim;   // bore radius, chamber height, flame radius, gas temperature
out vec3 vPos;
void main() { vec3 p = aPos * vec3(uCylDim.x * 0.997, uCylDim.y, uCylDim.x * 0.997); vPos = (uModel * vec4(p, 1.0)).xyz; gl_Position = uViewProj * vec4(vPos, 1.0); }
)";
inline const char* kFlameFS = R"(
in vec3 vPos; out vec4 o; uniform mat4 uModelInv; uniform vec4 uCylDim; uniform vec4 uGas;   // heat release 0..1, burned fraction, seed, cut on
uniform sampler2D uDepth;
void main() {
    vec3 ro = (uModelInv * vec4(uCam.xyz, 1.0)).xyz, rd = normalize((uModelInv * vec4(vPos, 1.0)).xyz - ro);
    // Enter/exit of the ray through the cylinder; local y runs from the crown (0) up to the chamber roof (h).
    float A = dot(rd.xz, rd.xz), Bq = dot(ro.xz, rd.xz), C = dot(ro.xz, ro.xz) - sq(uCylDim.x), D = Bq * Bq - A * C; if (D <= 0.0) discard;
    float t0 = (-Bq - sqrt(D)) / A, t1 = (-Bq + sqrt(D)) / A, y0 = -ro.y / rd.y, y1 = (uCylDim.y - ro.y) / rd.y;
    t0 = max(max(t0, min(y0, y1)), 0.0); t1 = min(t1, max(y0, y1));
    if (uGas.w > 0.5) { vec3 cn = mat3(uModelInv) * uClip.xyz; float cd = uClip.w - dot((inverse(uModelInv) * vec4(0, 0, 0, 1)).xyz, uClip.xyz); float dn = dot(rd, cn), dd = cd - dot(ro, cn); if (abs(dn) > 1e-5) { float tc = dd / dn; if (dn > 0.0) t1 = min(t1, tc); else t0 = max(t0, tc); } else if (dd < 0.0) discard; }
    vec2 suv = gl_FragCoord.xy * uRes.zw; float z = texture(uDepth, suv).r; vec4 wp = uInvViewProj * vec4(vec3(suv, z) * 2.0 - 1.0, 1.0); t1 = min(t1, length(wp.xyz / wp.w - uCam.xyz));
    if (t1 <= t0) discard;
    const int N = 14; float dt = (t1 - t0) / float(N), j = ign(gl_FragCoord.xy + 5.588238 * mod(uJitter.z, 64.0)); vec3 e = vec3(0.0); float a = 0.0;
    for (int i = 0; i < N; ++i) {
        vec3 q = ro + rd * (t0 + (float(i) + j) * dt); vec3 d = q - vec3(0.0, uCylDim.y, 0.0); float r = length(d);
        float w = texture(uNoise, q * 26.0 + vec3(uGas.z, uGas.z * 0.7, 0.0)).r - 0.5, w2 = texture(uNoise, q * 70.0 + uGas.z).g - 0.5;
        float s = r - uCylDim.z + (w * 0.010 + w2 * 0.004) * smoothstep(0.002, 0.012, uCylDim.z);
        float front = exp(-sq(s / 0.0016)), inside = smoothstep(0.0015, -0.003, s);
        float curl = 0.55 + 0.9 * texture(uNoise, q * 34.0 + vec3(0.0, uGas.z, uGas.z)).b;
        e += (vec3(0.16, 0.40, 1.0) * front * 5.0 + vec3(1.0, 0.40, 0.09) * inside * curl * smoothstep(900.0, 2600.0, uCylDim.w)) * dt * 26.0;
        a += inside * dt * 9.0;
    }
    a = clamp(a * uGas.x, 0.0, 0.6); o = vec4(e * (0.10 + 0.9 * uGas.x), a);
}
)";

// Soft round sprites: water vapour from a cold exhaust, steam from the cap, afterfire.
inline const char* kPartVS = R"(
layout(location = 0) in vec4 aP; layout(location = 1) in vec4 aC;
out vec2 vQ; out vec4 vC; out float vZ;
void main() {
    vec2 c = vec2((gl_VertexID & 1) * 2 - 1, (gl_VertexID >> 1) * 2 - 1); vec3 r = vec3(uView[0][0], uView[1][0], uView[2][0]), u = vec3(uView[0][1], uView[1][1], uView[2][1]);
    vec3 p = aP.xyz + (r * c.x + u * c.y) * aP.w; gl_Position = uViewProj * vec4(p, 1.0); vQ = c; vC = aC; vZ = gl_Position.w;
}
)";
inline const char* kPartFS = R"(
in vec2 vQ; in vec4 vC; in float vZ; out vec4 o; uniform sampler2D uDepth;
void main() { float r = dot(vQ, vQ); if (r > 1.0) discard; float d = textureLod(uDepth, gl_FragCoord.xy * uRes.zw, 0.0).r; float z = uProj[3][2] / (d * 2.0 - 1.0 + uProj[2][2]);
    float a = abs(vC.a) * sq(1.0 - r) * clamp((z - vZ) / 0.05, 0.0, 1.0); o = vec4(vC.rgb * a, vC.a < 0.0 ? 0.0 : a); }      // negative alpha: light only, hides nothing
)";

inline const char* kTaaFS = R"(
in vec2 vUV; out vec4 o; uniform sampler2D uCur, uHist, uVel, uDepth; uniform float uBlend;
vec3 toY(vec3 c) { return vec3(dot(c, vec3(0.25, 0.5, 0.25)), dot(c, vec3(0.5, 0.0, -0.5)), dot(c, vec3(-0.25, 0.5, -0.25))); }
vec3 toC(vec3 c) { return vec3(c.x + c.y - c.z, c.x + c.z, c.x - c.y - c.z); }
vec3 tm(vec3 c) { return c / (1.0 + max(c.r, max(c.g, c.b))); } vec3 itm(vec3 c) { return c / max(1e-4, 1.0 - max(c.r, max(c.g, c.b))); }
void main() {
    vec2 px = uRes.zw; vec2 best = vUV; float bz = 1.0;
    for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) { vec2 q = vUV + vec2(x, y) * px; float z = textureLod(uDepth, q, 0.0).r; if (z < bz) { bz = z; best = q; } }
    vec2 v = textureLod(uVel, best, 0.0).xy * 0.5, h = vUV - v; vec3 c = toY(tm(textureLod(uCur, vUV, 0.0).rgb)), m1 = vec3(0.0), m2 = vec3(0.0);
    for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) { vec3 s = toY(tm(textureLod(uCur, vUV + vec2(x, y) * px, 0.0).rgb)); m1 += s; m2 += s * s; }
    m1 /= 9.0; vec3 sd = sqrt(max(m2 / 9.0 - m1 * m1, 0.0)) * 1.25;
    if (any(lessThan(h, vec2(0.0))) || any(greaterThan(h, vec2(1.0)))) { o = vec4(itm(max(toC(c), 0.0)), 1.0); return; }
    // Catmull-Rom history fetch in five bilinear taps
    vec2 sp = h * uRes.xy, t1 = floor(sp - 0.5) + 0.5, f = sp - t1, w0 = f * (-0.5 + f * (1.0 - 0.5 * f)), w1 = 1.0 + f * f * (-2.5 + 1.5 * f), w2 = f * (0.5 + f * (2.0 - 1.5 * f)), w3 = f * f * (-0.5 + 0.5 * f), w12 = w1 + w2;
    vec2 p0 = (t1 - 1.0) * px, p3 = (t1 + 2.0) * px, p12 = (t1 + w2 / w12) * px;
    vec4 s = vec4(textureLod(uHist, vec2(p12.x, p0.y), 0.0).rgb, 1.0) * (w12.x * w0.y) + vec4(textureLod(uHist, vec2(p0.x, p12.y), 0.0).rgb, 1.0) * (w0.x * w12.y) + vec4(textureLod(uHist, p12, 0.0).rgb, 1.0) * (w12.x * w12.y)
           + vec4(textureLod(uHist, vec2(p3.x, p12.y), 0.0).rgb, 1.0) * (w3.x * w12.y) + vec4(textureLod(uHist, vec2(p12.x, p3.y), 0.0).rgb, 1.0) * (w12.x * w3.y);
    vec3 hc = toY(tm(max(s.rgb / s.w, 0.0))), q = hc - m1; vec3 k = abs(q / max(sd, 1e-4)); float mk = max(k.x, max(k.y, k.z)); if (mk > 1.0) hc = m1 + q / mk;
    float b = mix(uBlend, 0.35, clamp(length(v * uRes.xy) * 0.04, 0.0, 1.0));
    o = vec4(itm(max(toC(mix(hc, c, b)), 0.0)), 1.0);
}
)";

inline const char* kDownFS = R"(
in vec2 vUV; out vec4 o; uniform sampler2D uSrc; uniform float uFirst;
void main() {
    vec2 t = 1.0 / vec2(textureSize(uSrc, 0)); vec3 s = vec3(0.0);
    s += texture(uSrc, vUV).rgb * 0.125;
    s += (texture(uSrc, vUV + t * vec2(-2, -2)).rgb + texture(uSrc, vUV + t * vec2(2, -2)).rgb + texture(uSrc, vUV + t * vec2(-2, 2)).rgb + texture(uSrc, vUV + t * vec2(2, 2)).rgb) * 0.03125;
    s += (texture(uSrc, vUV + t * vec2(0, -2)).rgb + texture(uSrc, vUV + t * vec2(-2, 0)).rgb + texture(uSrc, vUV + t * vec2(2, 0)).rgb + texture(uSrc, vUV + t * vec2(0, 2)).rgb) * 0.0625;
    s += (texture(uSrc, vUV + t * vec2(-1, -1)).rgb + texture(uSrc, vUV + t * vec2(1, -1)).rgb + texture(uSrc, vUV + t * vec2(-1, 1)).rgb + texture(uSrc, vUV + t * vec2(1, 1)).rgb) * 0.125;
    if (uFirst > 0.5) { float l = max(s.r, max(s.g, s.b)); s *= max(l - 1.6, 0.0) / max(l, 1e-4); s = min(s, vec3(30.0)); }
    o = vec4(s, 1.0);
}
)";
inline const char* kUpFS = R"(
in vec2 vUV; out vec4 o; uniform sampler2D uSrc;
void main() { vec2 t = 1.0 / vec2(textureSize(uSrc, 0)); vec3 s = texture(uSrc, vUV).rgb * 4.0;
    s += (texture(uSrc, vUV + t * vec2(-1, 0)).rgb + texture(uSrc, vUV + t * vec2(1, 0)).rgb + texture(uSrc, vUV + t * vec2(0, -1)).rgb + texture(uSrc, vUV + t * vec2(0, 1)).rgb) * 2.0;
    s += texture(uSrc, vUV + t * vec2(-1, -1)).rgb + texture(uSrc, vUV + t * vec2(1, -1)).rgb + texture(uSrc, vUV + t * vec2(-1, 1)).rgb + texture(uSrc, vUV + t * vec2(1, 1)).rgb; o = vec4(s / 16.0, 1.0); }
)";
inline const char* kFinalFS = R"(
in vec2 vUV; out vec4 o; uniform sampler2D uSrc, uBloom; uniform vec2 uOut; uniform vec3 uHaze[3]; uniform float uHazeAmt; uniform sampler3D uNoise;
vec3 curve(vec3 x) { x *= 1.0; vec3 y = 1.0 - exp(-x * (1.0 + 0.55 * x) / (1.0 + 0.45 * x)); return y; }
void main() {
    vec2 uv = vUV;
    for (int i = 0; i < 3; ++i) {          // hot gas bends the light behind the outlets
        vec2 d = (uv - uHaze[i].xy) * vec2(uOut.x / uOut.y, 1.0); float r = uHaze[i].z; if (r > 0.0) { float k = exp(-dot(d, d) / (r * r)) * uHazeAmt; vec2 w = vec2(texture(uNoise, vec3(uv * 9.0, uCam.w * 1.7)).r, texture(uNoise, vec3(uv * 9.0 + 3.7, uCam.w * 1.9)).g) - 0.5; uv += w * k * 0.0010; }
    }
    vec2 t = 1.0 / vec2(textureSize(uSrc, 0)); vec3 c = texture(uSrc, uv).rgb;
    vec3 nb = (texture(uSrc, uv + vec2(t.x, 0)).rgb + texture(uSrc, uv - vec2(t.x, 0)).rgb + texture(uSrc, uv + vec2(0, t.y)).rgb + texture(uSrc, uv - vec2(0, t.y)).rgb) * 0.25;
    c = max(c + clamp((c - nb) * 0.45, -0.25 * c - 0.02, 0.35 * c + 0.02), 0.0);
    c += texture(uBloom, uv).rgb * 0.032; c *= uJitter.w;
    float l = dot(c, vec3(0.2126, 0.7152, 0.0722)); vec3 pc = curve(c), lc = c * (curve(vec3(l)).x / max(l, 1e-4)); c = mix(pc, lc, 0.35);
    c = clamp(c, 0.0, 1.0); c = mix(c, c * c * (3.0 - 2.0 * c), 0.28);
    vec2 q = vUV - 0.5; c *= 1.0 - 0.38 * smoothstep(0.10, 0.62, dot(q, q));
    c = mix(12.92 * c, 1.055 * pow(max(c, 0.0031308), vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c));
    o = vec4(c + (ign(gl_FragCoord.xy) - 0.5) / 255.0, 1.0);
}
)";

}  // namespace gfx::glsl
