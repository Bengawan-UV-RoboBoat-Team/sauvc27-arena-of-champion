// Lapisan lantai dan dinding kolam: ubin + nat, garis lane, kaustik bergerak,
// cahaya matahari yang teredam kedalaman, dan kabut air sepanjang jalur pandang.
// Shader ini tidak memakai lampu Gazebo (unlit): pencahayaan dihitung di sini.
// Warna uniform ditulis dalam sRGB; perhitungan linear (Gazebo mengubah output ke sRGB).
#version 330

in block
{
  vec3 wpos;
} inPs;

uniform vec3 camera_position;
uniform float t;
uniform vec3 sun_dir;
uniform vec3 sun_color;
uniform vec3 ambient;
uniform vec3 water_scatter;
uniform vec3 water_extinction;
uniform float caustic_strength;
uniform float caustic_scale;     // jumlah sel kaustik per meter

uniform vec3 tile_color;
uniform vec3 grout_color;
uniform float tile_size;         // m
uniform float grout_width;       // m

// Garis lane di lantai: lane_n garis pada y = lane_y0 + i * lane_dy, dari x0 ke x1, ujung T.
uniform vec3 lane_color;
uniform float lane_y0;
uniform float lane_dy;
uniform float lane_n;
uniform float lane_w;
uniform float lane_x0;
uniform float lane_x1;
uniform float lane_t_len;

out vec4 fragColor;

const float N_WATER = 1.333;

vec3 lin(vec3 c) { return pow(c, vec3(2.2)); }

float valueNoise(vec2 p)
{
  vec2 i = floor(p);
  vec2 f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  float a = fract(sin(dot(i, vec2(127.1, 311.7))) * 43758.5453);
  float b = fract(sin(dot(i + vec2(1.0, 0.0), vec2(127.1, 311.7))) * 43758.5453);
  float c = fract(sin(dot(i + vec2(0.0, 1.0), vec2(127.1, 311.7))) * 43758.5453);
  float d = fract(sin(dot(i + vec2(1.0, 1.0), vec2(127.1, 311.7))) * 43758.5453);
  return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

float hash1(vec2 p)
{
  return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

vec2 hash2(vec2 p)
{
  p = vec2(dot(p, vec2(127.1, 311.7)), dot(p, vec2(269.5, 183.3)));
  return fract(sin(p) * 43758.5453);
}

// Jarak ke tepi sel Voronoi (F2 - F1); titik sel bergerak melingkar.
float voronoiEdge(vec2 p, float time)
{
  vec2 ip = floor(p);
  vec2 fp = fract(p);
  float f1 = 8.0;
  float f2 = 8.0;
  for (int j = -1; j <= 1; ++j)
  {
    for (int i = -1; i <= 1; ++i)
    {
      vec2 o = vec2(float(i), float(j));
      vec2 r = hash2(ip + o);
      r = 0.5 + 0.42 * sin(time + 6.2831 * r);
      vec2 d = o + r - fp;
      float dd = dot(d, d);
      if (dd < f1) { f2 = f1; f1 = dd; }
      else if (dd < f2) { f2 = dd; }
    }
  }
  return sqrt(f2) - sqrt(f1);
}

float caustic(vec2 p, float blur)
{
  p *= caustic_scale;
  // warp dua tingkat: tepi sel jadi lengkung, tidak seperti jaring
  vec2 q = p + 0.45 * vec2(valueNoise(p * 0.7 + t * 0.15), valueNoise(p * 0.7 + 7.3 - t * 0.13));
  q += 0.18 * vec2(sin(q.y * 2.1 + t * 0.9), cos(q.x * 1.9 - t * 0.8));
  float w = 0.05 + blur;
  float a = voronoiEdge(q + vec2(t * 0.10, t * 0.06), t * 0.8);
  float b = voronoiEdge(q * 1.41 + vec2(5.2 - t * 0.08, 1.3 + t * 0.11), t * 1.05);
  float ca = 1.0 - smoothstep(0.0, w, a);
  float cb = 1.0 - smoothstep(0.0, w * 1.3, b);
  float c = ca * ca * 0.8 + cb * cb * 0.5 + ca * cb * 2.0;
  // terang-redup skala besar (fokus gelombang berubah-ubah)
  return c * (0.45 + 0.9 * valueNoise(p * 0.35 + vec2(t * 0.05, -t * 0.04)));
}

// 1 di nat, 0 di ubin. Nat memudar di kejauhan (anti-aliasing).
float groutMask(vec2 uv)
{
  vec2 g = uv / tile_size;
  vec2 f = abs(fract(g) - 0.5) * tile_size;          // jarak ke tengah ubin (m)
  vec2 edge = 0.5 * tile_size - f;                     // jarak ke nat
  vec2 fw = fwidth(uv) + 1e-5;
  vec2 m = 1.0 - smoothstep(grout_width * 0.5 - fw, grout_width * 0.5 + fw, edge);
  float fade = 1.0 - smoothstep(0.15, 0.6, max(fw.x, fw.y) / tile_size);
  return max(m.x, m.y) * fade;
}

float laneMask(vec2 p)
{
  float idx = clamp(floor((p.y - lane_y0) / lane_dy + 0.5), 0.0, lane_n - 1.0);
  float dy = abs(p.y - (lane_y0 + idx * lane_dy));
  float hw = 0.5 * lane_w;
  bool line = dy < hw && p.x > lane_x0 && p.x < lane_x1;
  bool tee = dy < 0.5 * lane_t_len && (abs(p.x - lane_x0) < hw || abs(p.x - lane_x1) < hw);
  return (line || tee) ? 1.0 : 0.0;
}

void main()
{
  vec3 P = inPs.wpos;
  // normal datar dari turunan posisi, dibalik supaya menghadap kamera (bagian dalam kolam)
  vec3 n = normalize(cross(dFdx(P), dFdy(P)));
  if (dot(n, camera_position - P) < 0.0)
    n = -n;

  // --- Warna permukaan (albedo) ---
  vec2 uv;
  if (abs(n.z) > 0.5)      uv = P.xy;
  else if (abs(n.x) > 0.5) uv = P.yz;
  else                     uv = P.xz;

  vec2 tileId = floor(uv / tile_size);
  vec3 albedo = lin(tile_color) * (0.93 + 0.12 * hash1(tileId));
  albedo = mix(albedo, lin(grout_color), groutMask(uv));
  if (n.z > 0.7)
    albedo = mix(albedo, lin(lane_color), laneMask(P.xy));
  vec3 scatter = lin(water_scatter);
  vec3 sun = lin(sun_color);
  vec3 amb = lin(ambient);

  // --- Pencahayaan ---
  vec3 Ls = -normalize(sun_dir);                     // menuju matahari, di udara
  float depth = max(-P.z, 0.0);
  vec3 col;
  if (P.z > 0.0)
  {
    // di atas permukaan air (tepi dinding)
    col = albedo * (sun * max(dot(n, Ls), 0.0) + amb);
  }
  else
  {
    // sinar matahari dibiaskan masuk air
    vec3 Lw = -refract(-Ls, vec3(0.0, 0.0, 1.0), 1.0 / N_WATER);
    float path = depth / max(Lw.z, 0.2);
    vec3 Tsun = exp(-water_extinction * path);

    // Pola kaustik: di lantai, titik di permukaan tempat sinar ini masuk; di dinding,
    // koordinat dinding (z sedikit diregangkan) dan lebih redup.
    bool wall = abs(n.z) < 0.5;
    vec2 ps = wall ? vec2(uv.x, uv.y * 0.6) : P.xy + Lw.xy * path;
    float blur = clamp(fwidth(ps.x + ps.y) * caustic_scale * 1.5, 0.0, 0.35) + 0.03 / (depth + 0.2);
    float c = caustic(ps, blur) * (wall ? 0.55 : 1.0);
    float cfade = smoothstep(0.0, 0.25, depth) * (1.0 - smoothstep(0.25, 0.6, blur));
    float lit = max(dot(n, Lw), 0.0) * 0.6 + 0.4;   // dinding tetap dapat cahaya hambur
    vec3 light = sun * Tsun * lit * (0.6 + caustic_strength * c * cfade);
    light += amb * 0.5;
    col = albedo * light;
  }

  // --- Kabut air sepanjang jalur pandang (hanya bagian yang di dalam air) ---
  vec3 C = camera_position;
  float L = length(P - C);
  float inWater;
  if (C.z <= 0.0 && P.z <= 0.0)      inWater = L;
  else if (C.z > 0.0 && P.z > 0.0)   inWater = 0.0;
  else if (C.z > 0.0)                inWater = L * (-P.z) / (C.z - P.z);
  else                               inWater = L * (-C.z) / (P.z - C.z);
  vec3 Tv = exp(-water_extinction * inWater);
  col = col * Tv + scatter * (1.0 - Tv);

  fragColor = vec4(col, 1.0);
}
