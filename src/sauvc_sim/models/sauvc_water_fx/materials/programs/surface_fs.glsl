// Permukaan air kolam (dilihat dari atas dan dari bawah air).
//  - Riak: jumlah gelombang sinus berarah (dispersi gravitasi + kapiler), hanya mengubah normal.
//  - Dari atas: Fresnel (Schlick), pantulan langit, kilau matahari. Bagian yang tembus
//    pandang dibiarkan transparan; warna air di bawahnya dihitung shader lantai (pool_fs).
//  - Dari bawah: Snell's window (langit hanya terlihat dalam kerucut ~48.6 derajat),
//    di luar itu total internal reflection, lalu kabut air sesuai jarak.
// Warna uniform ditulis dalam sRGB; Gazebo mengubah output shader ke sRGB, jadi
// semua perhitungan di sini linear.
#version 330

in block
{
  vec3 wpos;
} inPs;

uniform vec3 camera_position;   // posisi kamera, frame world
uniform float t;                // waktu simulasi (s)
uniform float side;             // 1 = bidang hadap atas, -1 = hadap bawah
uniform vec3 sun_dir;           // arah datang cahaya matahari (menuju lantai)
uniform vec3 sky_zenith;
uniform vec3 sky_horizon;
uniform vec3 water_scatter;     // warna air (cahaya terhambur)
uniform vec3 water_extinction;  // koefisien redaman per meter (R, G, B)
uniform float ripple;           // kemiringan riak (0 = air diam)

out vec4 fragColor;

const float N_WATER = 1.333;
const int NWAVES = 10;

vec3 lin(vec3 c) { return pow(c, vec3(2.2)); }

vec2 waveGrad(vec2 p, float detail)
{
  vec2 g = vec2(0.0);
  float wavelength = 3.0;
  float slope = ripple;
  for (int i = 0; i < NWAVES; ++i)
  {
    float ang = float(i) * 2.39996 + 0.4;          // sudut emas: arah tidak berulang
    vec2 d = vec2(cos(ang), sin(ang));
    float k = 6.28318 / wavelength;
    float w = sqrt(9.81 * k + 0.074 / 1000.0 * k * k * k);
    float phase = float(i) * 1.7;
    // gelombang pendek dimatikan kalau lebih kecil dari piksel (anti-aliasing)
    float keep = 1.0 - smoothstep(0.5, 1.5, detail / wavelength);
    g += keep * slope * cos(k * dot(d, p) - w * t + phase) * d;
    wavelength *= 0.7;
    slope *= 0.9;
  }
  return g;
}

vec3 sky(vec3 dir)
{
  float h = clamp(dir.z, 0.0, 1.0);
  vec3 c = mix(lin(sky_horizon), lin(sky_zenith), pow(h, 0.5));
  // di bawah horizon: tepi kolam / bangunan, lebih gelap
  return dir.z < 0.0 ? lin(sky_horizon) * 0.35 : c;
}

void main()
{
  vec3 V = inPs.wpos - camera_position;
  float dist = length(V);
  V /= dist;
  bool above = camera_position.z > inPs.wpos.z;

  // Dua bidang (hadap atas dan hadap bawah) di posisi sama: pakai yang menghadap kamera.
  if (above != (side > 0.0))
    discard;

  vec3 L = -normalize(sun_dir);   // menuju matahari
  vec3 scatter = lin(water_scatter);

  float pix = length(fwidth(inPs.wpos.xy)) * 4.0;   // ukuran piksel di permukaan (m)
  vec3 N = normalize(vec3(-waveGrad(inPs.wpos.xy, pix), 1.0));

  if (above)
  {
    float cosi = clamp(dot(-V, N), 0.0, 1.0);
    float F = 0.02 + 0.98 * pow(1.0 - cosi, 5.0);
    vec3 R = reflect(V, N);
    vec3 refl = sky(R);
    float rl = max(dot(R, L), 0.0);
    float spec = pow(rl, 1200.0) * 12.0 + pow(rl, 90.0) * 0.35;

    float base = 0.08;  // sedikit warna air untuk objek di bawah permukaan
    vec3 col = (F * refl + base * scatter) / (F + base) + vec3(spec);
    float alpha = clamp(F + base + spec * 0.5, 0.0, 1.0);
    fragColor = vec4(col, alpha);
    return;
  }

  // Kamera di bawah air, melihat ke atas.
  float cosi = clamp(dot(V, N), 0.0, 1.0);
  float sint2 = N_WATER * N_WATER * (1.0 - cosi * cosi);
  vec3 col;
  float alpha;
  vec3 mirror = scatter * 0.8;   // pantulan isi kolam
  if (sint2 >= 1.0)
  {
    col = mirror;    // total internal reflection
    alpha = 1.0;
  }
  else
  {
    float cost = sqrt(1.0 - sint2);
    float F = 0.02 + 0.98 * pow(1.0 - cost, 5.0);
    vec3 T = refract(V, -N, N_WATER);
    vec3 trans = sky(T) * 1.4 + vec3(pow(max(dot(T, L), 0.0), 400.0) * 10.0);
    col = mix(trans, mirror, F);
    alpha = mix(0.7, 1.0, F);
  }

  // Kabut air sepanjang jarak kamera -> permukaan.
  vec3 Tr = exp(-water_extinction * dist);
  col = col * Tr + scatter * (1.0 - Tr);
  alpha = mix(1.0, alpha, (Tr.r + Tr.g + Tr.b) / 3.0);
  fragColor = vec4(col, alpha);
}
