// Vertex shader bersama untuk permukaan air dan lapisan lantai/dinding kolam.
// Hanya meneruskan posisi frame world. Normal dihitung di fragment shader dari
// turunan posisi: mesh Ogre-Next menyimpan normal sebagai qtangent, bukan "normal".
#version 330

in vec4 vertex;

uniform mat4 worldviewproj_matrix;
uniform mat4 world_matrix;

out gl_PerVertex
{
  vec4 gl_Position;
};

out block
{
  vec3 wpos;
} outVs;

void main()
{
  outVs.wpos = (world_matrix * vertex).xyz;
  gl_Position = worldviewproj_matrix * vertex;
}
