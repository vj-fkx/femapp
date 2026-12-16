#version 440

// Feature 019b (design §5.7): the faces of the solids, shaded by their
// normal at each vertex, in their color (or the highlight when bit 0 of
// the alpha is set).

layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec4 color;

layout(location = 0) out vec4 v_color;
layout(location = 1) out vec3 v_normal;

layout(std140, binding = 0) uniform MeshUniforms {
    mat4 viewProjection;
    mat4 view;
    vec4 offset;
    vec4 params;
    vec4 edgeColor;
    vec4 highlightColor;
} u;

void main()
{
    v_color = color;
    v_normal = mat3(u.view) * normal;
    gl_Position = u.viewProjection * vec4(position + u.offset.xyz, 1.0);
}
