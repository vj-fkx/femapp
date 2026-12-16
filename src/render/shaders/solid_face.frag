#version 440

layout(location = 0) in vec4 v_color;
layout(location = 1) in vec3 v_normal;

layout(location = 0) out vec4 fragColor;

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
    // REQ-019b-18: the light along the view, 0.35 + 0.65 |n . v|; the
    // absolute value lights a face seen from either side.
    float length2 = dot(v_normal, v_normal);
    float facing = length2 > 0.0 ? abs(v_normal.z) * inversesqrt(length2) : 1.0;
    float light = 0.35 + 0.65 * facing;

    // Alpha carries flags: bit 0 = selected.
    int flags = int(v_color.a * 255.0 + 0.5);
    vec3 base = (flags & 1) != 0 ? u.highlightColor.rgb : v_color.rgb;
    fragColor = vec4(base * light, 1.0);
}
