#version 440

// Feature 013 (design 013 §5.3): the diagram of an internal force: a vertex
// on the axis (tip 0) or at the tip of its ordinate (tip 1), moved by
// scale x value x direction.

layout(location = 0) in vec3 base;      // from the origin of the diagram
layout(location = 1) in vec3 direction; // of the ordinate, unit
layout(location = 2) in float value;
layout(location = 3) in float tip;

layout(location = 0) out float v_value;

layout(std140, binding = 0) uniform DiagramUniforms {
    mat4 viewProjection;
    vec4 offset;        // origin of the diagram minus the camera target
    vec4 params;        // scale, 1: the outline
    vec4 positiveColor; // rgb, alpha of the fill
    vec4 negativeColor;
    vec4 outlineColor;
} u;

void main()
{
    v_value = value;
    vec3 p = base + tip * u.params.x * value * direction;
    gl_Position = u.viewProjection * vec4(p + u.offset.xyz, 1.0);
}
