#version 440

// Feature 024 (design 024 §5.5; REQ-024-17, 20): a corner of a 2D element,
// moved with the deformed shape: position + scale x displacement.

layout(location = 0) in vec3 position;     // from the origin of the scene
layout(location = 1) in vec3 displacement; // of its node
layout(location = 2) in float value;       // of the corner (binding 1)

layout(location = 0) out float v_value;

layout(std140, binding = 0) uniform PlaneUniforms
{
    mat4 viewProjection;
    vec4 origin;     // origin of the scene minus the camera target
    vec4 params;     // scale, 1: colored, bands (0: continuous)
    vec4 range;      // min, max
    vec4 plainColor; // not colored, or no value
}
u;

void main()
{
    v_value = value;
    gl_Position = u.viewProjection * vec4(position + u.params.x * displacement + u.origin.xyz, 1.0);
}
