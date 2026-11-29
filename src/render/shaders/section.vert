#version 440

// Feature 013 (design 013 §5.5): a vertex of an extruded section, moved with
// the deformed shape: centre + r + scale (displacement + rotation x r).

layout(location = 0) in vec3 centre;       // of its sample, from the origin of the scene
layout(location = 1) in vec3 offset;       // r, from the axis (global)
layout(location = 2) in vec3 displacement; // of its sample
layout(location = 3) in vec3 rotation;     // of its sample
layout(location = 4) in vec3 normal;       // of its face
layout(location = 5) in float value;       // of its sample (binding 1)

layout(location = 0) out float v_value;
layout(location = 1) out vec3 v_normal; // in view space

layout(std140, binding = 0) uniform SectionUniforms {
    mat4 viewProjection;
    mat4 view;
    vec4 origin;     // origin of the scene minus the camera target
    vec4 params;     // scale, 1: colored, bands (0: continuous)
    vec4 range;      // min, max
    vec4 plainColor; // not colored, or no value
} u;

void main()
{
    vec3 moved = displacement + cross(rotation, offset);
    vec4 p = vec4(centre + offset + u.params.x * moved + u.origin.xyz, 1.0);
    v_value = value;
    v_normal = mat3(u.view) * normal;
    gl_Position = u.viewProjection * p;
}
