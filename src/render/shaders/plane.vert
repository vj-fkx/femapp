#version 440

// Feature 024 (design 024 §5.5; REQ-024-17, 20): a corner of a 2D element,
// moved with the deformed shape: position + scale x displacement. Feature
// 025 (design §5.4; REQ-025-22, 23): also the outer faces of the 3D elements
// and the cut section; the undeformed position goes to the clip plane and
// the drawn one to the shading.

layout(location = 0) in vec3 position;     // from the origin of the scene
layout(location = 1) in vec3 displacement; // of its node
layout(location = 2) in float value;       // of the corner (binding 1)

layout(location = 0) out float v_value;
layout(location = 1) out vec3 v_model; // undeformed, from the origin of the scene
layout(location = 2) out vec3 v_drawn; // drawn, from the origin of the scene

layout(std140, binding = 0) uniform PlaneUniforms
{
    mat4 viewProjection;
    vec4 origin;     // origin of the scene minus the camera target
    vec4 params;     // scale, 1: colored, bands (0: continuous)
    vec4 range;      // min, max
    vec4 plainColor; // not colored, or no value
    vec4 clipNormal; // xyz; w: 1 clipped
    vec4 clipPoint;  // xyz, from the origin of the scene
    vec4 light;      // xyz: the viewing direction; w: 1 shaded
}
u;

void main()
{
    v_value = value;
    v_model = position;
    v_drawn = position + u.params.x * displacement;
    gl_Position = u.viewProjection * vec4(v_drawn + u.origin.xyz, 1.0);
}
