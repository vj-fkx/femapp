#version 440

// Feature 013 (REQ-013-08, 09): an extruded section, lit on both sides as
// the faces of the mesh, in the colors of the result (render::valueColor)
// or plain.

layout(location = 0) in float v_value;
layout(location = 1) in vec3 v_normal;

layout(location = 0) out vec4 fragColor;

layout(std140, binding = 0) uniform SectionUniforms {
    mat4 viewProjection;
    mat4 view;
    vec4 origin;
    vec4 params;
    vec4 range;
    vec4 plainColor;
} u;

layout(binding = 1) uniform sampler2D colormap;

void main()
{
    float light = 0.35 + 0.65 * abs(normalize(v_normal).z);
    vec3 base = u.plainColor.rgb;
    if (u.params.y > 0.5 && !isnan(v_value) && !isinf(v_value)) {
        float span = u.range.y - u.range.x;
        float t = span > 0.0 ? clamp((v_value - u.range.x) / span, 0.0, 1.0) : 0.0;
        float bands = u.params.z;
        if (bands >= 1.0) {
            float band = min(floor(t * bands), bands - 1.0);
            t = (band + 0.5) / bands;
        }
        // Texel i holds the color at i / 255.
        base = texture(colormap, vec2((t * 255.0 + 0.5) / 256.0, 0.5)).rgb;
    }
    fragColor = vec4(base * light, 1.0);
}
