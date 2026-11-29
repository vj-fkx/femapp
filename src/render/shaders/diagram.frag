#version 440

// Feature 013 (REQ-013-06): the fill of a diagram, translucent, one color for
// the positive values and one for the negative; the outline, opaque.

layout(location = 0) in float v_value;

layout(location = 0) out vec4 fragColor;

layout(std140, binding = 0) uniform DiagramUniforms {
    mat4 viewProjection;
    vec4 offset;
    vec4 params;
    vec4 positiveColor;
    vec4 negativeColor;
    vec4 outlineColor;
} u;

void main()
{
    if (u.params.y > 0.5) {
        fragColor = vec4(u.outlineColor.rgb, 1.0);
        return;
    }
    fragColor = v_value >= 0.0 ? u.positiveColor : u.negativeColor;
}
