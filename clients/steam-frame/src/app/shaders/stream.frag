#version 450
// SPDX-License-Identifier: MPL-2.0
// Samples the decoded NV12 picture through an immutable YCbCr-conversion sampler (BT.709, narrow
// range). The host streams the application's sRGB-encoded values, so the result is already
// gamma-encoded R'G'B'. An sRGB swapchain encodes on write, so it gets linear values; a UNORM
// swapchain gets the encoded values as they are.

layout(set = 0, binding = 0) uniform sampler2D streamImage;

layout(push_constant) uniform Push
{
    vec4 uvRect;
    vec4 params;
} pc;

layout(location = 0) in vec2 inUv;
layout(location = 0) out vec4 outColor;

vec3 SrgbToLinear(vec3 c)
{
    vec3 low = c / 12.92;
    vec3 high = pow((c + 0.055) / 1.055, vec3(2.4));
    return mix(low, high, step(vec3(0.04045), c));
}

void main()
{
    vec3 rgb = clamp(texture(streamImage, inUv).rgb, 0.0, 1.0);
    if (pc.params.x > 0.5)
    {
        rgb = SrgbToLinear(rgb);
    }
    outColor = vec4(rgb, 1.0);
}
