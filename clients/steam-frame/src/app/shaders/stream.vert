#version 450
// SPDX-License-Identifier: MPL-2.0
// Full-screen triangle mapping one eye's half of the side-by-side stream onto the viewport.

layout(push_constant) uniform Push
{
    vec4 uvRect; // u0, v0, u1, v1 inside the decoded allocation
    vec4 params; // x: 1 = output is an sRGB swapchain (write linear values)
} pc;

layout(location = 0) out vec2 outUv;

void main()
{
    // vertices (0,0) (2,0) (0,2): the viewport clips to the unit square
    vec2 p = vec2(float((gl_VertexIndex << 1) & 2), float(gl_VertexIndex & 2));
    outUv = mix(pc.uvRect.xy, pc.uvRect.zw, p);
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0); // Vulkan: y = -1 is the top row
}
