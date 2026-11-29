#version 300 es
precision highp float;
precision highp usampler2D;

in vec2 TexCoord;
out vec4 FragColor;

uniform usampler2D uTex;
uniform vec2 uDisplayOffset;
uniform vec2 uDisplaySize;

void main() {
    ivec2 texel = ivec2(uDisplayOffset + TexCoord * uDisplaySize);
    uint p = texelFetch(uTex, texel, 0).r;
    vec3 rgb = vec3(
        float((p >> 0u) & 0x1fu),
        float((p >> 5u) & 0x1fu),
        float((p >> 10u) & 0x1fu)
    ) / 31.0;
    FragColor = vec4(rgb, 1.0);
}
