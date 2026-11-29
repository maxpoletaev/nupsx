#version 300 es
precision highp float;

in vec2 TexCoord;
out vec4 FragColor;

uniform sampler2D uTex;
uniform vec2 uDisplaySize;

void main() {
    ivec2 texel = ivec2(TexCoord * uDisplaySize);
    FragColor = texelFetch(uTex, texel, 0);
}
