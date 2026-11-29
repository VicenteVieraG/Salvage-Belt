#version 330

uniform vec4 colDiffuse;

in float sunlight;
in float distanceToEye;

out vec4 finalColor;

void main() {
    float haze = smoothstep(200.0, 920.0, distanceToEye) * 0.72;
    finalColor = vec4(mix(colDiffuse.rgb * sunlight, vec3(0.10, 0.14, 0.19), haze), 1.0);
}
