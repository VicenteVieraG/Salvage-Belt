#version 330

in vec3 normal;
out vec4 finalColor;

void main() {
    vec3 n = normalize(normal);
    float y = n.y + 0.006 * sin(n.x * 18.0 + n.z * 11.0) * (1.0 - n.y * n.y);
    float belts = 0.58 + 0.20 * sin(31.0 * y) + 0.12 * sin(86.0 * y);
    vec3 bands = mix(vec3(0.53, 0.33, 0.19), vec3(0.99, 0.79, 0.50), belts);
    float light = max(0.0, dot(n, normalize(vec3(-0.62, 0.42, 0.66))));
    finalColor = vec4(bands * (0.12 + 0.88 * light), 1.0);
}
