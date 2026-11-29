#version 330

in vec3 vertexPosition;
in vec3 vertexNormal;
in mat4 instanceTransform;

uniform mat4 mvp;
uniform vec3 eye;

out float sunlight;
out float distanceToEye;

void main() {
    vec3 center = instanceTransform[3].xyz;
    distanceToEye = length(center - eye);
    float scale = smoothstep(105.0, 195.0, distanceToEye)
                * (1.0 - smoothstep(580.0, 920.0, distanceToEye));
    vec4 world = instanceTransform * vec4(vertexPosition * scale, 1.0);
    vec3 normal = normalize(mat3(instanceTransform) * vertexNormal);
    sunlight = 0.33 + 0.67 * max(dot(normal, normalize(vec3(-0.6, 0.8, 0.5))), 0.0);
    gl_Position = mvp * world;
}
