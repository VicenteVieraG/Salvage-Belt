#version 330

uniform vec3 eye;
uniform vec3 viewForward;
uniform vec3 viewRight;
uniform vec3 viewUp;
uniform vec2 screenSize;
uniform vec2 halfFrustum;
uniform vec3 planetCenter;
uniform vec2 ringRadii;

out vec4 finalColor;

float hash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

vec3 stars(vec3 ray) {
    const float pi = 3.14159265;
    vec2 grid = vec2(atan(ray.z, ray.x) / (2.0 * pi) + 0.5, acos(clamp(ray.y, -1.0, 1.0)) / pi)
              * vec2(512.0, 256.0);
    vec2 cell = floor(grid);
    float seed = hash(cell);
    vec2 offset = vec2(0.2) + 0.6 * vec2(hash(cell + 13.7), hash(cell - 5.9));
    float pixel = clamp(max(fwidth(grid.x), fwidth(grid.y)), 0.012, 0.18);
    float star = (1.0 - smoothstep(0.025, 0.025 + pixel, length(fract(grid) - offset)))
               * step(0.979, seed) * (0.026 / (0.026 + pixel));
    return vec3(0.019, 0.031, 0.056) + star * vec3(0.78, 0.86, 1.0);
}

vec3 ringLayer(vec3 ray, float height, float seed) {
    // Sample a thin layer in world coordinates. Several heights give the belt
    // thickness and keep the ring visible from within its plane.
    float vertical = abs(ray.y) < 0.00001 ? (ray.y < 0.0 ? -0.00001 : 0.00001) : ray.y;
    float distance = (height - eye.y) / vertical;
    vec2 point = eye.xz + clamp(distance, 0.0, 5200.0) * ray.xz;
    vec2 fromPlanet = point - planetCenter.xz;
    float radius = length(fromPlanet);
    float annulus = smoothstep(ringRadii.x, ringRadii.x + 90.0, radius)
                  * (1.0 - smoothstep(ringRadii.y - 150.0, ringRadii.y, radius));
    float gap = smoothstep(30.0, 64.0, abs(radius - 2110.0));
    float radialPixel = fwidth(radius);
    float band = 0.56 + 0.23 * cos(radius * 0.032) * (1.0 - smoothstep(22.0, 65.0, radialPixel))
                      + 0.16 * cos(radius * 0.114) * (1.0 - smoothstep(7.0, 24.0, radialPixel));
    float visibility = smoothstep(240.0, 580.0, distance) * (1.0 - smoothstep(3400.0, 5000.0, distance));
    // Use coarser radial variation to keep flecks visible at grazing angles.
    float angle = atan(fromPlanet.y, fromPlanet.x);
    vec2 grid = vec2(radius * 0.076, (angle / 6.2831853 + 0.5) * 3072.0) + seed;
    vec2 cell = floor(grid);
    cell.y = mod(cell.y, 3072.0);
    float strength = hash(cell);
    vec2 offset = vec2(0.18) + 0.64 * vec2(hash(cell + 8.3), hash(cell + 43.5));

    // As a cell approaches a pixel in size, blend its speck into the dust average.
    vec2 footprint = fwidth(grid);
    float pixel = max(footprint.x, footprint.y);
    float grain = (1.0 - smoothstep(0.08, 0.08 + clamp(pixel, 0.015, 0.2), length(fract(grid) - offset)))
                  * smoothstep(0.70, 1.0, strength);
    grain = mix(grain, 0.018, smoothstep(0.20, 0.95, pixel));
    return annulus * gap * band * visibility
         * (vec3(0.072, 0.061, 0.049) + grain * vec3(0.83, 0.72, 0.57));
}

void main() {
    vec2 screen = (2.0 * gl_FragCoord.xy / screenSize - 1.0) * halfFrustum;
    vec3 ray = normalize(viewForward + screen.x * viewRight + screen.y * viewUp);
    vec3 color = stars(ray);
    color += ringLayer(ray, -23.0, 3.0);
    color += ringLayer(ray, -8.0, 21.0);
    color += ringLayer(ray, 8.0, 51.0);
    color += ringLayer(ray, 23.0, 85.0);
    finalColor = vec4(color, 1.0);
}
