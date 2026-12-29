"""The F-16A's paint, drawn by the graphics card (see shaders.py for the shared parts).

Every corner carries its place on the aircraft in inches, so the pattern stays sharp at
any distance and needs no picture files. The greys are modelled on the three-tone scheme
of photographs: dark grey above, medium grey nose, light grey below. No national
or unit markings.
"""

# What a surface is, which decides its pattern. The shader below uses the same numbers.
PLAIN, BODY, WING, FIN, PETALS = range(5)

PAINT_VERTEX = """
in vec4 p3d_Vertex;
in vec3 p3d_Normal;
in vec4 p3d_Color;
in vec4 anchor;  // place on the aircraft in inches (right, back, up), and the kind
uniform mat4 p3d_ModelViewProjectionMatrix;
uniform mat4 p3d_ModelMatrix;
uniform float nozzle_scale;
out vec3 position;
out vec3 normal;
out vec4 paint;
out vec3 place;
out vec3 facing;  // the normal in the aircraft's axes, before turning
flat out int kind;
void main() {
    vec4 corner = p3d_Vertex;
    kind = int(anchor.w + 0.5);
    if (kind == 4) corner.xz *= mix(1.0, nozzle_scale, anchor.y);
    gl_Position = p3d_ModelViewProjectionMatrix * corner;
    position = (p3d_ModelMatrix * corner).xyz;
    normal = mat3(p3d_ModelMatrix) * p3d_Normal;
    paint = p3d_Color;
    place = anchor.xyz;
    facing = p3d_Normal;
}
"""

PAINT_FRAGMENT = """
in vec3 position;
in vec3 normal;
in vec4 paint;
in vec3 place;
in vec3 facing;
flat in int kind;
out vec4 colour;

const vec3 DARK = vec3(0.300, 0.318, 0.338);
const vec3 MEDIUM = vec3(0.490, 0.507, 0.516);
const vec3 LIGHT = vec3(0.575, 0.598, 0.610);
const vec3 RADOME = vec3(0.400, 0.415, 0.425);

// How much of this pixel a line covers. `off` is the distance from the line, in inches.
float line(float off, float half_width) {
    float pixel = max(fwidth(off), 0.001);
    return clamp((half_width - abs(off)) / pixel + 0.5, 0.0, 1.0)
         * min(1.0, 2.0 * half_width / pixel);
}

// The outline of a rectangular door, centred at `middle`.
float door(vec2 p, vec2 middle, vec2 half_size) {
    vec2 off = abs(p - middle) - half_size;
    return line(max(off.x, off.y), 0.25);
}

// Lines along the body begin and end at lines across it, as real panels do.
float body_lines(vec3 p) {
    float side = abs(p.x);
    if (p.z < 60.0 && side > 20.4) return 0.0;  // the small fins below
    float seen = 0.0;
    const float across[13] = float[13](90.5, 112.0, 141.0, 166.0, 191.0, 219.0, 247.0, 268.0,
                                       296.0, 345.0, 377.0, 414.0, 453.0);
    for (int i = 0; i < 13; i++) seen = max(seen, line(p.y - across[i], 0.25));
    if (p.z > 91.0) {
        if (p.y > 112.0 && p.y < 219.0) seen = max(seen, line(p.z - 102.5, 0.22));
        if (p.y > 247.0 && p.y < 453.0) seen = max(seen, line(side - 17.5, 0.22));
        if (p.y > 268.0 && p.y < 377.0) seen = max(seen, line(side - 29.0, 0.22));
        // The air-refuelling door behind the cockpit.
        seen = max(seen, door(p.xy, vec2(0.0, 320.5), vec2(5.5, 14.0)));
    } else if (p.y > 200.0) {
        if (p.y > 219.0 && p.y < 453.0) seen = max(seen, line(p.z - 80.0, 0.22));
        // The doors of the landing gear: one behind the intake, one on each side.
        if (p.z < 62.0) seen = max(seen, door(p.xy, vec2(0.0, 233.0), vec2(8.5, 26.0)));
        if (p.z < 80.0) seen = max(seen, door(vec2(side, p.y), vec2(24.0, 318.0),
                                              vec2(12.0, 34.0)));
    }
    return seen;
}

float wing_lines(vec3 p) {
    float bl = abs(p.x);
    float seen = 0.0;
    if (p.y < 430.0) {
        const float along[4] = float[4](71.0, 103.0, 137.5, 160.0);
        for (int i = 0; i < 4; i++) seen = max(seen, line(bl - along[i], 0.22));
        seen = max(seen, line(p.y - (300.0 + 0.62 * (bl - 54.0)), 0.22));
        seen = max(seen, line(p.y - (340.0 + 0.40 * (bl - 54.0)), 0.22));
    } else {
        seen = line(p.y - (490.0 + 0.62 * (bl - 41.0)), 0.22);
    }
    return seen;
}

float fin_lines(vec3 p) {
    float seen = max(line(p.z - 138.5, 0.35), line(p.z - 213.0, 0.22));
    seen = max(seen, line(p.y - (453.0 + (p.z - 138.5) * 1.02), 0.22));
    if (p.y < 505.0 + (p.z - 138.5) * 0.6) seen = max(seen, line(p.z - 176.0, 0.22));
    return seen;
}

void main() {
    vec3 n = normalize(normal);
    vec3 up = normalize(facing);
    vec3 base = paint.rgb;
    float shine = paint.a;
    float seams = 0.0;
    if (kind == 1) {
        base = mix(LIGHT, MEDIUM, smoothstep(-0.45, -0.30, up.z));
        if (place.z < 84.0) base = mix(LIGHT, MEDIUM, smoothstep(0.35, 0.60, up.z));
        // The dark top begins beside the pilot, slanting back towards the spine.
        float start = 168.0 + max(place.z - 91.0, 0.0) * 1.7;
        base = mix(base, DARK, smoothstep(-3.0, 3.0, place.y - start) * step(91.0, place.z)
                               * smoothstep(0.02, 0.12, up.z));
        base = mix(RADOME, base, smoothstep(90.0, 91.0, place.y));
        seams = body_lines(place);
    } else if (kind == 2) {
        base = up.z > 0.0 ? DARK : LIGHT;
        seams = wing_lines(place);
    } else if (kind == 3) {
        base = DARK;
        seams = fin_lines(place);
    } else if (kind == 4) {
        // Fifteen overlapping plates outside; ribs inside.
        float plate = abs(fract(place.x * 15.0) - 0.5);
        float gap = smoothstep(0.36, 0.40, plate);
        base = mix(vec3(0.27, 0.265, 0.26), vec3(0.135, 0.13, 0.13), gap);
        base *= 1.0 - 0.35 * place.y * place.y;  // sooty towards the end
        if (place.z > 0.5) {
            base = vec3(0.085, 0.078, 0.074) * (0.7 + 0.6 * plate) * (0.35 + place.y);
            shine = 0.05;
        }
    }
    base *= 1.0 - 0.30 * seams;

    vec3 to_eye = normalize(camera_position - position);
    // Light thrown back by the ground and the clouds, so that shaded greys stay apart.
    vec3 from_below = vec3(0.38, 0.38, 0.35) * pow(0.5 - 0.5 * n.z, 2.0);
    vec3 lit = base * (sunlight(n) + from_below);
    float highlight = pow(max(dot(n, normalize(to_eye + sun_direction)), 0.0), 26.0);
    float edge_on = pow(1.0 - max(dot(n, to_eye), 0.0), 4.0);
    lit += shine * (0.45 * highlight * vec3(1.0, 0.95, 0.85)
                    + 0.40 * edge_on * sky_colour(reflect(-to_eye, n)));
    colour = vec4(lit, 1.0);
}
"""

# The canopy: lightly gold-tinted glass with a bright edge and a small sun.
GLASS_FRAGMENT = """
in vec3 position;
in vec3 normal;
out vec4 colour;
void main() {
    vec3 n = normalize(normal);
    vec3 to_eye = normalize(camera_position - position);
    float edge_on = pow(1.0 - max(dot(n, to_eye), 0.0), 3.0);
    float highlight = pow(max(dot(n, normalize(to_eye + sun_direction)), 0.0), 180.0);
    vec3 mirrored = sky_colour(reflect(-to_eye, n));
    float mirror = 0.10 + 0.70 * edge_on;
    vec3 tint = vec3(0.34, 0.26, 0.10);
    float cover = clamp(0.27 + 0.55 * edge_on + highlight, 0.0, 1.0);
    colour = vec4(mix(tint, mirrored, mirror) + highlight * vec3(1.0, 0.95, 0.85), cover);
}
"""

# The afterburner flame: brightest where you look through most of it, soft at its sides.
FLAME_FRAGMENT = """
uniform vec4 glow;
in vec3 position;
in vec3 normal;
in vec4 paint;
out vec4 colour;
void main() {
    float towards = abs(dot(normalize(normal), normalize(camera_position - position)));
    colour = vec4(glow.rgb * glow.a * paint.r * towards * towards, 1.0);
}
"""
