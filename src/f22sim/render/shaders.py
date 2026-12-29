"""Small programs that run on the graphics card (GLSL), shared by the whole world.

A *vertex* shader places each corner of a triangle. A *fragment* shader picks the
colour of each pixel. All positions are Panda3D axes in metres, measured from the
aircraft (the floating origin).
"""

from math import cos, radians, sin

from panda3d.core import GraphicsStateGuardian, LVector3f, NodePath, Shader

# The sun: in the south-west, so a flight heading north is lit from behind.
_SUN_BEARING = radians(222)
_SUN_HEIGHT = radians(40)
SUN_DIRECTION = LVector3f(
    sin(_SUN_BEARING) * cos(_SUN_HEIGHT), cos(_SUN_BEARING) * cos(_SUN_HEIGHT), sin(_SUN_HEIGHT)
)

_VERSION = "#version 130\n"

# Sky colour, haze and sunlight. Everything uses these, so the distant ground melts
# into exactly the colour of the sky behind it. The colours and strengths are tuned.
_AIR = """
uniform vec3 camera_position;
uniform float camera_altitude;
uniform float view_distance;
uniform vec3 sun_direction;

vec3 sky_colour(vec3 direction) {
    float up = max(direction.z, 0.0);
    float thin_air = clamp(camera_altitude / 16000.0, 0.0, 1.0);
    vec3 overhead = mix(vec3(0.16, 0.37, 0.69), vec3(0.05, 0.13, 0.38), thin_air);
    vec3 horizon = mix(vec3(0.71, 0.81, 0.89), vec3(0.62, 0.76, 0.90), thin_air);
    vec3 colour = mix(horizon, overhead, 1.0 - exp(-5.0 * up));
    float towards_sun = max(dot(normalize(vec3(direction.xy, up)), sun_direction), 0.0);
    return colour + vec3(0.30, 0.22, 0.10) * pow(towards_sun, 10.0);
}

// 0 is perfectly clear, 1 is completely hidden. Haze is thick near the ground and
// thin high up: it falls to about a third every 2500 m.
float haze_amount(vec3 position) {
    vec3 ray = position - camera_position;
    float a = camera_altitude / 2500.0;
    float b = max(camera_altitude + ray.z, 0.0) / 2500.0;
    float thickness = abs(b - a) < 0.002 ? exp(-a) : (exp(-a) - exp(-b)) / (b - a);
    return 1.0 - exp(-3.5 * length(ray) / view_distance * thickness);
}

vec3 add_haze(vec3 colour, vec3 position) {
    vec3 direction = normalize(position - camera_position);
    return mix(colour, sky_colour(direction), haze_amount(position));
}

vec3 sunlight(vec3 normal) {
    vec3 from_sky = mix(vec3(0.42, 0.42, 0.39), vec3(0.50, 0.56, 0.65), normal.z * 0.5 + 0.5);
    return from_sky + vec3(0.86, 0.81, 0.70) * max(dot(normal, sun_direction), 0.0);
}
"""


def make_shader(vertex: str, fragment: str, shared: str = "") -> Shader:
    start = _VERSION + _AIR + shared
    return Shader.make(Shader.SL_GLSL, start + vertex, start + fragment)


def check_shaders(root: NodePath, gsg: GraphicsStateGuardian) -> None:
    """Compile every shader below `root` now, and stop if one does not work.

    Otherwise Panda3D would only print a message, and carry on with a white world.
    """
    for node in root.findAllMatches("**"):
        if node.getShader() is None:
            continue
        # Panda3D hands out a read-only shader here, so compile the same text again.
        text = [node.getShader().getText(kind) for kind in (Shader.ST_vertex, Shader.ST_fragment)]
        shader = Shader.make(Shader.SL_GLSL, *text)
        shader.prepareNow(gsg.getPreparedObjects(), gsg)
        if shader.getErrorFlag():
            raise RuntimeError(
                f"The graphics card ({gsg.getDriverRenderer()}) could not compile the shader "
                f"for '{node.getName()}'. The reason is printed above."
            )


# For the aircraft and cockpit. The alpha part of a corner's colour is its shine.
LIT_VERTEX = """
in vec4 p3d_Vertex;
in vec3 p3d_Normal;
in vec4 p3d_Color;
uniform mat4 p3d_ModelViewProjectionMatrix;
uniform mat4 p3d_ModelMatrix;
out vec3 position;
out vec3 normal;
out vec4 paint;
void main() {
    gl_Position = p3d_ModelViewProjectionMatrix * p3d_Vertex;
    position = (p3d_ModelMatrix * p3d_Vertex).xyz;
    normal = mat3(p3d_ModelMatrix) * p3d_Normal;
    paint = p3d_Color;
}
"""
LIT_FRAGMENT = """
in vec3 position;
in vec3 normal;
in vec4 paint;
out vec4 colour;
void main() {
    vec3 n = normalize(normal);
    vec3 to_eye = normalize(camera_position - position);
    vec3 lit = paint.rgb * sunlight(n);
    float highlight = pow(max(dot(n, normalize(to_eye + sun_direction)), 0.0), 40.0);
    float edge_on = pow(1.0 - max(dot(n, to_eye), 0.0), 4.0);
    lit += paint.a * (0.8 * highlight * vec3(1.0, 0.95, 0.85)
                      + 0.5 * edge_on * sky_colour(reflect(-to_eye, n)));
    colour = vec4(lit, 1.0);
}
"""

SKY_VERTEX = """
in vec4 p3d_Vertex;
uniform mat4 p3d_ModelViewProjectionMatrix;
out vec3 direction;
void main() {
    gl_Position = p3d_ModelViewProjectionMatrix * p3d_Vertex;
    direction = p3d_Vertex.xyz;
}
"""
SKY_FRAGMENT = """
in vec3 direction;
out vec4 colour;
void main() {
    vec3 d = normalize(direction);
    vec3 sky = sky_colour(d);
    sky += vec3(1.0, 0.95, 0.80) * smoothstep(0.99985, 0.99992, dot(d, sun_direction));
    // A speck of noise hides the steps between nearly equal blues.
    float speck = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453);
    colour = vec4(sky + (speck - 0.5) / 255.0, 1.0);
}
"""
