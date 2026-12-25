/* A small game that is not ours: Win32 + OpenGL 2, its own level, camera and enemy, with the characters plugged in
 * through tf_characters.dll. See README.md.
 *
 *   host.exe [character]                 play
 *   host.exe --check [character] [dir]   scripted run without a visible window; pictures (.bmp) into dir
 */
#include <windows.h>
#include <GL/gl.h>
#include <GL/glext.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tf_characters.h"

#define WIDTH 1280
#define HEIGHT 720

static void die(const char *what) {
    char why[512] = "";
    tf_error(why, sizeof why);
    fprintf(stderr, "%s: %s\n", what, why);
    exit(1);
}
static int32_t must(int32_t answer, const char *what) {
    if (answer < 0) die(what);
    return answer;
}

/* ---------- The host's level: boxes, used both for drawing and as the character's collision. ---------- */

typedef struct { float lo[3], hi[3]; uint32_t type; float color[3]; } Box;
static const Box LEVEL[] = {
    {{-200, -1, -200}, {200, 0, 200}, TF_TARMAC, {0.10f, 0.11f, 0.12f}},
    {{-20, 0, 50}, {20, 14, 70}, TF_BUILDING, {0.30f, 0.22f, 0.16f}},
    {{45, 0, -10}, {65, 22, 30}, TF_BUILDING, {0.17f, 0.22f, 0.29f}},
    {{-70, 0, 0}, {-50, 5, 20}, TF_BUILDING, {0.22f, 0.26f, 0.18f}},
};
#define BOXES (sizeof LEVEL / sizeof LEVEL[0])
static TfTriangle level_triangles[BOXES * 12];

static void build_level(void) {
    /* Corner bits: 1 = x, 2 = y, 4 = z. Counter-clockwise from outside. */
    static const int quads[6][4] = {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}};
    TfTriangle *t = level_triangles;
    for (size_t b = 0; b < BOXES; b++)
        for (int q = 0; q < 6; q++)
            for (int half = 0; half < 2; half++, t++) {
                int pick[3] = {0, 1 + half, 2 + half};
                for (int v = 0; v < 3; v++) {
                    int c = quads[q][pick[v]];
                    for (int a = 0; a < 3; a++) t->vertices[v][a] = (c >> a & 1) ? LEVEL[b].hi[a] : LEVEL[b].lo[a];
                }
                t->type = LEVEL[b].type;
            }
}

/* ---------- The host's enemy: a pillar that walks around and hits back. ---------- */

static struct { float at[3], health, cooldown; } enemy = {{0, 4, 25}, 1000, 0};

static void enemy_turn(const TfState *player, float dt) {
    if (enemy.health <= 0) {
        must(tf_set_targets(NULL, 0), "targets");
        return;
    }
    float dx = player->position[0] - enemy.at[0], dz = player->position[2] - enemy.at[2];
    float gap = sqrtf(dx * dx + dz * dz);
    if (gap > 6) {
        enemy.at[0] += dx / gap * 3 * dt;
        enemy.at[2] += dz / gap * 3 * dt;
    }
    enemy.cooldown -= dt;
    if (gap < 8 && enemy.cooldown <= 0 && !(player->flags & TF_DEAD)) {
        enemy.cooldown = 3;
        must(tf_damage_player("IMPACT_MELEENORMAL_MED", enemy.at[0], enemy.at[1], enemy.at[2]), "damage");
    }
    TfTarget t = {1, TF_TARGET_LOCKABLE | TF_TARGET_SOLID, {enemy.at[0], enemy.at[1], enemy.at[2]}, 1.5f, 4, 0};
    must(tf_set_targets(&t, 1), "targets");
}

static int enemy_hits(void) {
    TfHit hits[32];
    int n = must(tf_take_hits(hits, 32), "hits");
    for (int i = 0; i < n; i++) {
        enemy.health -= hits[i].damage;
        printf("hit: %s %.0f -> %.0f\n", hits[i].impact, hits[i].damage, enemy.health);
    }
    return n;
}

/* ---------- OpenGL ---------- */

#define GL_CALLS(X) \
    X(PFNGLCREATESHADERPROC, glCreateShader) X(PFNGLSHADERSOURCEPROC, glShaderSource) X(PFNGLCOMPILESHADERPROC, glCompileShader) \
    X(PFNGLGETSHADERIVPROC, glGetShaderiv) X(PFNGLGETSHADERINFOLOGPROC, glGetShaderInfoLog) X(PFNGLCREATEPROGRAMPROC, glCreateProgram) \
    X(PFNGLATTACHSHADERPROC, glAttachShader) X(PFNGLLINKPROGRAMPROC, glLinkProgram) X(PFNGLGETPROGRAMIVPROC, glGetProgramiv) \
    X(PFNGLUSEPROGRAMPROC, glUseProgram) X(PFNGLGETUNIFORMLOCATIONPROC, glGetUniformLocation) X(PFNGLUNIFORM1IPROC, glUniform1i) \
    X(PFNGLUNIFORM3FVPROC, glUniform3fv) X(PFNGLUNIFORM4FVPROC, glUniform4fv) X(PFNGLUNIFORMMATRIX4FVPROC, glUniformMatrix4fv) \
    X(PFNGLBINDATTRIBLOCATIONPROC, glBindAttribLocation) X(PFNGLVERTEXATTRIBPOINTERPROC, glVertexAttribPointer) \
    X(PFNGLENABLEVERTEXATTRIBARRAYPROC, glEnableVertexAttribArray) X(PFNGLGENBUFFERSPROC, glGenBuffers) X(PFNGLBINDBUFFERPROC, glBindBuffer) \
    X(PFNGLBUFFERDATAPROC, glBufferData) X(PFNGLACTIVETEXTUREPROC, glActiveTexture_) X(PFNGLCOMPRESSEDTEXIMAGE2DPROC, glCompressedTexImage2D_) \
    X(PFNGLBLENDEQUATIONPROC, glBlendEquation_) X(PFNGLGENFRAMEBUFFERSPROC, glGenFramebuffers) X(PFNGLBINDFRAMEBUFFERPROC, glBindFramebuffer) \
    X(PFNGLGENRENDERBUFFERSPROC, glGenRenderbuffers) X(PFNGLBINDRENDERBUFFERPROC, glBindRenderbuffer) \
    X(PFNGLRENDERBUFFERSTORAGEPROC, glRenderbufferStorage) X(PFNGLFRAMEBUFFERRENDERBUFFERPROC, glFramebufferRenderbuffer)
#define X(type, name) static type name;
GL_CALLS(X)
#undef X

static void load_gl(void) {
    char bare[64];
#define X(type, name)                                                              \
    strcpy(bare, #name);                                                           \
    if (bare[strlen(bare) - 1] == '_') bare[strlen(bare) - 1] = 0;                 \
    name = (type)(void *)wglGetProcAddress(bare);                                  \
    if (!name) { fprintf(stderr, "OpenGL lacks %s\n", bare); exit(1); }
    GL_CALLS(X)
#undef X
}

static const char *VERTEX_SHADER =
    "#version 120\n"
    "uniform mat4 view_projection, model;\n"
    "attribute vec3 position, normal; attribute vec4 tangent, color; attribute vec2 uv;\n"
    "varying vec3 at, n, t; varying vec4 vc; varying vec2 st;\n"
    "void main() {\n"
    "  vec4 p = model * vec4(position, 1.0);\n"
    "  at = p.xyz; n = mat3(model) * normal; t = mat3(model) * tangent.xyz; vc = color; st = uv;\n"
    "  gl_Position = view_projection * p;\n"
    "}\n";

/* The original's character shader (docs/CONTRACT.md, "Material parameters"); the result is linear light. */
static const char *FRAGMENT_SHADER =
    "#version 120\n"
    "uniform vec4 p[18]; uniform vec3 eye_at; uniform float cutoff_; uniform int plain;\n"
    "uniform sampler2D base, layer1, spec, bump; uniform samplerCube env;\n"
    "varying vec3 at, n, t; varying vec4 vc; varying vec2 st;\n"
    "vec4 show(vec4 c) { return vec4(pow(clamp(c.rgb, 0.0, 1.0), vec3(1.0 / 2.2)), c.a); }\n"
    "void main() {\n"
    "  vec3 N = normalize(n);\n"
    "  if (plain != 0) {\n"
    "    float grid = step(0.04, fract(at.x * 0.1)) * step(0.04, fract(at.z * 0.1)) * step(0.04, fract(at.y * 0.25 + 0.02));\n"
    "    gl_FragColor = show(vec4(vc.rgb * (0.45 + 0.6 * max(0.0, dot(N, normalize(vec3(0.4, 0.8, -0.45))))) * (0.7 + 0.3 * grid), 1.0));\n"
    "    return;\n"
    "  }\n"
    "  vec4 v = 2.0 * clamp(vc, 0.0, 1.0);\n"
    "  vec4 c;\n"
    "  if (p[0].x > 0.5) { c = texture2D(base, st); c.a *= p[2].a * p[4].x; c *= v; }\n"
    "  else { c = p[2] * v; c.a *= p[4].x; }\n"
    "  if (p[0].y > 0.5) { vec4 l = texture2D(layer1, st); float a = l.a * p[3].a * p[4].y; c.rgb *= l.rgb * v.rgb * a + 1.0 - a; }\n"
    "  if (c.a < cutoff_) discard;\n"
    "  if (p[0].w > 0.5 && dot(t, t) > 0.0) {\n"
    "    vec4 s = texture2D(bump, st);\n"
    "    vec3 b = vec3(s.a, s.g, s.b) * 2.0 - 1.0; b = normalize(vec3(b.xy * p[7].x, b.z));\n"
    "    vec3 T = normalize(t);\n"
    "    N = normalize(b.x * p[7].y * T + b.y * p[7].z * cross(T, N) + b.z * N);\n"
    "  }\n"
    "  vec3 eye = normalize(eye_at - at), diffuse = p[9].rgb + p[11].rgb, shine = vec3(0.0);\n"
    "  for (int i = 0; i < 3; i++) {\n"
    "    vec3 L = normalize(p[12 + i].xyz);\n"
    "    diffuse += max(0.0, dot(L, N)) * p[15 + i].rgb * p[12 + i].w;\n"
    "    if (p[1].y > 0.5) shine += p[15 + i].rgb * pow(max(0.0, dot(eye, reflect(-L, N))), p[5].x) * p[15 + i].a;\n"
    "  }\n"
    "  diffuse = mix(diffuse, vec3(1.0), p[10].rgb); shine *= p[5].y;\n"
    "  if (p[1].w > 0.5) { diffuse = vec3(1.0); shine = vec3(0.0); }\n"
    "  vec3 mirror = p[0].z > 0.5 ? texture2D(spec, st).rgb : p[8].rgb;\n"
    "  float fresnel = p[1].z > 0.5 ? mix(p[5].z, 1.0, pow(1.0 - max(dot(N, eye), 0.0), p[5].w)) : 1.0;\n"
    "  vec3 o = c.rgb * diffuse + shine * mirror * fresnel;\n"
    "  if (p[1].x > 0.5) {\n"
    "    vec3 r = reflect(-eye, N); r.z = -r.z;\n"
    "    vec4 e = textureCube(env, r); e *= mix(e.a * p[6].z, 1.0, fresnel);\n"
    "    o += mirror * p[6].y * e.rgb * ((1.0 - p[6].x) + diffuse * p[6].x);\n"
    "  }\n"
    "  gl_FragColor = show(vec4(o, c.a));\n"
    "}\n";

static GLuint program;
static GLint u_vp, u_model, u_params, u_eye, u_cutoff, u_plain;
static PFNGLUNIFORM1FPROC glUniform1f_;

static GLuint shader(GLenum kind, const char *source) {
    GLuint s = glCreateShader(kind);
    GLint ok;
    glShaderSource(s, 1, &source, NULL);
    glCompileShader(s);
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetShaderInfoLog(s, sizeof log, NULL, log);
        fprintf(stderr, "shader: %s\n", log);
        exit(1);
    }
    return s;
}

static GLuint vertex_buffer, index_buffer;

static void start_gl(void) {
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS); /* no lines along the cube's edges */
    static const char *attributes[] = {"position", "normal", "tangent", "uv", "color"};
    static const char *samplers[] = {"base", "layer1", "spec", "bump", "env"};
    GLint ok;
    load_gl();
    glUniform1f_ = (PFNGLUNIFORM1FPROC)(void *)wglGetProcAddress("glUniform1f");
    program = glCreateProgram();
    glAttachShader(program, shader(GL_VERTEX_SHADER, VERTEX_SHADER));
    glAttachShader(program, shader(GL_FRAGMENT_SHADER, FRAGMENT_SHADER));
    for (int i = 0; i < 5; i++) glBindAttribLocation(program, i, attributes[i]);
    glLinkProgram(program);
    glGetProgramiv(program, GL_LINK_STATUS, &ok);
    if (!ok) { fprintf(stderr, "the shader program does not link\n"); exit(1); }
    glUseProgram(program);
    for (int i = 0; i < 5; i++) glUniform1i(glGetUniformLocation(program, samplers[i]), i);
    u_vp = glGetUniformLocation(program, "view_projection");
    u_model = glGetUniformLocation(program, "model");
    u_params = glGetUniformLocation(program, "p");
    u_eye = glGetUniformLocation(program, "eye_at");
    u_cutoff = glGetUniformLocation(program, "cutoff_");
    u_plain = glGetUniformLocation(program, "plain");
    glGenBuffers(1, &vertex_buffer);
    glGenBuffers(1, &index_buffer);
    for (int i = 0; i < 5; i++) glEnableVertexAttribArray(i);
}

static void attributes(const TfVertex *base) {
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(TfVertex), base->position);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(TfVertex), base->normal);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(TfVertex), base->tangent);
    glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, sizeof(TfVertex), base->uv);
    glVertexAttribPointer(4, 4, GL_FLOAT, GL_FALSE, sizeof(TfVertex), base->color);
}

/* ---------- Caches of what the library hands out, by id. Ids are never used twice. ---------- */

typedef struct { uint32_t id, revision, vertex_count, index_count; TfVertex *vertices, *posed; uint32_t *indices; GLuint vbo, ibo; } Mesh;
static Mesh *meshes;
static size_t mesh_count;

static Mesh *mesh(uint32_t id, uint32_t revision) {
    Mesh *m = NULL;
    for (size_t i = 0; i < mesh_count && !m; i++)
        if (meshes[i].id == id) m = &meshes[i];
    if (m && m->revision == revision) return m;
    if (!m) {
        meshes = realloc(meshes, (mesh_count + 1) * sizeof *meshes);
        m = &meshes[mesh_count++];
        memset(m, 0, sizeof *m);
        m->id = id;
        glGenBuffers(1, &m->vbo);
        glGenBuffers(1, &m->ibo);
    }
    TfMesh info;
    must(tf_mesh_info(id, &info), "mesh info");
    m->revision = revision;
    m->vertex_count = info.vertex_count;
    m->index_count = info.index_count;
    m->vertices = realloc(m->vertices, (info.vertex_count + 1) * sizeof(TfVertex));
    m->posed = realloc(m->posed, (info.vertex_count + 1) * sizeof(TfVertex));
    m->indices = realloc(m->indices, (info.index_count + 1) * sizeof(uint32_t));
    must(tf_mesh(id, m->vertices, info.vertex_count, m->indices, info.index_count), "mesh");
    glBindBuffer(GL_ARRAY_BUFFER, m->vbo);
    glBufferData(GL_ARRAY_BUFFER, info.vertex_count * sizeof(TfVertex), m->vertices, GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m->ibo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, info.index_count * sizeof(uint32_t), m->indices, GL_STATIC_DRAW);
    return m;
}

/* Linear-blend skinning on the CPU; a real host does this in its vertex shader. */
static void pose(Mesh *m, float (*matrices)[16], uint32_t count) {
    for (uint32_t i = 0; i < m->vertex_count; i++) {
        const TfVertex *v = &m->vertices[i];
        TfVertex *o = &m->posed[i];
        *o = *v;
        for (int a = 0; a < 3; a++) o->position[a] = o->normal[a] = o->tangent[a] = 0;
        for (int j = 0; j < 4; j++) {
            float w = v->weights[j];
            if (w == 0 || v->joints[j] >= count) continue;
            const float *k = matrices[v->joints[j]];
            for (int a = 0; a < 3; a++) {
                o->position[a] += w * (k[a] * v->position[0] + k[4 + a] * v->position[1] + k[8 + a] * v->position[2] + k[12 + a]);
                o->normal[a] += w * (k[a] * v->normal[0] + k[4 + a] * v->normal[1] + k[8 + a] * v->normal[2]);
                o->tangent[a] += w * (k[a] * v->tangent[0] + k[4 + a] * v->tangent[1] + k[8 + a] * v->tangent[2]);
            }
        }
    }
}

typedef struct { uint32_t id; GLuint name; GLenum kind; } Texture;
static Texture *textures;
static size_t texture_count, textures_skipped;

static Texture *texture(uint32_t id) {
    for (size_t i = 0; i < texture_count; i++)
        if (textures[i].id == id) return &textures[i];
    TfTexture info;
    must(tf_texture_info(id, &info), "texture info");
    GLenum format = 0, external = GL_RGBA;
    int block = 16;
    switch (info.dxgi_format) {
        case 28: format = GL_RGBA8; block = 0; break;
        case 29: format = GL_SRGB8_ALPHA8; block = 0; break;
        case 87: format = GL_RGBA8; external = GL_BGRA; block = 0; break;
        case 91: format = GL_SRGB8_ALPHA8; external = GL_BGRA; block = 0; break;
        case 71: format = GL_COMPRESSED_RGBA_S3TC_DXT1_EXT; block = 8; break;
        case 72: format = GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT; block = 8; break;
        case 74: format = GL_COMPRESSED_RGBA_S3TC_DXT3_EXT; break;
        case 75: format = GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT; break;
        case 77: format = GL_COMPRESSED_RGBA_S3TC_DXT5_EXT; break;
        case 78: format = GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT; break;
        default: fprintf(stderr, "texture %u: format %u\n", id, info.dxgi_format); textures_skipped++;
    }
    textures = realloc(textures, (texture_count + 1) * sizeof *textures);
    Texture *t = &textures[texture_count++];
    t->id = id;
    t->kind = info.layers == 6 ? GL_TEXTURE_CUBE_MAP : GL_TEXTURE_2D;
    glGenTextures(1, &t->name);
    glBindTexture(t->kind, t->name);
    glTexParameteri(t->kind, GL_TEXTURE_MIN_FILTER, info.mips > 1 ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    glTexParameteri(t->kind, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    static const GLint edges[] = {GL_REPEAT, GL_CLAMP_TO_EDGE, GL_MIRRORED_REPEAT};
    glTexParameteri(t->kind, GL_TEXTURE_WRAP_S, edges[info.address_u]);
    glTexParameteri(t->kind, GL_TEXTURE_WRAP_T, edges[info.address_v]);
    glTexParameteri(t->kind, GL_TEXTURE_MAX_LEVEL, (GLint)info.mips - 1);
    if (!format) return t;
    uint8_t *bytes = malloc(info.byte_count), *at = bytes;
    must(tf_texture(id, bytes, info.byte_count), "texture");
    for (uint32_t layer = 0; layer < info.layers; layer++) {
        GLenum face = t->kind == GL_TEXTURE_2D ? GL_TEXTURE_2D : GL_TEXTURE_CUBE_MAP_POSITIVE_X + layer;
        for (uint32_t mip = 0; mip < info.mips; mip++) {
            GLsizei w = max(info.width >> mip, 1), h = max(info.height >> mip, 1);
            GLsizei size = block ? (w + 3) / 4 * ((h + 3) / 4) * block : w * h * 4;
            if (at + size > bytes + info.byte_count) { fprintf(stderr, "texture %u is short\n", id); textures_skipped++; break; }
            if (block) glCompressedTexImage2D_(face, mip, format, w, h, 0, size, at);
            else glTexImage2D(face, mip, format, w, h, 0, external, GL_UNSIGNED_BYTE, at);
            at += size;
        }
    }
    free(bytes);
    return t;
}

/* ---------- One frame ---------- */

static void view_projection(const TfCamera *c, float out[16]) {
    const float *q = c->rotation, x = q[0], y = q[1], z = q[2], w = q[3];
    float r[9] = {1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w),
                  2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w),
                  2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)};
    float view[16] = {0}, near_ = 0.2f, far_ = 1500, f = 1 / tanf(c->fov / 2);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) view[j * 4 + i] = r[i * 3 + j];
        view[12 + i] = -(r[i * 3] * c->position[0] + r[i * 3 + 1] * c->position[1] + r[i * 3 + 2] * c->position[2]);
    }
    view[15] = 1;
    float p[4] = {f * HEIGHT / WIDTH, f, (far_ + near_) / (near_ - far_), 2 * far_ * near_ / (near_ - far_)};
    for (int j = 0; j < 4; j++) {
        out[j * 4] = p[0] * view[j * 4];
        out[j * 4 + 1] = p[1] * view[j * 4 + 1];
        out[j * 4 + 2] = p[2] * view[j * 4 + 2] + p[3] * view[j * 4 + 3];
        out[j * 4 + 3] = -view[j * 4 + 2];
    }
}

static const float IDENTITY[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

static void plain_box(const Box *b) {
    static const int quads[6][4] = {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}};
    static const float normals[6][3] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
    TfVertex v[24];
    memset(v, 0, sizeof v);
    for (int q = 0; q < 6; q++)
        for (int k = 0; k < 4; k++) {
            TfVertex *o = &v[q * 4 + k];
            for (int a = 0; a < 3; a++) {
                o->position[a] = (quads[q][k] >> a & 1) ? b->hi[a] : b->lo[a];
                o->normal[a] = normals[q][a];
                o->color[a] = b->color[a];
            }
        }
    glBindBuffer(GL_ARRAY_BUFFER, vertex_buffer);
    glBufferData(GL_ARRAY_BUFFER, sizeof v, v, GL_STREAM_DRAW);
    attributes(NULL);
    glDrawArrays(GL_QUADS, 0, 24);
}

static TfDraw *draws;
static float (*matrices)[16];
static uint32_t draw_capacity, matrix_capacity;

static uint32_t draw_frame(void) {
    TfCamera camera;
    float vp[16];
    must(tf_camera(&camera), "camera");
    view_projection(&camera, vp);
    glViewport(0, 0, WIDTH, HEIGHT);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glClearColor(0.42f, 0.55f, 0.68f, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glUniformMatrix4fv(u_vp, 1, GL_FALSE, vp);
    glUniform3fv(u_eye, 1, camera.position);

    /* The host's own things. */
    glUniform1i(u_plain, 1);
    glUniformMatrix4fv(u_model, 1, GL_FALSE, IDENTITY);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    for (size_t b = 0; b < BOXES; b++) plain_box(&LEVEL[b]);
    if (enemy.health > 0) {
        Box e = {{enemy.at[0] - 1.2f, 0, enemy.at[2] - 1.2f}, {enemy.at[0] + 1.2f, 8, enemy.at[2] + 1.2f}, 0, {0.5f, 0.08f, 0.06f}};
        plain_box(&e);
    }

    /* The characters: solid things first, then the blended ones. */
    uint32_t count, matrix_count;
    must(tf_draw_counts(&count, &matrix_count), "draw counts");
    if (count > draw_capacity) draws = realloc(draws, (draw_capacity = count * 2) * sizeof *draws);
    if (matrix_count > matrix_capacity) matrices = realloc(matrices, (matrix_capacity = matrix_count * 2) * sizeof *matrices);
    must(tf_draws(draws, draw_capacity, matrices, matrix_capacity), "draws");
    glUniform1i(u_plain, 0);
    for (int blended = 0; blended < 2; blended++)
        for (uint32_t i = 0; i < count; i++) {
            const TfDraw *d = &draws[i];
            if ((d->blend >= TF_BLEND_ALPHA) != blended) continue;
            Mesh *m = mesh(d->mesh, d->mesh_revision);
            if (!m->index_count) continue;
            for (int t = 0; t < 5; t++)
                if (d->textures[t]) {
                    glActiveTexture_(GL_TEXTURE0 + t); /* first: an upload binds here too */
                    Texture *x = texture(d->textures[t]);
                    glBindTexture(x->kind, x->name);
                }
            glActiveTexture_(GL_TEXTURE0);
            glUniform4fv(u_params, 18, d->params[0]);
            glUniform1f_(u_cutoff, d->blend == TF_BLEND_MASK ? d->cutoff : 0);
            if (d->cull == 2) glDisable(GL_CULL_FACE);
            else {
                glEnable(GL_CULL_FACE);
                glCullFace(d->cull ? GL_FRONT : GL_BACK);
            }
            glDepthMask(!blended);
            if (blended) glEnable(GL_BLEND);
            else glDisable(GL_BLEND);
            switch (d->blend) {
                case TF_BLEND_ADD: glBlendFunc(GL_SRC_ALPHA, GL_ONE); break;
                case TF_BLEND_MULTIPLY: glBlendFunc(GL_DST_COLOR, GL_ZERO); break;
                case TF_BLEND_SUBTRACT: glBlendFunc(GL_ZERO, GL_ONE_MINUS_SRC_ALPHA); break;
                default: glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            }
            if (d->flags & 1) {
                pose(m, matrices + d->first_matrix, d->matrix_count);
                glUniformMatrix4fv(u_model, 1, GL_FALSE, IDENTITY);
                glBindBuffer(GL_ARRAY_BUFFER, vertex_buffer);
                glBufferData(GL_ARRAY_BUFFER, m->vertex_count * sizeof(TfVertex), m->posed, GL_STREAM_DRAW);
            } else {
                glUniformMatrix4fv(u_model, 1, GL_FALSE, matrices[d->first_matrix]);
                glBindBuffer(GL_ARRAY_BUFFER, m->vbo);
            }
            attributes(NULL);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m->ibo);
            glDrawElements(GL_TRIANGLES, m->index_count, GL_UNSIGNED_INT, NULL);
        }
    return count;
}

/* ---------- Window and input ---------- */

static HDC device;
static float mouse[2];
static int wheel;

static LRESULT CALLBACK on_message(HWND w, UINT m, WPARAM a, LPARAM b) {
    if (m == WM_DESTROY) PostQuitMessage(0);
    if (m == WM_KEYDOWN && a == VK_ESCAPE) DestroyWindow(w);
    if (m == WM_MOUSEWHEEL) wheel = 6;
    return DefWindowProcA(w, m, a, b);
}

static HWND open_window(int visible) {
    WNDCLASSA c = {0};
    c.style = CS_OWNDC;
    c.lpfnWndProc = on_message;
    c.hInstance = GetModuleHandleA(NULL);
    c.hCursor = LoadCursor(NULL, IDC_ARROW);
    c.lpszClassName = "tf-host";
    RegisterClassA(&c);
    RECT r = {0, 0, WIDTH, HEIGHT};
    AdjustWindowRect(&r, WS_OVERLAPPEDWINDOW & ~(WS_THICKFRAME | WS_MAXIMIZEBOX), FALSE);
    HWND w = CreateWindowA("tf-host", "Another game", WS_OVERLAPPEDWINDOW & ~(WS_THICKFRAME | WS_MAXIMIZEBOX), CW_USEDEFAULT, CW_USEDEFAULT,
                           r.right - r.left, r.bottom - r.top, NULL, NULL, c.hInstance, NULL);
    device = GetDC(w);
    PIXELFORMATDESCRIPTOR p;
    memset(&p, 0, sizeof p);
    p.nSize = sizeof p;
    p.nVersion = 1;
    p.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    p.iPixelType = PFD_TYPE_RGBA;
    p.cColorBits = 32;
    p.cDepthBits = 24;
    SetPixelFormat(device, ChoosePixelFormat(device, &p), &p);
    if (!wglMakeCurrent(device, wglCreateContext(device))) { fprintf(stderr, "no OpenGL\n"); exit(1); }
    if (visible) ShowWindow(w, SW_SHOW);
    return w;
}

static int key(int k) { return GetAsyncKeyState(k) < 0; }

static TfInput read_input(HWND window, uint32_t body) {
    TfInput in = {0};
    if (GetForegroundWindow() != window) return in;
    RECT r;
    POINT now, middle;
    GetWindowRect(window, &r);
    middle.x = (r.left + r.right) / 2;
    middle.y = (r.top + r.bottom) / 2;
    GetCursorPos(&now);
    SetCursorPos(middle.x, middle.y);
    mouse[0] = mouse[0] * 0.5f + (now.x - middle.x) * 0.03f;
    mouse[1] = mouse[1] * 0.5f - (now.y - middle.y) * 0.03f;
    in.left[0] = (float)(key('D') - key('A'));
    in.left[1] = (float)(key('W') - key('S'));
    in.right[0] = fmaxf(-1, fminf(1, mouse[0]));
    in.right[1] = fmaxf(-1, fminf(1, mouse[1]));
    if (body == TF_CAR) {
        if (key('W')) in.buttons |= TF_DOWN;
        if (key('S')) in.buttons |= TF_LEFT;
        if (key(VK_SPACE)) in.buttons |= TF_L2;
        if (key(VK_SHIFT)) in.buttons |= TF_L1;
        in.left[1] = 0;
    } else {
        if (key(VK_SPACE)) in.buttons |= TF_DOWN;
        if (key(VK_SHIFT)) in.buttons |= body == TF_ROBOT ? TF_L2 : TF_DOWN;
        if (key('E')) in.buttons |= TF_LEFT;
        if (key('Q')) in.buttons |= TF_RIGHT;
        if (key(VK_MBUTTON)) in.buttons |= TF_L1;
    }
    if (key(VK_LBUTTON)) in.buttons |= TF_R2;
    if (key(VK_RBUTTON)) in.buttons |= TF_R1;
    if (key('T') || wheel > 0) in.buttons |= TF_UP;
    if (wheel > 0) wheel--;
    return in;
}

/* ---------- The scripted check ---------- */

static int failures;
static void check(int ok, const char *what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
    failures += !ok;
}

static uint32_t picture(const char *dir, const char *name) {
    uint32_t count = draw_frame(), size = WIDTH * HEIGHT * 3;
    char path[512];
    uint8_t *pixels = malloc(size);
    glFinish();
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, WIDTH, HEIGHT, GL_BGR, GL_UNSIGNED_BYTE, pixels);
    BITMAPFILEHEADER f = {0x4d42, sizeof f + sizeof(BITMAPINFOHEADER) + size, 0, 0, sizeof f + sizeof(BITMAPINFOHEADER)};
    BITMAPINFOHEADER i = {sizeof i, WIDTH, HEIGHT, 1, 24, BI_RGB, size, 0, 0, 0, 0};
    snprintf(path, sizeof path, "%s/%s.bmp", dir, name);
    FILE *out = fopen(path, "wb");
    if (!out) { fprintf(stderr, "cannot write %s\n", path); exit(1); }
    fwrite(&f, sizeof f, 1, out);
    fwrite(&i, sizeof i, 1, out);
    fwrite(pixels, size, 1, out);
    fclose(out);
    free(pixels);
    printf("  %s: %u draws, OpenGL error 0x%x\n", path, count, glGetError());
    return count;
}

static TfState play(float seconds, uint32_t buttons, float x, float y) {
    TfInput in = {buttons, {x, y}, {0, 0}};
    TfState s;
    must(tf_set_input(&in), "input");
    for (int i = 0; i < (int)(seconds * 60 + 0.5f); i++) must(tf_advance(1 / 60.0f), "advance");
    must(tf_state(&s), "state");
    return s;
}

/* The transform key at the top of a jump. */
static TfState change_in_a_jump(void) {
    play(0.1f, TF_DOWN, 0, 0);
    play(0.4f, 0, 0, 0);
    play(0.1f, TF_UP, 0, 0);
    return play(0.1f, 0, 0, 0);
}

static void scripted(const char *dir) {
    TfTarget t = {1, TF_TARGET_LOCKABLE | TF_TARGET_SOLID, {0, 4, 25}, 1.5f, 4, 0};
    TfState s = play(1, 0, 0, 0);
    TfInput none = {0};
    check(tf_open(NULL) == TF_BAD_ARGUMENT && tf_change_character("Nobody") == TF_NOT_FOUND, "wrong calls answer an error");
    check(s.body == TF_ROBOT && s.health > 0 && fabsf(s.position[1]) < 0.2f, "stands in the host's level");
    check(picture(dir, "1-robot") > 0, "is drawn");
    must(tf_set_targets(&t, 1), "targets");
    play(0.3f, TF_L1, 0, 0);
    s = play(1.0f, TF_L1 | TF_R2, 0, 0);
    check((s.flags & TF_LOCKED) && s.locked == 1, "locks on to the host's enemy");
    picture(dir, "2-shooting");
    play(1.0f, TF_L1 | TF_R2, 0, 0);
    check(enemy_hits() > 0, "hits the host's enemy");
    must(tf_set_targets(NULL, 0), "targets");
    must(tf_spawn_prop("block", 6, 0, 8), "prop");
    int ai = must(tf_spawn_ai("Barricade", 8, 0, 14), "AI");
    play(1.5f, 0, 0, 0);
    TfState other;
    check(tf_ai_state(ai, &other) == TF_OK && other.health > 0, "an AI Transformer is there");
    picture(dir, "3-enemy");
    uint32_t id = 0;
    check(tf_ai_foe(ai, &id) == TF_FOE_PLAYER, "and fights the player");
    int ally = must(tf_spawn_ai("Jazz", -8, 0, 4), "ally");
    check(tf_ai_side(ally, 1) == TF_OK && tf_ai_order(ally, TF_ORDER_FIGHT, NULL, 0) == TF_OK, "takes a side and an order");
    play(0.5f, 0, 0, 0);
    check(tf_ai_foe(ally, &id) == TF_FOE_AI && id == (uint32_t)ai, "an ally fights the player's enemy");
    check(tf_ai_side(99, 1) == TF_NOT_FOUND && tf_ai_set_foe(ally, TF_FOE_AI, (uint32_t)ally) < 0, "refuses nonsense about them");
    check(tf_remove_ai(ally) == TF_OK, "the ally leaves");
    check(tf_remove_ai(ai) == TF_OK && tf_ai_state(ai, &other) == TF_NOT_FOUND, "and leaves");
    must(tf_teleport(0, 0, -150, 0), "teleport");
    play(1, 0, 0, 0);
    s = change_in_a_jump();
    check(s.body == TF_ROBOT && s.position[1] > 1, "changes form only on the ground, as in the original");
    play(2, 0, 0, 0);
    check(tf_set_rules(1u << 31) == TF_BAD_ARGUMENT && tf_set_rules(TF_RULE_UNSTICK | TF_RULE_LIMIT_FALL | TF_RULE_TRANSFORM_IN_AIR) == TF_OK, "takes the host's rules");
    s = change_in_a_jump();
    check(s.body != TF_ROBOT && s.position[1] > 1, "changes in a jump when the host allows it");
    must(tf_set_rules(TF_RULE_UNSTICK | TF_RULE_LIMIT_FALL), "rules");
    play(4, 0, 0, 0);
    play(0.1f, TF_UP, 0, 0);
    s = play(7, 0, 0, 0); /* a jet slides for about four seconds */
    check(s.body == TF_ROBOT, "and back");
    must(tf_teleport(0, 0, -150, 0), "teleport");
    play(1, 0, 0, 0);
    play(0.1f, TF_UP, 0, 0);
    s = play(0.45f, 0, 0, 0);
    picture(dir, "4-transforming");
    play(2.5f, 0, 0, 0);
    float from = s.position[2];
    s = play(2, TF_DOWN, 0, 0);
    check(s.body >= TF_CAR && s.position[2] - from > 10, "drives or flies");
    picture(dir, "5-vehicle");
    int bones = must(tf_bones(NULL, 0), "bones");
    TfBone *b = malloc((size_t)bones * sizeof *b);
    check(bones > 0 && tf_bones(b, bones) == bones && tf_bones(b, bones - 1) == TF_TOO_SMALL, "gives its skeleton");
    free(b);
    must(tf_set_input(&none), "input");
    check(textures_skipped == 0, "every texture is uploaded");
}

int main(int argc, char **argv) {
    int checking = argc > 1 && !strcmp(argv[1], "--check");
    const char *character = argc > 1 + checking ? argv[1 + checking] : "BumbleBee";
    const char *dir = argc > 2 + checking ? argv[2 + checking] : ".";
    TfContract c;
    if (tf_contract(&c) != TF_OK || c.magic != TF_MAGIC || c.major != TF_MAJOR || c.state_size != sizeof(TfState) || c.draw_size != sizeof(TfDraw)) {
        fprintf(stderr, "tf_characters.dll does not match this program\n");
        return 1;
    }
    printf("%d characters\n", must(tf_load(NULL, NULL), "load"));
    TfOpen open = {sizeof open, checking ? 0 : TF_OPEN_AUDIO, 0, 0, {0, 0, 0}, 0, ""};
    snprintf(open.character, sizeof open.character, "%s", character);
    must(tf_open(&open), "open");
    build_level();
    must(tf_set_world(level_triangles, BOXES * 12), "world");
    HWND window = open_window(!checking);
    start_gl();

    if (checking) {
        /* A hidden window has no pixels of its own. */
        GLuint target, buffers[2];
        glGenFramebuffers(1, &target);
        glBindFramebuffer(GL_FRAMEBUFFER, target);
        glGenRenderbuffers(2, buffers);
        glBindRenderbuffer(GL_RENDERBUFFER, buffers[0]);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, WIDTH, HEIGHT);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, buffers[0]);
        glBindRenderbuffer(GL_RENDERBUFFER, buffers[1]);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, WIDTH, HEIGHT);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, buffers[1]);
        printf("%s\n", character);
        scripted(dir);
        must(tf_close(), "close");
        /* A second session in the same process, as after a level change. */
        must(tf_open(&open), "open again");
        TfState s = play(1, 0, 0, 1);
        check(s.position[2] > 3 && s.health == s.max_health, "opens again after closing");
        must(tf_close(), "close");
        printf("HOST passed=%s failures=%d\n", failures ? "false" : "true", failures);
        return failures != 0;
    }

    ShowCursor(FALSE);
    SetForegroundWindow(window);
    LARGE_INTEGER rate, last, now;
    QueryPerformanceFrequency(&rate);
    QueryPerformanceCounter(&last);
    for (;;) {
        MSG m;
        while (PeekMessageA(&m, NULL, 0, 0, PM_REMOVE)) {
            if (m.message == WM_QUIT) {
                tf_close();
                return 0;
            }
            TranslateMessage(&m);
            DispatchMessageA(&m);
        }
        QueryPerformanceCounter(&now);
        float dt = (float)(now.QuadPart - last.QuadPart) / rate.QuadPart;
        if (dt < 1 / 144.0f) { Sleep(1); continue; }
        last = now;
        TfState s;
        must(tf_state(&s), "state");
        enemy_turn(&s, dt);
        TfInput in = read_input(window, s.body);
        must(tf_set_input(&in), "input");
        must(tf_advance(dt), "advance");
        enemy_hits();
        draw_frame();
        SwapBuffers(device);
        char title[256];
        snprintf(title, sizeof title, "Another game - %s %s - health %.0f / %.0f - enemy %.0f", s.model, s.phase, s.health, s.max_health, enemy.health);
        SetWindowTextA(window, title);
    }
}
