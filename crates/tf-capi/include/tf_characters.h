/* The characters as a plug-in library for another game (docs/CONTRACT.md).
 *
 * Metres, right-handed, +Y up, heading 0 = +Z. All calls from one thread. Every call answers 0 or a count, or one
 * of the negative errors below; tf_error has the text. No game content is inside: tf_load reads the user's install.
 */
#ifndef TF_CHARACTERS_H
#define TF_CHARACTERS_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#define TF_STATIC_ASSERT(c, m) static_assert(c, m)
#else
#define TF_STATIC_ASSERT(c, m) _Static_assert(c, m)
#endif

#define TF_MAGIC 0x31434654u
#define TF_MAJOR 1u /* another major: do not use the library */
#define TF_MINOR 3u /* a higher minor only adds calls */

enum {
    TF_OK = 0,
    TF_BAD_ARGUMENT = -1,
    TF_NOT_OPEN = -2,
    TF_BUSY = -3,
    TF_LOAD_FAILED = -4,
    TF_TOO_SMALL = -5,  /* nothing was written */
    TF_NOT_FOUND = -6,
    TF_FAULTED = -7     /* a caught crash: only tf_error and tf_close work */
};

/* TfInput.buttons: the original's pad. */
enum {
    TF_L2 = 0x0001,     /* block; handbrake */
    TF_R2 = 0x0002,     /* fire weapon 1 */
    TF_L1 = 0x0004,     /* lock on; boost */
    TF_R1 = 0x0008,     /* fire weapon 2 */
    TF_UP = 0x0010,     /* triangle / Y: transform */
    TF_RIGHT = 0x0020,  /* circle / B: grab, pick up, throw; horn */
    TF_DOWN = 0x0040,   /* cross / A: jump; accelerate */
    TF_LEFT = 0x0080,   /* square / X: attack; brake */
    TF_SELECT = 0x0100,
    TF_L3 = 0x0200,
    TF_R3 = 0x0400,
    TF_START = 0x0800
};

/* TfTriangle.type. Bit 31 makes the triangle solid from both sides. */
enum {
    TF_TARMAC = 1,
    TF_GRASS = 2,
    TF_SAND = 3,
    TF_MUD = 4,
    TF_BUILDING = 5 /* the only climbable one */
};
#define TF_TWO_SIDED 0x80000000u

enum { TF_TARGET_LOCKABLE = 1, TF_TARGET_SOLID = 2 };
enum { TF_HIT_MELEE = 0, TF_HIT_AREA = 1, TF_HIT_SHOT = 2 };
enum { TF_ROBOT = 0, TF_TRANSFORMING = 1, TF_CAR = 2, TF_HELICOPTER = 3, TF_JET = 4 };
enum { TF_DEAD = 1, TF_HOLDING = 2, TF_AIMING = 4, TF_LOCKED = 8 };
enum { TF_BLEND_OPAQUE, TF_BLEND_MASK, TF_BLEND_ALPHA, TF_BLEND_ADD, TF_BLEND_MULTIPLY, TF_BLEND_SUBTRACT };
/* tf_set_rules: what he does that the original does not. */
enum {
    TF_RULE_TRANSFORM_IN_AIR = 1, /* changes form in a jump or a fall too */
    TF_RULE_UNSTICK = 2,          /* cannot hang between steep faces or roll on the spot on rough ground */
    TF_RULE_LIMIT_FALL = 4,       /* falls at 60 m/s at most (since 1.2) */
    TF_RULE_FULL_SWING = 8,       /* a pole he swings hits every target before him within its reach (since 1.3) */
    TF_RULE_PLAIN_BOSSES = 16     /* every hit hurts Barricade, BumbleBee, Ironhide and Megatron as AI (since 1.3) */
};
/* AI Transformers (since 1.3). */
enum { TF_FOE_NEAREST = 0, TF_FOE_NOBODY = 1, TF_FOE_PLAYER = 2, TF_FOE_AI = 3, TF_FOE_TARGET = 4 };
enum { TF_ORDER_FIGHT = 0, TF_ORDER_WAIT = 1, TF_ORDER_GO = 2, TF_ORDER_FOLLOW = 3 };
enum { TF_FORM_FREE = 0, TF_FORM_ROBOT = 1, TF_FORM_VEHICLE = 2 };
enum { TF_OPEN_AUDIO = 1, TF_OPEN_NO_INTERPOLATION = 2 };

typedef struct {
    uint32_t magic, major, minor;
    uint32_t open_size, input_size, triangle_size, target_size, hit_size, state_size, camera_size;
    uint32_t draw_size, vertex_size, mesh_size, texture_size, bone_size;
    float units_per_metre;
} TfContract;

typedef struct {
    uint32_t size;  /* sizeof(TfOpen) */
    uint32_t flags;
    float tick_hz;  /* 0 = the original's 30 */
    float heading;
    float position[3];
    uint32_t reserved;
    char character[64];
} TfOpen;

typedef struct { uint32_t buttons; float left[2], right[2]; } TfInput; /* sticks -1..1, right + and up + */
typedef struct { float vertices[3][3]; uint32_t type; } TfTriangle;    /* counter-clockwise from outside */

typedef struct {
    uint32_t id, flags;
    float position[3]; /* the centre */
    float radius, half_height;
    uint32_t reserved;
} TfTarget;

typedef struct {
    uint32_t target, kind;
    float damage, point[3], from[3];
    char impact[48];
} TfHit;

typedef struct { uint32_t slot; float muzzle[3], direction[3]; char weapon[48]; } TfShot;
typedef struct { uint32_t slot; float at[3], radius; } TfBlast;
/* held: 0 nothing, 1 held, its place not known yet, 2 held at grip (column by column, seen from his feet and heading). */
typedef struct { uint32_t id, held; float grip[16]; } TfLoad;
typedef struct { uint32_t id, thrown; } TfReleased;

typedef struct {
    uint32_t body, native_state, flags, weapon_slot;
    float position[3]; /* on foot: between the feet */
    float centre[3];
    float rotation[4]; /* x y z w */
    float velocity[3];
    float aim[3];
    float health, max_health, nitro;
    uint32_t locked, hits_taken, reserved;
    char phase[32], character[64], model[64];
} TfState;

typedef struct { float position[3], rotation[4], fov; } TfCamera; /* looks along its -Z; fov vertical, radians */

typedef struct {
    uint64_t id;
    uint32_t mesh, mesh_revision, first_matrix, matrix_count, flags /* 1 = skinned */, blend;
    float cutoff;
    uint32_t cull;        /* 0 back faces, 1 front faces, 2 none */
    uint32_t textures[5]; /* base, layer 1, specular, normal, environment cube; 0 = none */
    uint32_t owner;       /* 0 nobody's, 1 the player's, 2 + index an AI Transformer's (since 1.3; 0 before) */
    float params[18][4];  /* docs/CONTRACT.md */
} TfDraw;

typedef struct {
    float position[3], normal[3], tangent[4], uv[2], color[4];
    uint16_t joints[4];
    float weights[4];
} TfVertex;

typedef struct { uint32_t vertex_count, index_count; } TfMesh;
typedef struct {
    uint32_t width, height, layers, mips, dxgi_format, byte_count;
    uint32_t address_u, address_v; /* outside 0..1: 0 repeat, 1 clamp, 2 mirror */
} TfTexture;
typedef struct { int32_t parent; float matrix[4][4]; char name[60]; } TfBone;

TF_STATIC_ASSERT(sizeof(TfContract) == 64, "TfContract");
TF_STATIC_ASSERT(sizeof(TfOpen) == 96, "TfOpen");
TF_STATIC_ASSERT(sizeof(TfInput) == 20, "TfInput");
TF_STATIC_ASSERT(sizeof(TfTriangle) == 40, "TfTriangle");
TF_STATIC_ASSERT(sizeof(TfTarget) == 32, "TfTarget");
TF_STATIC_ASSERT(sizeof(TfHit) == 84, "TfHit");
TF_STATIC_ASSERT(sizeof(TfShot) == 76, "TfShot");
TF_STATIC_ASSERT(sizeof(TfBlast) == 20, "TfBlast");
TF_STATIC_ASSERT(sizeof(TfLoad) == 72, "TfLoad");
TF_STATIC_ASSERT(sizeof(TfReleased) == 8, "TfReleased");
TF_STATIC_ASSERT(sizeof(TfState) == 264, "TfState");
TF_STATIC_ASSERT(sizeof(TfCamera) == 32, "TfCamera");
TF_STATIC_ASSERT(sizeof(TfDraw) == 352, "TfDraw");
TF_STATIC_ASSERT(sizeof(TfVertex) == 88, "TfVertex");
TF_STATIC_ASSERT(sizeof(TfMesh) == 8, "TfMesh");
TF_STATIC_ASSERT(sizeof(TfTexture) == 32, "TfTexture");
TF_STATIC_ASSERT(sizeof(TfBone) == 128, "TfBone");

int32_t tf_contract(TfContract *out);
int32_t tf_error(char *out, uint32_t cap);

/* install NULL: TF_GAME_DIR, else the default folder. cache_dir NULL: a temporary folder. -> character count */
int32_t tf_load(const char *install, const char *cache_dir);
int32_t tf_character_name(uint32_t index, char *out, uint32_t cap);

int32_t tf_open(const TfOpen *open);
int32_t tf_close(void);

/* What the host gives. Each stays in force until the next call. */
int32_t tf_set_world(const TfTriangle *triangles, uint32_t count);
int32_t tf_set_input(const TfInput *input);
int32_t tf_set_targets(const TfTarget *targets, uint32_t count);
int32_t tf_set_camera(const TfCamera *camera); /* NULL: the original's camera */
int32_t tf_set_rules(uint32_t rules);           /* TF_RULE_ bits; a new session has TF_RULE_UNSTICK | TF_RULE_LIMIT_FALL */
/* What the host's crosshair is on; NULL: the original's ray. solid: shots end there. */
int32_t tf_set_aim(const float point[3], uint32_t solid);
/* on: the host decides whom he keeps his aim on and whom his blows go for (NULL: nobody); 0: the original's lock-on. */
int32_t tf_set_focus(uint32_t on, const float lock[3], const float strike[3]);
/* What he takes at the next grab press. kind: 0 nothing, 1 a block, 2 a pole, 3 something small; half: half its greatest length. */
int32_t tf_set_offer(uint32_t kind, uint32_t id, const float at[3], float half);
int32_t tf_lose_load(void);                     /* what he held is gone */
int32_t tf_set_volume(float volume);            /* 0 to 1, from any thread; at 0 nothing new begins */
int32_t tf_heal(float amount);

int32_t tf_teleport(float x, float y, float z, float heading);
/* His vehicle where the host moves it: a car (the point under it) or a flyer (his reported position), quaternion x y z w (identity = facing +Z),
   velocity. Said every tick; a flyer not told for four ticks flies by himself again. A flyer that crashes falls by himself. */
int32_t tf_carry_vehicle(const float position[3], const float rotation[4], const float velocity[3]);
int32_t tf_change_character(const char *character);
int32_t tf_damage_player(const char *impact, float x, float y, float z); /* from a point */
int32_t tf_spawn_ai(const char *character, float x, float y, float z);   /* -> index */
int32_t tf_remove_ai(uint32_t index);
/* Since 1.3. Without these calls an AI Transformer is the player's enemy and fights only him, as in the original. */
int32_t tf_ai_side(uint32_t index, uint32_t ally);                       /* 1: on the player's side */
int32_t tf_ai_set_foe(uint32_t index, uint32_t foe, uint32_t id);        /* TF_FOE_; id: an AI index or a target's id */
int32_t tf_ai_foe(uint32_t index, uint32_t *id);                         /* -> TF_FOE_ it fights now; id may be NULL */
int32_t tf_ai_order(uint32_t index, uint32_t order, const float to[3], float near_enough); /* TF_ORDER_; to: only to go */
int32_t tf_ai_form(uint32_t index, uint32_t form);                       /* TF_FORM_ */
int32_t tf_ai_damage(uint32_t index, const char *impact, float x, float y, float z);
int32_t tf_ai_heal(uint32_t index, float amount);
int32_t tf_ai_teleport(uint32_t index, float x, float y, float z, float heading);
int32_t tf_ai_carry_vehicle(uint32_t index, const float position[3], const float rotation[4], const float velocity[3]);
int32_t tf_spawn_prop(const char *prop, float x, float y, float z);      /* "block", "pole", "small" or a name */

int32_t tf_advance(float dt); /* one host frame -> simulation ticks run */

/* What the host reads after tf_advance. */
int32_t tf_state(TfState *out);
int32_t tf_ai_state(uint32_t index, TfState *out);
int32_t tf_camera(TfCamera *out);
int32_t tf_take_hits(TfHit *out, uint32_t cap);  /* -> count */
int32_t tf_take_shots(TfShot *out, uint32_t cap); /* the player's own shots -> count */
int32_t tf_take_blasts(TfBlast *out, uint32_t cap); /* where they went off -> count */
/* The same three of the AI Transformers; by[i]: the index of the one out[i] is from. */
int32_t tf_take_ai_hits(uint32_t *by, TfHit *out, uint32_t cap);
int32_t tf_take_ai_shots(uint32_t *by, TfShot *out, uint32_t cap);
int32_t tf_take_ai_blasts(uint32_t *by, TfBlast *out, uint32_t cap);
int32_t tf_load_held(TfLoad *out);
int32_t tf_take_released(TfReleased *out, uint32_t cap); /* what he let go of -> count */
int32_t tf_sounds(char *out, uint32_t cap);      /* what was heard, as JSON -> length */
int32_t tf_bones(TfBone *out, uint32_t cap);     /* -> count; cap 0 only counts */

/* Drawing: count, then copy the same frame. Matrices are column-major. */
int32_t tf_draw_counts(uint32_t *draws, uint32_t *matrices);
int32_t tf_draws(TfDraw *out, uint32_t cap, float (*matrices)[16], uint32_t matrix_cap); /* -> count */
/* Mesh and texture ids can end with the model they belong to: read them in the frame their draw first appears. */
int32_t tf_mesh_info(uint32_t mesh, TfMesh *out);
int32_t tf_mesh(uint32_t mesh, TfVertex *out, uint32_t vertex_cap, uint32_t *indices, uint32_t index_cap);
int32_t tf_texture_info(uint32_t texture, TfTexture *out);
int32_t tf_texture(uint32_t texture, uint8_t *out, uint32_t cap); /* -> bytes */

#ifdef __cplusplus
}
#endif
#endif
