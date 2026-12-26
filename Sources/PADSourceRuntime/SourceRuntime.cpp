#include "PADSourceRuntime.h"

// Host bindings for the specific original definitions imported from 5198d80.
// SwiftPM uses Clang on all supported platforms. Avoid platform headers here
// so the same translation unit can also be checked for arm64-apple-ios.
static inline void V_swap(int &a, int &b) { int t=a; a=b; b=t; }
namespace {
#define FASTCALL
#define RESTRICT __restrict
#define Assert(test) do { if (!(test)) __builtin_trap(); } while (false)
#define CHECK_VALID(v) ((void)0)
#define IS_NAN(x) (!__builtin_isfinite(x))
#define DevMsg(...) ((void)0)
#define FLT_EPSILON __FLT_EPSILON__
#define DEG2RAD(x) ((float)(x) * (3.14159265358979323846f / 180.f))
#define memset __builtin_memset
#define NULL nullptr
#define DEDICATED 1
#define CHECKSTUCK_MINTIME 0.05
#define IN_SPEED (1 << 17)
using vec_t = float;
constexpr int PITCH = 0, YAW = 1, ROLL = 2;
constexpr bool s_bMathlibInitialized = true;
inline float sqrtf(float x) { return __builtin_sqrtf(x); }
inline float FloatMakePositive(float x) { return __builtin_fabsf(x); }
inline float FastSqrt(float x) { return sqrtf(x); }
inline void SinCos(float a, float *s, float *c) {
    *s = __builtin_sinf(a);
    *c = __builtin_cosf(a);
}
struct Vector {
    float x, y, z;
    Vector() = default;
    Vector(float a, float b, float c) : x(a), y(b), z(c) {}
    Vector(PADVec3 v) : x(v.x), y(v.y), z(v.z) {}
    operator PADVec3() const { return {x, y, z}; }
    void Init() { x = y = z = 0; }
    void Init(float a, float b, float c) { x = a; y = b; z = c; }
    Vector operator-(Vector v) const { return {x-v.x,y-v.y,z-v.z}; }
    float &operator[](int i) { return i == 0 ? x : i == 1 ? y : z; }
    float operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
    float Dot(Vector v) const { return x*v.x + y*v.y + z*v.z; }
    float Length() const { return sqrtf(Dot(*this)); }
    float LengthSqr() const { return Dot(*this); }
    void operator*=(float k) { x*=k; y*=k; z*=k; }
    float Length2D() const { return sqrtf(x*x + y*y); }
    float NormalizeInPlace();
    bool operator==(Vector v) const { return x == v.x && y == v.y && z == v.z; }
    void operator+=(Vector v) { x += v.x; y += v.y; z += v.z; }
    Vector operator*(float k) const { return {x*k,y*k,z*k}; }
    Vector operator-() const { return {-x,-y,-z}; }
    bool IsValid() const { return __builtin_isfinite(x) && __builtin_isfinite(y) && __builtin_isfinite(z); }
    Vector operator+(Vector v) const { return {x+v.x,y+v.y,z+v.z}; }
    void operator-=(Vector v) { x -= v.x; y -= v.y; z -= v.z; }
};
using QAngle = Vector;
inline Vector operator*(float k, Vector v) { return v*k; }
inline void VectorCopy(Vector v, Vector &out) { out = v; }
inline void VectorAdd(Vector a, Vector b, Vector &out) { out = a+b; }
inline void VectorScale(Vector v, float k, Vector &out) { out = v*k; }
inline void VectorMA(Vector v, float k, Vector b, Vector &out) { out = v+b*k; }
inline float DotProduct(Vector a, Vector b) { return a.Dot(b); }
#include "Private/Math.inc"
inline float VectorNormalize(Vector &v) { return _VectorNormalize(v); }

inline float Vector::NormalizeInPlace() { return VectorNormalize(*this); }
inline void VectorSubtract(Vector a, Vector b, Vector &out) { out = a; out -= b; }
inline void CrossProduct(Vector a, Vector b, Vector &out) {
    out = {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}
inline float fabs(float x) { return __builtin_fabsf(x); }
inline float clamp(float x, float low, float high) { return x < low ? low : (x > high ? high : x); }
constexpr int IN_JUMP = 2, MAX_CLIP_PLANES = 5;
constexpr float COORD_RESOLUTION = 1.0f / 32, PLAYER_MAX_SAFE_FALL_SPEED = 580;
constexpr bool g_bMovementOptimizations = true;
const Vector vec3_origin{0,0,0};
struct CBaseEntity;
template <class T> using CHandle = const T *;

struct ConVar {
    float value;
    float GetFloat() const { return value; }
};
// game/shared/baseplayer_shared.h, public/const.h. The dry-ground
// adapter only enters the walking branch.
enum stepsoundtimes_t { STEPSOUNDTIME_NORMAL, STEPSOUNDTIME_ON_LADDER,
                        STEPSOUNDTIME_WATER_KNEE, STEPSOUNDTIME_WATER_FOOT };
constexpr int FL_DUCKING = 2, MOVETYPE_WALK = 2, MOVETYPE_LADDER = 9;
struct CBaseEntity {};
struct CBasePlayer : CBaseEntity {
    float m_flStepSoundTime;
    int GetFlags() const { return m_Local.m_bDucked ? FL_DUCKING : 0; }
    bool ladder, checkingSnap;
    int GetMoveType() const { return ladder ? MOVETYPE_LADDER : MOVETYPE_WALK; }
    int GetWaterLevel() const { return 0; } // WalkMove called on grounded players only.
    float GetStepSize() { checkingSnap = true; return m_Local.m_flStepSize; }
    void GetStepSoundVelocities(float *, float *);
    void SetStepSoundTime(stepsoundtimes_t, bool);
    struct { bool deadflag; } pl;
    struct { bool m_bDucked, m_bAllowAutoMovement; float m_flStepSize; } m_Local;
    int m_StuckLast;
    bool grounded, server;
    float gravity, m_surfaceFriction, m_flWaterJumpTime;
    Vector base, eye;
    float GetGravity() const { return gravity; }
    Vector GetBaseVelocity() const { return base; }
    void SetBaseVelocity(Vector v) { base = v; }
    Vector GetViewOffset() const { return eye; }
    void SetViewOffset(Vector v) { eye = v; }
    const CBaseEntity *GetGroundEntity() const { return grounded ? this : nullptr; }
    int entindex() const { return 0; } // Each call has exactly one player slot.
    bool IsServer() const { return server; }
};
#include "Private/Steps.inc"
struct CMoveData {
    Vector position, m_vecVelocity, m_outWishVel, m_vecViewAngles;
    float m_flMaxSpeed, m_flClientMaxSpeed, m_outStepHeight;
    int m_nButtons;
    float m_flForwardMove, m_flSideMove, m_flUpMove;
    Vector GetAbsOrigin() const { return position; }
    void SetAbsOrigin(Vector v) { position = v; }
};
using EntityHandle_t = int;
constexpr int INVALID_ENTITY_HANDLE = -1;
#include "Private/Groups.inc"
struct trace_t {
    Vector endpos;
    bool startsolid, allsolid;
    float fraction, fractionleftsolid;
    int contents, surface;
    struct Plane { Vector normal; float dist; } plane;
};
struct Host {
    float frametime, time;
    float Time() const { return time; }
    bool IsWorldEntity(int hit) const { return hit == 0; }
    // This port accepts world brushes only. No dynamic entity touch list.
    int contacts;
    void AddToTouched(const trace_t &, Vector) { ++contacts; }
};
inline bool IsX360() { return false; }
Vector rgv3tStuckTable[54];
struct CGameMovement {
    CBasePlayer playerStorage{};
    CMoveData moveStorage{};
    Host clock{};
    CBasePlayer *player = &playerStorage;
    CMoveData *mv = &moveStorage;
    Host *engine = &clock, *gpGlobals = &clock;
    float m_flStuckCheckTime[1][2]{};
    PADTracePlayer tracePlayer = nullptr;
    int sweeps = 0;
    bool failed = false, sawSnap = false;
    float beforeSnap = 0;
    PADPositionBlocked blocked = nullptr;
    void *context = nullptr;
    ConVar sv_maxvelocity{}, sv_stopspeed{}, sv_friction{}, sv_maxspeed{};
    ConVar sv_accelerate{}, sv_airaccelerate{}, sv_bounce{};
    float gravity{}, airCap{}, standZ{}, duckZ{};
    CGameMovement() = default;
    CGameMovement(const PADMove &s, PADVars params) {
        mv->position = s.origin;
        mv->m_vecVelocity = s.velocity;
        mv->m_outWishVel = s.wish;
        player->base = s.base;
        player->gravity = s.gravity;
        player->m_surfaceFriction = s.surfaceFriction;
        player->m_flWaterJumpTime = s.waterJumpTime;
        player->grounded = s.grounded != 0;
        player->pl.deadflag = s.dead != 0;
        clock.frametime = params.dt;
        gravity = params.gravity;
        airCap = params.airSpeedCap;
        sv_maxvelocity.value = params.maxVelocity;
        sv_stopspeed.value = params.stopSpeed;
        sv_friction.value = params.friction;
    }
    void commit(PADMove &s) const {
        s.origin = mv->position;
        s.velocity = mv->m_vecVelocity;
        s.wish = mv->m_outWishVel;
        s.base = player->base;
    }
    float GetCurrentGravity() const { return gravity; }
    float GetAirSpeedCap() const { return airCap; }
    Vector GetPlayerMins(bool) const { return {-16,-16,0}; }
    Vector GetPlayerViewOffset(bool duck) const { return {0,0,duck ? duckZ : standZ}; }
    Host *MoveHelper() { return &clock; }
    EntityHandle_t TestPlayerPosition(Vector point, int, trace_t &) {
        return blocked(context, point) ? 0 : INVALID_ENTITY_HANDLE;
    }
    // The lane callback enforces MASK_PLAYERSOLID on the active player hull.
    int PlayerSolidMask() const { return 0x201400B; }
    void TracePlayerBBox(Vector start, Vector end, int, int, trace_t &result) {
        result = {};
        PADHullTrace hit{};
        if (failed || !tracePlayer || !tracePlayer(context, start, end, &hit)) {
            failed = true;
            result.startsolid = result.allsolid = true;
            result.endpos = start;
            return;
        }
        result.startsolid = hit.startSolid != 0;
        result.allsolid = hit.allSolid != 0;
        result.endpos = hit.end;
        result.fraction = hit.fraction;
        result.plane.normal = hit.normal;
        if (player->checkingSnap) {
            if (!sawSnap) beforeSnap = start.z;
            sawSnap = true;
        } else if (start.x != end.x || start.y != end.y ||
                   (!player->grounded && start.z != end.z)) {
            ++sweeps;
        }
    }
    // Rough-landing audio and view punch need a separate presentation bridge.
    void PlayerRoughLandingEffects(float) {}
    int TryPlayerMove(Vector *first = nullptr, trace_t *trace = nullptr);
    void StepMove(Vector &, trace_t &);
    void StayOnGround();
    void WalkMove();
    void AirMove();
    void WaterMove();
    void CheckVelocity();
    void StartGravity();
    void FinishGravity();
    void Friction();
    bool CanAccelerate();
    void AirAccelerate(Vector &,float,float);
    void Accelerate(Vector &,float,float);
    void FullNoClipMove(float,float);
    int ClipVelocity(Vector &, Vector &, Vector &, float);
    int CheckStuck();
    void SetDuckedEyeOffset(float);
};
// Upstream CreateStuckTable checks int idx against sizeof(array).
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wsign-compare"
#define DIST_EPSILON (1.f / 32.f)
#include "Private/Movement.inc"
#undef DIST_EPSILON
#pragma clang diagnostic pop

// Only the general plane representation is admitted. No compact box brush
// or SIMD box shortcut is constructed from inferred plane ordering.
using cplane_t = trace_t::Plane;
struct cbrushside_t { cplane_t *plane; bool bBevel; int surfaceIndex; };
struct cbrush_t {
    int numsides, firstbrushside, contents;
    bool IsBox() const { return false; }
    int GetBox() const { __builtin_trap(); }
};
struct cboxbrush_t {};
struct BSP {
    cbrushside_t *map_brushsides;
    cboxbrush_t *map_boxbrushes;
    int nullsurface = -1, selected = -1;
    int *GetSurfaceAtIndex(int index) { selected = index; return &selected; }
};
struct TraceInfo_t {
    BSP *m_pBSPData;
    trace_t m_trace;
    Vector m_start, m_end, m_extents, m_mins, m_maxs;
    bool m_bDispHit;
    float epsilon;
};
inline void IntersectRayWithBoxBrush(TraceInfo_t *, const cbrush_t *, cboxbrush_t *) { __builtin_trap(); }
inline bool IsTraceBoxIntersectingBoxBrush(TraceInfo_t *, cboxbrush_t *) { __builtin_trap(); }
#define NEVER_UPDATED -99999
#define DIST_EPSILON (pTraceInfo->epsilon)
#include "Private/Collision.inc"
class CGameRules {
public:
    bool ShouldCollide(int,int);
};
#include "Private/Rules.inc"
} // namespace

const char *PADSourceRevision() { return "5198d80"; }
int PADSourceShouldCollide(int a, int b) {
    // Sandbox group 20 is world-only. World solids (slot zero) are handled
    // separately from this dynamic pair test by the scene filter.
    if (a<0 || b<0 || a>=LAST_SHARED_COLLISION_GROUP || b>=LAST_SHARED_COLLISION_GROUP) return 0;
    return CGameRules().ShouldCollide(a,b);
}
PADStepRules PADGetStepRules(int ducked, float speed) {
    CBasePlayer p{};
    p.m_Local.m_bDucked = ducked != 0;
    float walk, run;
    p.GetStepSoundVelocities(&walk, &run);
    p.SetStepSoundTime(STEPSOUNDTIME_NORMAL, speed < run);
    return {walk, run, p.m_flStepSoundTime, speed < run};
}
PADBasis PADAngleVectors(PADVec3 angles) {
    Vector f,r,u;
    AngleVectors(angles,&f,&r,&u);
    return {f,r,u};
}
void PADMovement(PADOperation op, PADMove *s, PADVars p, PADVec3 direction,
                 float speed, float acceleration) {
    CGameMovement m(*s,p);
    Vector wish(direction);
    switch (op) {
        case PADStartGravity: m.StartGravity(); break;
        case PADFinishGravity: m.FinishGravity(); break;
        case PADCheckVelocity: m.CheckVelocity(); break;
        case PADFriction: m.Friction(); break;
        case PADGroundAccelerate: m.Accelerate(wish, speed, acceleration); break;
        case PADAirAccelerate: m.AirAccelerate(wish, speed, acceleration); break;
    }
    m.commit(*s);
}
void PADNoClip(PADMove *s, PADVars p, PADVec3 angles, PADVec3 input, int speed,
               float factor, float maxSpeed, float maxAcceleration) {
    CGameMovement m(*s,p);
    m.mv->m_vecViewAngles = angles;
    m.mv->m_flForwardMove = input.x;
    m.mv->m_flSideMove = input.y;
    m.mv->m_flUpMove = input.z;
    m.mv->m_nButtons = speed ? IN_SPEED : 0;
    m.sv_maxspeed.value = maxSpeed;
    m.FullNoClipMove(factor, maxAcceleration);
    m.commit(*s);
}
PADVec3 PADClipVelocity(PADVec3 incoming, PADVec3 normal) {
    CGameMovement m;
    Vector v(incoming), n(normal), out;
    m.ClipVelocity(v,n,out,1.f);
    return out;
}
float PADDuckEye(float standingZ, float duckedZ, float progress) {
    CGameMovement m;
    m.standZ = standingZ;
    m.duckZ = duckedZ;
    m.SetDuckedEyeOffset(SimpleSpline(progress));
    return m.player->eye.z;
}
PADTravelReport PADTravel(PADTravelMode mode, PADMove *s, PADVars vars, PADTravelInput in,
                          PADTracePlayer trace, void *context) {
    CGameMovement m(*s,vars);
    m.tracePlayer = trace;
    m.context = context;
    m.sv_accelerate.value = in.accel;
    m.sv_airaccelerate.value = in.airAccel;
    m.player->m_Local.m_bAllowAutoMovement = true;
    m.player->m_Local.m_flStepSize = in.stepSize;
    m.mv->m_vecViewAngles = in.angles;
    m.mv->m_flForwardMove = in.input.x;
    m.mv->m_flSideMove = in.input.y;
    m.mv->m_flUpMove = in.input.z;
    m.mv->m_flMaxSpeed = in.maxSpeed;
    m.mv->m_flClientMaxSpeed = in.clientSpeed;
    m.mv->m_nButtons = in.jumping ? IN_JUMP : 0;
    switch (mode) {
        case PADWalk: m.WalkMove(); break;
        case PADAir: m.AirMove(); break;
        case PADWater: m.WaterMove(); break;
        case PADLadderSlide: m.player->ladder = true; m.TryPlayerMove(); break;
    }
    if (!m.failed) m.commit(*s);
    return {m.sweeps, m.clock.contacts, m.sawSnap && s->origin.z != m.beforeSnap,
            m.mv->m_outStepHeight};
}
int PADCheckStuck(PADStuckState *state, int server, float time, PADVec3 *position,
                  PADPositionBlocked blocked, void *context) {
    // The upstream table uses an unguarded firsttime flag. Force its first
    // initialization under the language's thread-safe local static guard.
    static const bool initialized = (CreateStuckTable(), true);
    (void)initialized;
    if (!blocked || !position || !state || state->index < 0) return -1;
    CGameMovement m;
    m.mv->position = *position;
    m.player->server = server != 0;
    m.player->m_StuckLast = state->index % 54;
    m.clock.time = time;
    m.m_flStuckCheckTime[0][server ? 0 : 1] = state->lastTest;
    m.blocked = blocked;
    m.context = context;
    int result = m.CheckStuck();
    *position = m.mv->position;
    state->index = m.player->m_StuckLast % 54;
    state->lastTest = m.m_flStuckCheckTime[0][server ? 0 : 1];
    return result;
}

struct PADBrush {
    cbrush_t brush;
    cplane_t *planes;
    cbrushside_t *sides;
};
PADBrush *PADCreateBrush(const PADPlane *planes, int count, int contents) {
    if (!planes || count <= 0) return nullptr;
    auto *b = new PADBrush{{count,0,contents}, new cplane_t[count], new cbrushside_t[count]};
    for (int i=0; i<count; ++i) {
        b->planes[i] = {Vector(planes[i].normal), planes[i].distance};
        b->sides[i] = {&b->planes[i], planes[i].bevel != 0, i};
    }
    return b;
}
void PADDestroyBrush(PADBrush *b) {
    if (!b) return;
    delete[] b->sides;
    delete[] b->planes;
    delete b;
}
PADHit PADTraceBrush(const PADBrush *b, PADVec3 start, PADVec3 end, PADVec3 extents,
                     int point, int swept, float tolerance) {
    BSP bsp{b->sides, nullptr, -1, -1};
    TraceInfo_t info{};
    info.m_pBSPData = &bsp;
    info.m_start = start;
    info.m_end = end;
    info.m_extents = extents;
    info.m_mins = info.m_extents * -1.f;
    info.m_maxs = info.m_extents;
    info.epsilon = tolerance;
    info.m_trace.fraction = 1;
    info.m_trace.surface = -1;
    if (!swept) CM_TestBoxInBrush(&info, &b->brush);
    else if (point) CM_ClipBoxToBrush<true>(&info, &b->brush);
    else CM_ClipBoxToBrush<false>(&info, &b->brush);
    const trace_t &t = info.m_trace;
    return {t.startsolid, t.allsolid, t.surface, t.fraction, t.fractionleftsolid};
}

#undef DIST_EPSILON
#include "SceneMath.h"
#include "SourceView.h"
#include "SourceAmbient.h"
#include "SourcePhysics.h"
#include "SourceSurface.h"
