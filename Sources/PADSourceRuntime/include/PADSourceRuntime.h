#ifndef PAD_SOURCE_RUNTIME_H
#define PAD_SOURCE_RUNTIME_H
#ifdef __cplusplus
extern "C" {
#endif

// This interface never shares C++ object layouts or engine pointers with GLua.
typedef struct { float x, y; } PADUV;
typedef struct { PADUV m_Position, m_TexCoord; } PADSurfaceVertex;
int PADClipSurface(const PADSurfaceVertex *input, int count, float left, float top,
                   float right, float bottom, PADSurfaceVertex *output, int capacity);
typedef struct { float x, y, z; } PADVec3;
typedef struct { PADVec3 forward, right, up; } PADBasis;
typedef struct {
    PADVec3 origin, velocity, base, wish;
    float gravity, surfaceFriction, waterJumpTime;
    int grounded, dead;
} PADMove;
typedef struct {
    float dt, gravity, maxVelocity, friction, stopSpeed, airSpeedCap;
} PADVars;
typedef enum {
    PADStartGravity, PADFinishGravity, PADCheckVelocity, PADFriction,
    PADGroundAccelerate, PADAirAccelerate
} PADOperation;

const char *PADSourceRevision(void);
int PADSourceShouldCollide(int groupA, int groupB);
typedef struct { float walk, run, interval; int walking; } PADStepRules;
PADStepRules PADGetStepRules(int ducked, float speed);
PADBasis PADAngleVectors(PADVec3 angles);
void PADMovement(PADOperation op, PADMove *state, PADVars vars, PADVec3 direction,
                 float wishSpeed, float acceleration);
void PADNoClip(PADMove *state, PADVars vars, PADVec3 angles, PADVec3 input, int speed,
               float factor, float maxSpeed, float maxAcceleration);
PADVec3 PADClipVelocity(PADVec3 incoming, PADVec3 normal);
float PADDuckEye(float standingZ, float duckedZ, float progress);
// The callback is synchronous. The host owns BSP traversal, player hull,
// mask and trace validation. No Swift reference survives the call.
typedef struct { PADVec3 end, normal; float fraction; int startSolid, allSolid; } PADHullTrace;
typedef int (*PADTracePlayer)(void *context, PADVec3 start, PADVec3 end, PADHullTrace *out);
typedef enum { PADWalk, PADAir, PADWater, PADLadderSlide } PADTravelMode;
typedef struct {
    PADVec3 angles, input;
    float maxSpeed, clientSpeed, accel, airAccel, stepSize;
    int jumping;
} PADTravelInput;
typedef struct { int sweeps, contacts, snapped; float stepHeight; } PADTravelReport;
PADTravelReport PADTravel(PADTravelMode mode, PADMove *state, PADVars vars, PADTravelInput input,
                          PADTracePlayer trace, void *context);

typedef int (*PADPositionBlocked)(void *context, PADVec3 point);
typedef struct { int index; float lastTest; } PADStuckState;
int PADCheckStuck(PADStuckState *state, int server, float time, PADVec3 *position,
                  PADPositionBlocked blocked, void *context);

typedef struct { PADVec3 normal; float distance; int bevel; } PADPlane;
typedef struct { int startSolid, allSolid, side; float fraction, leftSolid; } PADHit;
typedef struct PADBrush PADBrush;
PADBrush *PADCreateBrush(const PADPlane *planes, int count, int contents);
void PADDestroyBrush(PADBrush *brush);
PADHit PADTraceBrush(const PADBrush *brush, PADVec3 start, PADVec3 end, PADVec3 extents,
                     int isPoint, int swept, float tolerance);

// Matrix storage here is column-major. Source uses rows internally.
typedef struct { float x, y, z, w; } PADVec4;
typedef struct { PADVec4 c0, c1, c2, c3; } PADMatrix;
typedef struct { PADMatrix view, projection, worldToClip; } PADView;
typedef struct { PADVec4 planes[6]; } PADFrustum;
// Input points to the first byte of a compressed row, never the dvis_t header.
int PADDecompressVis(const unsigned char *row, int available, int clusters,
                     unsigned char *out, int capacity);
float PADVerticalFOV(float horizontalDegrees, float aspect);
PADView PADComputeView(PADVec3 eye, PADVec3 forward, PADVec3 up, float verticalRadians,
                       float aspect, float znear, float zfar);
PADFrustum PADBuildFrustum(PADVec3 eye, PADVec3 forward, PADVec3 right, PADVec3 up,
                           float verticalRadians, float aspect, float znear, float zfar);
int PADCullBounds(const PADFrustum *frustum, PADVec3 minimum, PADVec3 maximum);
// One validated BSP leaf's 28-byte lighting samples. Output order +X -X +Y -Y +Z -Z.
int PADLeafAmbient(const unsigned char *bytes, int byteCount, PADVec3 mins, PADVec3 maxs,
                   PADVec3 point, PADVec3 *sixColors);
PADVec3 PADLinearLight(unsigned char r, unsigned char g, unsigned char b, int exponent);
float PADSrgbDecode(float value);
float PADSrgbEncode(float value);
const char *PADMetalCommon(void);
float PADLightStyle(int style, const char *pattern, float seconds);
void PADLightPlane(const unsigned char *samples, int count, int styles, int bumpPlanes,
                   const float *weights, PADVec3 *colors);

PADVec3 PADTransform(PADVec3 angles, PADVec3 origin, PADVec3 value, int inverse, int direction);
PADVec3 PADAdvanceRotation(PADVec3 angles, PADVec3 localVelocity, float delta);
typedef struct {
    PADVec3 center, angles, inertia, velocity, angularVelocity;
    float mass;
} PADRigidBody;
typedef struct { PADVec3 linear, angular; } PADImpulse;
PADImpulse PADImpulseAtPoint(const PADRigidBody *body, PADVec3 impulse, PADVec3 point, int velocity);
PADVec3 PADVelocityAtPoint(const PADRigidBody *body, PADVec3 point);
PADVec3 PADShadowVelocity(PADVec3 speed, PADVec3 delta, float speedLimit, float dampingLimit,
                         float scaleDelta, float damping, int angular);
typedef struct { int hit, startSolid, side; float enter, leave; } PADBoundsHit;
PADBoundsHit PADRayBox(PADVec3 start, PADVec3 delta, PADVec3 mins, PADVec3 maxs, float tolerance);
float PADRayTriangle(PADVec3 start, PADVec3 delta, PADVec3 a, PADVec3 b, PADVec3 c, int oneSided);
PADVec3 PADShadowRotationDelta(PADVec3 current, PADVec3 target);
int PADBoxTriangle(PADVec3 center, PADVec3 extents, PADVec3 a, PADVec3 b, PADVec3 c,
                   PADVec3 normal, float tolerance);
int PADBoxesIntersect(PADVec3 aMin, PADVec3 aMax, PADVec3 bMin, PADVec3 bMax);

#ifdef __cplusplus
}
#endif
#endif
