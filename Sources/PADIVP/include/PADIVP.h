#ifndef PAD_IVP_H
#define PAD_IVP_H
#ifdef __cplusplus
extern "C" {
#endif
typedef struct PADIVPSurface PADIVPSurface;
typedef struct PADIVPScene PADIVPScene;
typedef struct {float x,y,z;} PADIVPVector;
typedef struct {float x,y,z,w;} PADIVPRotation;
typedef struct {
    PADIVPVector origin, velocity, spin;
    PADIVPRotation rotation;
    int sleeping;
} PADIVPPose;
typedef struct {
    PADIVPPose pose;
    PADIVPVector center, inertia;
    float mass, linearDrag, angularDrag;
    int immovable, pinned, gravity, collision, material, drag, collisionGroup;
    // PHY surfaceprop names have no guaranteed external runtime index.
    int hasStudioSurface, shadowMover;
    float studioFriction, studioElasticity;
} PADIVPBody;
typedef struct {
    int first,second;
    PADIVPVector point,normal;
    float penetration;
} PADIVPContact;

// Each part is one convex point cloud, or a three-point triangle for open meshes.
// The scene retains the compiled surface until all IVP objects using it are gone.
PADIVPSurface *PADIVPBuild(const PADIVPVector *points, int pointCount, const int *counts, int partCount);
// Only static terrain may omit triangles below IVP's area threshold.
PADIVPSurface *PADIVPBuildTerrain(const PADIVPVector *points, int pointCount, int *rejected);
// The caller must authenticate these memory-mapped IVP surfaces against
// the packaged BSP before passing them in. Never pass untrusted PHY data.
PADIVPSurface *PADIVPLoadWorldSolid(const unsigned char *vphy, int length, int index);
void PADIVPFreeSurface(PADIVPSurface *surface);
PADIVPScene *PADIVPCreate(PADIVPVector gravity, float deltaSeconds);
void PADIVPDestroy(PADIVPScene *scene);
// A session may rebuild the same world when its topology changes.
typedef struct { unsigned int havana; int ivp; } PADIVPRandomState;
PADIVPRandomState PADIVPReadRandom(const PADIVPScene *scene);
void PADIVPWriteRandom(PADIVPScene *scene, PADIVPRandomState state);
typedef int (*PADIVPGroupPolicy)(int groupA, int groupB);
int PADIVPSetGroupPolicy(PADIVPScene *scene, PADIVPGroupPolicy policy);
int PADIVPAdd(PADIVPScene *scene, int id, PADIVPSurface *surface, const PADIVPBody *body);
// Convert the most recently added immovable world solid to a fluid phantom.
int PADIVPWater(PADIVPScene *scene, float surfaceZ, float density, float damping);
int PADIVPSetBuoyancy(PADIVPScene *scene, int id, float ratio);
int PADIVPSetSpeed(PADIVPScene *scene, int id, PADIVPVector linear, PADIVPVector spin);
// Register before creating any bodies. World keys belong to the BSP's
// materialtable, runtime keys to the mounted physical material catalog.
int PADIVPSetSurface(PADIVPScene *scene, int world, int index, float friction, float elasticity);
int PADIVPSetPair(PADIVPScene *scene, int a, int b, float friction, float elasticity);
int PADIVPExclude(PADIVPScene *scene, int a, int b);
int PADIVPAttachRope(PADIVPScene *scene, int a, int b, PADIVPVector localA, PADIVPVector localB,
                     float minimum, float maximum);
int PADIVPAttachFixed(PADIVPScene *scene, int a, int b, PADIVPVector origin, PADIVPRotation rotation);
// Joint frames are local to each body. Angles and motor speeds are degrees.
typedef struct { float minRotation,maxRotation,angularVelocity,torque; } PADIVPAxis;
typedef struct {
    PADIVPVector parentAnchor,childAnchor;
    PADIVPRotation parentRotation,childRotation;
    PADIVPAxis x,y,z;
    int clockwise,angularOnly,disableCollision;
    int studioRagdoll; // body A is the child, body B the parent, in tree order
} PADIVPJoint;
int PADIVPAttachJoint(PADIVPScene *scene,int parent,int child,const PADIVPJoint *joint);

// Source vehicle convention: local +Y is forward, +X across the axle, +Z up.
// Hardpoints, radii and travel use Source inches. Suspension is per kg.
typedef struct {
    PADIVPVector left,right;
    float radius,travel,spring,damping,compression,stabilizer,friction,driveShare;
} PADIVPAxle;
typedef struct {
    PADIVPAxle front,rear;
    float horsepower,gearRatio,axleRatio,maxRPM,maxSteerDegrees;
    // Additional forward gears. Zero second gear selects a single ratio.
    float secondGear,thirdGear,fourthGear,shiftUpRPM,shiftDownRPM;
    float fifthGear,fastSteer,slowMPH,fastMPH,maxMPH,reverseMPH,frontBrake,rearBrake;
    float autobrakeSpeedGain,autobrakeSpeedFactor,totalWheelMass,boostMaxMPH;
    float addGravity,counterTorqueFactor,tiltForceHeight;
} PADIVPVehicle;
typedef struct {
    PADIVPVector center;
    float rotation,steer,angularSpeed,compression,normalForce;
    int grounded;
} PADIVPWheel;
int PADIVPAttachVehicle(PADIVPScene *scene,int id,const PADIVPVehicle *setup);
int PADIVPDrive(PADIVPScene *scene,int id,float throttle,float steer,float brake,int handbrake);
int PADIVPReadEngine(PADIVPScene *scene,int id,int *gear,float *rpm);
int PADIVPReadWheels(PADIVPScene *scene,int id,PADIVPWheel *out,int capacity);

typedef struct {
    float fraction;
    PADIVPVector normal;
    int startedSolid,allSolid,material;
} PADIVPTrace;
// Sweep a point (zero extents) or an AABB against a compact surface.
int PADIVPSweep(PADIVPSurface *surface,PADIVPVector origin,PADIVPRotation rotation,
                PADIVPVector start,PADIVPVector end,PADIVPVector mins,PADIVPVector maxs,PADIVPTrace *hit);
// Source SweepIVP: translate every convex leaf of a fixed-orientation
// moving collide, returning the earliest contact against the target tree.
int PADIVPSweepCollide(PADIVPSurface *moving, PADIVPRotation orientation,
                       PADIVPVector start, PADIVPVector end,
                       PADIVPSurface *target, PADIVPVector origin, PADIVPRotation rotation, PADIVPTrace *hit);
int PADIVPShadowTarget(PADIVPScene *scene, const PADIVPSurface *shape, PADIVPVector origin, PADIVPRotation rotation, float seconds);
int PADIVPAdvance(PADIVPScene *scene, PADIVPPose *out, int count);
int PADIVPContacts(PADIVPScene *scene, PADIVPContact *out, int capacity);
#ifdef __cplusplus
}
#endif
#endif
