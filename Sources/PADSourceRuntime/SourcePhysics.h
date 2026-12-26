namespace {
namespace scene {
struct Ray_t {
    Vector m_Start, m_Delta, m_Extents;
    bool m_IsRay;
};
struct BoxTraceInfo_t { float t1, t2; int hitside; bool startsolid; };
#define FORCEINLINE inline
#include "Private/Queries.inc"
#undef FORCEINLINE

// A read-only snapshot adapter for the methods in vphysics/physics_object.
// IVP simulation, contact generation and constraint storage are not here.
struct IVP_U_Point { double k[3]; };
struct IVP_U_Float_Point {
    float k[3];
    void set_to_zero() { *this = {}; }
    void add(const IVP_U_Float_Point *a) {
        for (int i=0;i<3;++i) k[i] += a->k[i];
    }
    void add(const IVP_U_Float_Point *a, const IVP_U_Float_Point *b) {
        for (int i=0;i<3;++i) k[i] = a->k[i] + b->k[i];
    }
    void subtract(const IVP_U_Point *a, const IVP_U_Point *b) {
        for (int i=0;i<3;++i) k[i] = float(a->k[i] - b->k[i]);
    }
    void calc_cross_product(const IVP_U_Float_Point *a, const IVP_U_Float_Point *b) {
        Vector v;
        CrossProduct({a->k[0],a->k[1],a->k[2]}, {b->k[0],b->k[1],b->k[2]}, v);
        *this = {{v.x,v.y,v.z}};
    }
    void inline_calc_cross_product(const IVP_U_Float_Point *a, const IVP_U_Float_Point *b) {
        calc_cross_product(a,b);
    }
    void set_pairwise_mult(const IVP_U_Float_Point *a, const IVP_U_Float_Point *b) {
        for (int i=0;i<3;++i) k[i] = a->k[i] * b->k[i];
    }
    void set_multiple(const IVP_U_Float_Point *a, float scale) {
        for (int i=0;i<3;++i) k[i] = a->k[i] * scale;
    }
    void mult(float scale) { set_multiple(this,scale); }
    float quad_length() const { return DotProduct(k,k); }
    float real_length() const { return sqrtf(quad_length()); }
};
struct IVP_U_Matrix {
    matrix3x4_t rotation;
    IVP_U_Point position;
    const IVP_U_Point *get_position() const { return &position; }
    void rotate(const IVP_U_Float_Point *in, IVP_U_Float_Point *out, bool inverse) const {
        // S * R * inverse(S) with S(x,y,z) = (x,-z,y).
        Vector v = transform(rotation,{in->k[0],in->k[2],-in->k[1]},inverse,true);
        *out = {{v.x,-v.z,v.y}};
    }
    void inline_vimult3(const IVP_U_Float_Point *v, IVP_U_Float_Point *out) const { rotate(v,out,true); }
    void vmult3(const IVP_U_Float_Point *v, IVP_U_Float_Point *out) const { rotate(v,out,false); }
};
struct IVP_Core {
    IVP_U_Matrix pose;
    IVP_U_Float_Point speed, speed_change, rot_speed, rot_speed_change, inverseInertia;
    float inverseMass;
    const IVP_U_Matrix *get_m_world_f_core_PSI() const { return &pose; }
    const IVP_U_Point *get_position_PSI() const { return pose.get_position(); }
    const IVP_U_Float_Point *get_inv_rot_inertia() const { return &inverseInertia; }
    float get_inv_mass() const { return inverseMass; }
    IVP_Core *get_core() { return this; }
};
using AngularImpulse = Vector;
struct CPhysicsObject {
    IVP_Core *m_pObject;
    void CalculateVelocityOffset(const Vector &, const Vector &, Vector *, AngularImpulse *) const;
    void CalculateForceOffset(const Vector &, const Vector &, Vector *, AngularImpulse *) const;
    void GetVelocityAtPoint(const Vector &, Vector *) const;
};
constexpr float metersPerInch = 0.0254f;
#define HL2IVP(x) (double)((x)*metersPerInch)
#define IVP2HL(x) (float)((x)*(1.f/metersPerInch))
#define ConvertForceImpulseToIVP ConvertPositionToIVP
#define ConvertForceImpulseToHL ConvertPositionToHL
// Only the orientation operations needed by physics_shadow.cpp. Use
// double intermediates for close rotations so acos(w) retains small angles.
struct IVP_U_Quat {
    double x,y,z,w;
    void set_invert_unit_quat(const IVP_U_Quat *q) { *this = {-q->x,-q->y,-q->z,q->w}; }
    void set_mult_quat(const IVP_U_Quat *p, const IVP_U_Quat *q) {
        *this = {p->w*q->x+p->x*q->w+p->y*q->z-p->z*q->y,
                 p->w*q->y-p->x*q->z+p->y*q->w+p->z*q->x,
                 p->w*q->z+p->x*q->y-p->y*q->x+p->z*q->w,
                 p->w*q->w-p->x*q->x-p->y*q->y-p->z*q->z};
    }
    void normize_quat() {
        double n = __builtin_sqrt(x*x+y*y+z*z+w*w);
        if (n == 0) { *this = {0,0,0,1}; return; }
        x/=n; y/=n; z/=n; w/=n;
    }
};
inline IVP_U_Quat ivpOrientation(PADVec3 angles) {
    Quaternion q;
    AngleQuaternion(angles,q);
    return {q.x,-q.z,q.y,q.w};
}
inline double acos(double x) { return __builtin_acos(x); }
#include "Private/Physics.inc"
#undef ConvertForceImpulseToIVP
#undef ConvertForceImpulseToHL
#undef HL2IVP
#undef IVP2HL

inline IVP_Core snapshot(const PADRigidBody &body) {
    IVP_Core c{};
    AngleMatrix(body.angles,c.pose.rotation);
    ConvertPositionToIVP(body.center,c.pose.position);
    ConvertPositionToIVP(body.velocity,c.speed);
    ConvertAngularImpulseToIVP(body.angularVelocity,c.rot_speed);
    c.inverseMass = 1.f/body.mass;
    // GetInertia reports the principal moments unchanged apart from axis
    // order and absolute value. No inch conversion belongs on these values.
    c.inverseInertia = {{1.f/body.inertia.x,1.f/body.inertia.z,1.f/body.inertia.y}};
    return c;
}
} // namespace scene
} // namespace

PADImpulse PADImpulseAtPoint(const PADRigidBody *body, PADVec3 impulse, PADVec3 point, int velocity) {
    auto core = scene::snapshot(*body);
    scene::CPhysicsObject object{&core};
    Vector linear, angular;
    if (velocity) object.CalculateVelocityOffset(impulse,point,&linear,&angular);
    else object.CalculateForceOffset(impulse,point,&linear,&angular);
    return {linear,angular};
}
PADVec3 PADVelocityAtPoint(const PADRigidBody *body, PADVec3 point) {
    auto core = scene::snapshot(*body);
    scene::CPhysicsObject object{&core};
    Vector velocity;
    object.GetVelocityAtPoint(point,&velocity);
    return velocity;
}
PADVec3 PADShadowVelocity(PADVec3 speed, PADVec3 delta, float limit, float dampLimit,
                         float scaleDelta, float damping, int angular) {
    scene::IVP_U_Float_Point v, d;
    if (angular) {
        scene::ConvertAngularImpulseToIVP(speed,v);
        scene::ConvertAngularImpulseToIVP(delta,d);
    } else {
        scene::ConvertPositionToIVP(speed,v);
        scene::ConvertPositionToIVP(delta,d);
    }
    const float units = angular ? DEG2RAD(1) : scene::metersPerInch;
    scene::ComputeController(v,d,limit*units,dampLimit*units,scaleDelta,damping);
    Vector out;
    if (angular) scene::ConvertAngularImpulseToHL(v,out);
    else scene::ConvertPositionToHL(v,out);
    return out;
}
PADVec3 PADShadowRotationDelta(PADVec3 current, PADVec3 target) {
    scene::IVP_U_Quat diff;
    scene::QuaternionDiff(scene::ivpOrientation(target),scene::ivpOrientation(current),diff);
    Vector axis, out;
    float angle;
    scene::QuaternionAxisAngle(diff,axis,angle);
    VectorNormalize(axis);
    scene::IVP_U_Float_Point local{{axis.x*angle,axis.y*angle,axis.z*angle}};
    scene::ConvertAngularImpulseToHL(local,out);
    return out;
}
int PADBoxTriangle(PADVec3 center, PADVec3 extents, PADVec3 a, PADVec3 b, PADVec3 c,
                   PADVec3 normal, float tolerance) {
    auto plane = scene::makePlane(scene::PLANE_ANYZ,normal,Vector(normal).Dot(a));
    return scene::IsBoxIntersectingTriangle(center,extents,a,b,c,plane,tolerance);
}
float PADRayTriangle(PADVec3 start, PADVec3 delta, PADVec3 a, PADVec3 b, PADVec3 c, int oneSided) {
    scene::Ray_t ray{start,delta,vec3_origin,true};
    return scene::IntersectRayWithTriangle(ray,a,b,c,oneSided != 0);
}
PADBoundsHit PADRayBox(PADVec3 start, PADVec3 delta, PADVec3 mins, PADVec3 maxs, float tolerance) {
    scene::BoxTraceInfo_t trace{};
    bool hit = scene::IntersectRayWithBox(start,delta,mins,maxs,tolerance,&trace);
    return {hit,trace.startsolid,trace.hitside,trace.t1,trace.t2};
}
int PADBoxesIntersect(PADVec3 aMin,PADVec3 aMax,PADVec3 bMin,PADVec3 bMax) {
    return scene::IsBoxIntersectingBox(aMin,aMax,bMin,bMax);
}
