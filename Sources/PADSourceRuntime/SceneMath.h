// Private translation-unit bindings shared by the view and rigid body paths.
// The archive definitions use a scalar float ABI, including for matrix rows.
namespace {
namespace scene {
constexpr double M_PI = 3.14159265358979323846264338327950288;
#define RAD2DEG(x) ((x) * (180.0f / 3.14159265358979323846f))
inline float sin(float a) { return __builtin_sinf(a); }
inline float cos(float a) { return __builtin_cosf(a); }
inline float tan(float a) { return __builtin_tanf(a); }
inline float tanf(float a) { return __builtin_tanf(a); }
inline float atan(float a) { return __builtin_atanf(a); }
inline float atan2f(float a, float b) { return __builtin_atan2f(a,b); }
inline float sqrt(float a) { return sqrtf(a); }
inline float pow(float a, float b) { return __builtin_powf(a,b); }
inline float fpmax(float a, float b) { return a > b ? a : b; }
inline bool HushAsserts() { return false; }
inline void VectorNormalizeFast(Vector &v) { VectorNormalize(v); }
inline float DotProduct(const float *a, const float *b) {
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
struct matrix3x4_t {
    // The fourth row is storage for VMatrix, untouched by 3x4 operations.
    float m[4][4]{};
    const float *operator[](int i) const { return m[i]; }
    float *operator[](int i) { return m[i]; }
};
struct Quaternion {
    float x, y, z, w;
    float &operator[](int i) { return i == 0 ? x : (i == 1 ? y : (i == 2 ? z : w)); }
    float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : (i == 2 ? z : w)); }
    bool IsValid() const { return __builtin_isfinite(x) && __builtin_isfinite(y) &&
                                  __builtin_isfinite(z) && __builtin_isfinite(w); }
};
void MatrixAngles(const matrix3x4_t &, float *);
inline void MatrixAngles(const matrix3x4_t &m, QAngle &result) {
    float out[3];
    MatrixAngles(m, out);
    result = {out[0],out[1],out[2]};
}
#include "Private/Pose.inc"

inline Vector transform(const matrix3x4_t &mat, Vector v, bool inverse, bool direction) {
    const float in[3] = {v.x,v.y,v.z};
    float out[3];
    if (direction) {
        if (inverse) VectorIRotate(in,mat,out);
        else VectorRotate(in,mat,out);
    } else {
        if (inverse) VectorITransform(in,mat,out);
        else VectorTransform(in,mat,out);
    }
    return {out[0],out[1],out[2]};
}
} // namespace scene
} // namespace

PADVec3 PADTransform(PADVec3 angles, PADVec3 origin, PADVec3 value, int inverse, int direction) {
    scene::matrix3x4_t m;
    scene::AngleMatrix(angles,origin,m);
    return scene::transform(m,value,inverse != 0,direction != 0);
}
PADVec3 PADAdvanceRotation(PADVec3 angles, PADVec3 velocity, float delta) {
    const Vector v(velocity);
    const double speed = __builtin_sqrt(double(v.x)*v.x + double(v.y)*v.y + double(v.z)*v.z);
    if (speed == 0 || delta == 0) return angles;
    const Vector axis(float(v.x/speed),float(v.y/speed),float(v.z/speed));
    scene::Quaternion oldPose, increment, next;
    scene::AngleQuaternion(angles,oldPose);
    scene::AxisAngleQuaternion(axis, float(__builtin_fmod(speed * delta,720.0)), increment);
    scene::QuaternionMult(oldPose,increment,next);
    scene::QuaternionNormalize(next);
    QAngle out;
    scene::QuaternionAngles(next,out);
    return out;
}
