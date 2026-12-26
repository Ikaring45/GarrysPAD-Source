namespace {
namespace scene {
using VMatrixRaw_t = float[4];
struct VMatrix : matrix3x4_t {
    const matrix3x4_t &As3x4() const { return *this; }
    void Init(float a, float b, float c, float d, float e, float f, float g, float h,
              float i, float j, float k, float l, float n, float o, float p, float q) {
        const float rows[4][4] = {{a,b,c,d}, {e,f,g,h}, {i,j,k,l}, {n,o,p,q}};
        __builtin_memcpy(m,rows,sizeof(rows));
    }
    PADVec4 column(int i) const { return {m[0][i],m[1][i],m[2][i],m[3][i]}; }
    PADMatrix columns() const { return {column(0),column(1),column(2),column(3)}; }
};
struct CViewSetup {
    Vector origin, angles;
    float m_flAspectRatio, zNear, zFar, fov;
    int width, height;
    bool m_bOrtho, m_bOffCenter, m_bViewToProjectionOverride;
    float m_OrthoLeft, m_OrthoTop, m_OrthoRight, m_OrthoBottom;
    float m_flOffCenterBottom, m_flOffCenterTop, m_flOffCenterLeft, m_flOffCenterRight;
    VMatrix m_ViewToProjection;
};
enum { FRUSTUM_RIGHT, FRUSTUM_LEFT, FRUSTUM_TOP, FRUSTUM_BOTTOM, FRUSTUM_NEARZ, FRUSTUM_FARZ };
constexpr int PLANE_ANYZ = 5;
struct cplane_t {
    Vector normal;
    float dist;
    int type, signbits;
};
inline cplane_t makePlane(int type, const Vector &n, float distance) {
    int bits = int(n.x < 0) | (int(n.y < 0)<<1) | (int(n.z < 0)<<2);
    return {n,distance,type,bits};
}
struct Frustum_t {
    cplane_t planes[6];
    void SetPlane(int i, int type, const Vector &n, float distance) {
        planes[i] = makePlane(type,n,distance);
    }
    const cplane_t *GetPlane(int index) const { return &planes[index]; }
};
#ifndef _WIN32
#define __cdecl
#endif
int __cdecl BoxOnPlaneSide(const float *, const float *, const cplane_t *);
inline int BoxOnPlaneSide(const Vector &a, const Vector &b, const cplane_t *p) {
    float mins[3] = {a.x,a.y,a.z}, maxs[3] = {b.x,b.y,b.z};
    return BoxOnPlaneSide(mins,maxs,p);
}
#define memcpy __builtin_memcpy
#define ALIGN128 alignas(128)
#include "Private/LightTable.inc"
#include "Private/Render.inc"
#undef ALIGN128
#undef memcpy
#ifndef _WIN32
#undef __cdecl
#endif

// ComputeViewMatrix uses lazy, mutable statics. Run its sole initialization
// under the C++ magic-static guard before entering concurrent render passes.
inline void initializeCamera() {
    static const bool ready = [] {
        VMatrix view;
        ComputeViewMatrix(&view, vec3_origin, vec3_origin);
        return true;
    }();
    (void)ready;
}
// A single validated row mounted as cluster zero. The original decoder
// uses the cluster count only for the decoded size and the input offset
// is relative to the start of this structure.
using byte = unsigned char;
constexpr int maxClusters = 65536; // public/bspfile.h, MAX_MAP_CLUSTERS
struct VisibilityRow {
    int bitofs[1][2];
    byte compressed[2 * (maxClusters / 8)];
};
struct CCollisionBSPData {
    int numclusters, numvisibility;
    VisibilityRow *map_vis;
};
#define ConMsg(...) ((void)0)
#include "Private/Visibility.inc"
#undef ConMsg

// The engine globals used by the original lightstyle sampler are isolated
// per worker. Only the active pattern is overridden for this sample.
constexpr int MAX_LIGHTSTYLES = 64;
struct INetworkStringTable {
    int index;
    const char *pattern;
    const char *GetStringUserData(int i, int *length) const {
        const char *p = i == index ? pattern : nullptr;
        *length = p ? int(__builtin_strlen(p)) + 1 : 0;
        return p;
    }
};
struct StyleClock {
    INetworkStringTable *m_pLightStyleTable;
    float seconds;
    float GetTime() const { return seconds; }
};
thread_local StyleClock cl{};
thread_local int d_lightstylevalue[MAX_LIGHTSTYLES]{}, d_lightstylenumframes[MAX_LIGHTSTYLES]{};
thread_local int d_lightstyleframe[MAX_LIGHTSTYLES]{};
constexpr int r_framecount = 1;
struct ColorRGBExp32 { unsigned char r,g,b; signed char exponent; };
static_assert(sizeof(ColorRGBExp32) == 4, "RGBExp32 size");
constexpr int lightChunk = 128;
thread_local Vector blocklights[1][lightChunk];
#define ARRAYSIZE(x) int(sizeof(x)/sizeof(x[0]))
#include "Private/StyleTable.inc"
#include "Private/Lighting.inc"
#undef ARRAYSIZE
} // namespace scene
} // namespace

int PADDecompressVis(const unsigned char *row, int available, int clusters,
                     unsigned char *out, int capacity) {
    if (!row || !out || clusters < 1 || clusters > scene::maxClusters) return 0;
    const int bytes = (clusters + 7) / 8;
    if (capacity < bytes) return 0;
    // The original function trusts its BSP. Reject partial, zero-length
    // or overlong runs before handing it a bounded copy of this row.
    int used = 0;
    for (int remaining=bytes; remaining>0;) {
        if (used >= available) return 0;
        if (row[used++]) { --remaining; continue; }
        if (used >= available) return 0;
        int run = row[used++];
        if (!run || run > remaining) return 0;
        remaining -= run;
    }
    scene::VisibilityRow view;
    view.bitofs[0][0] = __builtin_offsetof(scene::VisibilityRow,compressed);
    __builtin_memcpy(view.compressed,row,used);
    scene::CCollisionBSPData data{clusters,used,&view};
    scene::CM_DecompressVis(&data,0,0,out);
    return 1;
}
const char *PADMetalCommon() {
    return
#include "Private/Shader.inc"
    ;
}
float PADLightStyle(int style, const char *pattern, float seconds) {
    if (style < 0 || style >= scene::MAX_LIGHTSTYLES || !(seconds >= 0 && seconds <= 1.e8f)) return 0;
    if (!pattern || !*pattern) pattern = style == 63 ? "a" : scene::GetDefaultLightstyleString(style);
    scene::INetworkStringTable table{style,pattern};
    scene::cl = {&table,seconds};
    scene::R_AnimateLight();
    scene::cl.m_pLightStyleTable = nullptr;
    return scene::LightStyleValue(style);
}
void PADLightPlane(const unsigned char *samples, int count, int styles, int bumpPlanes,
                   const float *weights, PADVec3 *out) {
    // blocklights[0] is the base plane consumed by non-bump materials. Skip
    // the three directional planes before reading the next style's base.
    if (!out || !samples || !weights || count < 1 || styles < 1 || styles > 4 ||
        (bumpPlanes != 1 && bumpPlanes != 4)) return;
    scene::ColorRGBExp32 chunk[scene::lightChunk];
    for (int start=0;start<count;) {
        int n = (count-start < scene::lightChunk) ? count-start : scene::lightChunk;
        for (int i=0;i<n;++i) scene::blocklights[0][i].Init();
        for (int s=0;s<styles;++s) {
            if (weights[s] <= 0) continue;
            auto offset = (static_cast<long long>(s)*count*bumpPlanes + start)*sizeof(chunk[0]);
            __builtin_memcpy(chunk,samples + offset,n*sizeof(chunk[0]));
            scene::AccumulateLightstyles(chunk,n,weights[s]);
        }
        for (int i=0;i<n;++i) out[start+i] = scene::blocklights[0][i];
        start += n;
    }
}
float PADVerticalFOV(float horizontal, float aspect) {
    return DEG2RAD(scene::CalcFovY(horizontal,aspect));
}
PADView PADComputeView(PADVec3 eye, PADVec3 forward, PADVec3 up, float vertical,
                       float aspect, float znear, float zfar) {
    scene::initializeCamera();
    scene::CViewSetup setup{};
    setup.origin = eye;
    scene::VectorAngles(forward,up,setup.angles);
    setup.fov = scene::CalcFovX(RAD2DEG(vertical),aspect);
    setup.m_flAspectRatio = aspect;
    setup.zNear = znear;
    setup.zFar = zfar;
    scene::VMatrix view, projection, combined;
    scene::ComputeViewMatrices(&view,&projection,&combined,setup);
    return {view.columns(),projection.columns(),combined.columns()};
}
PADFrustum PADBuildFrustum(PADVec3 eye, PADVec3 forward, PADVec3 right, PADVec3 up,
                           float vertical, float aspect, float znear, float zfar) {
    scene::Frustum_t f;
    const float vfov = RAD2DEG(vertical);
    scene::GeneratePerspectiveFrustum(eye,forward,right,up,znear,zfar,scene::CalcFovX(vfov,aspect),vfov,f);
    PADFrustum out;
    for (int i=0;i<6;++i) {
        const auto &p = f.planes[i];
        out.planes[i] = {p.normal.x,p.normal.y,p.normal.z,p.dist};
    }
    return out;
}
int PADCullBounds(const PADFrustum *planes, PADVec3 mins, PADVec3 maxs) {
    scene::Frustum_t f;
    for (int i=0;i<6;++i) {
        PADVec4 p = planes->planes[i];
        f.SetPlane(i,scene::PLANE_ANYZ,{p.x,p.y,p.z},p.w);
    }
    return scene::R_CullBox(mins,maxs,f);
}
PADVec3 PADLinearLight(unsigned char r, unsigned char g, unsigned char b, int exponent) {
    if (exponent < -128 || exponent > 127) return {};
    return {scene::TexLightToLinear(r,exponent), scene::TexLightToLinear(g,exponent),
            scene::TexLightToLinear(b,exponent)};
}
float PADSrgbDecode(float value) { return scene::SrgbGammaToLinear(value); }
float PADSrgbEncode(float value) { return scene::SrgbLinearToGamma(value); }
