// Portable adapter for the Source trace.cpp convex solver and IVP ledge tree.
// World.cpp supplies the surface handle, coordinate conversion and lock.
namespace sourceTrace {
struct Vector {
    float x=0,y=0,z=0;
    Vector()=default;
    Vector(float a,float b,float c):x(a),y(b),z(c){}
    explicit Vector(Vec p):x(p.x),y(p.y),z(p.z){}
    void Init(float a=0,float b=0,float c=0){ x=a;y=b;z=c; }
    float operator[](int i) const { return i==0?x:i==1?y:z; }
    float &operator[](int i) { return i==0?x:i==1?y:z; }
    Vector operator-() const { return {-x,-y,-z}; }
    Vector operator+(Vector b) const { return {x+b.x,y+b.y,z+b.z}; }
    Vector operator-(Vector b) const { return {x-b.x,y-b.y,z-b.z}; }
    Vector operator*(float t) const { return {t*x,t*y,t*z}; }
    Vector &operator*=(float t) { return *this=*this*t; }
    bool operator==(Vector b) const { return x==b.x && y==b.y && z==b.z; }
    float LengthSqr() const { return x*x+y*y+z*z; }
    float Length() const { return std::sqrt(x*x+y*y+z*z); }
};
const Vector vec3_origin{};
Vector operator*(float f,Vector a){ return a*f; }
float DotProduct(Vector a,Vector b){ return a.x*b.x+a.y*b.y+a.z*b.z; }
void CrossProduct(Vector a,Vector b,Vector &v){ v={a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
Vector CrossProduct(Vector a,Vector b){ Vector result; CrossProduct(a,b,result);return result; }
void VectorAdd(Vector a,Vector b,Vector &v){ v=a+b; }
void VectorSubtract(Vector a,Vector b,Vector &v){ v=a-b; }
float VectorNormalize(Vector &a){ float n=a.Length(); if(n>0) a*=1/n;return n; }
struct Ray_t { Vector m_Start,m_Delta; };
struct trace_t {
    Vector endpos;
    struct {Vector normal;float dist;} plane;
    float fraction;
    unsigned contents;
    bool allsolid,startsolid;
};
void CM_ClearTrace(trace_t *t){ *t={}; t->fraction=1; }
struct IConvexInfo { virtual unsigned int GetContents(int)=0; };
constexpr unsigned CONTENTS_SOLID=1;
constexpr struct { float collisionSweepEpsilon,collisionSweepIncrementalEpsilon; }
    g_PhysicsUnits{1.f/32.f,1.f/256.f};
template<typename T,int N> struct CUtlVectorFixedGrowable {
    std::vector<T> values;
    int AddToTail(){ values.emplace_back();return int(values.size())-1; }
    int Count() const { return int(values.size()); }
    T &operator[](int i){ return values[i]; }
    void FastRemove(int n){ values[n]=values.back();values.pop_back(); }
};
using std::max;
using std::min;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Weverything"
#define VPROF(...)
#define Assert(...)
#define AssertMsg(...)
#define FORCEINLINE inline
#include "Private/TraceTypes.inc"
#include "Private/TraceSimplex.inc"
#include "Private/TraceBox.inc"
#include "Private/TraceDefaults.inc"
#include "Private/TraceConvex.inc"
#pragma clang diagnostic pop

// Some compact ledges share one point array across the entire map. Use
// only the indices referenced by this leaf, never its neighbours' vertices.
class CTraceIVP final : public ITraceObject {
    IVP_U_Matrix matrix;
    const IVP_Compact_Ledge *leaf=nullptr, *winner=nullptr, *centerLeaf=nullptr;
    const trace_t &trace;
    float best=1;
    void collect() {
        if(trace.fraction<best){winner=leaf;best=trace.fraction;}
    }
public:
    const IVP_Compact_Surface *m_pSurface;
    CTraceIVP(const IVP_Compact_Surface *surface,PADIVPRotation q,const trace_t &result)
        :trace(result),m_pSurface(surface) {
        matrix.init();orientation(q).set_matrix(&matrix);
    }
    const Vector *stationary=nullptr;
    bool inside=false;
    void SetLedge(const IVP_Compact_Ledge *ledge) {
        // SweepAgainstNode writes a shorter fraction immediately after the
        // support pass. Remember its leaf before the next one is activated.
        collect();
        leaf=ledge;
        // A zero-length support simplex may be degenerate at a symmetry
        // centre. Only closed convex leaves can contain a stationary point.
        if (!stationary || inside || leaf->get_n_triangles()<=2) return;
        auto *tri=leaf->get_first_triangle();
        bool pos=false,neg=false;
        for(int i=0;i<leaf->get_n_triangles();++i) {
            Vector p[3];
            for(int j=0;j<3;++j) p[j]=GetVertByIndex(tri[i].get_edge(j)->get_start_point_index());
            Vector normal=CrossProduct(p[1]-p[0],p[2]-p[0]);
            float d=DotProduct(*stationary-p[0],normal);
            if (d>0) pos=true;
            if (d<0) neg=true;
            if(pos && neg) return;
        }
        inside=pos || neg;
        if(inside) centerLeaf=leaf;
    }
    int material() {
        collect();
        if(!winner) winner=centerLeaf;
        if(!winner) return -1;
        const auto *tri=winner->get_first_triangle();
        const int material=tri[0].get_material_index();
        // A convex seam does not identify a unique triangle. Do not invent
        // one when the Source ledge has several different surface indices.
        for(int i=1;i<winner->get_n_triangles();++i)
            if(int(tri[i].get_material_index())!=material) return -1;
        return material;
    }
    float TransformLengthToLocal(float length) const { return length*inch; }
    void TransformPositionToLocal(Vector v,IVP_U_Float_Point &target) const {
        IVP_U_Float_Point input;input.set(v.x*inch,-v.z*inch,v.y*inch);matrix.vimult3(&input,&target);
    }
    void RotateRelativePositionToLocal(Vector v,IVP_U_Float_Point &out) const { TransformPositionToLocal(v,out); }
    int SupportMap(const Vector &v,Vector *out) const override {
        IVP_U_Float_Point dir,local;dir.set(v.x,-v.z,v.y);matrix.vimult3(&dir,&local);
        auto *points=leaf->get_point_array();
        auto *tri=leaf->get_first_triangle();
        int index=tri->get_edge(0)->get_start_point_index();
        auto best=points[index].dot_product(&local);
        for(int i=0;i<leaf->get_n_triangles();++i) {
            for(int k=0;k<3;++k) {
                int j=tri[i].get_edge(k)->get_start_point_index();
                auto dot=points[j].dot_product(&local);
                if(dot>best){ best=dot;index=j; }
            }
        }
        *out=GetVertByIndex(index);
        return index;
    }
    Vector GetVertByIndex(int index) const override {
        IVP_U_Float_Point v;
        matrix.vmult3(leaf->get_point_array()+index,&v);
        return Vector(source(v,inch));
    }
    float Radius() const override { return m_pSurface->upper_limit_radius/inch; }
};

#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Weverything"
#include "Private/TraceTree.inc"
#include "Private/TraceSolver.inc"
#pragma clang diagnostic pop
#undef VPROF
#undef Assert
#undef AssertMsg
#undef FORCEINLINE
#undef TEST_EPSILON
#undef CHECK_TOI_CALCS
#undef VectorNormalize_FastLowPrecision
#undef BRUTE_FORCE_VERT_COUNT
} // namespace sourceTrace

static int sweepLocked(PADIVPSurface *shape,Vec origin,PADIVPRotation q,Vec start,Vec end,
                Vec mins,Vec maxs,PADIVPTrace *out) {
    using namespace sourceTrace;
    if(!out || !shape || !rotationOK(q) || !valid(origin) || !valid(start) || !valid(end) ||
        !valid(mins) || !valid(maxs) || mins.x>maxs.x || mins.y>maxs.y || mins.z>maxs.z) return 0;
    const Vector extents=(Vector(maxs)-Vector(mins))*.5f;
    const Vector offset=(Vector(maxs)+Vector(mins))*.5f-Vector(origin);
    trace_t result;
    CM_ClearTrace(&result);
    CTraceAABB box(-extents,extents,extents==vec3_origin);
    CTraceIVP object(shape->value->data,q,result);
    CTraceRay ray(Vector(start)+offset,Vector(end)+offset);
    if(ray.m_length==0) object.stationary=&ray.m_start;
    CTraceSolverSweptObject solver(&result,&box,&ray,&object,ray.m_start,~0u,nullptr);
    solver.DoSweep();
    const int material=object.material();
    if(object.inside && result.fraction==1) {
        result.startsolid=result.allsolid=true;
        result.fraction=0;
    }
    const auto &n=result.plane.normal;
    *out={result.fraction,{n.x,n.y,n.z},result.startsolid,result.allsolid,material};
    return valid(out->normal) && std::isfinite(out->fraction);
}

int PADIVPSweep(PADIVPSurface *shape,Vec origin,PADIVPRotation q,Vec start,Vec end,
                Vec mins,Vec maxs,PADIVPTrace *out) {
    std::lock_guard<std::mutex> lock(gate());
    return sweepLocked(shape,origin,q,start,end,mins,maxs,out);
}

// CPhysicsTrace::SweepIVP, vphysics/trace.cpp 1342-1376. Walk the source
// leaves in reverse traversal order, retain the actual target leaf before
// the next iteration resets the trace/ray, and keep the original origin
// (a compound shape's origin need not lie inside any of its convexes).
int PADIVPSweepCollide(PADIVPSurface *moving,PADIVPRotation orientation,
                       Vec start,Vec end,PADIVPSurface *target,Vec origin,
                       PADIVPRotation rotation,PADIVPTrace *hit) {
    using namespace sourceTrace;
    if (!moving || !target || !hit || !rotationOK(orientation) || !rotationOK(rotation) ||
        !valid(start) || !valid(end) || !valid(origin)) return 0;
    std::lock_guard<std::mutex> lock(gate());
    const Vector a=Vector(start)-Vector(origin), b=Vector(end)-Vector(origin);
    PADIVPTrace best{1,{},0,0,-1};
    std::vector<const IVP_Compact_Ledgetree_Node *> stack;
    stack.push_back(moving->value->data->get_compact_ledge_tree_root());
    while (!stack.empty() && best.fraction>0) {
        auto *node=stack.back();
        stack.pop_back();
        if (!node->is_terminal()) {
            stack.push_back(node->left_son());
            stack.push_back(node->right_son());
            continue;
        }
        trace_t tr;
        CM_ClearTrace(&tr);
        CTraceIVP swept(moving->value->data,orientation,tr);
        swept.SetLedge(node->get_compact_ledge());
        CTraceIVP obstacle(target->value->data,rotation,tr);
        CTraceRay ray(a,b);
        CTraceSolverSweptObject solver(&tr,&swept,&ray,&obstacle,a,~0u,nullptr);
        solver.SetEpsilon(0.25f); // g_PhysicsUnits.globalCollisionTolerance, convert.cpp
        solver.DoSweep();
        if (!std::isfinite(tr.fraction)) return 0;
        if (tr.fraction < best.fraction) {
            const auto &n=tr.plane.normal;
            best={tr.fraction,{n.x,n.y,n.z},tr.startsolid,tr.allsolid,obstacle.material()};
        }
    }
    *hit=best;
    return valid(best.normal);
}
