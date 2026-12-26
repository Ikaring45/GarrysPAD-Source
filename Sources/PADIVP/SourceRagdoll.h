// Adapters for the supplied game/shared/ragdoll_shared.cpp. All positions
// visible to the original routine are in Source inches. Called with gate held.
namespace studioRagdoll {
using sourceTrace::Vector;
using sourceTrace::vec3_origin;
using byte=unsigned char;
using CBaseEntity=PADIVPScene;
constexpr int MASK_SOLID=1, COLLISION_GROUP_NONE=0;
static Vec vec(Vector p) { return {p.x,p.y,p.z}; }
struct matrix3x4_t { IVP_U_Quat rotation; IVP_U_Point origin; };
static void MatrixSetColumn(Vector p,int,matrix3x4_t &m) { m.origin=position(vec(p)); }

struct BoneBody {
    Entry *entry;
    float GetMass() const { return entry->object->get_core()->get_mass(); }
    void GetPosition(Vector *p,void *) const {
        matrix3x4_t m;
        GetPositionMatrix(&m);
        *p=Vector(source(m.origin,inch));
    }
    void GetPositionMatrix(matrix3x4_t *m) const {
        entry->object->get_quat_world_f_object_AT(&m->rotation,&m->origin);
    }
    void SetPositionMatrix(const matrix3x4_t &m,bool teleport) const {
        auto obj=entry->object;
        bool reset=teleport && obj->is_collision_detection_enabled();
        if(reset) obj->enable_collision_detection(IVP_FALSE);
        obj->beam_object_to_new_position(&m.rotation,&m.origin,IVP_FALSE);
        if(reset) obj->enable_collision_detection();
    }
    void LocalToWorld(Vector *out,Vector local) const {
        IVP_U_Matrix m;
        entry->object->get_m_world_f_object_AT(&m);
        IVP_U_Point point=position(vec(local)),result;
        m.vmult4(&point,&result);
        *out=Vector(source(result,inch));
    }
    void GetVelocityAtPoint(Vector target,Vector *velocity) const {
        auto *core=entry->object->get_core();
        auto pos=position(vec(target));
#include "Private/PointVelocity.inc"
        *velocity=Vector(source(speed,inch));
    }
    void SetVelocity(const Vector *v,const Vector *w) const {
        entry->object->ensure_in_simulation_now();
        speed(entry->object->get_core(),vec(*v),vec(*w));
    }
};

static bool PhysHasContactWithOtherInDirection(BoneBody *bone,Vector dir) {
    for(auto *l=bone->entry->object->get_first_friction_synapse();l;l=l->get_next()) {
        auto *contact=l->get_contact_point();
        int side=contact->get_synapse(0)==l?0:1;
        Entry *other=owner(contact->get_synapse(1-side)->get_object());
        if(!other || other->studioBone) continue;
        IVP_U_Float_Point normal;
        IVP_Contact_Point_API::get_surface_normal_ws(contact,&normal);
        if(DotProduct(Vector(source(normal,side?-1:1)),dir)>0) return true;
    }
    return false;
}
struct Ray_t {
    Vector start,end;
    void Init(Vector a,Vector b) { start=a;end=b; }
};
struct trace_t {
    bool blocked=false;
    bool DidHit() const { return blocked; }
};
static void UTIL_TraceRay(const Ray_t &ray,int,CBaseEntity *scene,int,trace_t *tr) {
    for(const auto &e:scene->entries) {
        if(e->studioBone || e->collisionGroup==12 || !e->collision || e->object->get_controller_phantom()) continue;
        IVP_U_Point pos;
        IVP_U_Quat q;
        e->object->get_quat_world_f_object_AT(&q,&pos);
        PADIVPSurface surface{e->shape};
        PADIVPTrace result{};
        if(sweepLocked(&surface,source(pos,inch),{float(q.x),float(q.z),float(-q.y),float(q.w)},
                       vec(ray.start),vec(ray.end),{},{},&result) && result.fraction<1) {
            tr->blocked=true;
            return;
        }
    }
}
struct ragdollelement_t {
    BoneBody *pObject;
    bool pConstraint;
    int parentIndex;
    Vector originParentSpace;
};
struct Group {
    hk_Local_Constraint_System *system;
    void ClearErrorState() { system->clear_error(); }
};
struct ragdoll_t {
    ragdollelement_t list[32];
    int listCount=0;
    Group *pGroup;
};
#define Assert(x) ((void)0)
#define DevMsg(...) ((void)0)
#include "Private/RagdollSeparation.inc"
#undef DevMsg
#undef Assert

static void solve(PADIVPScene &s) {
    Group group{s.ragdollGroup->system};
    ragdoll_t rag{};
    rag.pGroup=&group;
    BoneBody bodies[32]{};
    auto add=[&](Entry *e) -> int {
        for(int i=0;i<rag.listCount;++i) if(bodies[i].entry==e) return i;
        if(rag.listCount==32) return -1;
        int i=rag.listCount++;
        bodies[i].entry=e;
        rag.list[i]={&bodies[i],false,-1,{}};
        return i;
    };
    for(auto &bone:s.studio) {
        int parent=add(bone.parent),child=add(bone.child);
        if(parent<0 || child<=parent) return;
        rag.list[child]={&bodies[child],true,parent,Vector(bone.originParentSpace)};
    }
    // physics_prop_ragdoll.cpp waits for IsInErrorState(). This Havana
    // revision records individual errors but never advances its group
    // counter. Apply constraint_groupparams_t::Defaults in gameplay time.
    // Correcting every small transient would inject energy into a vehicle
    // carrying a ragdoll when the projection repeatedly enters its hull.
    constexpr float tolerance=3.0f, minimumTime=15*0.015f;
    bool separated=false;
    for(int i=1;i<rag.listCount;++i) {
        const auto &link=rag.list[i];
        Vector start,target;
        link.pObject->GetPosition(&start,nullptr);
        rag.list[link.parentIndex].pObject->LocalToWorld(&target,link.originParentSpace);
        if((target-start).LengthSqr()>tolerance*tolerance) { separated=true; break; }
    }
    if(!separated) {
        s.studioErrorSeconds=0;
        group.ClearErrorState();
        return;
    }
    s.studioErrorSeconds+=s.env->get_delta_PSI_time();
    if(s.studioErrorSeconds+1.e-6f<minimumTime) return;
    s.studioErrorSeconds=0;
    RagdollSolveSeparation(rag,&s);
}
} // namespace studioRagdoll
