#include "PADIVP.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <utility>
#include <vector>
#pragma clang diagnostic push
#include "PortConfig.h"
#include <ivp_physics.hxx>
#include <ivp_templates.hxx>
#include <ivp_material.hxx>
#include <ivp_compact_surface.hxx>
#include <ivp_compact_ledge.hxx>
#include <ivp_surman_polygon.hxx>
#include <ivp_surbuild_pointsoup.hxx>
#include <ivp_surbuild_ledge_soup.hxx>
#include <ivp_collision_filter.hxx>
#include <ivp_controller.hxx>
#include <ivp_phantom.hxx>
#include <ivp_controller_buoyancy.hxx>
#include <ivp_liquid_surface_descript.hxx>
#include <ivp_ray_solver.hxx>
#include <ivp_car_system.hxx>
#include <ivp_controller_raycast_car.hxx>
#include <ivp_mindist.hxx>
#include <ivp_mindist_intern.hxx>
#include <ivp_listener_collision.hxx>
#include <ivp_friction.hxx>
#include <hk_physics/physics.h>
#include <hk_physics/constraint/constraint.h>
#include <hk_physics/constraint/hinge/hinge_constraint.h>
#include <hk_physics/constraint/hinge/hinge_bp_builder.h>
#include <hk_physics/constraint/limited_ball_socket/limited_ball_socket_bp.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint_bp.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint_bp_builder.h>
#include <hk_physics/constraint/fixed/fixed_bp.h>
#include <hk_physics/constraint/fixed/fixed_constraint.h>
#include <hk_physics/constraint/stiff_spring/stiff_spring_bp.h>
#include <hk_physics/constraint/stiff_spring/stiff_spring_constraint.h>
#include <hk_physics/constraint/local_constraint_system/local_constraint_system.h>
#include <hk_physics/constraint/local_constraint_system/local_constraint_system_bp.h>
#pragma clang diagnostic pop

extern int ivp_srand_read(void);
extern void qh_srand(int);

namespace {
// Source 5198d80 physics_constraint.cpp SeedRandomGenerators, ReadRandom
// and WriteRandom. The IVP sleep-check cadence uses process-wide state.
// Keep each environment's sequence separate under the existing IVP gate.
struct PhysicsRandom {
    unsigned int havana = 'h'+'a'+'v'+'o'+'k';
    int ivp = 1;

    void read() {
        havana = hk_Math::hk_random_seed;
        ivp = ivp_srand_read();
    }
    void write() const {
        hk_Math::srand01(havana);
        ivp_srand(ivp);
    }
};

struct PhysicsRandomScope {
    PhysicsRandom saved;
    PhysicsRandom &scene;
    explicit PhysicsRandomScope(PhysicsRandom &state) : scene(state) {
        saved.read();
        scene.write();
    }
    ~PhysicsRandomScope() {
        scene.read();
        saved.write();
    }
};

// IVP's environment manager, allocation pools and QuickHull state are shared.
std::mutex &gate() { static std::mutex m; return m; }
constexpr double inch = 0.0254;
constexpr double degree = 0.017453292519943295;
using Vec = PADIVPVector;
using Pair = std::pair<int,int>;
Pair ordered(int i, int j) { return i < j ? Pair{i,j} : Pair{j,i}; }
bool valid(Vec v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
IVP_U_Point position(Vec v) {
    IVP_U_Point p; p.set(v.x*inch,-v.z*inch,v.y*inch); return p;
}
IVP_U_Quat orientation(PADIVPRotation q) {
    IVP_U_Quat out; out.x=q.x; out.y=-q.z; out.z=q.y; out.w=q.w;
    out.normize_quat(); return out;
}
template<typename T> Vec source(const T &v, double unit) {
    return {float(v.k[0]/unit), float(v.k[2]/unit), float(-v.k[1]/unit)};
}
void speed(IVP_Core *core,Vec linear,Vec spin) {
    core->speed.set(linear.x*inch,-linear.z*inch,linear.y*inch);
    core->rot_speed.set(spin.x*degree,-spin.z*degree,spin.y*degree);
    core->speed_change.set_to_zero();
    core->rot_speed_change.set_to_zero();
    core->apply_velocity_limit();
}
struct Surface {
    IVP_Compact_Surface *data;
    Vec extents;
    explicit Surface(IVP_Compact_Surface *s, Vec ext = {}) : data(s),extents(ext) {}
    ~Surface() { ivp_free_aligned(data); }
};
#include "Private/DragIntegral.inc"
struct DragVector {
    float x,y,z;
    void operator*=(float f) { x*=f;y*=f;z*=f; }
};
constexpr int CALLBACK_DO_FLUID_SIMULATION = 1;
struct Entry;
using CPhysicsObject = Entry;
struct Entry {
    int index, material, collisionGroup=0;
    std::shared_ptr<Surface> shape;
    IVP_SurfaceManager_Polygon manager;
    IVP_Real_Object *object = nullptr;
    bool collision, awake;
    bool studioBone=false;
    std::unique_ptr<IVP_Material_Simple> studioSurface;
    Vec velocity, spin;
    // Source defaults for a polytope built from a vertex cloud.
    float buoyancyRatio=1;
    float GetBuoyancyRatio() const { return buoyancyRatio; }
    // Only BSP movers have shadow targets. Physgun is driven by velocity.
    bool shadowMover=false;
    Vec target{};
    IVP_U_Quat targetRotation;
    float remaining=0;
    bool GetShadowController() const { return shadowMover; }
    // Linear and angular goals from ComputeShadowControllerIVP, physics_shadow.cpp.
    // Resample the server goal on each PSI, including the ragdoll substeps.
    void stepShadow(float dt) {
        IVP_U_Point current; IVP_U_Quat q;
        object->get_quat_world_f_object_AT(&q,&current);
        const auto goal=position(target);
        IVP_U_Float_Point delta;
        delta.subtract(&goal,&current);
        const float scale=1.f/std::max(dt,remaining);
        remaining=std::max(0.f,remaining-dt);
        // q^-1 * goal is in local coordinates, the frame IVP uses for
        // rot_speed. Select the short arc even at a +/-360 degree wrap.
        const auto &r=targetRotation;
        const double x=q.w*r.x-q.x*r.w-q.y*r.z+q.z*r.y;
        const double y=q.w*r.y-q.y*r.w-q.z*r.x+q.x*r.z;
        const double z=q.w*r.z-q.z*r.w-q.x*r.y+q.y*r.x;
        const double w=q.w*r.w+q.x*r.x+q.y*r.y+q.z*r.z;
        const double mag=std::sqrt(x*x+y*y+z*z);
        const double rate=mag>1.e-8 ? (w<0 ? -2. : 2.)*std::atan2(mag,std::fabs(w))*scale/mag : 0.;
        if(delta.quad_length()>1.e-14f || mag>1.e-7) object->ensure_in_simulation_now();
        auto *core=object->get_core();
        core->speed.set(delta.k[0]*scale,delta.k[1]*scale,delta.k[2]*scale);
        core->rot_speed.set(x*rate,y*rate,z*rate);
    }
    int CallbackFlags() const {
        auto *core=object->get_core();
        return !core->pinned && !core->physical_unmoveable ? CALLBACK_DO_FLUID_SIMULATION : 0;
    }
    float m_dragCoefficient=1, m_angDragCoefficient=1;
    IVP_Real_Object *m_pObject=nullptr;
    DragVector m_dragBasis{}, m_angDragBasis{};
    float GetInvMass() const { return m_pObject->get_core()->get_inv_mass(); }
    float GetDragInDirection(const IVP_U_Float_Point &) const;
    float GetAngularDragInDirection(const IVP_U_Float_Point &) const;
    void prepareDrag() {
        m_pObject=object;
        const DragVector areaFractions{1,1,1};
        const Vec ext=shape->extents;
        DragVector delta{float(ext.x*inch),float(ext.z*inch),float(ext.y*inch)};
#include "Private/DragBasis.inc"
    }
    Entry(int slot, const PADIVPBody &body, std::shared_ptr<Surface> s)
        : index(slot),material(body.material),shape(s),manager(shape->data),
          collision(body.collision), awake(!body.immovable && !body.pinned && !body.pose.sleeping),
          velocity(body.pose.velocity), spin(body.pose.spin) {}
};
#include "Private/DragDirection.inc"
#include "Private/DragMotion.inc"
#include "Private/FluidAttacher.inc"
#include "Private/FluidParameters.inc"
float ConvertDensityToIVP(float density) { return density; }
// The one water brush in the bundled maps is static with zero current.
// Source flips the normal before converting the plane to IVP coordinates.
struct Water final : IVP_Liquid_Surface_Descriptor {
    float height;
    explicit Water(float z):height(z) {}
    void calc_liquid_surface(IVP_Environment *, IVP_Core *, IVP_U_Float_Hesse *plane,
                             IVP_U_Float_Point *current) override {
        plane->set(0,1,0);
        plane->hesse_val=height*inch;
        current->set_to_zero();
    }
};
Entry *owner(IVP_Real_Object *obj) {
    return obj ? static_cast<Entry *>(obj->client_data) : nullptr;
}
struct Filter final : IVP_Collision_Filter {
    PADIVPGroupPolicy groups=nullptr;
    std::set<Pair> excluded;
    IVP_BOOL check_objects_for_collision_detection(IVP_Real_Object *a, IVP_Real_Object *b) override {
        Entry *x=owner(a), *y=owner(b);
        if (!x || !y || x->index==y->index || excluded.count(ordered(x->index,y->index))) return IVP_FALSE;
        // Static func_vehicleclip has a world slot but still uses Source
        // collision group 12. The ordinary world always blocks moving bodies.
        if ((x->index && y->index) || x->shadowMover || y->shadowMover ||
            x->collisionGroup==12 || y->collisionGroup==12) {
            if (groups && !groups(x->collisionGroup,y->collisionGroup)) return IVP_FALSE;
            if (!groups && (x->collisionGroup==12 || y->collisionGroup==12) &&
                x->collisionGroup!=7 && y->collisionGroup!=7) return IVP_FALSE;
        }
        return IVP_TRUE;
    }
    void environment_will_be_deleted(IVP_Environment *) override {}
};
struct Materials final : IVP_Material_Manager {
    std::map<Pair,std::pair<float,float>> pairs;
    using Table = std::map<int,std::unique_ptr<IVP_Material_Simple>>;
    Table runtime, world;
    IVP_Material *lookup(Table &table,int index) {
        auto it=table.find(index);
        if(it!=table.end()) return it->second.get();
        auto fallback=world.find(0);
        if(fallback!=world.end()) return fallback->second.get();
        return IVP_Material_Manager::get_material_by_index(nullptr,0);
    }
    IVP_Material *get_material_by_index(const IVP_U_Point *,int index) override {
        // IVP invokes this for the nonzero material bits of a compact triangle.
        return lookup(world,index);
    }
    static IVP_DOUBLE bounded(IVP_DOUBLE f) { return f<0?0:(f>1?1:f); }
    Materials() : IVP_Material_Manager(IVP_FALSE) {}
    const std::pair<float,float> *find(IVP_Contact_Situation *s) {
        Entry *a=owner(s->objects[0]), *b=owner(s->objects[1]);
        if (!a || !b || a->studioSurface || b->studioSurface) return nullptr;
        auto it=pairs.find(ordered(a->material,b->material));
        return it==pairs.end() ? nullptr : &it->second;
    }
    IVP_DOUBLE get_friction_factor(IVP_Contact_Situation *s) override {
        if (auto *p=find(s)) return bounded(p->first);
        return bounded(IVP_Material_Manager::get_friction_factor(s));
    }
    IVP_DOUBLE get_elasticity(IVP_Contact_Situation *s) override {
        if (auto *p=find(s)) return p->second;
        return bounded(IVP_Material_Manager::get_elasticity(s));
    }
};
struct Joint {
    hk_Local_Constraint_System *system;
    std::vector<hk_Constraint *> items;
    bool active = false;
    explicit Joint(IVP_Environment *env) {
        hk_Local_Constraint_System_BP bp;
        system = new hk_Local_Constraint_System(static_cast<hk_Environment *>(env), &bp);
    }
    ~Joint() {
        if (active) system->deactivate();
        delete system;
        for (auto *item:items) delete item;
    }
};
} // namespace

struct PADIVPSurface { std::shared_ptr<Surface> value; };
namespace { struct RayCar; }
struct PADIVPScene {
    PhysicsRandom random;
    Filter filter;
    CDragController drag;
    std::unique_ptr<Water> water;
    Materials materials;
    IVP_Environment *env = nullptr;
    std::vector<std::unique_ptr<Entry>> entries;
    std::vector<std::unique_ptr<Joint>> joints;
    struct Bone { Entry *child,*parent; Vec originParentSpace; };
    std::vector<Bone> studio;
    float studioErrorSeconds=0;
    Joint *ragdollGroup = nullptr; // owned by joints, activated once after all links
    std::vector<PADIVPContact> contacts;
    std::map<int,Entry *> indexed;
    std::map<int,RayCar *> cars; // released by the controller core-deletion callback
    bool live=false;
    Entry *lookup(int i) {
        auto it=indexed.find(i);
        return it==indexed.end()?nullptr:it->second;
    }
    ~PADIVPScene() {
        joints.clear();
        for(auto &entry:entries) if(entry->object) entry->object->delete_and_check_vicinity();
        delete env;
    }
};

#include "SourceDynamics.h"
#include "SourceSweep.h"
#include "SourceRagdoll.h"

static PADIVPSurface *build(const Vec *points,int size,const int *counts,int parts,int *rejected) {
    if (!points || !counts || parts<=0 || parts>16384 || size<3) return nullptr;
    int consumed=0;
    for(int i=0;i<parts;++i) {
        if (counts[i]<3 || counts[i]>4096 || counts[i]>size-consumed) return nullptr;
        consumed+=counts[i];
    }
    if (consumed!=size) return nullptr;
    for(int i=0;i<size;++i) if(!valid(points[i])) return nullptr;
    std::lock_guard<std::mutex> lock(gate());
    std::vector<IVP_Compact_Ledge*> ledges;
    for (int part=0,base=0;part<parts;++part) {
        int n=counts[part];
        std::vector<IVP_U_Point> storage(n);
        IVP_U_Vector<IVP_U_Point> vertices;
        for (int j=0;j<n;++j) { storage[j]=position(points[base+j]);vertices.add(&storage[j]); }
        auto *ledge=n==3
            ? IVP_SurfaceBuilder_Pointsoup::convert_triangle_to_compace_ledge(&storage[0],&storage[1],&storage[2])
            : IVP_SurfaceBuilder_Pointsoup::convert_pointsoup_to_compact_ledge(&vertices);
        base+=n;
        if (!ledge && rejected && n==3) { ++*rejected; continue; }
        if (!ledge) {
            for (auto *item:ledges) ivp_free_aligned(item);
            return nullptr;
        }
        ledges.push_back(ledge);
    }
    if (ledges.empty()) return nullptr;
    IVP_SurfaceBuilder_Ledge_Soup builder;
    for(auto *ledge:ledges) builder.insert_ledge(ledge);
    auto *data=builder.compile(); // takes ownership of the individual ledges
    if (!data) return nullptr;
    Vec lo=points[0], hi=lo;
    for(int i=1;i<size;++i) {
        const Vec v=points[i];
        lo={std::min(lo.x,v.x),std::min(lo.y,v.y),std::min(lo.z,v.z)};
        hi={std::max(hi.x,v.x),std::max(hi.y,v.y),std::max(hi.z,v.z)};
    }
    return new PADIVPSurface{std::make_shared<Surface>(data,Vec{hi.x-lo.x,hi.y-lo.y,hi.z-lo.z})};
}
PADIVPSurface *PADIVPBuild(const Vec *points,int size,const int *counts,int parts) {
    return build(points,size,counts,parts,nullptr);
}
PADIVPSurface *PADIVPBuildTerrain(const Vec *points,int count,int *rejected) {
    if (!rejected || count<=0 || count%3!=0 || count>16384*3) return nullptr;
    *rejected=0;
    std::vector<int> counts(count/3,3);
    return build(points,count,counts.data(),count/3,rejected);
}
// CPhysCollide::UnserializeFromBuffer / CPhysCollideCompactSurface::Init.
// Only the two authenticated world lumps reach this loader. IVP's internal
// relative links are trusted native data, not an external file parser.
PADIVPSurface *PADIVPLoadWorldSolid(const unsigned char *vphy,int length,int index) {
    static_assert(sizeof(IVP_Compact_Surface)==48, "IVPS binary layout");
    static_assert(sizeof(IVP_Compact_Ledgetree_Node)==28, "IVPS ledgetree layout");
    constexpr int header = 28;
    constexpr int nodeSize = sizeof(IVP_Compact_Ledgetree_Node);
    if (!vphy || index<0 || length<header+80 || length>8388607 ||
        memcmp(vphy,"VPHY\0\1\0\0",8) || memcmp(vphy+header+44,"IVPS",4)) return nullptr;
    int size,root;
    memcpy(&size,vphy+8,4);
    memcpy(&root,vphy+header+32,4);
    if (size!=length-header || root<48 || root>size-nodeSize || (root&15)) return nullptr;
    std::lock_guard<std::mutex> lock(gate());
    auto *data=static_cast<IVP_Compact_Surface *>(ivp_malloc_aligned(size,32));
    if (!data) return nullptr;
    memcpy(data,vphy+header,size);
    if (data->get_size()!=size) { ivp_free_aligned(data); return nullptr; }
    data->dummy[0]=index;
    return new PADIVPSurface{std::make_shared<Surface>(data)};
}
void PADIVPFreeSurface(PADIVPSurface *surface) {
    std::lock_guard<std::mutex> lock(gate()); delete surface;
}
PADIVPScene *PADIVPCreate(Vec gravity,float dt) {
    if (!valid(gravity) || !(dt>=IVP_MIN_DELTA_PSI_TIME && dt<=IVP_MAX_DELTA_PSI_TIME)) return nullptr;
    std::lock_guard<std::mutex> lock(gate());
    std::unique_ptr<PADIVPScene> s(new PADIVPScene);
    PhysicsRandomScope randomScope(s->random);
    qh_srand(1);
    IVP_Application_Environment app;
    app.collision_filter=&s->filter; app.material_manager=&s->materials;
    s->env=IVP_Environment_Manager::get_environment_manager()->create_environment(&app,"PAD",0);
    if (!s->env) return nullptr;
    s->env->set_delta_PSI_time(dt);
    s->env->set_global_collision_tolerance(float((0.25-0.0001)*inch));
    auto g=position(gravity);
    s->env->set_gravity(&g);
    // The first event loop also dispatches the initial PSI at time zero.
    // Prime it without bodies so the first command advances one fixed step.
    s->env->simulate_time_step();
    return s.release();
}
void PADIVPDestroy(PADIVPScene *s) { std::lock_guard<std::mutex> lock(gate()); delete s; }
PADIVPRandomState PADIVPReadRandom(const PADIVPScene *s) {
    std::lock_guard<std::mutex> lock(gate());
    if (!s) return {};
    return {s->random.havana,s->random.ivp};
}
void PADIVPWriteRandom(PADIVPScene *s,PADIVPRandomState state) {
    if (!s || state.ivp==0) return;
    std::lock_guard<std::mutex> lock(gate());
    s->random.havana=state.havana;
    s->random.ivp=state.ivp;
}
int PADIVPSetGroupPolicy(PADIVPScene *s,PADIVPGroupPolicy policy) {
    if (!s || !policy) return 0;
    std::lock_guard<std::mutex> lock(gate());
    if (s->live || !s->entries.empty()) return 0;
    s->filter.groups=policy;
    return 1;
}
int PADIVPAdd(PADIVPScene *s,int id,PADIVPSurface *shape,const PADIVPBody *p) {
    if (!s || !shape || !p || id<0 || !valid(p->pose.origin) || !valid(p->pose.velocity) ||
        !valid(p->pose.spin) || !valid(p->center) || !valid(p->inertia) || !(p->mass>0) ||
        !(p->inertia.x>0 && p->inertia.y>0 && p->inertia.z>0)) return 0;
    std::lock_guard<std::mutex> lock(gate());
    if (s->live || (id!=0 && s->lookup(id))) return 0;
    std::unique_ptr<Entry> e(new Entry(id,*p,shape->value));
    e->collisionGroup=p->collisionGroup;
    e->shadowMover=p->shadowMover!=0;
    e->target=p->pose.origin;
    e->targetRotation=orientation(p->pose.rotation);
    IVP_Template_Real_Object t;
    t.physical_unmoveable=p->immovable?IVP_TRUE:IVP_FALSE;
    t.mass=p->mass;t.rot_inertia_is_factor=IVP_FALSE;t.auto_check_rot_inertia=0;
    t.rot_inertia.set(p->inertia.x,p->inertia.z,p->inertia.y);
    t.speed_damp_factor=p->linearDrag;
    t.rot_speed_damp_factor.set(p->angularDrag,p->angularDrag,p->angularDrag);
    // Use the engine's own default material for absent surface catalogs.
    if (p->hasStudioSurface) {
        if (!std::isfinite(p->studioFriction) || p->studioFriction<0 ||
            !std::isfinite(p->studioElasticity) || p->studioElasticity<0) return 0;
        e->studioSurface.reset(new IVP_Material_Simple(p->studioFriction,p->studioElasticity));
        e->studioSurface->second_friction_x=0;
        t.material=e->studioSurface.get();
    } else {
        t.material=s->materials.lookup(s->materials.runtime,p->material);
    }
    IVP_U_Matrix local;local.init();local.vv=position(p->center);
    t.mass_center_override=&local;
    auto q=orientation(p->pose.rotation);
    auto pos=position(p->pose.origin);
    auto *object=s->env->create_polygon(&e->manager,&t,&q,&pos);
    if (!object) return 0;
    e->object=object;object->client_data=e.get();
    if (!p->immovable) {
        if (p->pinned) object->set_pinned(IVP_TRUE);
        if (p->drag && !p->pinned) {
            e->prepareDrag();
            object->get_core()->add_core_controller(&s->drag);
        }
        if (!p->gravity) object->get_core()->rem_core_controller(s->env->get_gravity_controller());
    }
    s->indexed.emplace(id,e.get());
    s->entries.push_back(std::move(e));
    return 1;
}
int PADIVPWater(PADIVPScene *s,float surfaceZ,float density,float damping) {
    if(!s || !std::isfinite(surfaceZ) || !std::isfinite(density) || density<=0 ||
       !std::isfinite(damping) || damping<0) return 0;
    std::lock_guard<std::mutex> lock(gate());
    if(s->live || s->water || s->entries.empty()) return 0;
    auto *entry=s->entries.back().get();
    if(entry->index!=0 || !entry->object->get_core()->physical_unmoveable) return 0;
#include "Private/FluidTrigger.inc"
    entry->object->convert_to_phantom(&trigger);
    auto *phantom=entry->object->get_controller_phantom();
    if(!phantom) return 0;
    s->water.reset(new Water(surfaceZ));
    struct Parameters { float damping; } params{damping};
    const auto *pParams=&params;
#include "Private/FluidTemplate.inc"
    // The phantom owns the active set. Its teardown releases the attacher.
    new CBuoyancyAttacher(buoyancy_input,phantom->get_intruding_cores(),s->water.get());
    return 1;
}
int PADIVPSetBuoyancy(PADIVPScene *s,int id,float ratio) {
    if(!s || id<=0 || !std::isfinite(ratio) || ratio<0) return 0;
    std::lock_guard<std::mutex> lock(gate());
    auto *entry=s->lookup(id);
    if(!entry) return 0;
    entry->buoyancyRatio=ratio;
    return 1;
}
int PADIVPSetSpeed(PADIVPScene *s,int id,Vec linear,Vec spin) {
    if(!s || !valid(linear) || !valid(spin)) return 0;
    std::lock_guard<std::mutex> lock(gate());
    auto *e=s->lookup(id); if (!e) return 0;
    if (!s->live) { e->velocity=linear; e->spin=spin; e->awake=true; return 1; }
    e->object->ensure_in_simulation_now(); speed(e->object->get_core(),linear,spin);
    return 1;
}
int PADIVPSetSurface(PADIVPScene *s,int world,int index,float friction,float elasticity) {
    if(!s || index<0 || (world && index>127) || !std::isfinite(friction) || friction<0 ||
       !std::isfinite(elasticity) || elasticity<0) return 0;
    std::lock_guard<std::mutex> lock(gate());
    if(s->live || !s->entries.empty()) return 0;
    auto &table=world?s->materials.world:s->materials.runtime;
    auto &value=table[index];
    value.reset(new IVP_Material_Simple(friction,elasticity));
    value->second_friction_x=0;
    return 1;
}
int PADIVPSetPair(PADIVPScene *s,int a,int b,float friction,float elasticity) {
    if(!s || !std::isfinite(friction) || friction<0 || !(elasticity>=0 && elasticity<=1)) return 0;
    std::lock_guard<std::mutex> lock(gate());
    s->materials.pairs[ordered(a,b)]={friction,elasticity};
    return 1;
}
int PADIVPExclude(PADIVPScene *s,int a,int b) {
    if (!s || a==b || s->live || !s->lookup(a) || !s->lookup(b)) return 0;
    s->filter.excluded.insert(ordered(a,b)); return 1;
}

int PADIVPAttachRope(PADIVPScene *s,int a,int b,Vec localA,Vec localB,float minimum,float maximum) {
    if (!s || a==b || s->live || !s->lookup(a) || !s->lookup(b) || !(maximum>=minimum && minimum>=0)) return 0;
    std::lock_guard<std::mutex> lock(gate());
    hk_Stiff_Spring_BP bp;
    bp.m_tau=1; bp.m_length=maximum*inch; bp.m_min_length=minimum*inch;
    bp.m_translation_os_ks[0].set(localA.x*inch,-localA.z*inch,localA.y*inch);
    bp.m_translation_os_ks[1].set(localB.x*inch,-localB.z*inch,localB.y*inch);
    std::unique_ptr<Joint> j(new Joint(s->env));
    j->items.push_back(new hk_Stiff_Spring_Constraint(j->system,&bp,
        static_cast<hk_Rigid_Body*>(s->lookup(a)->object),static_cast<hk_Rigid_Body*>(s->lookup(b)->object)));
    s->joints.push_back(std::move(j));return 1;
}
int PADIVPAttachFixed(PADIVPScene *s,int a,int b,Vec origin,PADIVPRotation rotation) {
    if (!s || a==b || s->live || !s->lookup(a) || !s->lookup(b)) return 0;
    std::lock_guard<std::mutex> lock(gate());
    hk_Fixed_BP bp;
    IVP_U_Matrix relative;relative.init();orientation(rotation).set_matrix(&relative);
    relative.vv=position(origin);
    static_assert(sizeof(bp.m_transform_os_ks)==sizeof(float)*16,"Havana transform layout");
    relative.get_4x4_column_major(reinterpret_cast<float*>(&bp.m_transform_os_ks));
    bp.m_tau=1;
    std::unique_ptr<Joint> j(new Joint(s->env));
    j->items.push_back(new hk_Fixed_Constraint(j->system,&bp,
        static_cast<hk_Rigid_Body*>(s->lookup(a)->object),static_cast<hk_Rigid_Body*>(s->lookup(b)->object)));
    s->joints.push_back(std::move(j));return 1;
}
int PADIVPShadowTarget(PADIVPScene *s,const PADIVPSurface *shape,Vec origin,PADIVPRotation rotation,float seconds) {
    const float norm=rotation.x*rotation.x+rotation.y*rotation.y+rotation.z*rotation.z+rotation.w*rotation.w;
    if(!std::isfinite(norm) || norm<1e-10f) return 0;
    if(!s || !shape || !valid(origin) || !std::isfinite(seconds) || seconds<0) return 0;
    std::lock_guard<std::mutex> lock(gate());
    for(auto &e:s->entries) if(e->shadowMover && e->shape==shape->value) {
        e->target=origin;
        e->targetRotation=orientation(rotation);
        e->remaining=seconds;
        return 1;
    }
    return 0;
}
int PADIVPAdvance(PADIVPScene *s,PADIVPPose *out,int count) {
    if (!s || !out || count<1) return 0;
    std::lock_guard<std::mutex> lock(gate());
    for (int i=1;i<=count;++i) if(!s->lookup(i)) return 0;
    PhysicsRandomScope randomScope(s->random);
    if (!s->live) {
        for(auto &e:s->entries) if(e->collision) e->object->enable_collision_detection();
        for(auto &j:s->joints) { j->system->activate();j->active=true; }
        for(auto &e:s->entries) if(e->awake) e->object->ensure_in_simulation_now();
        // Reviving a frozen IVP core resets its linear velocity. Restore the
        // requested initial velocities only after all islands are awake.
        for(auto &e:s->entries) if(e->awake) speed(e->object->get_core(),e->velocity,e->spin);
        s->live=true;
    }
    for(auto &e:s->entries) if(e->shadowMover) e->stepShadow(s->env->get_delta_PSI_time());
    for(auto &car:s->cars) car.second->applyInput();
    s->env->simulate_time_step();
    if(!s->studio.empty()) studioRagdoll::solve(*s);
    s->contacts.clear();
    for(int i=1;i<=count;++i) {
        auto *obj=s->lookup(i)->object;
        IVP_U_Point pos;IVP_U_Quat q;obj->get_quat_world_f_object_AT(&q,&pos);
        IVP_Core *core=obj->get_core();
        IVP_U_Float_Point v,w;
        v.add(&core->speed,&core->speed_change);w.add(&core->rot_speed,&core->rot_speed_change);
        auto &pose=out[i-1];
        pose.origin=source(pos,inch);pose.velocity=source(v,inch);pose.spin=source(w,degree);
        pose.rotation={float(q.x),float(q.z),float(-q.y),float(q.w)};
        pose.sleeping=!IVP_MTIS_SIMULATED(obj->get_movement_state());
        if(!valid(pose.origin) || !valid(pose.velocity) || !valid(pose.spin) ||
           !valid({pose.rotation.x,pose.rotation.y,pose.rotation.z}) || !std::isfinite(pose.rotation.w)) return 0;
        for(auto *link=obj->get_first_friction_synapse();link;link=link->get_next()) {
            auto *contact=link->get_contact_point();
            int side=contact->get_synapse(0)==link?0:1;
            Entry *other=owner(contact->get_synapse(1-side)->get_object());
            if(!other || (other->index!=0 && other->index<i)) continue;
            IVP_U_Float_Point normal;
            IVP_Contact_Point_API::get_surface_normal_ws(contact,&normal);
            auto n=source(normal,side?-1:1);
            auto p=source(*contact->get_contact_point_ws(),inch);
            // IVP exposes the contact plane, not a public overlap depth.
            if(valid(n) && valid(p)) s->contacts.push_back({i,other->index,p,n,0.f});
        }
    }
    return 1;
}
int PADIVPContacts(PADIVPScene *s,PADIVPContact *out,int capacity) {
    if(!s) return 0;
    std::lock_guard<std::mutex> lock(gate());
    int n=int(s->contacts.size());
    if (out && capacity>=n) std::copy(s->contacts.begin(),s->contacts.end(),out);
    return n;
}
