// Included by World.cpp after the IVP scene and its locked lifetime boundary.
namespace {
bool rotationOK(PADIVPRotation q) {
    float n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    return n>1e-10f && std::isfinite(n);
}
bool isMovable(Entry *e) {
    return e && !e->object->get_core()->physical_unmoveable && !e->object->get_core()->pinned;
}

using constraint_axislimit_t = PADIVPAxis;
int ConvertCoordinateAxisToIVP(int a) { return a==0?0:3-a; }
float DEG2RAD(float a) { return float(a*degree); }
struct CPhysicsConstraint {
    void SetupRagdollAxis(int axis,const constraint_axislimit_t &data,hk_Limited_Ball_Socket_BP *bp);
    struct Reference { float mass; float GetMass() const { return mass; } };
    static void frame(hk_Transform &out,Vec anchor,PADIVPRotation q) {
        IVP_U_Matrix local; local.init(); orientation(q).set_matrix(&local); local.vv=position(anchor);
        static_assert(sizeof(hk_Transform)==sizeof(float)*16,"Havana transform layout");
        local.get_4x4_column_major(reinterpret_cast<float*>(&out));
    }
    bool attach(Joint &joint,IVP_Real_Object *parent,IVP_Real_Object *child,const PADIVPJoint &args) {
        struct {
            constraint_axislimit_t axes[3];
            bool onlyAngularLimits,useClockwiseRotations;
        } ragdoll{{args.x,args.y,args.z},args.angularOnly!=0,args.clockwise!=0};
        auto *ref=static_cast<hk_Rigid_Body*>(parent);
        auto *att=static_cast<hk_Rigid_Body*>(child);
        Reference mass{parent->get_core()->get_mass()};
        const Reference *m_pObjReference=&mass;
        hk_Limited_Ball_Socket_BP ballsocketBP;
        frame(ballsocketBP.m_transform_os_ks[0],args.parentAnchor,args.parentRotation);
        frame(ballsocketBP.m_transform_os_ks[1],args.childAnchor,args.childRotation);
#include "Private/RagdollLimits.inc"
        // ConvertRagdollToHinge selects a dedicated solver for knees and elbows.
        int axis=-1, freedom=0;
        for (int k=0;k<3;++k) if(ragdoll.axes[k].minRotation!=ragdoll.axes[k].maxRotation) {
            ++freedom;axis=k;
        }
        if(freedom==1 && !args.angularOnly) {
            const auto &lim=ragdoll.axes[axis];
            hk_Hinge_BP_Builder hinge;
            auto &m0=ballsocketBP.m_transform_os_ks[0];
            auto &m1=ballsocketBP.m_transform_os_ks[1];
            hk_Vector3 dir=m0.get_column(ConvertCoordinateAxisToIVP(axis));
            if(axis==2) for(int k=0;k<3;++k) dir(k)=-dir(k);
            hk_Vector3 worldAxis;
            worldAxis.set_rotated_dir(ref->get_cached_transform(),dir);
            hinge.set_axis_ws(ref,att,worldAxis);
            hinge.set_position_os(0,m0.get_translation());
            hinge.set_position_os(1,m1.get_translation());
            int perp=ConvertCoordinateAxisToIVP((axis+1)%3);
            hinge.set_axis_perp_os(0,m0.get_column(perp));
            hinge.set_axis_perp_os(1,m1.get_column(perp));
            hinge.set_tau(1);
            hinge.set_angular_limits(DEG2RAD(args.clockwise?lim.minRotation:-lim.maxRotation),
                                     DEG2RAD(args.clockwise?lim.maxRotation:-lim.minRotation));
            if(lim.torque>0) hinge.set_angular_motor(DEG2RAD(lim.angularVelocity),lim.torque*mass.mass);
            joint.items.push_back(new hk_Hinge_Constraint(joint.system,hinge.get_blueprint(),ref,att));
            return true;
        }
        hk_Ragdoll_Constraint_BP_Builder builder;
        if (builder.initialize_from_limited_ball_socket_bp(&ballsocketBP,ref,att)!=HK_OK) return false;
        auto *bp=const_cast<hk_Ragdoll_Constraint_BP *>(builder.get_blueprint());
#include "Private/RagdollMotors.inc"
        joint.items.push_back(new hk_Ragdoll_Constraint(joint.system,bp,ref,att));
        return true;
    }
};
#include "Private/RagdollAxis.inc"

float ConvertDistanceToIVP(float d) { return float(d*inch); }
void suspension(IVP_Template_Car_System &ivpVehicleData,int wheelIndex,const PADIVPAxle &a,float m_bodyMass) {
    const int i=0;
    struct Wheel { float frictionScale,springAdditionalLength; };
    struct Suspension { float springConstant,springDamping,springDampingCompression,maxBodyForce; };
    struct Axle { Wheel wheels; Suspension suspension; };
    struct { Axle axles[1]; } m_vehicleData{{{{a.friction,a.travel},{a.spring,a.damping,a.compression,0}}}};
#include "Private/CarSprings.inc"
    const auto &p=(wheelIndex%2==0)?a.left:a.right;
    ivpVehicleData.wheel_pos_Bos[wheelIndex].set(p.x*inch,-p.z*inch,p.y*inch);
    ivpVehicleData.wheel_radius[wheelIndex]=a.radius*inch;
}
bool validAxle(const PADIVPAxle &a) {
    return valid(a.left) && valid(a.right) && a.left.x<a.right.x &&
        a.radius>0 && a.radius<10000 && a.travel>0 && a.travel<10000 &&
        a.spring>0 && a.damping>=0 && a.compression>=0 && a.stabilizer>=0 &&
        a.friction>=0 && a.driveShare>=0 && a.driveShare<=1 &&
        std::isfinite(a.spring+a.damping+a.compression+a.stabilizer+a.friction);
}
struct CarRay final : IVP_Ray_Solver_Min {
    IVP_Real_Object *body;
    Filter &filter;
    CarRay(IVP_Ray_Solver_Template *ray,IVP_Real_Object *obj,Filter &f)
        :IVP_Ray_Solver_Min(ray),body(obj),filter(f) {}
    void add_hit_object(IVP_Real_Object *obj,const IVP_Compact_Ledge *ledge,
                        const IVP_Compact_Triangle *triangle,IVP_DOUBLE dist,IVP_U_Point *normal) override {
        if(obj==body || obj->get_controller_phantom() ||
           !filter.check_objects_for_collision_detection(body,obj)) return;
        IVP_Ray_Solver_Min::add_hit_object(obj,ledge,triangle,dist,normal);
    }
};

struct RayCar final : IVP_Controller_Raycast_Car {
    PADIVPScene *scene;
    PADIVPVehicle setup;
    struct Engine {
        float horsepower,gearRatio[5],axleRatio,maxRPM,shiftUpRPM,shiftDownRPM;
        int gearCount;
        bool isAutoTransmission;
        float maxSpeed,maxRevSpeed,boostMaxSpeed,autobrakeSpeedGain,autobrakeSpeedFactor;
    };
    struct { Engine engine; } m_vehicleData;
    struct { int gear; float engineRPM,speed; int wheelsInContact; } m_currentState{};
    const int m_wheelCount=4;
    RayCar *m_pCarSystem=this;
    void CalcEngineTransmission(float throttle);
    bool grounded[4]{};
    float accelerator=0,steer=0,brake=0;
    bool handbrake=false;
    RayCar(PADIVPScene *s,const IVP_Template_Car_System &car,const PADIVPVehicle &cfg)
        :IVP_Controller_Raycast_Car(s->env,&car),scene(s),setup(cfg) {
        m_vehicleData.engine={cfg.horsepower,{cfg.gearRatio,cfg.secondGear,cfg.thirdGear,cfg.fourthGear,cfg.fifthGear},
                              cfg.axleRatio,cfg.maxRPM,cfg.shiftUpRPM,cfg.shiftDownRPM,
                              cfg.fifthGear>0?5:(cfg.secondGear>0?4:1),true,
                              float(cfg.maxMPH*.44704/inch),float(cfg.reverseMPH*.44704/inch),
                              float(cfg.boostMaxMPH*.44704/inch),cfg.autobrakeSpeedGain,cfg.autobrakeSpeedFactor};
    }
    void update_wheel_positions() override {} // No graphical rigid bodies. Read the measured suspension below.
    void do_raycasts(IVP_Event_Sim *event,int count,IVP_Ray_Solver_Template *rays,
                     IVP_Ray_Hit *hits,IVP_FLOAT *friction) override {
        for(int i=0;i<count;++i) {
            CarRay solver(&rays[i],car_body,scene->filter);
            solver.check_ray_against_all_objects_in_sim(event->environment);
            auto *hit=solver.get_ray_hit();
            grounded[i]=(hit!=nullptr);
            hits[i]=hit?*hit:IVP_Ray_Hit{};
            friction[i]=0;
            if(!hit) continue;
            // physics_controller_raycast_vehicle.cpp:102 samples the body's
            // default material. Triangle overrides are for solid contacts.
            auto *material=hit->hit_real_object->l_default_material;
            const auto &axle=i<2?setup.front:setup.rear;
            friction[i]=material->get_friction_factor()*axle.friction;
        }
    }
    float driveForce(float throttle) {
        const float m_wheelRadius=std::max(setup.front.radius,setup.rear.radius)*inch;

#include "Private/CarDrive.inc"
        return wheel_force_by_throttle;
    }
    static constexpr bool IsPC() { return true; }
    void govern(float &throttle,float &brake_val,bool torqueBoost) {
        using std::max;
        using std::fabs;
#include "Private/CarGovernor.inc"
    }
    void applyInput() {
        float mph=std::fabs(get_body_speed(IVP_INDEX_Z)) / .44704f;
        float steeringLimit=setup.maxSteerDegrees;
        if(setup.fastMPH>setup.slowMPH) {
            float mix=std::max(0.f,std::min(1.f,(mph-setup.slowMPH)/(setup.fastMPH-setup.slowMPH)));
            steeringLimit+=mix*(setup.fastSteer-steeringLimit);
        }
        do_steering(steer*steeringLimit*degree);
        float throttle=brake>0?0:accelerator;
        float brakeValue=brake;
        CalcEngineTransmission(throttle);
        float speed=get_body_speed(IVP_INDEX_Z);
        m_currentState.speed=float(speed/inch);
        m_currentState.wheelsInContact=int(grounded[0])+int(grounded[1])+int(grounded[2])+int(grounded[3]);
        if(setup.maxMPH>0) govern(throttle,brakeValue,false);
        float requested=driveForce(throttle);
        auto *core=car_body->get_core();
        float mass=core->get_mass();
        float g=scene->env->get_gravity()->real_length();
        float stopping=std::min(std::fabs(speed)*mass/scene->env->get_delta_PSI_time(),
                                brakeValue*g*(mass+setup.totalWheelMass));
        float total=setup.front.driveShare+setup.rear.driveShare;
        for(int i=0;i<4;++i) {
            auto id=IVP_POS_WHEEL(i);
            auto &axle=i<2?setup.front:setup.rear;
            float braking=setup.frontBrake+setup.rearBrake;
            float share=braking>0?(i<2?setup.frontBrake:setup.rearBrake)/braking:.5f;
            float f=requested*.5f*axle.driveShare/total-std::copysign(stopping*.5f*share,speed);
            fix_wheel(id,(handbrake || (brakeValue>0 && std::fabs(speed)<.5f))?IVP_TRUE:IVP_FALSE);
            float torque=f*axle.radius*inch;
            if(torque!=get_wheel(id)->torque) change_wheel_torque(id,torque);
        }
    }
    void read(PADIVPWheel *out) {
        for(int i=0;i<4;++i) {
            const auto &axle=i<2?setup.front:setup.rear;
            auto *w=get_wheel(IVP_POS_WHEEL(i));
            float offset=grounded[i]?float(w->raycast_dist/inch)-axle.radius:axle.travel;
            auto &v=out[i];v.center=i%2==0?axle.left:axle.right;v.center.z-=offset;
            v.rotation=w->angle_wheel/degree;v.steer=i<2?-steering_angle/degree:0;
            v.angularSpeed=w->wheel_angular_velocity/degree;
            v.compression=axle.travel-offset;v.normalForce=w->pressure;v.grounded=grounded[i];
        }
    }
};
using CVehicleController = RayCar;
#include "Private/CarGearbox.inc"
} // namespace

int PADIVPAttachJoint(PADIVPScene *s,int a,int b,const PADIVPJoint *p) {
    if(!s || !p || a==b || a<1 || b<1 || !valid(p->parentAnchor) || !valid(p->childAnchor) ||
       !rotationOK(p->parentRotation) || !rotationOK(p->childRotation)) return 0;
    int dof=0;
    for(auto limit:{p->x,p->y,p->z}) {
        if(!(limit.minRotation>=-180 && limit.maxRotation<=180 && limit.minRotation<=limit.maxRotation &&
             limit.torque>=0) || !std::isfinite(limit.torque+limit.angularVelocity)) return 0;
        dof+=(limit.maxRotation>limit.minRotation);
    }
    if(!dof) return 0;
    std::lock_guard<std::mutex> lock(gate());
    auto *parent=s->lookup(a),*child=s->lookup(b);
    if(s->live || !parent || !child || (!isMovable(parent) && !isMovable(child))) return 0;
    // RagdollCreateObjects / RagdollActivate use one local constraint
    // system so each Havana iteration sweeps through the entire skeleton.
    Joint *group=s->ragdollGroup;
    std::unique_ptr<Joint> first;
    if(!group) { first.reset(new Joint(s->env)); group=first.get(); }
    if(group->items.size()>=31 || !CPhysicsConstraint().attach(*group,parent->object,child->object,*p)) return 0;
    if(first) {
        s->ragdollGroup=group;
        s->joints.push_back(std::move(first));
    }
    if(p->studioRagdoll) {
        parent->studioBone=child->studioBone=true;
        s->studio.push_back({parent,child,p->childAnchor});
    }
    if(p->disableCollision) s->filter.excluded.insert(ordered(a,b));
    return 1;
}
int PADIVPAttachVehicle(PADIVPScene *s,int id,const PADIVPVehicle *p) {
    if(!s || id<1 || !p || !validAxle(p->front) || !validAxle(p->rear) ||
       !(p->front.driveShare+p->rear.driveShare>0 && p->horsepower>0 && p->gearRatio>0 &&
         p->axleRatio>0 && p->maxRPM>0 && p->maxSteerDegrees>=0 && p->maxSteerDegrees<90) ||
       !std::isfinite(p->horsepower*p->gearRatio*p->axleRatio/p->maxRPM) ||
       p->front.left.y<=p->rear.left.y || p->front.right.y<=p->rear.right.y) return 0;
    std::lock_guard<std::mutex> lock(gate());
    if(!(p->autobrakeSpeedGain>=0 && p->autobrakeSpeedFactor>=0 && p->totalWheelMass>=0 && p->boostMaxMPH>=0)
       || !std::isfinite(p->autobrakeSpeedGain+p->autobrakeSpeedFactor+p->totalWheelMass+p->boostMaxMPH)) return 0;
    if(!(p->fifthGear>=0 && p->frontBrake>=0 && p->rearBrake>=0 && p->fastSteer>=0 &&
         p->fastSteer<90 && p->slowMPH>=0 && p->fastMPH>=0 && p->maxMPH>=0 && p->reverseMPH>=0) ||
       !std::isfinite(p->frontBrake+p->rearBrake+p->fastMPH+p->slowMPH+p->maxMPH+p->reverseMPH) ||
       (p->fifthGear>0 && !(p->fourthGear>p->fifthGear && p->secondGear>0))) return 0;
    if(p->secondGear!=0 && !(p->gearRatio>p->secondGear && p->secondGear>p->thirdGear &&
       p->thirdGear>p->fourthGear && p->fourthGear>0 && p->shiftUpRPM<p->maxRPM &&
       p->shiftDownRPM>0 && p->shiftDownRPM<p->shiftUpRPM)) return 0;
    auto *e=s->lookup(id);
    if(s->live || s->cars.count(id) || !isMovable(e) || !(s->env->get_gravity()->k[1]>0)) return 0;
    IVP_Template_Car_System car(4,2);
    car.car_body=e->object;
    float mass=e->object->get_core()->get_mass();
    {
        auto &ivpVehicleData=car;
        struct { struct { float counterTorqueFactor,tiltForceHeight,addGravity; } body; }
            m_vehicleData{{p->counterTorqueFactor,p->tiltForceHeight,p->addGravity}};
        float m_gravityLength=s->env->get_gravity()->real_length(),m_bodyMass=mass;
        if(!std::isfinite(p->counterTorqueFactor) || !std::isfinite(p->tiltForceHeight) ||
           !std::isfinite(p->addGravity*m_gravityLength*mass)) return 0;
#include "Private/CarBody.inc"
    }
    for(int i=0;i<4;++i) {
        auto &axle=i<2?p->front:p->rear;
        suspension(car,i,axle,mass);
        car.stabilizer_constant[i/2]=axle.stabilizer*mass;
        car.wheel_max_rotation_speed[i/2]=p->maxMPH>0
            ? std::max(p->maxMPH,p->boostMaxMPH)*.44704f/(axle.radius*inch)
            : p->maxRPM*(2*IVP_PI/60)/((p->fifthGear>0?p->fifthGear:(p->secondGear>0 ? p->fourthGear : p->gearRatio))*p->axleRatio);
    }
    auto *controller=new RayCar(s,car,*p);
    s->cars[id]=controller;
    return 1;
}
int PADIVPDrive(PADIVPScene *s,int id,float throttle,float steer,float brake,int handbrake) {
    if(!s || !(std::fabs(throttle)<=1 && std::fabs(steer)<=1 && brake>=0 && brake<=1)) return 0;
    std::lock_guard<std::mutex> lock(gate());
    auto it=s->cars.find(id); if(it==s->cars.end()) return 0;
    auto *car=it->second;
    car->accelerator=throttle;car->steer=steer;car->brake=brake;car->handbrake=handbrake!=0;
    return 1;
}
int PADIVPReadEngine(PADIVPScene *s,int id,int *gear,float *rpm) {
    if(!s || !gear || !rpm) return 0;
    std::lock_guard<std::mutex> lock(gate());
    auto it=s->cars.find(id); if(it==s->cars.end()) return 0;
    *gear=it->second->m_currentState.gear+1;
    *rpm=it->second->m_currentState.engineRPM;
    return std::isfinite(*rpm);
}
int PADIVPReadWheels(PADIVPScene *s,int id,PADIVPWheel *out,int count) {
    if(!s || !out || count<4) return 0;
    std::lock_guard<std::mutex> lock(gate());
    auto it=s->cars.find(id); if(it==s->cars.end()) return 0;
    it->second->read(out);
    return 1;
}
