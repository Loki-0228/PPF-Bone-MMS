#include "bridge_adapter.hpp"
#include "ppf_mms_bridge.h"

#include <array>
#include <btBulletCollisionCommon.h>
#include <BulletCollision/CollisionShapes/btShapeHull.h>
#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <vector>

namespace ppf::mms {
namespace {
constexpr std::array<std::array<uint32_t,3>,12> kTriangles{{
    {{0,2,1}},{{0,3,2}},{{4,5,6}},{{4,6,7}},{{0,1,5}},{{0,5,4}},
    {{1,2,6}},{{1,6,5}},{{2,3,7}},{{2,7,6}},{{3,0,4}},{{3,4,7}}
}};

bool Finite3(const float* v){return std::isfinite(v[0])&&std::isfinite(v[1])&&std::isfinite(v[2]);}
bool Finite16(const float* m){for(int i=0;i<16;++i)if(!std::isfinite(m[i]))return false;return true;}

void BoxVertices(float hx,float hy,float hz,const float* world,std::array<float,24>& out){
    const float local[8][3]={{-hx,-hy,-hz},{hx,-hy,-hz},{hx,hy,-hz},{-hx,hy,-hz},
                             {-hx,-hy,hz},{hx,-hy,hz},{hx,hy,hz},{-hx,hy,hz}};
    for(int i=0;i<8;++i){
        const float x=local[i][0],y=local[i][1],z=local[i][2];
        out[3*i+0]=world[0]*x+world[4]*y+world[8]*z+world[12];
        out[3*i+1]=world[1]*x+world[5]*y+world[9]*z+world[13];
        out[3*i+2]=world[2]*x+world[6]*y+world[10]*z+world[14];
    }
}

void QuaternionFromMatrix(const float* m,double* out){
    const double m00=m[0],m01=m[4],m02=m[8],m10=m[1],m11=m[5],m12=m[9],m20=m[2],m21=m[6],m22=m[10];
    const double trace=m00+m11+m22;
    double x,y,z,w;
    if(trace>0.0){
        const double s=std::sqrt(trace+1.0)*2.0;
        w=0.25*s;x=(m21-m12)/s;y=(m02-m20)/s;z=(m10-m01)/s;
    }else if(m00>m11&&m00>m22){
        const double s=std::sqrt(1.0+m00-m11-m22)*2.0;
        w=(m21-m12)/s;x=0.25*s;y=(m01+m10)/s;z=(m02+m20)/s;
    }else if(m11>m22){
        const double s=std::sqrt(1.0+m11-m00-m22)*2.0;
        w=(m02-m20)/s;x=(m01+m10)/s;y=0.25*s;z=(m12+m21)/s;
    }else{
        const double s=std::sqrt(1.0+m22-m00-m11)*2.0;
        w=(m10-m01)/s;x=(m02+m20)/s;y=(m12+m21)/s;z=0.25*s;
    }
    const double length=std::sqrt(x*x+y*y+z*z+w*w);
    if(!(length>1e-12)||!std::isfinite(length)){out[0]=0.0;out[1]=0.0;out[2]=0.0;out[3]=1.0;return;}
    out[0]=x/length;out[1]=y/length;out[2]=z/length;out[3]=w/length;
}

void MatrixFromPose(const float* p,const float* q,float* out){
    const float x=q[0],y=q[1],z=q[2],w=q[3];
    out[0]=1-2*(y*y+z*z);out[1]=2*(x*y+z*w);out[2]=2*(x*z-y*w);out[3]=0;
    out[4]=2*(x*y-z*w);out[5]=1-2*(x*x+z*z);out[6]=2*(y*z+x*w);out[7]=0;
    out[8]=2*(x*z+y*w);out[9]=2*(y*z-x*w);out[10]=1-2*(x*x+y*y);out[11]=0;
    out[12]=p[0];out[13]=p[1];out[14]=p[2];out[15]=1;
}
} // namespace

struct BridgeWorld::Impl {
    PpfMmsBridge* bridge=nullptr;
    uint32_t body_count=0;
    std::vector<std::vector<float>> vertices;
    std::vector<std::vector<uint32_t>> indices;
    std::vector<PpfMmsBodyDescV2> bodies;
    std::vector<PpfMmsCollisionPairV1> pairs;
    std::vector<PpfMmsJointSpring6DofV1> joints;
    std::vector<uint32_t> kinematic_bodies;
    std::vector<PpfMmsRootKeyV1> root_keys;
    std::vector<PpfMmsRootBodyV1> root_bodies;
};

BridgeWorld* BridgeWorld::Create(const MmsPhysicsSceneV1& scene,const MmsPhysicsSceneV1_1* mesh,std::string& error){
    if(scene.bodyCount==0||scene.bodyCount>4096){error="body count";return nullptr;}
    if(!scene.bodies||!scene.initialStates){error="missing bodies/states";return nullptr;}
    auto* w=new(std::nothrow) BridgeWorld; if(!w)return nullptr;
    w->impl_=new(std::nothrow) Impl; if(!w->impl_){delete w;return nullptr;}
    auto& d=*w->impl_; d.body_count=scene.bodyCount;
    d.vertices.resize(scene.bodyCount);d.indices.resize(scene.bodyCount);d.bodies.resize(scene.bodyCount);
    for(uint32_t i=0;i<scene.bodyCount;++i){
        const auto& body=scene.bodies[i];const auto& st=scene.initialStates[i];
        if(body.motion>MMS_PHYSICS_MOTION_KINEMATIC){error="body motion";delete w;return nullptr;}
        if(!Finite16(st.world)||!std::isfinite(body.mass)||!(body.mass>0)){error="state/mass";delete w;return nullptr;}
        std::vector<float> world_points;
        std::vector<uint32_t> tris;
        const MmsPhysicsBodyHullV1* hull=nullptr;
        if(mesh){for(uint32_t h=0;h<mesh->hullCount;++h)if(mesh->hulls[h].bodyIndex==i){hull=&mesh->hulls[h];break;}}
        if(hull&&hull->pointCount>=4){
            btConvexHullShape shape(reinterpret_cast<const btScalar*>(hull->points),static_cast<int>(hull->pointCount),3*sizeof(float));
            btShapeHull hullMesh(&shape);
            if(!hullMesh.buildHull(0.f)||hullMesh.numVertices()<4||hullMesh.numIndices()<12){error="hull build";delete w;return nullptr;}
            const btVector3* hv=hullMesh.getVertexPointer();
            const unsigned* hi=hullMesh.getIndexPointer();
            world_points.resize(3*hullMesh.numVertices());
            for(int v=0;v<hullMesh.numVertices();++v){
                const btVector3& q=hv[v];
                world_points[3*v+0]=st.world[0]*q.x()+st.world[4]*q.y()+st.world[8]*q.z()+st.world[12];
                world_points[3*v+1]=st.world[1]*q.x()+st.world[5]*q.y()+st.world[9]*q.z()+st.world[13];
                world_points[3*v+2]=st.world[2]*q.x()+st.world[6]*q.y()+st.world[10]*q.z()+st.world[14];
            }
            tris.assign(hi,hi+hullMesh.numIndices());
        }else{
            if(body.shape!=MMS_PHYSICS_SHAPE_BOX){error="only box bodies without hull";delete w;return nullptr;}
            if(!Finite3(body.size)||body.size[0]<=0||body.size[1]<=0||body.size[2]<=0){error="box size";delete w;return nullptr;}
            std::array<float,24> box;BoxVertices(body.size[0],body.size[1],body.size[2],st.world,box);
            world_points.assign(box.begin(),box.end());
            tris.resize(36);for(uint32_t t=0;t<12;++t)for(uint32_t k=0;k<3;++k)tris[3*t+k]=kTriangles[t][k];
        }
        d.vertices[i]=std::move(world_points);d.indices[i]=std::move(tris);
        const uint32_t vertexCount=static_cast<uint32_t>(d.vertices[i].size()/3);
        const uint32_t triangleCount=static_cast<uint32_t>(d.indices[i].size()/3);
        if(vertexCount<4||triangleCount<4){error="hull too small";delete w;return nullptr;}
        for(uint32_t index:d.indices[i])if(index>=vertexCount){error="hull index out of range";delete w;return nullptr;}
        float volume=hull?1.f:8.f*body.size[0]*body.size[1]*body.size[2];
        if(hull){
            float signedVolume=0.f;
            for(uint32_t t=0;t<triangleCount;++t){
                const uint32_t a=d.indices[i][3*t],b=d.indices[i][3*t+1],c=d.indices[i][3*t+2];
                const float* pa=&d.vertices[i][3*a];const float* pb=&d.vertices[i][3*b];const float* pc=&d.vertices[i][3*c];
                signedVolume+=pa[0]*(pb[1]*pc[2]-pb[2]*pc[1])-pa[1]*(pb[0]*pc[2]-pb[2]*pc[0])+pa[2]*(pb[0]*pc[1]-pb[1]*pc[0]);
            }
            volume=std::fabs(signedVolume)/6.f;
            if(!(volume>1e-12f)){error="hull volume";delete w;return nullptr;}
        }
        auto& desc=d.bodies[i];std::memset(&desc,0,sizeof(desc));
        desc.header_size=sizeof(desc);desc.version=1;desc.body_id=i;
        desc.kind=body.motion==MMS_PHYSICS_MOTION_DYNAMIC?0u:(body.motion==MMS_PHYSICS_MOTION_STATIC?1u:2u);
        if(body.motion==MMS_PHYSICS_MOTION_KINEMATIC)d.kinematic_bodies.push_back(i);
        desc.vertex_count=vertexCount;desc.triangle_count=triangleCount;desc.tetrahedron_count=0;
        desc.vertices=d.vertices[i].data();desc.triangles=d.indices[i].data();desc.tetrahedra=nullptr;
        desc.density=body.mass/volume;desc.volume=volume;
    }
    d.joints.resize(scene.jointCount);
    for(uint32_t j=0;j<scene.jointCount;++j){
        const auto& src=scene.joints[j];
        if(src.bodyA>=scene.bodyCount||src.bodyB>=scene.bodyCount||src.bodyA==src.bodyB){error="joint body";delete w;return nullptr;}
        auto& dst=d.joints[j];std::memset(&dst,0,sizeof(dst));
        dst.header_size=sizeof(dst);dst.version=1;dst.body_a=src.bodyA;dst.body_b=src.bodyB;
        const auto kindOf=[&](uint32_t b){const auto m=scene.bodies[b].motion;return m==MMS_PHYSICS_MOTION_STATIC?1u:(m==MMS_PHYSICS_MOTION_KINEMATIC?2u:0u);};
        dst.body_a_kind=kindOf(src.bodyA);dst.body_b_kind=kindOf(src.bodyB);
        dst.flags=1u|4u;
        if(!src.disableLinkedCollision)dst.flags|=2u;
        else d.pairs.push_back({src.bodyA,src.bodyB,0});
        dst.coordinate_model=1;
        std::memcpy(dst.frame_a,src.frameA,sizeof(dst.frame_a));std::memcpy(dst.frame_b,src.frameB,sizeof(dst.frame_b));
        for(int a=0;a<3;++a){
            const float lo=src.linearLower[a],hi=src.linearUpper[a];
            auto& ax=dst.linear[a];ax.lower=lo;ax.upper=hi;
            ax.mode=lo>hi?0u:(lo==hi?2u:1u);
            ax.spring_enabled=src.springEnabled[a]?1u:0u;
            ax.stiffness=src.stiffness[a];ax.damping=src.damping[a];ax.equilibrium=src.equilibrium[a];
            const float alo=src.angularLower[a],ahi=src.angularUpper[a];
            auto& aa=dst.angular[a];aa.lower=alo;aa.upper=ahi;
            aa.mode=alo>ahi?0u:(alo==ahi?2u:1u);
            aa.spring_enabled=src.springEnabled[3+a]?1u:0u;
            aa.stiffness=src.stiffness[3+a];aa.damping=src.damping[3+a];aa.equilibrium=src.equilibrium[3+a];
        }
        dst.limit_weight_linear=200000.f;dst.limit_weight_angular=2000.f;
    }
    PpfMmsSceneDescV2 desc{};desc.header_size=sizeof(desc);desc.version=2;desc.body_count=d.body_count;desc.body_count=d.body_count;
    desc.bodies=d.bodies.data();desc.joint_count=scene.jointCount;desc.joints=d.joints.empty()?nullptr:d.joints.data();desc.gravity[0]=0.f;desc.gravity[1]=-9.81f;desc.gravity[2]=0.f;
    desc.world_scaling=1.f;desc.frame_dt=1.f/60.f;desc.fps=60.0;
    const int32_t status=ppf_mms_create_v2_with_pairs(&desc,d.pairs.empty()?nullptr:d.pairs.data(),static_cast<uint32_t>(d.pairs.size()),&d.bridge);
    if(status!=PPF_MMS_STATUS_OK){error=ppf_mms_last_error()?ppf_mms_last_error():"create failed";delete w;return nullptr;}
    if(!d.kinematic_bodies.empty()){
        d.root_keys.resize(d.kinematic_bodies.size());
        d.root_bodies.resize(d.kinematic_bodies.size());
        for(std::size_t k=0;k<d.kinematic_bodies.size();++k){
            const uint32_t bodyIndex=d.kinematic_bodies[k];
            const auto& st=scene.initialStates[bodyIndex];
            auto& key=d.root_keys[k];std::memset(&key,0,sizeof(key));
            key.time_s=0.0;
            key.center_world_m[0]=st.world[12];key.center_world_m[1]=st.world[13];key.center_world_m[2]=st.world[14];
            QuaternionFromMatrix(st.world,key.rotation_world_wxyz);
            auto& rb=d.root_bodies[k];std::memset(&rb,0,sizeof(rb));
            rb.header_size=sizeof(rb);rb.version=1;rb.body_id=bodyIndex;rb.mode=1;
            rb.key_count=1;rb.keys=&d.root_keys[k];rb.control_count=0;rb.controls=nullptr;
        }
        PpfMmsRootMotionSetV1 set{};set.header_size=sizeof(set);set.version=1;set.body_controls=0;
        set.body_count=static_cast<uint32_t>(d.root_bodies.size());set.bodies=d.root_bodies.data();
        const int32_t rootStatus=ppf_mms_set_root_motion_v1(d.bridge,&set);
        if(rootStatus!=PPF_MMS_STATUS_OK){error=ppf_mms_last_error()?ppf_mms_last_error():"root install failed";delete w;return nullptr;}
    }
    return w;
}

MmsResult BridgeWorld::Step(const MmsPhysicsStepV1& step){
    if(!impl_||!impl_->bridge)return MMS_E_NOT_READY;
    if(step.stateCount!=impl_->body_count||!step.input||!step.output)return MMS_E_ARGUMENT;
    std::vector<PpfMmsBodyInput> in(impl_->body_count);
    std::vector<PpfMmsBodyOutput> out(impl_->body_count);
    for(uint32_t i=0;i<impl_->body_count;++i){
        auto& p=in[i];std::memset(&p,0,sizeof(p));p.index=i;
        if(Finite3(step.input[i].linearVelocity)&&Finite3(step.input[i].angularVelocity)){
            p.flags=PPF_MMS_INPUT_VELOCITY;
            std::memcpy(p.linear_velocity,step.input[i].linearVelocity,sizeof(p.linear_velocity));
            if(Finite3(step.input[i].force)&&(step.input[i].force[0]!=0.f||step.input[i].force[1]!=0.f||step.input[i].force[2]!=0.f)){
                p.flags|=PPF_MMS_INPUT_FORCE;
                std::memcpy(p.force,step.input[i].force,sizeof(p.force));
            }
        }
    }
    std::vector<PpfMmsRootPoseUpdateV1> updates;
    updates.reserve(impl_->kinematic_bodies.size());
    for(uint32_t bodyIndex:impl_->kinematic_bodies){
        const auto& world=step.input[bodyIndex].world;
        if(!Finite16(world))return MMS_E_ARGUMENT;
        PpfMmsRootPoseUpdateV1 update{};std::memset(&update,0,sizeof(update));
        update.header_size=sizeof(update);update.version=1;update.body_id=bodyIndex;
        update.center_world_m[0]=world[12];update.center_world_m[1]=world[13];update.center_world_m[2]=world[14];
        QuaternionFromMatrix(world,update.rotation_world_wxyz);
        updates.push_back(update);
    }
    if(!updates.empty()){
        const int32_t rootStatus=ppf_mms_update_root_motion_v1(impl_->bridge,updates.data(),static_cast<uint32_t>(updates.size()));
        if(rootStatus!=PPF_MMS_STATUS_OK)return MMS_E_FAILED;
    }
    PpfMmsStepInput si{};si.body_count=impl_->body_count;si.inputs=in.data();si.dt=step.seconds>0?step.seconds:1.f/60.f;
    PpfMmsStepOutput so{};so.body_count=impl_->body_count;so.outputs=out.data();
    if(ppf_mms_step(impl_->bridge,&si,&so)!=PPF_MMS_STATUS_OK)return MMS_E_FAILED;
    for(uint32_t i=0;i<impl_->body_count;++i){
        auto& dst=step.output[i];
        std::memcpy(dst.linearVelocity,out[i].linear_velocity,sizeof(dst.linearVelocity));
        std::memcpy(dst.angularVelocity,out[i].angular_velocity,sizeof(dst.angularVelocity));
        MatrixFromPose(out[i].position,out[i].quaternion,dst.world);
        dst.force[0]=dst.force[1]=dst.force[2]=0;dst.torque[0]=dst.torque[1]=dst.torque[2]=0;
    }
    return MMS_OK;
}

BridgeWorld::~BridgeWorld(){
    if(impl_){if(impl_->bridge)ppf_mms_destroy(impl_->bridge);delete impl_;}
}
} // namespace ppf::mms
