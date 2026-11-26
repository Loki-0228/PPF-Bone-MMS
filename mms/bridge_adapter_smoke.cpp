#include "bridge_adapter.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

int main(){
    MmsPhysicsBodyV1 bodies[2]{};
    MmsPhysicsStateV1 states[2]{};
    for(int i=0;i<2;++i){
        bodies[i].id=static_cast<uint64_t>(i+1);bodies[i].shape=MMS_PHYSICS_SHAPE_BOX;
        bodies[i].motion=MMS_PHYSICS_MOTION_DYNAMIC;bodies[i].size[0]=bodies[i].size[1]=bodies[i].size[2]=.5f;
        bodies[i].mass=1.f;bodies[i].margin=0.f;
        states[i].id=bodies[i].id;
        states[i].world[0]=states[i].world[5]=states[i].world[10]=states[i].world[15]=1.f;
        states[i].world[13]=i==0?0.f:2.f;
    }
    MmsPhysicsSceneV1 scene{};scene.h={sizeof(scene),1,0};scene.bodyCount=2;scene.bodies=bodies;scene.initialStates=states;
    std::string error;
    auto* world=ppf::mms::BridgeWorld::Create(scene,nullptr,error);
    if(!world){std::fprintf(stderr,"create: %s\n",error.c_str());return 1;}
    MmsPhysicsStepV1 step{};step.h={sizeof(step),1,0};step.stateCount=2;step.seconds=1.f/60.f;
    MmsPhysicsStateV1 in[2]{},out[2]{};
    for(int i=0;i<2;++i){in[i].id=states[i].id;std::memcpy(in[i].world,states[i].world,sizeof(in[i].world));}
    step.input=in;step.output=out;
    for(int f=0;f<30;++f){if(world->Step(step)!=MMS_OK){std::fprintf(stderr,"step %d failed\n",f);delete world;return 1;}}
    for(int i=0;i<2;++i){
        if(!std::isfinite(out[i].world[12])||!std::isfinite(out[i].world[13])){std::fprintf(stderr,"nonfinite body %d\n",i);delete world;return 1;}
        std::printf("body %d y=%.6f\n",i,out[i].world[13]);
    }
    if(out[0].world[13]>=0.f){std::fprintf(stderr,"body0 did not fall\n");delete world;return 1;}
    delete world;
    std::puts("PASS bridge adapter two-box create/step/readback");
    return 0;
}
