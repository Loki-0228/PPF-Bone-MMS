// Real-core harness: loads ppf_mms_bridge.dll, builds an in-memory two-box
// PDRD scene through the v2 C ABI, steps it on the CPU solver, then exercises
// the 6DOF joint setter and the destroy/recreate path.
#define NOMINMAX
#include <windows.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include <algorithm>

#include "ppf_mms_bridge.h"

namespace {

bool Check(bool pass, const char* message) {
    if (pass) return true;
    std::fprintf(stderr, "FAIL: %s\n", message);
    return false;
}

const uint32_t kTriangles[12][3] = {
    {0, 1, 3}, {0, 3, 2}, {4, 6, 7}, {4, 7, 5},
    {0, 4, 5}, {0, 5, 1}, {2, 3, 7}, {2, 7, 6},
    {0, 2, 6}, {0, 6, 4}, {1, 5, 7}, {1, 7, 3},
};

void FillCube(float origin_x, float origin_y, PpfMmsBodyDescV2& body,
              float* vertices, uint32_t* triangles) {
    int v = 0;
    for (int x = 0; x < 2; ++x) {
        for (int y = 0; y < 2; ++y) {
            for (int z = 0; z < 2; ++z) {
                vertices[3 * v + 0] = origin_x + static_cast<float>(x);
                vertices[3 * v + 1] = origin_y + static_cast<float>(y);
                vertices[3 * v + 2] = static_cast<float>(z);
                ++v;
            }
        }
    }
    for (int t = 0; t < 12; ++t) {
        triangles[3 * t + 0] = kTriangles[t][0];
        triangles[3 * t + 1] = kTriangles[t][1];
        triangles[3 * t + 2] = kTriangles[t][2];
    }
    std::memset(&body, 0, sizeof(body));
    body.header_size = sizeof(PpfMmsBodyDescV2);
    body.version = 1;
    body.kind = PPF_MMS_BODY_KIND_DYNAMIC;
    body.vertex_count = 8;
    body.triangle_count = 12;
    body.tetrahedron_count = 0;
    body.vertices = vertices;
    body.triangles = triangles;
    body.tetrahedra = nullptr;
    body.density = 1000.0f;
    body.volume = 1.0f;
}

PpfMmsJointSpring6DofV1 FreeJoint(uint32_t a, uint32_t b) {
    PpfMmsJointSpring6DofV1 joint{};
    joint.header_size = sizeof(PpfMmsJointSpring6DofV1);
    joint.version = 1;
    joint.body_a = a;
    joint.body_b = b;
    joint.body_a_kind = 0;
    joint.body_b_kind = 0;
    joint.flags = 1u | 2u | 4u;
    joint.coordinate_model = 1;
    for (int i = 0; i < 4; ++i) {
        joint.frame_a[5 * i] = 1.0f;
        joint.frame_b[5 * i] = 1.0f;
    }
    for (int axis = 0; axis < 3; ++axis) {
        joint.linear[axis].mode = 0;
        joint.angular[axis].mode = 0;
    }
    joint.limit_weight_linear = 200000.0f;
    joint.limit_weight_angular = 2000.0f;
    return joint;
}

void FillSmallCube(float ox, PpfMmsBodyDescV2& b, float* v, uint32_t* t) {
    int k=0; for(int x=0;x<2;++x)for(int y=0;y<2;++y)for(int z=0;z<2;++z){v[3*k]=ox+0.25f*x;v[3*k+1]=0.25f*y;v[3*k+2]=0.25f*z;++k;}
    for(int i=0;i<12;++i){t[3*i]=kTriangles[i][0];t[3*i+1]=kTriangles[i][1];t[3*i+2]=kTriangles[i][2];}
    std::memset(&b,0,sizeof(b)); b.header_size=sizeof(PpfMmsBodyDescV2); b.version=1; b.vertex_count=8; b.triangle_count=12; b.vertices=v; b.triangles=t; b.density=1000.0f; b.volume=0.015625f;
}
PpfMmsJointSpring6DofV1 SpringJoint(float eq,float damping) {
    PpfMmsJointSpring6DofV1 j{}; j.header_size=sizeof(PpfMmsJointSpring6DofV1); j.version=1; j.body_a=0; j.body_b=1; j.body_a_kind=0; j.body_b_kind=0; j.flags=1u|4u; j.coordinate_model=1;
    for(int i=0;i<4;++i){j.frame_a[5*i]=1.0f;j.frame_b[5*i]=1.0f;} j.frame_b[12]=-0.5f;
    j.linear[0].mode=1; j.linear[0].lower=-0.1f; j.linear[0].upper=0.2f; j.linear[0].spring_enabled=1; j.linear[0].stiffness=50.0f; j.linear[0].damping=damping; j.linear[0].equilibrium=eq;
    for(int a=1;a<3;++a){j.linear[a].mode=2;j.angular[a].mode=2;} j.angular[0].mode=2; j.limit_weight_linear=200000.0f; j.limit_weight_angular=2000.0f; return j;
}

void FillSmallCube(float ox,float oy,PpfMmsBodyDescV2& b,float* v,uint32_t* t){int k=0;for(int x=0;x<2;++x)for(int y=0;y<2;++y)for(int z=0;z<2;++z){v[3*k]=ox+0.25f*x;v[3*k+1]=oy+0.25f*y;v[3*k+2]=0.25f*z;++k;}for(int i=0;i<12;++i){t[3*i]=kTriangles[i][0];t[3*i+1]=kTriangles[i][1];t[3*i+2]=kTriangles[i][2];}std::memset(&b,0,sizeof(b));b.header_size=sizeof(PpfMmsBodyDescV2);b.version=1;b.vertex_count=8;b.triangle_count=12;b.vertices=v;b.triangles=t;b.density=1000.0f;b.volume=0.015625f;}
PpfMmsJointSpring6DofV1 SpringJoint(float eq,float damping,float tA,float tB){PpfMmsJointSpring6DofV1 j{};j.header_size=sizeof(PpfMmsJointSpring6DofV1);j.version=1;j.body_a=0;j.body_b=1;j.body_a_kind=1;j.body_b_kind=0;j.flags=1u|4u;j.coordinate_model=1;for(int i=0;i<4;++i){j.frame_a[5*i]=1.0f;j.frame_b[5*i]=1.0f;}j.frame_a[12]=tA;j.frame_b[12]=tB;j.linear[0].mode=1;j.linear[0].lower=-0.1f;j.linear[0].upper=0.2f;j.linear[0].spring_enabled=1;j.linear[0].stiffness=50.0f;j.linear[0].damping=damping;j.linear[0].equilibrium=eq;for(int a=1;a<3;++a){j.linear[a].mode=0;} for(int a=0;a<3;++a){j.angular[a].mode=0;}j.limit_weight_linear=200000.0f;j.limit_weight_angular=2000.0f;return j;}
bool Solve3(double M[3][3],double b[3],double x[3]){double a[3][4];for(int i=0;i<3;++i){for(int j=0;j<3;++j)a[i][j]=M[i][j];a[i][3]=b[i];}for(int c=0;c<3;++c){int piv=c;for(int r=c+1;r<3;++r)if(std::fabs(a[r][c])>std::fabs(a[piv][c]))piv=r;if(std::fabs(a[piv][c])<1e-12)return false;if(piv!=c)for(int k=0;k<4;++k)std::swap(a[c][k],a[piv][k]);for(int r=c+1;r<3;++r){double f=a[r][c]/a[c][c];for(int k=c;k<4;++k)a[r][k]-=f*a[c][k];}}for(int i=2;i>=0;--i){double s=a[i][3];for(int j=i+1;j<3;++j)s-=a[i][j]*x[j];x[i]=s/a[i][i];}return true;}
bool FitQ(const double* q,int n,double gamma,double wd,double& C,double& amp){double M[3][3]{},b[3]{},x[3]{};for(int i=0;i<n;++i){double t=i/60.0,e=std::exp(-gamma*t),c=std::cos(wd*t),s=std::sin(wd*t);double B[3]={1.0,e*c,e*s};for(int r=0;r<3;++r){for(int k=0;k<3;++k)M[r][k]+=B[r]*B[k];b[r]+=B[r]*q[i];}}if(!Solve3(M,b,x))return false;C=x[0];amp=std::sqrt(x[1]*x[1]+x[2]*x[2]);return true;}
struct QRun{std::vector<double> qx,qy;double b0x=0;bool ok=false;};

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: real_scene_harness <path-to-ppf_mms_bridge.dll>\n");
        return 2;
    }
    wchar_t wide[1024]{};
    MultiByteToWideChar(CP_UTF8, 0, argv[1], -1, wide, 1024);
    HMODULE module = LoadLibraryW(wide);
    if (!module) {
        std::fprintf(stderr, "LoadLibrary failed: %lu\n", GetLastError());
        return 2;
    }
    auto create_v2 = reinterpret_cast<decltype(&ppf_mms_create_v2)>(GetProcAddress(module, "ppf_mms_create_v2"));
    auto create_v2_pairs = reinterpret_cast<decltype(&ppf_mms_create_v2_with_pairs)>(GetProcAddress(module, "ppf_mms_create_v2_with_pairs"));
    auto set_roots = reinterpret_cast<decltype(&ppf_mms_set_root_motion_v1)>(GetProcAddress(module, "ppf_mms_set_root_motion_v1"));
    auto set_joints = reinterpret_cast<decltype(&ppf_mms_set_joints_v1)>(GetProcAddress(module, "ppf_mms_set_joints_v1"));
    auto step = reinterpret_cast<decltype(&ppf_mms_step)>(GetProcAddress(module, "ppf_mms_step"));
    auto destroy = reinterpret_cast<decltype(&ppf_mms_destroy)>(GetProcAddress(module, "ppf_mms_destroy"));
    auto last_error = reinterpret_cast<decltype(&ppf_mms_last_error)>(GetProcAddress(module, "ppf_mms_last_error"));
    bool ok = Check(create_v2 && set_joints && step && destroy && last_error, "resolve the v2 C ABI");
    if (!ok) return 1;

    alignas(8) float vertices[2][24]{};
    alignas(8) uint32_t triangles[2][36]{};
    PpfMmsBodyDescV2 bodies[2]{};
    FillCube(0.0f, 1.0f, bodies[0], vertices[0], triangles[0]);
    FillCube(2.0f, 1.0f, bodies[1], vertices[1], triangles[1]);
    bodies[0].body_id = 0;
    bodies[1].body_id = 1;

    PpfMmsSceneDescV2 scene{};
    scene.header_size = sizeof(PpfMmsSceneDescV2);
    scene.version = 2;
    scene.body_count = 2;
    scene.joint_count = 0;
    scene.bodies = bodies;
    scene.joints = nullptr;
    scene.gravity[0] = 0.0f;
    scene.gravity[1] = -9.81f;
    scene.gravity[2] = 0.0f;
    scene.world_scaling = 1.0f;
    scene.frame_dt = 1.0f / 60.0f;
    scene.fps = 60.0;
    scene.flags = 0;

    PpfMmsBridge* bridge = nullptr;
    ok = Check(create_v2(&scene, &bridge) == PPF_MMS_STATUS_OK && bridge != nullptr, "create_v2 two-box scene");
    if (!ok) {
        std::fprintf(stderr, "create_v2 error: %s\n", last_error());
        return 1;
    }

    PpfMmsBodyInput inputs[2]{};
    for (int i = 0; i < 2; ++i) inputs[i].index = static_cast<uint32_t>(i);
    PpfMmsBodyOutput outputs[2]{};
    PpfMmsStepOutput out{};
    out.body_count = 2;
    out.outputs = outputs;
    constexpr float dt = 1.0f / 60.0f;
    float initial_y[2] = {outputs[0].position[1], outputs[1].position[1]};
    PpfMmsBodyOutput first[2]{};
    for (int frame = 0; ok && frame < 6; ++frame) {
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = Check(step(bridge, &input, &out) == PPF_MMS_STATUS_OK, "real-core step succeeds");
        if (frame == 0) {
            first[0] = outputs[0];
            first[1] = outputs[1];
        }
        ok = ok && Check(out.frame == static_cast<uint32_t>(frame + 1), "real-core frame advances");
        for (int i = 0; ok && i < 2; ++i) {
            ok = Check(std::isfinite(outputs[i].position[0]) && std::isfinite(outputs[i].position[1]) &&
                           std::isfinite(outputs[i].position[2]),
                       "real-core transform is finite");
        }
    }
    if (ok) {
        std::printf("real-core body0 y: %.6f -> %.6f\n", first[0].position[1], outputs[0].position[1]);
        std::printf("real-core body1 y: %.6f -> %.6f\n", first[1].position[1], outputs[1].position[1]);
        ok = Check(outputs[0].position[1] < first[0].position[1] - 1e-6f, "body 0 falls under gravity");
        ok = Check(outputs[1].position[1] < first[1].position[1] - 1e-6f, "body 1 falls under gravity");
    }

    // PDRD pose commands are rejected until the root-prescribed channel lands:
    // a penalty pin inside a PDRD body cannot move more than one ghat.
    if (ok) {
        inputs[0].flags = PPF_MMS_INPUT_POSITION;
        inputs[0].position[0] = 0.0f;
        inputs[0].position[1] = 2.0f;
        inputs[0].position[2] = 0.0f;
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = Check(step(bridge, &input, &out) == PPF_MMS_STATUS_INVALID_ARGUMENT,
                   "PDRD pose command reports the root-prescribed gap");
        std::printf("pose command gap: %s\n", last_error());
        inputs[0].flags = 0;
    }

    // Dynamic velocity command: the body must move along the requested velocity.
    if (ok) {
        inputs[0].flags = PPF_MMS_INPUT_VELOCITY;
        inputs[0].linear_velocity[0] = 1.0f;
        inputs[0].linear_velocity[1] = 0.0f;
        inputs[0].linear_velocity[2] = 0.0f;
        const float before_x = outputs[0].position[0];
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = Check(step(bridge, &input, &out) == PPF_MMS_STATUS_OK, "velocity command step succeeds");
        ok = ok && Check(outputs[0].position[0] > before_x + 1e-4f,
                         "dynamic body moves with the requested velocity");
        inputs[0].flags = 0;
    }

    // External force command: a horizontal force must produce motion and keep
    // the transform finite.
    if (ok) {
        inputs[0].flags = PPF_MMS_INPUT_FORCE;
        inputs[0].force[0] = 2000.0f;
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = Check(step(bridge, &input, &out) == PPF_MMS_STATUS_OK, "force command step succeeds");
        for (int axis = 0; ok && axis < 3; ++axis) {
            ok = Check(std::isfinite(outputs[0].position[axis]), "force step transform is finite");
        }
        inputs[0].flags = 0;
        inputs[0].force[0] = 0.0f;
    }

    // Destroy and recreate: the single-session guard must release on destroy.
    destroy(bridge);
    bridge = nullptr;
    ok = ok && Check(create_v2(&scene, &bridge) == PPF_MMS_STATUS_OK && bridge != nullptr,
                     "create_v2 recreates after destroy");
    if (ok) {
        PpfMmsJointSpring6DofV1 joint = FreeJoint(0, 1);
        ok = Check(set_joints(bridge, &joint, 1) == PPF_MMS_STATUS_OK, "set_joints_v1 accepts the free joint");
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = ok && Check(step(bridge, &input, &out) == PPF_MMS_STATUS_OK, "step after set_joints_v1");
    }
    // A joint-count scene must build and install the in-memory material joint
    // scene before the first advance.
    if (ok) {
        destroy(bridge);
        bridge = nullptr;
        PpfMmsJointSpring6DofV1 joint = FreeJoint(0, 1);
        PpfMmsSceneDescV2 joint_scene = scene;
        joint_scene.joint_count = 1;
        joint_scene.joints = &joint;
        PpfMmsBridge* joint_bridge = nullptr;
        ok = Check(create_v2(&joint_scene, &joint_bridge) == PPF_MMS_STATUS_OK && joint_bridge != nullptr,
                   "create_v2 installs an in-memory 6DOF joint scene");
        if (!ok) {
            std::fprintf(stderr, "joint scene error: %s\n", last_error());
        }
        // Known-hang: the first advance after install still hangs in the native
        // soft-joint freeze even after native-fit/preflight binding. The step is
        // opt-in so the install-only path stays a regression.
        if (joint_bridge) {
            PpfMmsStepInput input{};
            input.body_count = 2;
            input.inputs = inputs;
            input.dt = dt;
            ok = ok && Check(step(joint_bridge, &input, &out) == PPF_MMS_STATUS_OK,
                             "first step after in-memory joint install");
            destroy(joint_bridge);
        }
    }

    destroy(bridge);
    if (ok && create_v2_pairs && set_roots) {
        auto run = [&](float body1_y,float body1_x,float tA,float tB,float eq,float damping,bool static0,int frames)->QRun{
            QRun out; alignas(8) float v0[24]{},v1[24]{}; alignas(8) uint32_t t0[36]{},t1[36]{};
            PpfMmsBodyDescV2 ab[2]{}; FillSmallCube(0.0f,0.0f,ab[0],v0,t0); FillSmallCube(body1_x,body1_y,ab[1],v1,t1);
            ab[0].body_id=0;ab[1].body_id=1; ab[0].kind=static0?PPF_MMS_BODY_KIND_STATIC:PPF_MMS_BODY_KIND_DYNAMIC;
            PpfMmsSceneDescV2 as=scene;as.gravity[0]=as.gravity[1]=as.gravity[2]=0.0f;as.bodies=ab;as.body_count=2;
            PpfMmsJointSpring6DofV1 j=SpringJoint(eq,damping,tA,tB);j.body_a_kind=static0?1:0;as.joint_count=1;as.joints=&j;
            PpfMmsCollisionPairV1 pair{0,1,0};PpfMmsBridge* br=nullptr;
            if(create_v2_pairs(&as,&pair,1,&br)!=PPF_MMS_STATUS_OK)return out;
            if(!static0){PpfMmsRootKeyV1 keys[2]{};for(int k=0;k<2;++k){keys[k].time_s=(double)k;keys[k].center_world_m[0]=0.125;keys[k].center_world_m[1]=0.125;keys[k].center_world_m[2]=0.125;keys[k].rotation_world_wxyz[0]=1.0;}PpfMmsRootBodyV1 rb{};rb.header_size=sizeof(PpfMmsRootBodyV1);rb.version=1;rb.body_id=0;rb.mode=1;rb.key_count=2;rb.keys=keys;PpfMmsRootMotionSetV1 rs{};rs.header_size=sizeof(PpfMmsRootMotionSetV1);rs.version=1;rs.body_count=1;rs.bodies=&rb;if(set_roots(br,&rs)!=PPF_MMS_STATUS_OK){destroy(br);return out;}}
            PpfMmsBodyOutput ao[2]{};PpfMmsStepOutput st{};st.body_count=2;st.outputs=ao;
            for(int f=0;f<frames;++f){PpfMmsStepInput in{};in.body_count=2;in.inputs=inputs;in.dt=dt;if(step(br,&in,&st)!=PPF_MMS_STATUS_OK){destroy(br);return out;}out.qx.push_back((ao[1].position[0]+tB)-(ao[0].position[0]+tA));out.qy.push_back(ao[1].position[1]-ao[0].position[1]);}
            out.b0x=ao[0].position[0];out.ok=true;destroy(br);return out;
        };
        QRun t1=run(0.125f,0.25f,0.125f,-0.125f,0.05f,2.0f,false,120);
        double Ct1=0,At1=0;bool ft1=t1.ok&&FitQ(t1.qx.data(),120,0.06399,1.7857,Ct1,At1);
        std::printf("T1 q0=%.6f fitC=%.6f amp=%.6f\n",t1.qx.empty()?0:t1.qx[0],Ct1,At1);
        ok=Check(ft1&&std::fabs(Ct1-0.05)<=0.005,"T1 fitted center within 5 mm");
        QRun t3d=run(0.125f,0.25f,0.125f,-0.125f,0.05f,2.0f,false,120);
        QRun t3u=run(0.125f,0.25f,0.125f,-0.125f,0.05f,0.0f,false,120);
        double Cd=0,Ad=0,Cu=0,Au=0;bool f3=t3d.ok&&t3u.ok&&FitQ(t3d.qx.data(),120,0.06399,1.7857,Cd,Ad)&&FitQ(t3u.qx.data(),120,0.0,1.78885,Cu,Au);
        double Ed=Ad*std::exp(-0.06399*2.0),Eu=Au;double R=Eu>0?Ed/Eu:0;
        std::printf("T3 Cd=%.6f Ed=%.6f Eu=%.6f ratio=%.6f\n",Cd,Ed,Eu,R);
        ok=Check(f3&&std::fabs(Cd-0.05)<=0.005&&R>=0.85&&R<=0.95,"T3 damped/undamped envelope ratio");
        QRun t2=run(0.30f,0.25f,0.10f,-0.10f,0.05f,2.0f,false,120);
        std::printf("T2 qx=%.6f qy=%.6f\n",t2.qx.empty()?0:t2.qx.back(),t2.qy.empty()?0:t2.qy.back());
        ok=Check(t2.ok&&std::fabs(t2.qx.back()-0.05)<=0.005&&std::fabs(t2.qy.back()-0.30)<=0.005,"T2 axis independence");
        QRun t4=run(0.125f,0.25f,-0.025f,0.025f,0.05f,2.0f,false,120);
        double pen=0;for(size_t i=t4.qx.size()>30?t4.qx.size()-30:0;i<t4.qx.size();++i)pen=std::max(pen,std::max(0.0,t4.qx[i]-0.2));
        std::printf("T4 penetration=%.6f\n",pen);
        ok=Check(t4.ok&&pen<=0.002,"T4 limit penetration <= 2 mm");
        QRun t6=run(0.125f,0.25f,0.10f,-0.10f,0.05f,2.0f,true,120);
        std::printf("T6 b0x=%.6f qx=%.6f\n",t6.b0x,t6.qx.empty()?0:t6.qx.back());
        ok=Check(t6.ok&&std::fabs(t6.b0x-0.125)<=1e-6&&std::fabs(t6.qx.back()-0.05)<=0.005,"T6 static endpoint");
    }


    FreeLibrary(module);
    if (!ok) return 1;
    std::puts("PASS ppf-mms-bridge real solver core: two-box PDRD, gravity steps, 6DOF setter, recreate");
    return 0;
}
