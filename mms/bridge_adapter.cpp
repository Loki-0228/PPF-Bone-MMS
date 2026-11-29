#include "bridge_adapter.hpp"
#include "rigid_world.hpp"
#include "ppf_mms_bridge.h"

#include <algorithm>
#include <array>
#include <btBulletCollisionCommon.h>
#include <BulletCollision/CollisionShapes/btShapeHull.h>
#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkPairDetector.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkEpaPenetrationDepthSolver.h>
#include <BulletCollision/NarrowPhaseCollision/btPointCollector.h>
#include <BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <mutex>
#include <vector>
#include <windows.h>

namespace ppf::mms {
namespace {

struct BridgeApi {
    using CreateV2WithPairsFn = int32_t (*)(const PpfMmsSceneDescV2*, const PpfMmsCollisionPairV1*, uint32_t, PpfMmsBridge**);
    using SetRootMotionV1Fn = int32_t (*)(PpfMmsBridge*, const PpfMmsRootMotionSetV1*);
    using UpdateRootMotionV1Fn = int32_t (*)(PpfMmsBridge*, const PpfMmsRootPoseUpdateV1*, uint32_t);
    using StepFn = int32_t (*)(PpfMmsBridge*, const PpfMmsStepInput*, PpfMmsStepOutput*);
    using DestroyFn = void (*)(PpfMmsBridge*);
    using LastErrorFn = const char* (*)();

    HMODULE module = nullptr;
    CreateV2WithPairsFn create_v2_with_pairs = nullptr;
    SetRootMotionV1Fn set_root_motion_v1 = nullptr;
    UpdateRootMotionV1Fn update_root_motion_v1 = nullptr;
    StepFn step = nullptr;
    DestroyFn destroy = nullptr;
    LastErrorFn last_error = nullptr;
};

std::wstring PluginDirectory() {
    HMODULE self = nullptr;
    if (!GetModuleHandleExW(
            GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            reinterpret_cast<LPCWSTR>(&PluginDirectory), &self) || !self) {
        return {};
    }
    wchar_t path[MAX_PATH * 4]{};
    const DWORD len = GetModuleFileNameW(self, path, static_cast<DWORD>(std::size(path)));
    if (len == 0 || len >= std::size(path)) return {};
    std::wstring dir(path, len);
    const std::size_t slash = dir.find_last_of(L"\\/");
    return slash == std::wstring::npos ? std::wstring{} : dir.substr(0, slash);
}

bool FileExistsW(const std::wstring& path) noexcept {
    const DWORD attrs = GetFileAttributesW(path.c_str());
    return attrs != INVALID_FILE_ATTRIBUTES && (attrs & FILE_ATTRIBUTE_DIRECTORY) == 0;
}

struct BridgeApiRegistry {
    std::mutex mu;
    BridgeApi cpu{};
    BridgeApi cuda{};
};

BridgeApiRegistry& ApiRegistry() {
    static BridgeApiRegistry reg;
    return reg;
}

const BridgeApi* LoadBridgeApi(bool useCuda, std::string& error) {
    auto& reg = ApiRegistry();
    std::lock_guard<std::mutex> lock(reg.mu);
    BridgeApi& slot = useCuda ? reg.cuda : reg.cpu;
    if (slot.module) return &slot;

    const wchar_t* dllName = useCuda ? L"ppf_mms_bridge_cuda.dll" : L"ppf_mms_bridge.dll";
    const std::wstring dir = PluginDirectory();
    HMODULE mod = nullptr;
    if (!dir.empty()) {
        const std::wstring fullPath = dir + L"\\" + dllName;
        mod = LoadLibraryExW(fullPath.c_str(), nullptr,
                             LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_DEFAULT_DIRS);
    }
    if (!mod) {
        mod = LoadLibraryW(dllName);
    }
    if (!mod) {
        const DWORD code = GetLastError();
        char buf[160];
        std::snprintf(buf, sizeof(buf), "failed to load %s (win32 error %lu)",
                      useCuda ? "ppf_mms_bridge_cuda.dll" : "ppf_mms_bridge.dll",
                      static_cast<unsigned long>(code));
        error = buf;
        return nullptr;
    }

    auto resolve = [&](const char* name) -> FARPROC {
        FARPROC p = GetProcAddress(mod, name);
        if (!p) error = std::string("missing bridge export: ") + name;
        return p;
    };
    slot.create_v2_with_pairs = reinterpret_cast<BridgeApi::CreateV2WithPairsFn>(resolve("ppf_mms_create_v2_with_pairs"));
    slot.set_root_motion_v1 = reinterpret_cast<BridgeApi::SetRootMotionV1Fn>(resolve("ppf_mms_set_root_motion_v1"));
    slot.update_root_motion_v1 = reinterpret_cast<BridgeApi::UpdateRootMotionV1Fn>(resolve("ppf_mms_update_root_motion_v1"));
    slot.step = reinterpret_cast<BridgeApi::StepFn>(resolve("ppf_mms_step"));
    slot.destroy = reinterpret_cast<BridgeApi::DestroyFn>(resolve("ppf_mms_destroy"));
    slot.last_error = reinterpret_cast<BridgeApi::LastErrorFn>(resolve("ppf_mms_last_error"));
    if (!slot.create_v2_with_pairs || !slot.set_root_motion_v1 || !slot.update_root_motion_v1 ||
        !slot.step || !slot.destroy || !slot.last_error) {
        FreeLibrary(mod);
        slot = {};
        return nullptr;
    }
    slot.module = mod;
    return &slot;
}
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
    // The bridge's quaternion fields are (w, x, y, z): identity is 1,0,0,0.
    if(!(length>1e-12)||!std::isfinite(length)){out[0]=1.0;out[1]=0.0;out[2]=0.0;out[3]=0.0;return;}
    out[0]=w/length;out[1]=x/length;out[2]=y/length;out[3]=z/length;
}

// Body-local sample points for an analytic primitive. btShapeHull turns them
// into a convex mesh, so spheres and capsules reach the bridge without a
// hand-written triangulation.
void PrimitivePoints(uint32_t shape,const float* size,std::vector<float>& out){
    constexpr int kLat=12,kLon=24;
    if(shape==MMS_PHYSICS_SHAPE_SPHERE){
        const float radius=size[0];
        for(int lat=0;lat<=kLat;++lat){
            const float theta=float(lat)*3.14159265358979323846f/float(kLat);
            const float y=std::cos(theta)*radius,ring=std::sin(theta)*radius;
            for(int lon=0;lon<kLon;++lon){
                const float phi=float(lon)*6.28318530717958647692f/float(kLon);
                out.push_back(std::cos(phi)*ring);out.push_back(y);out.push_back(std::sin(phi)*ring);
            }
        }
        return;
    }
    if(shape==MMS_PHYSICS_SHAPE_CAPSULE_Y){
        const float radius=size[0],half=std::max(0.f,size[1]*.5f);
        for(int lat=0;lat<=kLat/2;++lat){
            const float theta=float(lat)*1.57079632679489661923f/float(kLat/2);
            const float y=std::cos(theta)*radius,ring=std::sin(theta)*radius;
            for(int lon=0;lon<kLon;++lon){
                const float phi=float(lon)*6.28318530717958647692f/float(kLon);
                out.push_back(std::cos(phi)*ring);out.push_back(y+half);out.push_back(std::sin(phi)*ring);
            }
        }
        for(int lat=0;lat<=kLat/2;++lat){
            const float theta=float(lat)*1.57079632679489661923f/float(kLat/2);
            const float y=std::cos(theta)*radius,ring=std::sin(theta)*radius;
            for(int lon=0;lon<kLon;++lon){
                const float phi=float(lon)*6.28318530717958647692f/float(kLon);
                out.push_back(std::cos(phi)*ring);out.push_back(-y-half);out.push_back(std::sin(phi)*ring);
            }
        }
    }
}

void MatrixFromPose(const float* p,const float* q,float* out){
    // (w, x, y, z), matching the bridge's quaternion layout.
    const float w=q[0],x=q[1],y=q[2],z=q[3];
    out[0]=1-2*(y*y+z*z);out[1]=2*(x*y+z*w);out[2]=2*(x*z-y*w);out[3]=0;
    out[4]=2*(x*y-z*w);out[5]=1-2*(x*x+z*z);out[6]=2*(y*z+x*w);out[7]=0;
    out[8]=2*(x*z+y*w);out[9]=2*(y*z-x*w);out[10]=1-2*(x*x+y*y);out[11]=0;
    out[12]=p[0];out[13]=p[1];out[14]=p[2];out[15]=1;
}
} // namespace

struct BridgeWorld::Impl {
    const BridgeApi* api = nullptr;
    PpfMmsBridge* bridge=nullptr;
    uint32_t body_count=0;
    std::vector<std::vector<float>> vertices;
    std::vector<std::vector<uint32_t>> indices;
    std::vector<PpfMmsBodyDescV2> bodies;
    std::vector<PpfMmsCollisionPairV1> pairs;
    std::vector<PpfMmsJointSpring6DofV1> joints;
    // The bridge takes world-space vertices, so the solver's rest vectors already
    // carry the initial orientation. A root pose is therefore a rigid delta from
    // the initial frame: centre = delta * centroid_world, rotation = delta R.
    struct KinematicRef {
        uint32_t body=0;
        float initial[16]{};         // M0, column-major
        float inverse_initial[16]{}; // M0^-1, column-major
        double centroid_world[3]{};
    };
    // The bridge reports each body's centroid, not its authored origin, so the
    // local centroid offset is needed to rebuild the host transform on readback.
    std::vector<std::array<float,3>> centroid_local;
    // Rest vertices include this transform. A fitted world-space delta acts on
    // its axes to recover the host orientation.
    std::vector<std::array<float,16>> initial_world;
    // The authored origin of each body at creation or after the previous step.
    std::vector<std::array<float,3>> previous_position;
    // The velocity reported to the host last step. The host echoes it straight
    // back, and forwarding that echo as an override pins the body at a constant
    // speed — the solver never integrates gravity on top of it, measured as a
    // steady 0.163 m/s instead of free fall. So the override is only sent when
    // the host actually changed the value.
    std::vector<std::array<float,3>> previous_velocity;
    std::vector<uint32_t> motions;
    std::vector<KinematicRef> kinematic;
    std::vector<PpfMmsRootKeyV1> root_keys;
    std::vector<PpfMmsRootBodyV1> root_bodies;
    // The host pose each root received on the previous step, so the substep
    // split can carry the root along instead of snapping it at step start.
    // The centroid pose each root held on the previous host step, in the same
    // form the per-step update carries, so a substep split can interpolate
    // between them instead of snapping the root a whole step ahead.
    std::vector<PpfMmsRootPoseUpdateV1> root_previous;
    std::vector<PpfMmsRootPoseUpdateV1> root_posed; // scratch, reused per substep
    uint32_t pinned_kinematic=0; // kinematic bodies the root channel cannot own
    // The service-1.3 substep split: the host's authored step is consumed at
    // referenceRateHz, so changing the playback frame rate changes how much
    // authored time one host step covers without changing the solver's dt.
    unsigned max_substeps=1;
    float step_cost=0.f;       // EMA of one host step's wall seconds
    unsigned last_substeps=1;
};

// Inverse of a rigid transform in the COLUMN-MAJOR layout the host uses, where
// element (r, c) sits at 4*c+r and the translation is at 12, 13, 14. Writing the
// translation to 3/7/11 and then clearing those slots — as this did — silently
// returned the rotation alone with no translation at all.
void InvertRigid(const float* m,float* out){
    for(int row=0;row<3;++row)
        for(int column=0;column<3;++column)
            out[4*column+row]=m[4*row+column];
    for(int row=0;row<3;++row)
        out[12+row]=-(out[row]*m[12]+out[4+row]*m[13]+out[8+row]*m[14]);
    out[3]=out[7]=out[11]=0.f;out[15]=1.f;
}

// Column-major product out = a * b, matching the host's matrices.
void Multiply16(const float* a,const float* b,float* out){
    for(int column=0;column<4;++column)
        for(int row=0;row<4;++row){
            float sum=0.f;
            for(int k=0;k<4;++k)sum+=a[4*k+row]*b[4*column+k];
            out[4*column+row]=sum;
        }
}

// Column-major transform of a point: out = R * p + t, with (r, c) at 4*c+r.
void TransformPoint3(const float* m,const float* p,float* out){
    for(int row=0;row<3;++row)
        out[row]=m[row]*p[0]+m[4+row]*p[1]+m[8+row]*p[2]+m[12+row];
}

// Whether two bodies' world-space hulls already interpenetrate.
//
// The solver refuses a step whose contact pair starts inside its own offset,
// and gives no way to ask beforehand, so the test is done here. GJK with the
// EPA penetration solver answers "do these convex hulls intersect" directly,
// which is the question the refusal is about; an AABB test would answer a
// weaker one and let through exactly the pairs that fail.
template<typename Impl> bool BodiesOverlap(const Impl& d,uint32_t a,uint32_t b){
    const auto& va=d.vertices[a];const auto& vb=d.vertices[b];
    if(va.size()<12||vb.size()<12)return false;
    // Cheap reject first: disjoint AABBs cannot intersect.
    float amin[3]={1e30f,1e30f,1e30f},amax[3]={-1e30f,-1e30f,-1e30f};
    float bmin[3]={1e30f,1e30f,1e30f},bmax[3]={-1e30f,-1e30f,-1e30f};
    for(std::size_t v=0;v+2<va.size();v+=3)
        for(int k=0;k<3;++k){amin[k]=std::min(amin[k],va[v+k]);amax[k]=std::max(amax[k],va[v+k]);}
    for(std::size_t v=0;v+2<vb.size();v+=3)
        for(int k=0;k<3;++k){bmin[k]=std::min(bmin[k],vb[v+k]);bmax[k]=std::max(bmax[k],vb[v+k]);}
    for(int k=0;k<3;++k)if(amax[k]<bmin[k]||bmax[k]<amin[k])return false;
    btConvexHullShape first(va.data(),int(va.size()/3),3*sizeof(float));
    btConvexHullShape second(vb.data(),int(vb.size()/3),3*sizeof(float));
    btVoronoiSimplexSolver simplex;
    btGjkEpaPenetrationDepthSolver epa;
    btGjkPairDetector detector(&first,&second,&simplex,&epa);
    btGjkPairDetector::ClosestPointInput input;
    input.m_transformA=btTransform::getIdentity();
    input.m_transformB=btTransform::getIdentity();
    btPointCollector output;
    detector.getClosestPoints(input,output,nullptr);
    const btScalar distance=output.m_distance;
    // The hull shapes carry Bullet's default margin, which inflates each by
    // 0.04 world units; a pair is treated as overlapping when the gap is
    // smaller than the two margins plus the contact offset.
    return distance<0.05f;
}

bool CudaBridgeAvailable() noexcept {
    const std::wstring dir = PluginDirectory();
    if (dir.empty()) return false;
    return FileExistsW(dir + L"\\ppf_mms_bridge_cuda.dll") &&
           FileExistsW(dir + L"\\libsimbackend_cuda.dll");
}

void UnloadBridgeApis() noexcept {
    auto& reg = ApiRegistry();
    std::lock_guard<std::mutex> lock(reg.mu);
    if (reg.cpu.module) {
        FreeLibrary(reg.cpu.module);
        reg.cpu = {};
    }
    if (reg.cuda.module) {
        FreeLibrary(reg.cuda.module);
        reg.cuda = {};
    }
}

BridgeWorld* BridgeWorld::Create(const MmsPhysicsSceneV1& scene,const MmsPhysicsSceneV1* mesh,unsigned maxSubsteps,std::string& error,bool useCuda){
    const BridgeApi* api = LoadBridgeApi(useCuda, error);
    if (!api) return nullptr;
    if(scene.bodyCount==0||scene.bodyCount>4096){error="body count";return nullptr;}
    if(!scene.bodies||!scene.initialStates){error="missing bodies/states";return nullptr;}
    auto* w=new(std::nothrow) BridgeWorld; if(!w)return nullptr;
    w->impl_=new(std::nothrow) Impl; if(!w->impl_){delete w;return nullptr;}
    auto& d=*w->impl_; d.body_count=scene.bodyCount;
    d.max_substeps=std::max(1u,std::min(maxSubsteps,8u));
    d.vertices.resize(scene.bodyCount);d.indices.resize(scene.bodyCount);d.bodies.resize(scene.bodyCount);
    d.centroid_local.resize(scene.bodyCount);
    d.motions.resize(scene.bodyCount);
    for(uint32_t i=0;i<scene.bodyCount;++i)d.motions[i]=scene.bodies[i].motion;
    for(uint32_t i=0;i<scene.bodyCount;++i){
        const auto& body=scene.bodies[i];const auto& st=scene.initialStates[i];
        if(body.motion>MMS_PHYSICS_MOTION_KINEMATIC){error="body motion";delete w;return nullptr;}
        if(!Finite16(st.world)){error="state/world";delete w;return nullptr;}
        if(body.motion==MMS_PHYSICS_MOTION_DYNAMIC&&(!std::isfinite(body.mass)||!(body.mass>0))){error="state/mass";delete w;return nullptr;}
        const float bodyMass=body.motion==MMS_PHYSICS_MOTION_DYNAMIC?body.mass:1.f;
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
            std::vector<float> local;
            if(body.shape==MMS_PHYSICS_SHAPE_PLANE){
                // An MMS plane is unbounded and carries its normal in plane[4],
                // so the size check does not apply. The bridge only takes closed
                // meshes: represent it as a large slab under the same transform.
                // Keep the slab under the plane surface: a thick slab would start
                // the step already overlapping every body resting on it, which the
                // conservative CCD refuses.
                constexpr float kHalf=25.f,kThickness=.05f;
                std::array<float,24> box;BoxVertices(kHalf,kThickness,kHalf,st.world,box);
                for(int v=0;v<8;++v)
                    for(int axis=0;axis<3;++axis)
                        box[3*v+axis]-=kThickness*st.world[4+axis];
                world_points.assign(box.begin(),box.end());
                tris.resize(36);for(uint32_t t=0;t<12;++t)for(uint32_t k=0;k<3;++k)tris[3*t+k]=kTriangles[t][k];
            }else if(!Finite3(body.size)||body.size[0]<=0){
                error="primitive size";delete w;return nullptr;
            }else if(body.shape==MMS_PHYSICS_SHAPE_BOX){
                if(body.size[1]<=0||body.size[2]<=0){error="box size";delete w;return nullptr;}
                std::array<float,24> box;BoxVertices(body.size[0],body.size[1],body.size[2],st.world,box);
                world_points.assign(box.begin(),box.end());
                tris.resize(36);for(uint32_t t=0;t<12;++t)for(uint32_t k=0;k<3;++k)tris[3*t+k]=kTriangles[t][k];
            }else{
                PrimitivePoints(body.shape,body.size,local);
                if(local.size()<12){error="primitive points";delete w;return nullptr;}
                btConvexHullShape shape(reinterpret_cast<const btScalar*>(local.data()),static_cast<int>(local.size()/3),3*sizeof(float));
                btShapeHull hullMesh(&shape);
                if(!hullMesh.buildHull(0.f)||hullMesh.numVertices()<4||hullMesh.numIndices()<12){error="primitive hull";delete w;return nullptr;}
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
            }
        }
        d.vertices[i]=std::move(world_points);d.indices[i]=std::move(tris);
        const uint32_t vertexCount=static_cast<uint32_t>(d.vertices[i].size()/3);
        const uint32_t triangleCount=static_cast<uint32_t>(d.indices[i].size()/3);
        if(vertexCount<4||triangleCount<4){error="hull too small";delete w;return nullptr;}
        for(uint32_t index:d.indices[i])if(index>=vertexCount){error="hull index out of range";delete w;return nullptr;}
        float signedVolume=0.f;
        for(uint32_t t=0;t<triangleCount;++t){
            const uint32_t a=d.indices[i][3*t],b=d.indices[i][3*t+1],c=d.indices[i][3*t+2];
            const float* pa=&d.vertices[i][3*a];const float* pb=&d.vertices[i][3*b];const float* pc=&d.vertices[i][3*c];
            signedVolume+=pa[0]*(pb[1]*pc[2]-pb[2]*pc[1])-pa[1]*(pb[0]*pc[2]-pb[2]*pc[0])+pa[2]*(pb[0]*pc[1]-pb[1]*pc[0]);
        }
        const float volume=std::fabs(signedVolume)/6.f;
        if(!(volume>1e-12f)){error="body volume";delete w;return nullptr;}
        // The bridge root channel requires a FREE body that is the enabled parent
        // of a known joint. A kinematic body outside that domain stays pinned at
        // its initial pose instead of being root-driven.
        bool rootEligible=false;
        if(body.motion==MMS_PHYSICS_MOTION_KINEMATIC){
            for(uint32_t j=0;j<scene.jointCount;++j)
                if(scene.joints[j].bodyA==i&&scene.joints[j].disableLinkedCollision==0){rootEligible=true;break;}
        }
        auto& desc=d.bodies[i];std::memset(&desc,0,sizeof(desc));
        desc.header_size=sizeof(desc);desc.version=1;desc.body_id=i;
        // A root-driven kinematic body must be a free PDRD row so the root install
        // can own it; a kinematic body without a parent joint keeps the static pin.
        desc.kind=(body.motion==MMS_PHYSICS_MOTION_STATIC||(body.motion==MMS_PHYSICS_MOTION_KINEMATIC&&!rootEligible))?1u:0u;
        // World centroid and its body-local offset, used for both the root
        // channel (centroid pose) and readback (origin = centroid - R * offset).
        float inverseWorld[16];InvertRigid(st.world,inverseWorld);
        float worldCentroid[3]={0.f,0.f,0.f};
        for(uint32_t v=0;v<vertexCount;++v)
            for(int axis=0;axis<3;++axis)worldCentroid[axis]+=d.vertices[i][3*v+axis];
        for(int axis=0;axis<3;++axis)worldCentroid[axis]/=float(vertexCount);
        TransformPoint3(inverseWorld,worldCentroid,d.centroid_local[i].data());
        // The origin the host handed over is the position the first step's
        // velocity is measured from.
        d.previous_position.resize(scene.bodyCount);
        d.previous_position[i]={st.world[12],st.world[13],st.world[14]};
        d.initial_world.resize(scene.bodyCount);
        std::memcpy(d.initial_world[i].data(),st.world,sizeof(st.world));
        if(std::getenv("MMS_PPF_DIAG_POSE")){
            std::fprintf(stderr,"MMS_CREATE body=%u wc=(%.4f,%.4f,%.4f) invT=(%.4f,%.4f,%.4f) invRow1=(%.3f,%.3f,%.3f) cl=(%.4f,%.4f,%.4f)\n",
                i,double(worldCentroid[0]),double(worldCentroid[1]),double(worldCentroid[2]),
                double(inverseWorld[12]),double(inverseWorld[13]),double(inverseWorld[14]),
                double(inverseWorld[4]),double(inverseWorld[5]),double(inverseWorld[6]),
                double(d.centroid_local[i][0]),double(d.centroid_local[i][1]),double(d.centroid_local[i][2]));
        }
        if(body.motion==MMS_PHYSICS_MOTION_KINEMATIC&&rootEligible){
            Impl::KinematicRef ref;ref.body=i;
            for(int axis=0;axis<3;++axis)ref.centroid_world[axis]=double(worldCentroid[axis]);
            std::memcpy(ref.initial,st.world,sizeof(ref.initial));
            std::memcpy(ref.inverse_initial,inverseWorld,sizeof(ref.inverse_initial));
            d.kinematic.push_back(ref);
        }else if(body.motion==MMS_PHYSICS_MOTION_KINEMATIC){
            ++d.pinned_kinematic;
        }
        // World-space vertices, as the bridge header specifies. The readback has
        // to undo this by rotating the body-local centroid back out; see the
        // velocity and pose notes further down, and the transform helpers above,
        // which all use the host's column-major layout.
        desc.vertex_count=vertexCount;desc.triangle_count=triangleCount;desc.tetrahedron_count=0;
        desc.vertices=d.vertices[i].data();desc.triangles=d.indices[i].data();desc.tetrahedra=nullptr;
        desc.density=bodyMass/volume;desc.volume=volume;
    }
    d.joints.resize(scene.jointCount);
    for(uint32_t j=0;j<scene.jointCount;++j){
        const auto& src=scene.joints[j];
        if(src.bodyA>=scene.bodyCount||src.bodyB>=scene.bodyCount||src.bodyA==src.bodyB){error="joint body";delete w;return nullptr;}
        auto& dst=d.joints[j];std::memset(&dst,0,sizeof(dst));
        dst.header_size=sizeof(dst);dst.version=1;dst.body_a=src.bodyA;dst.body_b=src.bodyB;
        // The solver's joint record only distinguishes dynamic (0) from a pinned
        // static root (1). A kinematic body is root-driven and pinned the same
        // way, so it maps to 1; WORLD (2) is refused by the joint wire.
        // Only a truly static body is a pinned joint endpoint. A kinematic body
        // stays a free PDRD row so the root channel can own it; declaring it a
        // static root here would make the joint install lock it.
        const auto kindOf=[&](uint32_t b){
            const auto motion=scene.bodies[b].motion;
            if(motion==MMS_PHYSICS_MOTION_STATIC)return 1u;
            if(motion==MMS_PHYSICS_MOTION_KINEMATIC){
                for(const auto& ref:d.kinematic)if(ref.body==b)return 0u; // root-owned stays free
                return 1u; // pinned at the initial pose
            }
            return 0u;
        };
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
        // A limit weight is a stiffness (N/m and Nm/rad), so a fixed value is
        // only correct for one mass scale. 200000 N/m on a body of about one
        // kilogram at dt = 1/60 gives k*dt^2/m ~ 55, far past the
        // explicit-integration stability bound of 2; MMD rigid bodies are
        // lighter still. The first step of the real rigid140 scene then hits the
        // CG iteration cap (relative residual 6.8e-1) and the bridge is refused.
        // Derive the weight from the two endpoint masses instead,
        // k = alpha*(m_a+m_b)/dt^2, with alpha well inside the stability bound.
        //
        // MMS_PPF_LEGACY_LW restores the fixed pair for an A/B against the old
        // behaviour; diagnostic only, never set in normal use.
        if(!getenv("MMS_PPF_LEGACY_LW")){
            const double dt=1.0/60.0;
            const double alpha=getenv("MMS_PPF_LW_ALPHA")?atof(getenv("MMS_PPF_LW_ALPHA")):0.01;
            const double ma=d.bodies[src.bodyA].density*d.bodies[src.bodyA].volume;
            const double mb=d.bodies[src.bodyB].density*d.bodies[src.bodyB].volume;
            dst.limit_weight_linear=float(alpha*(ma+mb)/(dt*dt));
            dst.limit_weight_angular=float(dst.limit_weight_linear*0.01);
        }else{
            dst.limit_weight_linear=200000.f;
            dst.limit_weight_angular=2000.f;
        }
    }
    // The bridge reports contact failures by GLOBAL vertex index, so the body
    // that owns one has to be recoverable from a log. Only under MMS_PPF_DIAG.
    if(getenv("MMS_PPF_DIAG")){
        uint32_t base=0;
        for(uint32_t i=0;i<d.body_count;++i){
            const uint32_t count=uint32_t(d.vertices[i].size()/3);
            std::fprintf(stderr,"MMS_PPF_DIAG body=%u motion=%u verts=%u range=[%u,%u)\n",
                         i,scene.bodies[i].motion,count,base,base+count);
            base+=count;
        }
    }
    // MMS carries a per-body collision group/mask, the Bullet checkCollideWith
    // rule. The bridge has no group/mask field, only an explicit disabled-pair
    // table, so translate the masks into it: a pair collides only when each
    // body's group bit is inside the other body's mask. MMD uses this to keep
    // neighbouring rigid bodies (shared bone, chained hair) out of contact; the
    // bridge would otherwise collide every pair.
    for(uint32_t i=0;i<d.body_count;++i)
        for(uint32_t j=i+1;j<d.body_count;++j){
            // A pair of bodies that are BOTH prescribed cannot be separated by
            // any contact force, and Bullet never asks them to be: its pair
            // filter keeps a contact only when one side has an inverse mass.
            // MMD models rely on that, because hair and accessory bodies bound
            // to nearby bones overlap in the authored pose.
            //
            // THE SOLVER REFUSES A STEP WHOSE PAIR STARTS INSIDE ITS OWN CONTACT
            // OFFSET, and MMD authors such pairs routinely: hair, skirt and
            // accessory bodies bound to nearby bones are placed overlapping in
            // the authored pose and the author expects the solver to just keep
            // them apart, which is what Bullet does. Two measurements on
            // 2026-11-27 decided the rule.
            //
            // Excluding every pair of non-dynamic bodies (Bullet's actual pair
            // filter, which keeps a contact only when one side has an inverse
            // mass) was rejected: it clears the refusal but makes rigid140 fail
            // CG on 3 of 12 advances, because it also drops pairs that were
            // safely apart.
            //
            // Excluding only the pairs that ALREADY OVERLAP at create keeps all
            // three measured scenes clean: rigid140 5 of 5 advances, the 181-body
            // Miku 9 of 9, the 301-body Rin 1 of 1, with no CG failure, no
            // refusal and no fallback. A pair that starts interpenetrating has
            // no separation direction for the barrier to act along, so it can
            // never resolve; leaving it out of contact is what an "allow
            // existing intersections" grant would do anyway.
            if(BodiesOverlap(d,i,j)){
                bool already=false;
                for(const auto& p:d.pairs)
                    if((p.body_a==i&&p.body_b==j)||(p.body_a==j&&p.body_b==i)){already=true;break;}
                if(!already)d.pairs.push_back({i,j,0});
                continue;
            }
            int32_t gi=scene.bodies[i].collisionGroup,mi=scene.bodies[i].collisionMask;
            int32_t gj=scene.bodies[j].collisionGroup,mj=scene.bodies[j].collisionMask;
            // An unset (zero) group or mask means "collide with everything"; a
            // bare ABI test scene leaves both at zero.
            if(gi==0)gi=1;if(gj==0)gj=1;
            if(mi==0)mi=-1;if(mj==0)mj=-1;
            // "Continue" here means the pair KEEPS its contact; the pairs pushed
            // below are the disabled ones.
            if((gi&mj)!=0&&(gj&mi)!=0)continue;
            bool already=false;
            for(const auto& p:d.pairs)
                if((p.body_a==i&&p.body_b==j)||(p.body_a==j&&p.body_b==i)){already=true;break;}
            if(!already)d.pairs.push_back({i,j,0});
        }
    d.api=api;
    PpfMmsSceneDescV2 desc{};desc.header_size=sizeof(desc);desc.version=2;desc.body_count=d.body_count;
    desc.bodies=d.bodies.data();desc.joint_count=scene.jointCount;desc.joints=d.joints.empty()?nullptr:d.joints.data();desc.gravity[0]=0.f;desc.gravity[1]=-9.81f;desc.gravity[2]=0.f;
    desc.world_scaling=1.f;desc.frame_dt=1.f/60.f;desc.fps=60.0;
    const int32_t status=d.api->create_v2_with_pairs(&desc,d.pairs.empty()?nullptr:d.pairs.data(),static_cast<uint32_t>(d.pairs.size()),&d.bridge);
    if(status!=PPF_MMS_STATUS_OK){error=d.api->last_error()?d.api->last_error():"create failed";delete w;return nullptr;}
    if(!d.kinematic.empty()){
        // The root wire wants at least two keys for a kinematic body even when
        // the pose only arrives later through the per-step update, so seed a
        // hold pair at the initial pose.
        d.root_keys.resize(2*d.kinematic.size());
        d.root_bodies.resize(d.kinematic.size());
        for(std::size_t k=0;k<d.kinematic.size();++k){
            const auto& ref=d.kinematic[k];
            // Delta is identity at t=0, so the seeded pose is the rest centroid
            // with an identity rotation (rest vectors already hold orientation).
            const double identity[4]={1.0,0.0,0.0,0.0};
            for(int slot=0;slot<2;++slot){
                auto& key=d.root_keys[2*k+slot];std::memset(&key,0,sizeof(key));
                key.time_s=slot==0?0.0:1.0;
                for(int axis=0;axis<3;++axis)key.center_world_m[axis]=ref.centroid_world[axis];
                std::memcpy(key.rotation_world_wxyz,identity,sizeof(identity));
            }
            auto& rb=d.root_bodies[k];std::memset(&rb,0,sizeof(rb));
            rb.header_size=sizeof(rb);rb.version=1;rb.body_id=ref.body;rb.mode=1;
            rb.key_count=2;rb.keys=&d.root_keys[2*k];rb.control_count=0;rb.controls=nullptr;
        }
        // The substep split interpolates from the previous host pose, so seed it
        // with the pose the roots were installed at.
        // Delta is identity at the created frame, so every root starts at its
        // rest centroid with an identity rotation; the rest vectors already
        // carry the body's orientation.
        d.root_previous.resize(d.kinematic.size());
        d.root_posed.resize(d.kinematic.size());
        for(std::size_t k=0;k<d.kinematic.size();++k){
            auto& start=d.root_previous[k];std::memset(&start,0,sizeof(start));
            start.header_size=sizeof(start);start.version=1;start.body_id=d.kinematic[k].body;
            for(int axis=0;axis<3;++axis)start.center_world_m[axis]=d.kinematic[k].centroid_world[axis];
            start.rotation_world_wxyz[0]=1.0;
        }
        PpfMmsRootMotionSetV1 set{};set.header_size=sizeof(set);set.version=1;set.body_controls=0;
        set.body_count=static_cast<uint32_t>(d.root_bodies.size());set.bodies=d.root_bodies.data();
        const int32_t rootStatus=d.api->set_root_motion_v1(d.bridge,&set);
        if(rootStatus!=PPF_MMS_STATUS_OK){error=d.api->last_error()?d.api->last_error():"root install failed";delete w;return nullptr;}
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
        // The solver refuses ANY explicit velocity/force override while a root is
        // installed, not just for the root bodies. With roots present the step is
        // therefore pure solver physics: host velocities and forces are advisory
        // and are not forwarded. Scenes without roots keep the override channel.
        const bool rootsActive=!impl_->kinematic.empty();
        bool hostChangedVelocity=true;
        if(impl_->previous_velocity.size()>i){
            const auto& reported=impl_->previous_velocity[i];
            hostChangedVelocity=false;
            for(int axis=0;axis<3;++axis)
                if(std::fabs(reported[axis]-step.input[i].linearVelocity[axis])>1e-2f)hostChangedVelocity=true;
        }
        if(!rootsActive&&hostChangedVelocity&&Finite3(step.input[i].linearVelocity)&&
           Finite3(step.input[i].angularVelocity)){
            p.flags=PPF_MMS_INPUT_VELOCITY;
            std::memcpy(p.linear_velocity,step.input[i].linearVelocity,sizeof(p.linear_velocity));
            if(Finite3(step.input[i].force)&&(step.input[i].force[0]!=0.f||step.input[i].force[1]!=0.f||step.input[i].force[2]!=0.f)){
                p.flags|=PPF_MMS_INPUT_FORCE;
                std::memcpy(p.force,step.input[i].force,sizeof(p.force));
            }
        }
    }
    std::vector<PpfMmsRootPoseUpdateV1> updates;
    updates.reserve(impl_->kinematic.size());
    for(const auto& ref:impl_->kinematic){
        const auto& world=step.input[ref.body].world;
        if(!Finite16(world))return MMS_E_ARGUMENT;
        // The bridge poses are rigid deltas from the created frame: delta = M * M0^-1.
        float delta[16];Multiply16(world,ref.inverse_initial,delta);
        const float centroid[3]={float(ref.centroid_world[0]),float(ref.centroid_world[1]),float(ref.centroid_world[2])};
        float center[3];TransformPoint3(delta,centroid,center);
        PpfMmsRootPoseUpdateV1 update{};std::memset(&update,0,sizeof(update));
        update.header_size=sizeof(update);update.version=1;update.body_id=ref.body;
        for(int axis=0;axis<3;++axis)update.center_world_m[axis]=double(center[axis]);
        QuaternionFromMatrix(delta,update.rotation_world_wxyz);
        updates.push_back(update);
    }
    // The host's authored step must be consumed at referenceRateHz, exactly as
    // the local solver does: otherwise the bridge's internal dt follows the
    // playback frame rate (one 1/30 advance at 30 fps, one 1/30 and one 1/60 at
    // 60 fps) and the same authored time integrates differently. Split the host
    // step into substeps of the reference length, then let the wall budget cap
    // the count on a real-time host.
    const float hostSeconds=step.seconds>0.f?step.seconds:1.f/60.f;
    unsigned substeps=1;
    StepTiming timing{};
    if(ReadStepTiming(step,timing)){
        constexpr float rateEpsilon=1e-4f;
        const float referenceSteps=std::ceil(hostSeconds*float(timing.referenceRateHz)-rateEpsilon);
        const auto normalized=static_cast<unsigned>(
            std::clamp(referenceSteps,1.f,float(impl_->max_substeps)));
        substeps=normalized;
        const auto pace=PacedSubsteps(StepWallBudget(timing.stepRateHz,timing.frameBudgetSeconds),
                                      impl_->step_cost,impl_->last_substeps,impl_->max_substeps);
        substeps=SubstepsWithinPace(normalized,pace,impl_->max_substeps);
    }
    if(getenv("MMS_PPF_DIAG"))
        std::fprintf(stderr,"MMS_PPF_DIAG substeps=%u hostSeconds=%.6f\n",substeps,double(hostSeconds));
    const auto stepStart=std::chrono::steady_clock::now();
    for(unsigned sub=0;sub<substeps;++sub){
        if(!updates.empty()){
            // Carry the root from its last pose to this step's pose across the
            // substeps, so a split does not move the root a whole step early.
            const float t=float(sub+1)/float(substeps);
            auto& posed=impl_->root_posed;
            for(std::size_t k=0;k<updates.size();++k){
                const auto& previous=impl_->root_previous[k];
                auto& pose=posed[k];
                pose=updates[k];
                for(int axis=0;axis<3;++axis)
                    pose.center_world_m[axis]=previous.center_world_m[axis]+
                        (updates[k].center_world_m[axis]-previous.center_world_m[axis])*double(t);
                // nlerp is enough: one substep moves the root a fraction of a step.
                double blended[4];double norm=0.0;
                for(int q=0;q<4;++q){
                    blended[q]=previous.rotation_world_wxyz[q]+
                        (updates[k].rotation_world_wxyz[q]-previous.rotation_world_wxyz[q])*double(t);
                    norm+=blended[q]*blended[q];
                }
                norm=std::sqrt(norm);
                if(norm>0.0)for(int q=0;q<4;++q)pose.rotation_world_wxyz[q]=blended[q]/norm;
            }
            const int32_t rootStatus=impl_->api->update_root_motion_v1(impl_->bridge,posed.data(),
                                                                   static_cast<uint32_t>(posed.size()));
            if(rootStatus!=PPF_MMS_STATUS_OK)return MMS_E_FAILED;
        }
        PpfMmsStepInput si{};si.body_count=impl_->body_count;si.inputs=in.data();
        si.dt=hostSeconds/float(substeps);
        PpfMmsStepOutput so{};so.body_count=impl_->body_count;so.outputs=out.data();
        const int32_t stepStatus=impl_->api->step(impl_->bridge,&si,&so);
        if(stepStatus!=PPF_MMS_STATUS_OK){
            if(getenv("MMS_PPF_DIAG"))
                std::fprintf(stderr,"MMS_PPF_DIAG step failed status=%d err=%s\n",
                             int(stepStatus),impl_->api->last_error()?impl_->api->last_error():"(none)");
            return MMS_E_FAILED;
        }
    }
    impl_->last_substeps=substeps;
    impl_->step_cost=UpdateStepCost(impl_->step_cost,
        std::chrono::duration<float>(std::chrono::steady_clock::now()-stepStart).count());
    for(std::size_t k=0;k<updates.size();++k)impl_->root_previous[k]=updates[k];
    for(uint32_t i=0;i<impl_->body_count;++i){
        auto& dst=step.output[i];
        dst.id=step.input[i].id;
        std::memcpy(dst.angularVelocity,out[i].angular_velocity,sizeof(dst.angularVelocity));
        if(impl_->motions[i]!=MMS_PHYSICS_MOTION_DYNAMIC){
            // The host requires a non-dynamic body to keep the pose it passed in,
            // so static and kinematic bodies echo the host frame and only the
            // dynamic ones take the solver's centroid result.
            std::memcpy(dst.world,step.input[i].world,sizeof(dst.world));
            std::memcpy(dst.linearVelocity,out[i].linear_velocity,sizeof(dst.linearVelocity));
        }else{
            // The bridge reports every body as (centroid, rotation). The host frame
            // is the authored origin, so subtract the rotated body-local centroid.
            float delta[16];MatrixFromPose(out[i].position,out[i].quaternion,delta);
            float world[16];
            ComposeBridgeRotation(impl_->initial_world[i].data(),delta,world);
            world[3]=world[7]=world[11]=0.f;world[15]=1.f;
            // Rotate the body-local centroid, WITHOUT the matrix translation:
            // the world matrix carries the centroid position, and adding it in
            // again here is what made every dynamic body report zero.
            const float* local=impl_->centroid_local[i].data();
            float offset[3];
            for(int row=0;row<3;++row)
                offset[row]=world[row]*local[0]+world[4+row]*local[1]+world[8+row]*local[2];
            world[12]=out[i].position[0]-offset[0];
            world[13]=out[i].position[1]-offset[1];
            world[14]=out[i].position[2]-offset[2];
            if(std::getenv("MMS_PPF_DIAG_POSE")){
                std::fprintf(stderr,"MMS_POSE body=%u pos=(%.4f,%.4f,%.4f) cl=(%.4f,%.4f,%.4f) off=(%.4f,%.4f,%.4f) out=(%.4f,%.4f,%.4f)\n",
                    i,double(out[i].position[0]),double(out[i].position[1]),double(out[i].position[2]),
                    double(impl_->centroid_local[i][0]),double(impl_->centroid_local[i][1]),double(impl_->centroid_local[i][2]),
                    double(offset[0]),double(offset[1]),double(offset[2]),
                    double(world[12]),double(world[13]),double(world[14]));
            }
            std::memcpy(dst.world,world,sizeof(world));
            const auto& previous=impl_->previous_position[i];
            for(int axis=0;axis<3;++axis)
                dst.linearVelocity[axis]=(world[12+axis]-previous[axis])/hostSeconds;
        }

        dst.force[0]=dst.force[1]=dst.force[2]=0;dst.torque[0]=dst.torque[1]=dst.torque[2]=0;
    }
    // Remember where every body ended up, so the next step can report how fast it
    // got there.
    impl_->previous_velocity.resize(impl_->body_count);
    for(uint32_t i=0;i<impl_->body_count;++i){
        impl_->previous_position[i]={step.output[i].world[12],step.output[i].world[13],
                                     step.output[i].world[14]};
        impl_->previous_velocity[i]={step.output[i].linearVelocity[0],
                                     step.output[i].linearVelocity[1],
                                     step.output[i].linearVelocity[2]};
    }
    return MMS_OK;
}

BridgeWorld::~BridgeWorld(){
    if(impl_){if(impl_->bridge&&impl_->api)impl_->api->destroy(impl_->bridge);delete impl_;}
}
} // namespace ppf::mms
