# MMS 物理后端

`MmsPPFBone.dll` 是 Windows x64 原生插件。它在启动时通过 `mms.physics.backend` 注册并选中 PPF-Bone。支持 1.1 的 MMS 可使用 PPF-Bone 解算刚体和 PMX 2.1 软体。1.0 宿主使用刚体接口。

## 构建和安装

需要 Visual Studio 2022 的 x64 C++ 工具链、Windows SDK、CMake 3.24 或以上、Ninja，以及带 `include/mms/physics_backend.h` 的 MMS SDK 和 Bullet 3 源码。在仓库根目录的 **x64 Native Tools Command Prompt** 运行以下命令。

```powershell
cmake -S mms -B build -G "Ninja Multi-Config" -DCMAKE_TRY_COMPILE_CONFIGURATION=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

默认从同级的 `MMS-ABI-integration` 读取 `sdk/mms` 和 `third_party/bullet3`。源码位于其他位置时，在配置命令中传入 `-DMMS_SDK_DIR=<SDK目录>` 和 `-DPPF_BULLET_SOURCE_DIR=<Bullet源码目录>`。构建使用 C++20 和静态运行库，插件运行时只依赖 Windows 系统库。

将 `build/Release/PPFBone` 文件夹复制到宿主的 `PLUGINS` 目录，然后启动或重启支持该服务的 MMS 完整版。插件清单已嵌入 DLL。切换到 MMS 的内置物理引擎会取消插件选择，重新启动 MMS 会再次选中插件。需要在下次启动禁用插件时，将 `io.github.keqingsdog.ppf-bone` 加入 `PLUGINS/config.json` 的 `disabledPlugins`。

## 支持范围

- 支持球、盒、Y 轴胶囊和平面，以及静态、动态和运动学刚体。支持组与掩码、关节相连刚体的碰撞排除、摩擦和恢复系数。
- 六自由度关节支持局部坐标系、锁定轴、限位、弹簧、阻尼和平衡点。每个子步以宿主传入的位姿、速度和外力为准。静态与运动学矩阵直接回传，失败的子步由 MMS 走内置路径。
- `ppf_kernels.cpp` 直接调用 PPF 的 cubic 接触势能导数和 PDRD 刚体运算。`rigid_world.cpp` 在刚体自由度上迭代求解接触和关节。BulletCollision 提供形状、宽相和接触点，动力学由插件求解。
- `soft_world.cpp` 使用 PPF 的 Hooke 拉伸、Baraff–Witkin 剪切和 cubic 接触势执行 CPU 软体求解，读取 PMX 的连接、锚点和固定顶点，并向 MMS 返回节点位置和刚体反作用冲量。MMS 负责模型、重力预测、接触检测和顶点回写。PMX 簇碰撞模式在该后端按顶点接触求解。该路径使用离散碰撞。

`mms_ppf_smoke` 从构建产物加载真实 DLL，验证注册和卸载、独立世界、宿主位姿同步、碰撞形状和过滤、摩擦与反弹、线性与角度关节，以及受运动学刚体驱动的 12 刚体链。另用 MMS 的加载器和常规物理步进验证插件激活、刚体回写、落地、宿主六自由度关节和卸载。
