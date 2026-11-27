# MMS 与上游 PPF 求解器桥接

MMS 通过 C ABI 加载上游 PPF 求解器，用宿主提供的网格点云生成刚体凸包。在物理引擎设置中选择「上游 PPF」，或用 `MMS_PPF_BRIDGE=1` 强制走桥接。实时播放按计算开销降帧，定帧录制与烘焙使用完整计算预算。

## 本轮 CPU 续接

- 工作分支为 `mms-abi-cpp`。用户已选定本次只验证 Windows x64 CPU，CUDA 构建仍要求 12.8。
- 物理回放修复见 `b23a7c0`，DLL 生命周期修复及卸载回归见 `fe1a6a0`。
- 旧版在独立进程中重复运行 15° 倾倒就会出现分歧。一次独立运行末态高度为 3.9091，在整套测试后运行的两个终点分别为 0.2771、2.3627。旧日志中的朝向读数还受到细长刚体旋转回读误差影响。
- `Mesh::new` 现在按规范化顶点对分配碰撞边和铰链编号，桥接端共用同一份网格。宿主姿态按 `R_delta × R_created` 合成，线速度从相邻宿主原点取差分。常规 smoke 在创建不同世界前后比较 150 步倾倒的全部位姿。
- 固定拓扑后保留旧 PDRD 拟合时，15° 盒子的末态高度稳定在 1.501077。修复细长刚体的旋转拟合后，同一场景侧躺在地面，末态高度为 0.107832。独立运行和整套测试内的 150 步矩阵分量最大差为 0。
- 旧 CPU 桥在销毁世界并卸载 DLL 两秒后，创建世界时启动的 32 个线程仍然存活。现在每个 V2 世界持有独立 Rayon 线程池，`ppf_mms_destroy` 等待所有求解线程和已启用的看门狗退出。Windows 在 DLL 卸载时一并释放宿主线程保留的错误字符串。
- 单独回收线程后，Rayon 的缓存仍在进程堆中逐轮累积。Windows x64 桥现在将 Rust 分配放在 DLL 私有堆，显式卸载时等库的退出处理完成后销毁整堆。250 轮诊断每轮都确认私有堆和模块映射已释放，进程句柄数在各采样点均为 52。
- 其余有界三角调用已审计。转矩内核将反余弦输入夹在 [-1, 1]，两个余弦参数都在 [0, π] 内。角关节取规范化四元数的 SO(3) 主值对数，半角至多 π/2。以 CPU 源码实跑 23,048 个角关节输入，最大半角为 1.57079637。

从 `PPF-Bone` 根目录复跑。下列离线构建命令使用这台机器已有的 Cargo vendor 目录。首次配置 CMake 和编译插件需要 VS 2022 x64 开发环境。

```powershell
cargo build --offline --release -p ppf-mms-bridge --config ../.tmp-ppf-work/cargo-vendor.toml
cmake -S mms -B build -G "Ninja Multi-Config" -DCMAKE_TRY_COMPILE_CONFIGURATION=Release -DPPF_MMS_BRIDGE_DIR="$PWD/target/release"
cmake --build build --config Release --target mms_ppf_smoke mms_ppf_unload
ctest --test-dir build -C Release --output-on-failure
build/Release/mms_ppf_unload.exe build/Release/PPFBone/ppf_mms_bridge.dll normal 250
build/Release/mms_ppf_unload.exe build/Release/PPFBone/ppf_mms_bridge.dll watch 250
python mms/replay_rigid140.py --out ../.tmp-ppf-work/host-replay --steps 20
```

CMake 在构建插件时同步配套桥接 DLL，CTest 按插件路径加载依赖。独立诊断可运行 `build/Release/mms_ppf_smoke.exe build/Release/PPFBone/MmsPPFBone.dll`。`mms/replay_rigid140.py` 从 `../tests/UserFile` 复制测试夹具，启动隔离的 MMS 实例。每次保存 `profile.json`、`playback.csv`、`solver.log` 和 `host.log`。

`mms_ppf_unload_normal` 和 `mms_ppf_unload_watch` 分别在同一宿主进程执行三轮加载、求解、销毁和卸载。测试在销毁前保存线程句柄，在销毁返回后逐一查询退出状态，再检查 `FreeLibrary` 后的模块映射。执行步进的宿主线程一直保留到 DLL 卸载之后。

## 后续定位入口

在真实宿主回放中打开 `PPF_PHASE_STATS=1`，`solver.log` 末尾会给出各类接触遍历的累计计时。冻结基线的实际场景有 1,726 个顶点。一轮 20 步播放平均 179.55 ms，其中接触装配 85.60 ms。另一次全进程采样有 47 次装配，四类接触遍历合计 1,305 ms，边–边占 899 ms。下一步可以在边–边内核里分别测候选数量、过滤与窄相耗时。

最终 CPU Release 在 rigid140 回放中完成 20 次 advance，单次平均 109.75 ms，接触装配平均 45.45 ms。宿主呈现 19 帧，每帧 140 根骨骼的位姿均为有限值，退出码为 0。这是一轮播放采样，尚未测量可重复的性能变化。

本次闭环针对 Windows x64 CPU 的求解和播放。CUDA 路线需要 12.8 工具链。原始交接的逐提交历史、故障现场和旧构建命令可用 `git show 0da4431:HANDOFF-MMS-BRIDGE.md` 查看。模块接口、运行参数与历史读数见 [MMS 插件说明](mms/README.md)。
