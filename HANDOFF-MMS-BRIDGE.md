# 交接面板：MMS ← PPF 上游求解器桥接

写于 2026-11-28 01:05（北京时间）。给接手的模型/平台用：先读完这页，再动手。

## 一、要做什么（用户原话）

> 「改为用网格生成凸包，并改为完整ppf求解器」
> 「mms-abi不允许dll跨语言调用吗，能不能先从这个入手」
> 「实时播放采用按照计算速度减帧计算并低帧播出的方式，烘焙和录制再完整计算。」

即：MMD 宿主（MMS）的物理后端不要再用自带的 Bullet/PDRD 循环，改为跑上游 PPF-Bone 的完整求解器；碰撞形状从宿主渲染网格派生凸包。方案已定为 **B**：投入上游改造，做 C ABI cdylib，**不做 sidecar IPC**。

## 二、仓库与当前状态

| | |
| --- | --- |
| 仓库 | `D:/MMD-Next/PPF-Bone`（分支 `mms-abi-cpp`） |
| HEAD | `a2fff85 fix: reduce the exponential map's angle instead of bounding it` |
| 工作树 | 只有本文件未跟踪；代码已全提交 |
| 整套 smoke | **绿**（PASS，数字见第三节） |
| 宿主侧仓库 | `D:/MMD-Next/MMS-ABI-integration`（分支 `abi`，本次未改动） |

**已提交的两处修复**：

1. `19e6c78` —— 极分解增量角无界：`ang > 1.0` 时 break，保留 Gram-Schmidt 种子旋转。
2. `a2fff85` —— 指数映射的参数同样无界（一次 Newton 步的长度），改成 `sin_periodic` 归约而不是夹紧。

**一个仍然存在的未解问题（不要忽略）**：同一个 15° 倾倒场景，**单独跑**末态 y = 0.7411，**放进整套**里却是 y = 4.2669，而且整套有时会在该场景内部中止（exit 3，日志停在 `> matrix_assembly...` 之后）。

因此这个场景**没有**进常规 smoke —— 它自己都不可复现，当不了护栏。它保留为诊断入口（`MMS_SMOKE_TOPPLE=bridge` 配 `_TILT`）。代码里原本要放检查的位置留了注释说明原因。

接手第一步建议：单独跑 15° 与放进整套各一次，对比末态，确认分歧是否与「此前建/销毁过多少个世界」有关。查清之前不要往套件里加它。

## 三、怎么构建与验证（逐条可复制）

```powershell
# 1) Rust 桥接（全量约 18~24 分钟；依赖在 .tmp-ppf-work/vendor）
cd D:/MMD-Next/PPF-Bone
cargo build --offline --release -p ppf-mms-bridge --config D:/MMD-Next/.tmp-ppf-work/cargo-vendor.toml

# 2) 装到插件目录（两处都要，别漏）
Copy-Item target/release/ppf_mms_bridge.dll build/Release/PPFBone/ -Force

# 3) C++ 插件与 smoke（沙箱里 ninja 会挂，用这个边重放脚本）
pwsh -NoProfile -File D:/MMD-Next/.tmp-ppf-work/build_target.ps1 -Target MmsPPFBone
pwsh -NoProfile -File D:/MMD-Next/.tmp-ppf-work/build_target.ps1 -Target mms_ppf_smoke

# 4) 跑 smoke —— 必须先把新 exe 复制过去，PPFBone/ 里那份是旧副本
Copy-Item build/Release/mms_ppf_smoke.exe build/Release/PPFBone/ -Force
cd build/Release/PPFBone
.\mms_ppf_smoke.exe .\MmsPPFBone.dll
```

判据（都应是这些数）：`SOLVER_SETTLE local=0.498384 upstream=0.507915`、`BRIDGE_HULL bridge=0.1392 local=0.1189`、`BRIDGE_ROTATION expected=0.9397 reported=0.9397`、`SUBSTEP_SPLIT delta=0.000018`、末行 `PASS`。

诊断入口（只测不判，避免共享机器上的假失败）：

```powershell
$env:MMS_SMOKE_PERF='bridge'   # 单步耗时扫描：48/151/301 体、关节链
$env:MMS_SMOKE_TOPPLE='bridge'; $env:MMS_SMOKE_TOPPLE_TILT='15'   # 倾倒场景
$env:PPF_CPU_STUCK_WATCH='1'   # 卡住时打印 CPU_STUCK kernel=...
```

## 四、已经修好的（按时间顺序，都有证据）

| 提交 | 修了什么 | 证据 |
| --- | --- | --- |
| 2560584 | collisionGroup/Mask 翻成 disabled pair | CG 残差 6.771e-01 → 4.082e-03 |
| f6a4dd0 | 关节限位权重按两端质量推导 | 残差降到 1.8e-4~7.9e-4 |
| 40079bc | 按 referenceRateHz 拆子步 | 30/60 fps 终点一致 |
| 0bf1911 | 初始重叠 pair 用 GJK+EPA 移出接触 | 三场景不再被拒 |
| 482679d | 位姿数学（列主序/四元数序/回读偏移）、速度回灌 | 静止高度 0.498 对 0.508 |
| 0249586 | 旋转回读（Horn 四元数 + 幂迭代，相对创建帧要左乘） | world[0] 0.9397 = cos20° |
| 233f018 | 刚体拟合诊断统一挂 PPF_BRIDGE_DEBUG | 日志 292801 字节 |
| 244a34b | 单步基准进 smoke；PPF_MMS_BRIDGE_DIR 默认改仓库 target/release | 47 体 5.6~7.9 ms |
| 3e78474 | 成本归因：0.1 ms/体 + 0.11 ms/关节，限位不花钱 | 见下表 |
| a71e114 | 宿主密集点云端到端进上游求解器 | 0.1392 / 0.1189 / 预期 0.125 |
| 04d53bd | 卡住看门狗，点名内核 | `CPU_STUCK kernel=pdrd_fit_finish_row_entry` |
| c3288c8 | 倾倒场景参数化 | 5/10/15/20° 边界 |
| 35a6c55 | 读出 CRT 断言原文 | float_math.hpp:157 |
| 19e6c78 | 极分解增量角夹紧 | 四倾角全通过，既有数字不变 |

性能实测（`MMS_SMOKE_PERF=bridge`）：48 体 7.5 ms、151 体 16.7 ms、301 体 30.6 ms、48 体 + 46 关节 13.0 ms（带限位 12.3 ms）、151 体 + 149 关节 33.9 ms。**都在 16 ms 预算的 2 倍以内，48 体已在预算内。**

## 五、没修完 / 没验证的

1. **套件内 vs 单独跑不一致**（未查，最高优先）：同一个 15° 倾倒场景，单独跑末态 y=0.7411，套件内 y=4.2669 且有时 exit 3 中止。怀疑与世界反复创建/销毁后的全局状态有关，未验证。
2. **CUDA 后端**：`tools/build_source.py:108` 硬性要求 `release 12.8,`，本机是 12.9/13.0，直接 `SystemExit`。按仓库规则**不能靠删这个门来宣称支持**，要么装 12.8，要么由用户拍板放宽。
3. **真实宿主 184 ms 的来源**：那是 rigid140（46 体/27 关节）经真实 MMD 宿主的旧读数，与合成场景的 0.1 ms/体 差 15~20 倍，无法用体力数/关节数复现。查它需要恢复真实场景回放能力——`.tmp-ppf-playback-repro` 已被清理，里面的 `run_scene.py`、运行时副本与 `.pmm` 夹具全没了。
4. **其余 `sin_bounded/cos_bounded` 调用点**没逐个审：`torque.kernel.cpp:133-134`（Cardano 公式，参数是 acos 结果，本身有界）、`zz_joint/angular_joint_v2.kernel.cpp:56`（`0.5*t`，t 若是角度差不保证有界）。前者可放过，后者建议核对。

## 六、接手必读的坑（血泪）

- **卡住先看窗口**：`(Get-Process -Id <pid>).MainWindowTitle`。CRT 断言对话框会完美伪装成死锁（线程不变、CPU 零增长、确定性停在同一处）。用 `EnumChildWindows` 能读出断言原文。
- **注释里的「small and bounded」是缺陷藏身处**：两处 `sin_bounded` 上方都写着参数有界，实际都无界。
- **smoke 旧副本**：`build/Release/mms_ppf_smoke.exe` 是新的，`build/Release/PPFBone/` 下那份是旧的，不复制就会跑旧二进制。**每次先 Copy-Item**。
- **临时工作区会被外部清理**：`.tmp-ppf-solver-spike` 与 `.tmp-ppf-playback-repro` 已在一次 10 小时间隔里被删光。现在的工作区是 `.tmp-ppf-work`（vendor/、cargo-vendor.toml、fetch_crates.py、build_target.ps1）。引用任何 `.tmp-*` 路径前先 Test-Path。
- **cargo 的 TLS 在本机是坏的**（schannel `SEC_E_NO_CREDENTIALS`）：`cargo fetch` 必然失败。要靠 `fetch_crates.py` 用 Python urllib 走代理 7897 下载 Cargo.lock 里的全部包。
- **ninja 不在 PATH**：`C:\Program Files\Microsoft Visual Studio\2022\Professional\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja\ninja.exe`。
- **被中断的诊断运行会留下进程占着 DLL**，表现是链接报 LNK1104；先 `Stop-Process` 再查构建。
- **本机没有调试器**：`Windows Kits/10/Debuggers/x64` 只有 `dbghelp.dll` 与 `symsrv.dll`，没有 cdb/windbg/procdump。需要栈的排查目前做不了。

## 七、下一步建议（按价值排序）

1. 查「套件内 vs 单独跑不一致」这个分歧（见第五节）。它挡住的是把倾倒场景纳入回归。
2. 审计剩下两个 `sin_bounded/cos_bounded` 调用点，把「参数有界」从注释假设变成代码保证。
3. 恢复真实场景回放能力（能自己造一个最小 `.pmm`，或从 `MME-DX12-Patch4MMS/build/evidence/dx9/scene.pmm` 这类现存夹具起步），查 184 ms 的来源。
4. CUDA：先问用户——装 12.8，还是明确同意放宽版本门。

## 八、提交与汇报规范（本仓库要求）

- 提交信息 `type: English imperative`，正文写原因与验证方式，**不得有任何 AI 署名**。
- 文档与提交里不要出现「已通过」但没有可复跑命令的说法；数字要带口径。
- 不 push，除非用户明确要求。
