# PPF-Bone

上游项目 / Upstream · [st-tech/ppf-contact-solver](https://github.com/st-tech/ppf-contact-solver)

## 中文

PPF-Bone 是由 keqingsdog 维护的独立骨骼物理分支与发行版。它基于 9 月 27 日（0927）源码及提交上游的错误修复，相关基线实际相当于 10 月 1 日（1001）的状态。

在 Blender 中为各骨骼创建刚体或软体代理，用父子关节连接骨链，并用跨骨链弹簧构建横向或斜向连接。骨骼代理可以与支持的 PPF 材料发生接触。插件提供场景传输、模拟预览、获取结果和烘焙动画的工作流。更多功能和开发背景见[分支说明](README_BONE_FORK.md)与[构建说明](BUILDING_BONES.md)。

### 安装和使用

**当前下载：** Blender 插件 **1.0.70**；Windows x64 求解器 **2026.11.30**。插件和求解器分别发版。

1. 下载并解压 [Windows x64 求解器 ZIP（CPU / CUDA）](https://github.com/keqingsdog/PPF-Bone/releases/download/solver-2026.11.30/PPF-Bone-Windows-CPU-CUDA-2026.11.30.zip)，其中包含便携 Python。
2. 下载 [Blender 插件 1.0.70 ZIP](https://github.com/keqingsdog/PPF-Bone/releases/download/v1.0.70/PPF-Bone-Blender-1.0.70.zip)。在 Blender 中使用“从磁盘安装”，然后在插件设置中将求解器路径指向上一步解压后的文件夹。
3. 配置骨骼代理和连接，传输场景并运行模拟，再获取结果和烘焙动画。

本分支发布的预编译求解器仅支持 Windows x64，目前没有 Linux 或 macOS 的预编译求解器。

### 本次更新

- 已传输的场景可用“更新远程参数”提交 CG 容差、已有 MMD 关节的角限位或弹簧等数值。服务复用已传几何重新构建，完成后点“运行”从头模拟。改过几何仍需完整传输。同一 Blender 会话里，重复传输可复用未改动的骨骼动作采样。[Blender 插件 1.0.70](https://github.com/keqingsdog/PPF-Bone/releases/tag/v1.0.70)
- 在支持的世界缩放与步长范围内，新 MMD 会话的关节限位刚度按刚体质量、惯量和名义步长设上限，轻小刚体的动作可能更柔。一个 60 帧 MMD 场景在 CG 容差 0.01 下，CPU 原生求解由 474.6 秒降至 84.8 秒，CUDA 由 340.8 秒降至 35.8 秒。已有会话续算沿用原策略。[Windows 求解器 2026.11.30](https://github.com/keqingsdog/PPF-Bone/releases/tag/solver-2026.11.30)

[下载 2026.11.30 求解器源码](https://github.com/keqingsdog/PPF-Bone/archive/refs/tags/solver-2026.11.30.zip)。

## English

PPF-Bone is an independent bone-physics fork and distribution maintained by keqingsdog. It starts from the September 27 (0927) source and a bug fix submitted upstream, with the relevant baseline effectively equivalent to the October 1 (1001) state.

In Blender, create rigid or soft proxies for individual bones, connect bone chains with parent-child joints, and add transverse or diagonal connections using cross-chain springs. Bone proxies can contact supported PPF materials. The add-on provides a workflow for transferring scenes, previewing simulations, fetching results, and baking animation. See the [fork overview](README_BONE_FORK.md) and [build notes](BUILDING_BONES.md) for more details.

### Installation and use

**Current downloads:** Blender add-on **1.0.70** and Windows x64 solver **2026.11.30**. The add-on and solver have separate releases.

1. Download and extract the [Windows x64 solver ZIP (CPU / CUDA)](https://github.com/keqingsdog/PPF-Bone/releases/download/solver-2026.11.30/PPF-Bone-Windows-CPU-CUDA-2026.11.30.zip), which includes portable Python.
2. Download the [Blender add-on 1.0.70 ZIP](https://github.com/keqingsdog/PPF-Bone/releases/download/v1.0.70/PPF-Bone-Blender-1.0.70.zip). In Blender, choose Install from Disk, then point the solver path in the add-on settings to the folder extracted in step 1.
3. Configure bone proxies and connections, transfer the scene and run the simulation, then fetch the results and bake animation.

Prebuilt solver releases from this fork support Windows x64 only. No prebuilt Linux or macOS solver is provided by this fork.

### What's new

- Use **Update Params on Remote** to change CG tolerance or an existing MMD joint’s angular limits or springs. The service rebuilds using the uploaded geometry. Choose **Run** to start a new simulation with the edited values. Geometry edits require a full transfer. Repeating a transfer in the same Blender session can reuse unchanged bone animation samples. [Blender add-on 1.0.70](https://github.com/keqingsdog/PPF-Bone/releases/tag/v1.0.70)
- At supported world scales and time steps, new MMD sessions cap joint-limit stiffness using rigid-body mass, inertia and the nominal time step. Light bodies can move more freely at their limits. In one 60-frame MMD scene at CG tolerance 0.01, CPU solve time fell from 474.6 to 84.8 seconds and CUDA from 340.8 to 35.8 seconds. Existing sessions resume with their saved policy. [Windows solver 2026.11.30](https://github.com/keqingsdog/PPF-Bone/releases/tag/solver-2026.11.30)

[Download the 2026.11.30 solver source](https://github.com/keqingsdog/PPF-Bone/archive/refs/tags/solver-2026.11.30.zip).

## License and attribution / 许可与署名

许可 / License: Apache-2.0 — [LICENSE](LICENSE). 原项目署名 / Original project credits: ZOZO, st-tech, Ryoichi Ando. 来源与署名 / Provenance and attribution: [NOTICE](NOTICE_BONE_FORK.md).
