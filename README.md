# PPF-Bone-MMS

上游项目 / Upstream · [st-tech/ppf-contact-solver](https://github.com/st-tech/ppf-contact-solver) → [keqingsdog/PPF-Bone](https://github.com/keqingsdog/PPF-Bone)

## 中文

PPF-Bone-MMS 是基于 [keqingsdog/PPF-Bone](https://github.com/keqingsdog/PPF-Bone)（源自 [st-tech/ppf-contact-solver](https://github.com/st-tech/ppf-contact-solver)）维护的分支，面向 **MikuMikuStudio (MMS)** 提供统一 `1.0` ABI 原生刚体物理后端插件（`MmsPPFBone.dll`）与稀疏多档 CUDA GPU 加速发行（`cu12` + `cu13`），同时完整保留原版 PPF-Bone 的 Blender 插件与求解器源码。

### 在 MMS 中安装与使用（Windows x64）

Release 提供 **4 个独立资产**，按需下载即可，无需捆绑庞大的内嵌 Python 环境：

| Release 资产 | 说明 | 适用环境 |
| :--- | :--- | :--- |
| `setup-gpu-env.bat` | **独立 GPU / CUDA 一键检测与部署脚本** | 任意 Windows x64（可先单独下载运行查看本机推荐档位） |
| `PPFBone-MMS-win64-cpu.zip` | **CPU 核心插件包**（`MmsPPFBone.dll` + CPU `ppf_mms_bridge.dll`） | **必选**；无独显机器仅下此包即可运行 |
| `PPFBone-MMS-win64-cuda-cu13.zip` | **CUDA 13.0+ 稀疏 GPU 扩展包**（`sm_75/86/89/90/100/120`） | 推荐 RTX 20 / 30 / 40 / 50 且 NVIDIA 驱动 ≥ 580 |
| `PPFBone-MMS-win64-cuda-cu12.zip` | **CUDA 12.x 稀疏 GPU 扩展包**（`sm_61/75/86/89/90/100/120`） | 适用 GTX 10（Pascal）或旧版 NVIDIA 驱动（≥ 528） |

#### 快速部署步骤

1. **先检测本机显卡与驱动**（推荐）：下载 `setup-gpu-env.bat` 双击运行，脚本会自动输出本机 GPU 架构（SM）、驱动支持的 CUDA 版本以及推荐下载的 GPU 扩展包名称。
2. **下载并解压到同一目录**：
   - 下载 `PPFBone-MMS-win64-cpu.zip`（必选）并解压，得到 `PPFBone\` 目录；
   - 如需 GPU 加速，下载第 1 步推荐的 `PPFBone-MMS-win64-cuda-cu13.zip` 或 `PPFBone-MMS-win64-cuda-cu12.zip`，解压到**同一目录**（生成 `cuda_tiers\cu13\` 或 `cuda_tiers\cu12\`）。
3. **一键部署 GPU 后端**：将 `setup-gpu-env.bat` 放在该目录根下双击运行，脚本会自动将匹配的 `ppf_mms_bridge_cuda.dll`、`libsimbackend_cuda.dll` 与 `cudart64_*.dll` 部署进 `PPFBone\`（也可使用 `--tier cu12|cu13|cpu` 手动切换，或加 `--setup-python` 检测并记录外置 Python 环境至 `PPF_ENV_CONFIG.json`）。
4. **安装到 MMS**：将配置好的 `PPFBone` 文件夹复制到 MMS 根目录下的 `PLUGINS\` 目录，启动或重启支持 `mms.physics.backend` 1.0 服务的 MMS。
5. **在 MMS 中启用与切换**：
   - 打开 MMS 菜单 **「物理运算 → 物理运算设置」**，将物理引擎切换为 **`PPF-Bone`**；
   - 在引擎设置面板中选择：
     - **求解器 (`solver`)**：`内置 Bullet`（`local`，轻量高帧率，贴近原版 MMD 手感）或 `上游 PPF`（`upstream`，IPC 防穿模 + 6DOF 弹簧完整求解）；
     - **计算设备 (`computeDevice`)**：部署 GPU 扩展包后自动解锁 **`CUDA`**（未部署时保持 `CPU` 可用，不影响无独显机器加载）；
     - **最大内部子步 (`maxSubsteps`)**：`1..8`（默认 `8`）。
   - 也可通过环境变量 `MMS_PPF_BRIDGE=1`、`MMS_PPF_DEVICE=cuda|cpu` 强制指定后端以便批处理或 A/B 测试。更多技术细节见 [MMS 插件说明](mms/README.md)。

---

### Blender 插件与上游 PPF-Bone 说明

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

PPF-Bone-MMS is a fork of [keqingsdog/PPF-Bone](https://github.com/keqingsdog/PPF-Bone) (derived from [st-tech/ppf-contact-solver](https://github.com/st-tech/ppf-contact-solver)) adding a unified `1.0` ABI native physics backend plugin (`MmsPPFBone.dll`) for **MikuMikuStudio (MMS)** with sparse multi-tier CUDA GPU acceleration (`cu12` + `cu13`), while preserving the upstream Blender add-on and solver sources.

### Using in MMS (Windows x64)

Each release publishes **4 standalone assets** (no bloated bundled Python required):

| Release Asset | Contents | Target Environment |
| :--- | :--- | :--- |
| `setup-gpu-env.bat` | **Standalone GPU / CUDA detector & tier deployer** | Any Windows x64 PC (run first to see which GPU pack fits your hardware) |
| `PPFBone-MMS-win64-cpu.zip` | **CPU core plugin** (`MmsPPFBone.dll` + CPU `ppf_mms_bridge.dll`) | **Required**; runs standalone on CPU-only machines |
| `PPFBone-MMS-win64-cuda-cu13.zip` | **Sparse CUDA 13.0+ GPU pack** (`sm_75/86/89/90/100/120`) | RTX 20 / 30 / 40 / 50 with NVIDIA driver >= 580 |
| `PPFBone-MMS-win64-cuda-cu12.zip` | **Sparse CUDA 12.x GPU pack** (`sm_61/75/86/89/90/100/120`) | GTX 10 (Pascal) or older NVIDIA drivers (>= 528) |

1. Download and run `setup-gpu-env.bat` to inspect your GPU architecture (SM), driver CUDA support, and recommended GPU pack.
2. Download `PPFBone-MMS-win64-cpu.zip` (required) and, optionally, the recommended CUDA pack (`cu13` or `cu12`), and extract them into the **same folder** alongside `setup-gpu-env.bat`.
3. Run `setup-gpu-env.bat` again to stage the matching CUDA DLLs into `PPFBone\` (supports `--check-only`, `--tier auto|cu13|cu12|cpu`, and `--setup-python` for external Python detection).
4. Copy the `PPFBone` folder into your MMS `PLUGINS\` directory and restart MMS.
5. In MMS **Physics Settings**, select **`PPF-Bone`**, then choose `local` or `upstream` solver and `CPU` or `CUDA` compute device (or override via `MMS_PPF_BRIDGE=1` and `MMS_PPF_DEVICE=cuda|cpu`).

---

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
