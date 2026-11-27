# MMS 物理后端

`MmsPPFBone.dll` 是 Windows x64 原生插件。它通过 `mms.physics.backend` 服务接入 MMS，用 PPF 的 PDRD 算法求解刚性网格代理和关节。服务基础版本为 1.0；宿主提供 1.3 时插件可选消费步进时序属性，使物理轨迹不随播放帧率变化，并在实时播放/预览的重场景中按每步墙钟预算限制内部子步，避免拖动播放时钟。定帧录制、图片序列导出和离线烘焙走完整计算，不做实时降步。宿主提供 1.4 时插件还通过引擎设置表暴露计算设备和最大内部子步；提供 1.5 时 `create` 可以接收宿主提供的网格凸包点云。已有 PMX 2.1 软体由 MMS 内置引擎求解，可与宿主同步的刚体碰撞。

## 构建和安装

需要 Visual Studio 2022 的 x64 C++ 工具链、Windows SDK、CMake 3.24 或以上、Ninja，以及带 `include/mms/physics_backend.h` 的 MMS SDK 和 Bullet 3 源码。在仓库根目录的 **x64 Native Tools Command Prompt** 运行以下命令。

```powershell
cmake -S mms -B build -G "Ninja Multi-Config" -DCMAKE_TRY_COMPILE_CONFIGURATION=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

默认从同级的 `MMS-ABI-integration` 读取 `sdk/mms` 和 `third_party/bullet3`。源码位于其他位置时，在配置命令中传入 `-DMMS_SDK_DIR=<SDK目录>` 和 `-DPPF_BULLET_SOURCE_DIR=<Bullet源码目录>`。构建使用 C++20 和静态运行库，插件运行时只依赖 Windows 系统库。

将 `build/Release/PPFBone` 文件夹复制到宿主的 `PLUGINS` 目录，然后启动或重启支持该服务的 MMS 完整版。插件清单已嵌入 DLL。带新版菜单的 MMS 可在「物理运算 → 物理运算设置」的「物理引擎」下拉框中切换到 `PPF-Bone` 或内置引擎。重新启动 MMS 会按插件的启动逻辑再次选中 `PPF-Bone`。需要在下次启动禁用插件时，将 `io.github.keqingsdog.ppf-bone` 加入 `PLUGINS/config.json` 的 `disabledPlugins`。

## 支持范围

- 场景初始化时，从球、盒和 Y 轴胶囊生成闭合凸网格来表示原始刚体。球和胶囊使用多边形近似，地面保留解析平面；宿主提供网格凸包（服务 1.5）时改用宿主的点云。刚体的质量、惯量、骨骼驱动和碰撞组继续取自宿主。
- 六自由度弹簧关节保留两端的局部坐标系、锁定轴、限位、弹簧、阻尼和平衡点。关节和网格接触在同一 PDRD 刚体自由度上求解。支持关节相连刚体的碰撞排除、摩擦和恢复系数。
- BulletCollision 根据凸多面体生成接触点。插件调用 PPF 的 cubic 接触势能导数和 PDRD 刚体内核更新位姿和速度，MMS 负责把位姿写回骨骼。实时演算和烘焙使用同一个物理后端。该路径使用离散碰撞。
- 含有当前 MMS ABI 尚未提供给插件的关节类型的场景，由 MMS 内置引擎处理。

## 步进时序

MMS 每输出秒派发 `PhysicsRate` 个物理步。播放帧率从 30 fps 变为 60 fps 或 120 fps 时，每输出秒的步数不变，但每步覆盖的作者时间（`MmsPhysicsStepV1.seconds`）按帧率成比例变化。只按 `seconds` 决定子步数和速率相关常数的实现，会因此改变轨迹和每帧开销。

### 服务协商与能力位

- 插件启动时按 1.5、1.4、1.3、1.0 的顺序查询 `mms.physics.backend`。返回 minor >= 5 时额外声明 `MMS_PHYSICS_CAP_MESH_HULLS`（`1 << 9`）；返回 minor >= 4 时使用 `MmsPhysicsSolverWithSettingsV1` 注册，头部为 `{sizeof(MmsPhysicsSolverWithSettingsV1), 1, 4}`，并置 `MMS_PHYSICS_CAP_STEP_TIMING`（`1 << 7`）与 `MMS_PHYSICS_CAP_ENGINE_SETTINGS`（`1 << 8`）。
- 宿主只能回答 1.3 时沿用刚体注册表，头部 `{sizeof(MmsPhysicsSolverV1), 1, 0}`，只置时序能力位。1.0 宿主继续使用同一张刚体表，不声明可选能力。不探测 1.1 和 1.2：这两个版本没有定义时序或设置。
- 三个能力位都只影响宿主与插件之间的可选契约，不是场景能力，也不改变 create 契约。

### 扩展步进记录

声明能力后，宿主传入 `MmsPhysicsStepV1_1`，头为 `{64, 1, 1}`，基础字段与 `MmsPhysicsStepV1` 相同，追加以下字段：

| 字段 | 含义 |
| --- | --- |
| `timelineSpeed` | 每输出秒对应的作者秒数。30 fps 播放为 1，60 fps 播放为 2。 |
| `stepRateHz` | 每输出秒宿主派发的步数，等于宿主 PhysicsRate。 |
| `referenceRateHz` | 宿主参数校准参考率，按作者秒计，默认 60。 |
| `frameBudgetSeconds` | 宿主实时路径单个 FrameDriver 追赶段允许物理使用的墙钟秒数，当前 0.008。0 表示完整计算路径（定帧录制、图片序列导出、离线烘焙）：没有逐帧预算，按归一化的完整子步计算。 |

记录总长仍为 64 字节，`frameBudgetSeconds` 占用原保留字段所在的 offset 60。前三项满足墙钟步长 `seconds / timelineSpeed`、作者步率 `stepRateHz / timelineSpeed` 和不变式 `seconds / timelineSpeed = 1 / stepRateHz`。`base.seconds` 仍是作者秒步长。

### 子步归一

插件读取扩展记录前先校验：`h.minor >= 1` 且 `h.size >= sizeof(MmsPhysicsStepV1_1)`；`timelineSpeed` 有限且大于 0；`stepRateHz`、`referenceRateHz` 在 1..1000；`frameBudgetSeconds` 有限且在 0..1 之间（0 表示完整计算路径，合法）。任一条件不满足时退回只使用基础字段的旧路径。

校验通过时，子步数取以下两项的较大值，上限为引擎设置的 `maxSubsteps`（默认 8，见[引擎设置](#引擎设置)）：

1. 原有 travel 稳定性需求：按本步位移与最小几何特征的比例确定。
2. 参考率归一需求：`ceil(seconds * referenceRateHz - 1e-4)`。

内部步长 `dt = seconds / substeps`，用于加速度、阻尼、接触、摩擦和关节所有速率相关计算。默认 `referenceRateHz = 60` 时，30/60/120 fps 播放对应 1/2/4 个归一步，内部 dt 都是 1/60 作者秒（上限低于 4 时会被 `maxSubsteps` 截断）；同一作者时长在播放帧率变化时的轨迹和内部步数一致。

物理帧率已经高于参考率时（例如 120 Hz PhysicsRate 且 `referenceRateHz = 60`），每步 `seconds` 小于 1/60 作者秒，归一需求为 1，行为与旧实现一致，不会成倍增加子步。

### 实时子步预算

子步归一保证轻载时的轨迹一致，但重场景中 travel 稳定性需求和参考率归一需求都会把子步数抬高。实时播放时宿主每帧只给物理运算有限的追赶（catch-up）时间，求解器单步耗时超过该时间会钳住播放游标。扩展记录给出两个墙钟上限：

- `stepRateHz`：每输出秒的宿主步数，对应每步的墙钟长度 `1 / stepRateHz`。
- `frameBudgetSeconds`：实时路径单个 FrameDriver 追赶段允许物理使用的墙钟秒数（当前 0.008）。非零时它可能明显小于 `1 / stepRateHz`：301 体场景在 60 fps 播放时每步覆盖 1/30 作者秒，比 30 fps 播放的 1/60 步更贵，只按 `1 / stepRateHz = 16.6 ms` 设预算时追赶段仍然超时。

`frameBudgetSeconds = 0` 是完整计算路径（定帧录制、图片序列导出、离线烘焙），表示没有逐帧预算。此时每步预算为 `+inf`，子步数就是归一结果，求解器把整步完整算完。

实时路径取两者较小值作为每步预算：`wallBudget = frameBudgetSeconds > 0 ? min(1 / stepRateHz, frameBudgetSeconds) : +inf`。`nPace` 的除法结果在转换为整数前先夹紧到 `1..maxSubsteps`，因此 `+inf` 预算稳定得到设置的最大子步数，不会出现无限值到无符号整数的转换。

- 每个 timed step 用 `std::chrono::steady_clock`（Windows 上基于 QPC）测量墙钟耗时，按 `0.8 × 旧值 + 0.2 × 新值` 维护 EMA；首个样本直接作为初值，不与零混合。
- 每子步成本估计为 `EMA / 上一步子步数`。没有样本时不做限制。
- 预算内可负担的子步数 `nPace = clamp(floor(wallBudget × 0.85 / costPerSubstep), 1, maxSubsteps)`。
- 最终子步数为 `clamp(min(normalized, nPace), 1, maxSubsteps)`：精度只降不升，永远至少 1 个子步。

0.85 的系数作用在实时预算上，为宿主侧其他开销和墙钟测量误差留出余量。降级顺序是先放弃参考率归一多出的子步（30 fps 播放时通常没有这部分），再削减 travel 稳定性余量；每一步的 `dt` 随子步数上调，接触和关节仍按同一套速率相关计算出解。

负载轻时 `nPace` 达到上限 8，不小于 normalized，最终子步数就是归一结果，轨迹与没有预算限制时相同。`stepRateHz` 是宿主的 PhysicsRate，不随播放帧率变化，因此饱和时任意播放帧率下每墙钟秒的内部子步数和物理开销被限制在同一预算内；不饱和时仍由参考率归一保持同一作者时间的轨迹。

该机制只在收到合法扩展记录且 `frameBudgetSeconds > 0` 时生效。旧记录（`{48, 1, 0}`）和字段非法的扩展记录走旧路径；`frameBudgetSeconds = 0` 的完整计算路径按归一子步全量计算，不做实时降步。首个 timed step 尚无成本样本，使用完整子步数，因此结果与同参数旧记录一致。

### 旧宿主与回退

- 未查询到 1.3 的宿主不会收到扩展记录：插件不声明 `MMS_PHYSICS_CAP_STEP_TIMING`，step 记录仍为 `{48, 1, 0}`，子步仅由 travel 稳定性决定，其他行为与本版本之前相同。
- 未查询到 1.5 的宿主不会收到扩展场景：create 仍传入 `MmsPhysicsSceneV1`（`{40, 1, 0}`），全部刚体使用原始形状代理。
- 宿主声明 1.3 并传入扩展记录时，字段非法仍退回同一条旧路径。
- 旧路径在播放帧率变化时轨迹不同：60 fps 播放的 `seconds = 1/30` 被当作一个内部步长积分，与 30 fps 播放的 1/60 步长不等价。

### 一致性边界

- 轨迹与开销一致的前提是宿主按 ABI 传入扩展记录，并且 `seconds / timelineSpeed = 1 / stepRateHz` 成立。插件不读取播放帧率，也不自行推导作者时间轴。
- 归一后的内部 dt 以 `referenceRateHz` 为目标值。当 `seconds * referenceRateHz > maxSubsteps` 时，允许的最大子步也无法达到 1/referenceRateHz 的作者步长，dt 由上限决定；默认参考率与 `maxSubsteps = 8` 下只有单步作者时长超过 8/60 s 才会发生。
- 插件消费宿主按 `referenceRateHz` 归一后的 `erp`、`cfm`；软体阻尼由 MMS 内置引擎处理，插件内不再重新归一。
- 宿主改变 PhysicsRate 会改变每输出秒步数，因此同一段作者动画在实时演算中的墙钟时长随 PhysicsRate 变化。这是宿主配置行为，不属于插件偏差。
- 实时预算的下限是 1 个子步。若重场景中单个子步的耗时已超过墙钟预算，播放滞后仍会发生，插件不再继续降低精度；此时应降低宿主 PhysicsRate 或减少求解刚体。
- `frameBudgetSeconds = 0` 的完整计算路径（录制、导出、离线烘焙）没有逐帧追赶压力，预算为 `+inf`，不做实时降步；只有实时播放/预览传 0.008 并启用预算。

## 引擎设置

宿主提供 `mms.physics.backend` 1.4 时，注册的求解器表追加 `settingsSchema` 和 `applySettings`，由宿主在「物理运算设置」面板渲染并持久化。能力位 `MMS_PHYSICS_CAP_ENGINE_SETTINGS`（`1 << 8`）只在 1.4 宿主上声明；其他宿主继续使用刚体注册表，不暴露设置。

### 设置项

`schemaVersion = 1`，包含两项：

| id | 类型 | 默认 | 取值 |
| --- | --- | --- | --- |
| `computeDevice` | enum | `cpu` | `cpu` 可用；`cuda` 标记为 `available: false`，本构建没有 CUDA 求解后端。 |
| `maxSubsteps` | int | 8 | 1..8，单次 step 内部允许的最大子步数。 |

`maxSubsteps` 替换求解器内部的固定上限，同时作用于 travel 稳定性需求、参考率归一需求和实时预算的 `nPace` 上限；超过该值的子步数一律截断到设置值，最低仍为 1。宿主确认设置后立即对现有世界生效，不需要重建场景。

### applySettings

`applySettings` 接收宿主持久化的 JSON 对象，解析有界（最多 4096 字节），不引入额外依赖：

- `NULL` 或空字符串：恢复默认值（`cpu`、8）。
- `{"computeDevice":"cpu","maxSubsteps":1..8}`：接受并保存；未出现的键保持当前值。
- `computeDevice` 为 `cuda`：返回 `MMS_E_UNSUPPORTED`，不改动任何已保存值。
- 非法 JSON、错误的类型或越界的 `maxSubsteps`：返回 `MMS_E_ARGUMENT`，同样不改动已保存值。
- 未知键按 JSON 值跳过，便于宿主以后扩展 schema。

## 网格凸包

宿主提供 `mms.physics.backend` 1.5 且求解器声明 `MMS_PHYSICS_CAP_MESH_HULLS`（`1 << 9`）时，`create` 收到 `MmsPhysicsSceneV1_1`，头部为 `{56, 1, 1}`，基础字段与 `MmsPhysicsSceneV1` 相同，追加：

| 字段 | 含义 |
| --- | --- |
| `hullCount` | 凸包条目数量。 |
| `hulls` | `MmsPhysicsBodyHullV1` 数组，每项含 `bodyIndex`、`pointCount` 和 `points`。 |

`points` 是刚体局部空间的 `pointCount * 3` 个 float，坐标系与场景初始状态的位姿一致；位姿本身仍来自宿主状态。数组只在 `create` 调用期间由宿主持有，插件不保存指针。

### 凸包构建

- 对每个条目建立 `btConvexHullShape`，顶点按宿主点云顺序加入，`margin` 取自刚体的 `MmsPhysicsBodyV1::margin`。点云超过 32 个点时先做密集点云简化（见下一条）。
- 密集点云（`pointCount > 32`）先用 Bullet `btShapeHull` 求精确凸包；若凸包顶点仍超过 64，再用确定性最远点采样保留 64 个代表顶点，最后按同样的 `margin` 建立接触形状。简化只改变接触形状的顶点预算，`feature` 和 `radius` 始终由原始点云计算，避免接触宽度与 CCD 位移随简化漂移。`btShapeHull` 失败、顶点少于 4 或简化形状创建失败时退回完整点云凸包。
- 接触宽度和 CCD 位移用的几何量改由点云 AABB 推导：`feature` 为最小半轴长（不小于 `1e-4`），`radius` 为相对刚体局部原点的包围球半径。
- 平面刚体不使用点云，继续使用解析平面；指向平面的条目被忽略。
- 以下情况退回该刚体原来的球/盒/胶囊代理：条目缺失、`pointCount < 4`、点云在容差内共点/共线/共面（协方差行列式相对自身尺度接近 0），或凸包构建失败。
- 同一次 `create` 中同一个 `bodyIndex` 出现多次时，第一条生效，后续条目被忽略。

### 校验

`create` 对凸包列表做结构校验，任一失败返回 `MMS_E_ARGUMENT` 且不创建世界：`bodyIndex` 小于 `bodyCount`；`pointCount` 不超过 65536；`pointCount > 0` 时 `points` 非空；所有坐标有限。

未声明该能力或宿主低于 1.5 时 `create` 仍收到 `MmsPhysicsSceneV1`（`{40, 1, 0}`），全部刚体使用原始形状代理，行为与之前版本一致。

## 上游求解器桥接（实验，默认关闭）

除内置的 PDRD 刚体循环外，插件还可以把整个场景交给上游 PPF 求解器（`ppf_mms_bridge.dll`，由 `crates/ppf-mms-bridge` 以 C ABI 导出）。该路径默认关闭，只有设置环境变量 `MMS_PPF_BRIDGE=1` 时才尝试；不设置时行为与本版本之前完全相同，仍走本地 Bullet/PDRD 循环。

`plugin.json` 通过 `nativeDependencies` 声明 `ppf_mms_bridge.dll`，构建时把它链接为导入库并复制到 `build/Release/PPFBone`。插件与桥之间只传 C ABI 的 POD 记录，不跨模块传 STL 容器、C++ 对象或异常。

### 场景映射

| MMS 输入 | 桥接表示 |
| --- | --- |
| `MmsPhysicsBodyHullV1` 点云 | `btShapeHull` 求凸包三角网格，顶点变换到世界坐标后交给 `PpfMmsBodyDescV2` |
| 无点云的盒 / 球 / Y 轴胶囊 | 盒用 8 顶点 12 三角形；球和胶囊先采样再求凸包 |
| 平面 | 桥只接受闭合网格，平面表示为贴着表面下方的薄板 |
| `MmsPhysicsJointV1` | `PpfMmsJointSpring6DofV1`，含每轴模式、弹簧、阻尼、平衡点与限位权重 |
| `disableLinkedCollision` | `PpfMmsCollisionPairV1`，随 `ppf_mms_create_v2_with_pairs` 在创建期安装 |
| 每步速度 / 力 | `PPF_MMS_INPUT_VELOCITY` / `PPF_MMS_INPUT_FORCE`（力是单步速度冲量，见桥头文件的语义说明） |

桥的 root 通道要求被驱动刚体是自由的 PDRD 刚体，并且是某个已启用关节的父端。满足条件的运动学刚体在创建时以自由刚体传入并注册为 root，之后每步通过 `ppf_mms_update_root_motion_v1` 跟随宿主位姿；不满足条件的运动学刚体按静态钉在初始位姿。

桥返回的是每个刚体的质心位姿，不是 MMS 传入的原点变换。读回时用刚体局部质心偏移把质心还原成原点；非动态刚体直接回显宿主传入的位姿，满足宿主对非动态刚体必须保持位姿的要求。

### 当前状态

已用宿主 ABI 1.5 的真实场景验证到创建阶段：`rigid140`（46 个刚体、27 个关节）能整场经桥创建，46 个刚体全部转成凸包刚体，27 个关节按 `SOFT_INSTALL rows=27 bodies=46` 安装。

首步曾长期被上游求解器拒绝（PCG 在一万次迭代上限内不收敛，相对残差 0.68 至 0.05）。定位到两处映射问题后已能通过：

1. **碰撞掩码没有翻译**。MMS 每个刚体带 Bullet 的 `collisionGroup` / `collisionMask`，MMD 靠它把同骨骼、相邻头发段、布料层的刚体互相排除；桥的 ABI 只有显式 disabled-pair 表，逐刚体一对一映射会让所有 pair 都参与碰撞。翻译后首步残差从 6.771e-01 降到 4.082e-03。
2. **限位权重是固定值**。限位权重是刚度（N/m、Nm/rad），固定的 200000/2000 只对一种质量尺度成立：约一公斤的刚体在 dt = 1/60 下 `k*dt^2/m` 约 55，远超显式积分稳定界 2。改为按两端质量推导 `k = 0.01*(m_a+m_b)/dt^2` 后收敛，残差 1.8e-4 至 7.9e-4，低于求解器容差 1e-3。

真实宿主上连续五次 `rigid140`（46 刚体、27 关节）运行均无 CG 失败、无宿主拒绝、无回退。

### 时序归一

桥接路径按服务 1.3 的约定把宿主的作者步长除以 `referenceRateHz`：一步 1/30 作者秒在 60 Hz 参考率下拆成两个 1/60 子步，和本地求解器一致。拆分后根通道的质心位姿在两个子步之间插值，不会整步提前跳到位。实时路径再用实测单步耗时按 `frameBudgetSeconds` 收子步，完整计算路径（`frameBudgetSeconds = 0`）保持全部子步。

smoke 用落地高度做判据：8 × 1/30 与 16 × 1/60 落点差在有拆分时正好为 0，去掉拆分后是 0.0433，因此这条断言是真的会失败，不是恒真。

### 初始重叠的 pair

上游求解器拒绝「某个 contact pair 一开始就落在自己的 contact offset 以内」的步：barrier 没有分离方向可作用，该 pair 也带不了力。MMD 恰恰经常这样摆：头发、裙摆、饰件的刚体按邻近骨骼摆在互相重叠的位置，作者期待 Bullet 那种「先不管、后面自然推开」的行为。

adapter 在创建时用 GJK + EPA 穿透求解器在世界坐标凸包上测一遍（先用 AABB 排除），把真正重叠的 pair 加进 disabled 表。这类 pair 一开始就互相穿透，barrier 永远解不开，移出接触与「允许已相交」的授权等价。

实测（同一二进制、同一场景，改前 → 改后）：

| 场景 | 改前 | 改后 |
| --- | --- | --- |
| rigid140（46 体） | 15 次 advance 后被拒 | 全程无拒绝 |
| Miku（181 体） | 23 次 advance 后被拒 | 全程无拒绝 |
| Rin（301 体） | 7 次 advance 后被拒 | 全程无拒绝 |

按 Bullet 的 pair filter（只有一侧有逆质量才生成接触）整类排除非动态 pair 也能消掉拒绝，但实测会让 rigid140 12 次里 3 次 CG 失败，所以判据是「是否真的重叠」，不是「是否都非动态」。

**但该路径仍不能替代本地循环**：CPU 后端单步耗时 1 至 3 秒，远慢于实时播放的 16 ms 预算。原因是每步约 21 万次 kernel dispatch——46 个刚体、27 个关节，每次 advance 约 9 个 Newton 步、每次约 160 次 PCG 迭代，每轮迭代都要重新派发整套 kernel。CPU 后端逐次调用函数指针，这个数量级下就是秒级。

默认仍走本地求解器；场景不支持、桥缺失或桥返回失败时打印 `MMS_PPF_BRIDGE fallback: <原因>` 到 stderr 并回退。要达到实时，需要换 CUDA 后端或压低 dispatch 数量，二者都还没做。

### 怎么选中上游求解器

引擎设置（服务 1.4）里有 `solver` 一项：`local`（默认，内置 Bullet/PDRD）或 `upstream`（完整 PPF 求解器）。设置面板改完即生效，下一次创建世界时按新值选路。

环境变量 `MMS_PPF_BRIDGE=1` 仍然强制上游，A/B 与诊断照旧可用。两者是「或」的关系。

宿主把每引擎的设置持久化在 `data/settings.json` 的 `physicsEngineSettings` 段，按引擎显示名（本插件是 `PPF-Bone`）分键，并在首次建世界前回放。

实测（不设任何环境变量，只把 `{"solver":"upstream"}` 写进持久化设置）：桥接报告 `MMS_PPF_BRIDGE active` 两次、5 次 advance、无 CG 失败、无宿主拒绝；把这段设置去掉再跑，桥接报告 0 次，仍走本地求解器。

### 位姿与速度的约定（踩过的坑）

宿主的 `MmsPhysicsStateV1.world` 是**列主序**，元素 (r, c) 在 `4c+r`，平移在 12/13/14。adapter 里所有变换辅助函数都必须按这个布局写，包括 `InvertRigid`、`Multiply16`、`TransformPoint3`：它们曾经按行主序写，于是 `InvertRigid` 把逆平移写进 3/7/11 又把这三格清零，逆矩阵退化成「只有旋转、没有平移」，动态刚体的世界位置因此变成作者值的两倍（孤立盒子一帧：1.00→1.9973、4.00→7.9973、8.00→15.9973）。宿主 `ValidateOutput` 只查正交归一、有限、非动态保持位姿，位置数值不校验，所以「无拒绝」并不能证明刚体站对了地方。

四元数是 **`(w, x, y, z)`**，和桥接的 `rotation_world_wxyz` 一致。按 `(x, y, z, w)` 读会把单位四元数读成绕 x 轴半圈。

桥接报告的**旋转是相对创建帧的**，不是绝对的：`Scene::from_bridge` 把静止形状存成世界坐标，拿它和当前顶点做刚体拟合，得到的是「从创建时刻起转了多少」，t=0 时为单位四元数。绝对位姿要由 adapter 用创建时的变换左乘上去。桥接原先直接输出常量单位四元数，动态刚体因此永远轴对齐；现在 `BridgeSession::body_rotation` 用 Horn 四元数法（幂迭代取最大特征向量，无需 SVD）算这个增量。

桥接输出的 `linearVelocity` 恒为 0。宿主会把这个 0 回灌成下一步的输入速度，而速度是**覆盖式**的，于是每步都从静止重新开始：落体表现为恒定 0.163 m/s 漂移，正好是每步一帧重力。adapter 现在从报告的位置差分出速度，并且只在宿主真的改过这个值时才转发覆盖。

判据用「两个后端对同一场景给出相同的静止高度」：盒子从 4 落到 0.25 高地板，本地 0.498、上游 0.508。这个断言抓到了上面全部三个缺陷。

### 上游求解器已验证到什么程度

下面每一条都有对应的 smoke 断言或诊断可复跑，不是「跑过一次就算」。

| 能力 | 判据 | 结果 |
| --- | --- | --- |
| 宿主点云进入上游求解器 | 512 点球面云压扁到 1/5 高，`MMS_BRIDGE_HULL` | 桥接 0.1392、本地 0.1189，解析预期 0.125；若忽略点云退回球图元会是 0.525 |
| 位姿正确（位置/旋转） | 盒子作者 20° 倾斜自由落体，`MMS_BRIDGE_ROTATION` | `world[0]` 0.9397 = cos20° |
| 速度不被钉死 | 盒子落地静止高度，`MMS_SOLVER_SETTLE` | 本地 0.498、上游 0.508 |
| 作者步按参考率消费 | 8×1/30 与 16×1/60 两种播放，`MMS_SUBSTEP_SPLIT` | 差 1.8e-5 |
| 静态体 + 动态体、密集接触 | 47 至 301 体堆叠，`MMS_SMOKE_PERF` | 7.5 / 16.7 / 30.6 ms 每步，跑得完 |
| 关节 | 47 体 46 关节的链（自由与带限位） | 13.0 / 12.3 ms 每步，跑得完 |
| 运动学根通道 | `CheckBridgeKinematicRoot` | 每步根位姿被跟随 |
| 初始重叠的刚体 | `CheckBridgeOverlap` | 移出接触后正常前进 |

**明确不成立的一条**：细长刚体绕棱接近平衡地翻倒时，求解器会中止或挂起（见下）。这是目前唯一已知会让进程消失的场景类别。
### 一个已修复的缺陷：极分解增量角无界

**现象**（修复前）：0.2 × 1.5 × 0.2 的盒子倾斜 15° 落到 8 × 0.5 × 8 地板上，走桥接时进程在前 60 至 90 步之间「死掉」——退出码 3，最后输出 `PDRD_FIT_RUN_ENTER`（`step.rs:2402` 的调用点），没有断言输出也没有 panic 文本。本地求解器同场景 150 步正常翻倒。

所以缺陷在求解器的刚体拟合里，不在宿主、也不在 adapter 的回读路径：回读在 `step()` 返回之后才跑，日志已经死在它内部。

两条路径对这个场景的运动本身也不一致：第 30 步时盒子在本地还基本直立（upright 0.9611），走桥接已经翻了 60°（0.4877）。记录在案，未解释。

该场景不能放进 `mms_ppf_smoke` 的常规用例（会杀掉进程），改由 `MMS_SMOKE_TOPPLE=local|bridge` 单独跑：

```
MMS_SMOKE_TOPPLE=local  mms_ppf_smoke.exe MmsPPFBone.dll   # 跑完并打印 MMS_TOPPLE ... survived
MMS_SMOKE_TOPPLE=bridge mms_ppf_smoke.exe MmsPPFBone.dll   # 停在某一步，不再前进
```

倾角与盒高可以参数化（`MMS_SMOKE_TOPPLE_TILT` 单位是度、`_HALF` 是半高，默认 15 与 0.75），扫出来是这样：

| 倾角（半高 0.75） | 结果 |
| --- | --- |
| 5° | 150 步跑完，r 还立着（y 0.7622、upright 0.6203） |
| 10° | 第 90 步之后停止（y 0.5974、upright 0.3512） |
| 15° | 第 60 步之后停止（y 0.6438、upright 0.3884） |
| 20° | 150 步跑完，完全翻倒（y 0.1078、upright −0.0503） |

三个判据把方向钉住了：①**确定性**——`RAYON_NUM_THREADS=1` 停在同一位置、同样的 y 与 upright，所以不是线程竞争；②**与激烈程度无关**——20° 最激烈却通过；③两次失败都落在 upright≈0.35~0.39，也就是盒子绕棱翻倒、接近平衡的那段持续接触。终止形态中止（退出码 3）和挂起（一个进程跑了 11 分钟只烧 1.09 秒 CPU）都出现过。

卡住的是哪一个内核，现在能直接读出来。设 `PPF_CPU_STUCK_WATCH=1` 后，CPU 后端会记录当前正在派发的内核名，另起一个看门狗线程每两秒采样；某个内核超过 5 秒没返回就打印一行，每个卡住的派发只报一次：

```
CPU_STUCK kernel=pdrd_fit_finish_row_entry seconds=5
```

所以缺陷落在 `pdrd_fit_finish_row_entry`——刚体拟合的第三趟，按 body 逐个写 `PdrdRigidState`，本场景只有 2 个元素、走串行路径。

再往下不是无限循环，也不是普通阻塞：卡住时进程 36 个线程、CPU 在 10 秒内**零增长**（1.125 → 1.125），主窗口标题是 `Microsoft Visual C++ Runtime Library`。**它停在 CRT 的断言对话框上等人点按钮**，所以在编辑器里表现为「卡死」。把对话框的子控件文本读出来，断言原文是：

```
Assertion failed!
Program: ...\PPF-Bone\build\Release\PPFBone\ppf_mms_bridge.dll
File: D:\MMD-Next\PPF-Bone\crates\ppf-cts-solver\src\kernels/float_math.hpp
Line: 157
Expression: fabsf(x) <= float(BOUNDED_LIMIT) && "fmath::sin_bounded called with an unbounded argument"
```

也就是说：`fmath::sin_bounded` 收到了超过 7 的参数。`pdrd_rigid.kernel.cpp` 里这个调用是极分解的增量角 `0.5 * ang`，而 `ang = |on| / (|od| + 1e-9)`——`od` 是旋转与协方差的点积，在**接近半圈**的反极点附近趋近于零，1e-9 的 epsilon 挡不住，`ang` 可以任意大。同一文件第 187 行的注释正好在讨论这个反极奇点。所以缺陷是「极分解增量角没有夹紧」，不是并发、也不是迭代不收敛。

**修法**：`pdrd_rigid.kernel.cpp` 里那个迭代在 `ang > 1.0` 时直接 `break`，保留 Gram-Schmidt 种子给出的旋转。判据是「增量跑飞说明除法的分母丢了，不是刚体真的转了那么远」——种子本来就在极分解附近，此时继续更新只会把刚体甩到任意位置。

修完四个倾角全部跑完 150 步，且原来通过的两个场景几乎不变：

| 倾角（半高 0.75） | 修复前 | 修复后 |
| --- | --- | --- |
| 5° | 通过（y 0.7622、upright 0.6203） | 相同 |
| 10° | 第 90 步后停住 | 150 步通过（y 0.9888、upright 0.6457） |
| 15° | 第 60 步后停住 | 150 步通过（y 0.7411、upright 0.6046） |
| 20° | 通过（y 0.1078、upright −0.0503） | 通过（y 0.1079、upright −0.0471） |

smoke 的既有数字全部不变：`SOLVER_SETTLE` 0.498 / 0.508、`BRIDGE_HULL` 0.1392 / 0.1189、`BRIDGE_ROTATION` 0.9397、`SUBSTEP_SPLIT` 差 1.8e-5。

同一个缺陷还有第二个现场：`pdrd_exp_so3` 里 `sin_bounded(a)` 的参数是一次 Newton 步的长度，剧烈接触时同样无界。那里改成 `sin_periodic(a)`（并取 `sin_periodic(a + π/2)` 作余弦）——指数映射本身就按周期定义，用归约比夹紧更符合语义：极大的增量会自然衰减到单位旋转。

**这个场景没有进常规 smoke**，原因记在这里免得别人再加一遍：同一个 15° 倾倒场景，单独跑（`MMS_SMOKE_TOPPLE=bridge`）末态 y = 0.7411，放进整套里却是 y = 4.2669，而且整套有时会在该场景内部中止（exit code 3，日志停在 `> matrix_assembly...` 之后）。一个自己都不可复现的场景，当不了任何东西的护栏，所以它保留为诊断入口，直到这个分歧查清。

**两条没生效的改道路子**记下来免得重试：插件侧与 `ppf-mms-bridge` crate 里各调一次 `_set_error_mode(_OUT_TO_STDERR)`，对话框照旧——断言发生在编译内核那批 TU 自己的 CRT 实例里，从别的模块设这个模式到不了它。要压制得在那批 TU 里加静态初始化；更根本的做法是把触发断言的值修掉，这次就是后者。

两边用各自的引力通道：本地求解器吃每刚体的 force（mass 2 × -9.81 = -19.62），桥接用自己的重力向量。不给本地这条力，它根本不动，对照就失去意义。

CPU 后端的逐次派发诊断（`CPU_DISPATCH`、`CPU_LAUNCH`、`CPU_RUN_ENTER/EXIT`）现在只在设置 `PPF_CPU_TRACE=1` 时输出：这些行每次派发要写 4 至 5 行 stderr，而一步有 21 万次派发，打开时会把单步从 1 至 3 秒拖到 5 至 20 秒。

## 诊断（默认关闭）

以下环境变量只增加日志或提供 A/B 对照；不设置时物理行为与之前版本完全一致。两者都在创建世界时读取；简化开关在构建每个宿主凸包时读取。

- `MMS_PPF_TIMING=1`：启用 QPC 计时。每步追加一行到 `%TEMP%\mms_ppf_timing_<pid>.log`，也可用 `MMS_PPF_TIMING_PATH` 指定文件：
  `step=<n> substeps=<k> stepMs=<f> contactMs=<f> solveMs=<f>`。
  世界销毁时追加汇总：
  `summary steps=<n> avgStepMs=<f> minStepMs=<f> maxStepMs=<f> avgContactMs=<f> avgSolveMs=<f> hullBuildMs=<f> hulls=<n> hullVertexTotal=<n> hullVertexMax=<n>`。
  关闭时不做 QPC 调用，也不创建或追加日志文件。
- `MMS_PPF_HULL_SIMPLIFY=0`：关闭密集点云的 `btShapeHull` 简化，作为 A/B 对照；不设置或为非 0 值时保持默认的简化行为。该开关只改变接触形状的顶点预算，物理参数与其他默认路径不变。
- `MMS_PPF_BRIDGE=1`：创建世界时优先尝试上游求解器桥接，失败或场景不支持时回退本地循环并打印原因。该变量不是开关某个优化，而是选择另一条求解路径，默认关闭。
- `MMS_SMOKE_TOPPLE=local|bridge`：只跑倾倒诊断场景并退出，用于复现上面那条中止/挂起。不属于常规 smoke 断言。
- `MMS_SMOKE_TOPPLE_TILT=<度>`、`MMS_SMOKE_TOPPLE_HALF=<半高>`：改倾倒场景的倾角与盒高，默认 15 与 0.75。
- `MMS_SMOKE_PERF=bridge|local`：跑单步耗时扫描并退出（48/151/301 体的堆叠，加 47 体带 46 关节的链），打印 `MMS_PERF … avg=<f>ms`。只测不判——共享机器上做墙钟断言只会制造假失败。
- `MMS_PPF_DIAG_POSE=1`：每一步为每个刚体打印 `MMS_POSE body=<i> pos=… cl=… off=… out=…`，以及创建时的 `MMS_CREATE … invT=…`。位姿翻倍那类缺陷就是靠这两行定位的。
- `PPF_BRIDGE_ROT_DIAG=1`：桥接侧打印 `ROT_DIAG body=… start=… count=… rest_len=…` 与拟合出的四元数。
- `PPF_CPU_STUCK_WATCH=1`：CPU 后端记录当前派发的内核名，看门狗每两秒采样，超过 5 秒未返回就打印一次 `CPU_STUCK kernel=… seconds=…`。用来把「卡在某处」缩到具体内核。

## 测试

`mms_ppf_smoke` 从构建产物加载真实 DLL，验证注册和卸载、独立世界、宿主位姿同步、网格接触和过滤、摩擦与反弹、线性与角度关节，以及受运动学刚体驱动的 12 刚体链。测试同时启动一个 1.3 宿主，断言注册的 capabilities 含 `MMS_PHYSICS_CAP_STEP_TIMING`，并用同一作者时长构造两种播放帧率：`timelineSpeed = 1` 时每步 1/60 秒、共 60 步，`timelineSpeed = 2` 时每步 1/30 秒、共 30 步。两种输入在有接触反弹的场景中终点位置与速度一致；不读取时序属性的旧记录在同一场景中偏差明显更大，但该对照不作为失败条件。实时预算的决策另用纯函数断言：`frameBudgetSeconds = 0`、负数和 NaN 时 `StepWallBudget` 返回 `+inf`（完整计算、无实时预算），`PacedSubsteps(+inf, …)` 夹紧到 `maxSubsteps`（默认 8）；正数帧预算与 `1 / stepRateHz` 取小；0.85 预算系数、向下取整、1..`maxSubsteps` 夹紧、无样本保留最大子步和 0.8/0.2 成本 EMA 一并覆盖，均不依赖墙钟。为避免调度抖动，归一比较使用 `frameBudgetSeconds = 0` 的完整计算路径，只检验参考率归一；实际帧预算边界由纯函数覆盖。时序路径还断言首个 timed step（无成本样本，带 8 ms 帧预算）与旧记录结果相同、`frameBudgetSeconds = 0` 时 timed 路径与旧记录逐步一致。非法扩展记录（含越界 `frameBudgetSeconds`）回退旧路径另做断言。全部旧记录（`{48, 1, 0}`）断言继续通过。测试最后启动一个 1.4 宿主：断言注册表的头部与 `MMS_PHYSICS_CAP_ENGINE_SETTINGS` 能力位；schema 同时包含 `computeDevice` 与 `maxSubsteps`、CUDA 标记为不可用、子步上限范围 1..8；CPU 与 `maxSubsteps` 被接受并通过确定性场景的位置差验证 travel 上限与参考率归一截断；CUDA 返回 `MMS_E_UNSUPPORTED` 且保持旧值；NULL 与空字符串恢复默认；非法 JSON、错误类型和越界值返回 `MMS_E_ARGUMENT` 且不改动已保存值。最后启动一个 1.5 宿主：断言 `MMS_PHYSICS_CAP_MESH_HULLS` 能力位；扩展场景用高瘦盒点云替换球体代理，通过静止高度验证凸包生效；旧场景、共点云与共面云回退原始球代理；平面刚体即使收到条目仍保持解析平面；同一刚体的重复条目以第一条为准；越界 `bodyIndex` 与非有限坐标返回 `MMS_E_ARGUMENT`。密集点云用例用 512 点的球面点云断言接触形状顶点数不超过 64，并以静止高度验证简化后的球面接触；该断言通过 DLL 的只读诊断导出 `MmsPPFBoneTestLastHullVertexCount` 读取，该导出不属于物理服务 ABI。诊断用例另断言：默认不生成计时文件；设置 `MMS_PPF_TIMING=1` 与 `MMS_PPF_TIMING_PATH` 后写入 30 步的 step 行和含 `steps=30`、`avgStepMs`、`hullBuildMs` 等字段的 summary；设置 `MMS_PPF_HULL_SIMPLIFY=0` 时同一 512 点云保留完整点云（顶点数大于 64）。

用 MMS 加载原始 Sour Rin 的 187 个刚体和 273 个关节，验证 121 帧实时演算和物理烧录。另用带裙摆软体的版本验证 MMS 内置软体与 PPF-Bone 刚体共存。
