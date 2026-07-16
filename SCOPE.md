# mjwarp flex deformation plugin scope

本文档记录一个不 fork `mujoco_warp` 的外部插件方向：在 mjwarp 已有 flex 统一求解管线之上，补足布料/薄壳抓取和装袋场景需要的富接触与永久折痕能力。

## 目标

构建闭源插件 `mjwarp-flexdeform`，通过 `import mujoco_warp` 复用上游实现，而不是维护 fork。插件应让 `flexcomp` 布料在 mjwarp 的统一求解器中参与机器人、刚体、flex 接触和 flex 边约束的同一步求解。

## 已有基础

mjwarp flex 已经具备可复用的主干：

- `passive.py::_flex_elasticity` 将各向同性 FEM 弹性力累加到 `qfrc_spring_out`，并将阻尼累加到 `qfrc_damper_out`。
- `passive.py::_flex_bending` 已实现弹性弯曲力，并将其累加到 `qfrc_spring_out`。
- `collision_flex.py::_write_flex_contact` 会把 flex 接触写入标准接触数组，并填充 `contact_flex_out` / `contact_vert_out`。
- `collision_flex.py::flex_narrowphase` 已处理 flex 与若干 primitive 几何的接触，但会跳过非 sphere、capsule、box、cylinder 的几何类型，因此 mesh-flex 接触仍是缺口。
- `bvh.py::refit_flex_bvh` / `_compute_flex_bvh_bounds` 已维护 flex 的 BVH bounds，可作为自碰撞 broadphase 的基础。
- 上游 README 仍将 flex-flex collisions 和 `selfcollide` 列为未支持能力。

## 必做缺口

### 1. Flex 自碰撞

现状：上游 README 明确 flex-flex collisions 和 `selfcollide` 未支持；现有 flex 窄相主要面向 flex 与外部几何体，不生成 flex 顶点/边对 flex 三角/边的自碰撞接触。

插件工作：

1. midphase：复用 flex BVH 产生候选 vertex-triangle (VT) 与 edge-edge (EE) 对。
2. topology filter：过滤共享顶点、同三角形、相邻边/面等拓扑邻接，避免把材料连续性当作碰撞。
3. narrowphase：实现点-三角、边-边最近距离，以 `flex_radius` / thickness / margin 判定命中。
4. contact write：命中后写入标准 contact buffer，并填充 flex/vertex 标识，使约束装配和求解器自动接管。

这是最大工作量和最大风险点，尤其是薄壳快速运动时的穿隧问题。

### 2. Mesh-flex 接触

现状：现有 flex 窄相会跳过非 sphere、capsule、box、cylinder 几何，因此 mesh 夹爪不能直接和 flex 布料接触。

插件工作：

1. 对夹爪等 mesh 几何实现 flex 三角/顶点 vs mesh 的窄相。
2. 优先复用 mjwarp 现有 convex/GJK/SDF 相关基础设施；若目标 mesh 非凸，则通过凸分解、SDF 或外部近似逐步支持。
3. 短期可用 primitive 近似夹爪，先验证抓取流程，再替换成 mesh 窄相。

### 3. 塑性弯曲 / 永久折痕

这是塑料袋形状保持的核心项。塑料袋并不必须依靠几何体积守恒来维持形状；实际工程中更关键的是塑性弯曲，也就是让边的静止二面角随屈服而更新，从而留下永久折痕。

插件工作：

1. 将每条弯曲边的 rest dihedral angle 放在插件伴随状态中，而不是写入 mjwarp `Data`。
2. 在弯曲力 kernel 中使用可变 rest angle 计算弹性回复力，继续累加到 `qfrc_spring_out`。
3. 在弯曲力后追加 plastic update kernel：当 `|theta - theta_rest|` 超过屈服角时，使 `theta_rest` 按速率朝当前 `theta` 推进。
4. 通过参数暴露屈服角、塑性速率、硬化/软化策略和最大永久角变化。

## 体积 / 气压模型调查结论

结论：**体积或气压模型不是塑料袋形状保持的必需项**。对当前“抓取/装袋/留下褶皱”的目标，第一优先级仍然是自碰撞、mesh-flex 接触和塑性弯曲；体积/气压只应作为“密封袋、充气袋、气球感”这类附加现象的可选模块。

调查依据：

- 薄壳/布料的主流建模把材料响应分成 membrane/stretching 与 flexural/bending 两类能量；离散薄壳模型中，弯曲能量直接由当前二面角与参考二面角的差定义，而不是由封闭体积定义。
- 薄壳塑性文献也把塑性状态表示成应变的内部变量；对弯曲部分，离散状态可以是角度变化，并在每个时间步做 plastic update。这与“更新 rest dihedral angle 留下折痕”的插件路线一致。
- PBD/XPBD 系统通常把 dihedral/isometric bending constraint、edge-edge/point-triangle collision constraint、volume constraint 列为不同约束族；volume constraint 是可组合约束，不是布料或塑性弯曲成立的前提。
- 气球/充气体论文会显式使用 distance + volume constraint 或压力/反作用力来表达 inflation/deflation；这说明体积/气压适用于“内部空气主导形状”的对象，而普通开口塑料袋、揉皱袋子的永久形状主要由弯曲塑性、接触和摩擦决定。

因此插件默认路线应为：

1. **默认关闭 volume/pressure**，不把体积漂移作为核心验收指标。
2. **优先实现塑性二面角**：每条弯曲边维护插件侧 `theta_rest_plastic`，屈服后朝当前 `theta` 更新。
3. **只在场景需要“被空气撑起”时启用 volume/pressure**：例如密封袋、抽真空/充气袋、气球、需要近似内部空气不可压缩的闭合薄壳。
4. **若实现 volume/pressure，也做成独立模块**：计算闭合壳体积与参考体积/目标压力的偏差，把惩罚力作为额外被动力累加到 `qfrc_spring_out`，并允许 per-flex 开关和刚度配置。

判定规则：如果袋口开放、空气可快速进出，或者任务只要求被抓取、折叠、装入物体并保留褶皱，则不需要体积/气压；如果袋体被封口、需要鼓包、抽吸、气囊式抗压或流固耦合近似，则需要可选体积/气压模块。

## 插件结构约束

- 不 fork 上游；只通过公开 Python API 和少量可选上游 hook 接入。
- 新参数以 flexcomp 名称为 key 放在插件配置层，XML 可保持不变。
- 自碰撞 buffer、塑性 rest angle、可选体积/压力状态放在插件伴随状态对象中。
- 自碰撞接触可能显著增加 `d.contact` 使用量，运行前需要保守增大并固定 `nconmax`，以保持 CUDA Graph 捕获友好。
- 所有 kernel 按 world 维度批量执行，避免破坏 mjwarp 的 `nworld` 并行模型。

## 验收阶梯

1. 单片布料自碰撞不把拓扑相邻面误报为碰撞。
2. 布料快速折叠时 VT/EE 接触能显著减少自穿。
3. primitive 夹爪可抓起袋口；随后替换为 mesh 夹爪接触。
4. 反复揉捏/提起后，袋子通过塑性二面角留下永久折痕。
5. 同一场景扩展到多 world 批量运行，并保持固定 buffer、无动态分配、可图捕获。

## 参考资料

- Gingold et al., “A Discrete Model for Inelastic Deformation of Thin Shells”：薄壳塑性可通过塑性应变状态与 plastic update 表达，离散弯曲塑性可存角度变化。https://cims.nyu.edu/gcl/papers/secord2004sds.pdf
- Grinspun et al., “Discrete Shells”：离散薄壳弯曲能量基于当前二面角与参考二面角之差；改变参考二面角可表达折痕/塑性形变。https://www.multires.caltech.edu/pubs/Shells.pdf
- InteractiveComputerGraphics PositionBasedDynamics：dihedral/isometric bending、edge-edge/point-triangle distance、volume constraint 是可组合但相互独立的约束族。https://github.com/InteractiveComputerGraphics/PositionBasedDynamics
- Kim, “Physically plausible balloon dynamics via position-based constraints and geodesic-weighted forces”：气球/充气场景使用 distance + volume constraints 与气流反作用力，适合作为可选气压模块的参考，而非普通开口塑料袋的必需项。https://journals.plos.org/plosone/article?id=10.1371/journal.pone.0348597

## 非目标

- 不从零实现完整布料引擎。
- 不把体积守恒作为塑料袋形状保持的必要条件。
- 不改写 mjwarp 的统一求解器。
