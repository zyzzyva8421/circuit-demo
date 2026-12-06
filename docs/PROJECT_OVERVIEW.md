# circuit-demo 项目概览与改进方向

> 基于 Qt + ELK 布局引擎的电路原理图自动布局/绘制项目，核心目标是把 Java ELK layered 布局算法完整移植到 C++ 并获得可与之对比/竞争的布局质量。

---

## 一、项目结构

```
circuit-demo/
├── main.cpp                  # 程序入口：Qt 应用 + 命令行布局模式
├── mainwindow.cpp/.h         # Qt 主窗口：画布渲染、交互（约 930 行）
├── circuitgraph.h            # 核心数据结构 CircuitGraph / CNode / CEdge（约 890 行）
├── netlistparser.h           # SPICE-like 网表解析器（头文件实现）
│
├── src/elk/                  # ★ ELK 布局引擎（C++ 移植核心）
│   ├── elk.hpp               # 布局入口 applyElkLayout() 声明
│   ├── elk_types.hpp         # 基础类型（ElkNode, ElkEdge, Port, Point 等）
│   ├── elk_graph.hpp/.cpp    # ElkGraph / LGraph 数据结构
│   ├── elk_layered.hpp/.cpp  # 分层布局算法：分层、交叉最小化、BK 放置、正交路由
│   ├── elk_circuit_layout.hpp/.cpp  # 电路图适配层：电路网表 → ELK 图 + 布局主流程
│   ├── elk_circuit_adapter.hpp      # 网表 → ElkGraph 转换
│   ├── elk_node.hpp / elk_port.hpp / elk_edge.hpp / elk_shape.hpp / elk_lgraph.hpp
│   └── ...                   # ELK 数据模型头文件
│
├── test_*.cpp                # 多个测试可执行文件（见下表）
│
├── layout_script.js          # elkjs 运行时脚本（JS 版 ELK，用于对比基线）
├── reproduce_elk.json / run_repro.js / test_placement_only.js  # elkjs 复现/对比工具
│
├── *.v                       # 测试网表：test_circuit.v, complex.v, deep_hierarchy.v,
│                             # aes_cipher_top.v, onehot16.v, ge2.v, eqne.v, timescale.v,
│                             # 1_2_yosys.v（OpenROAD 输出的大网表）等
│
├── run.sh                    # 主程序运行脚本（带超时/内存保护）
├── run_regression.sh         # 回归测试脚本（内置网表）
├── run_regression_tiered.sh  # 分层回归：tiny/small/medium/large/xlarge 五档
├── benchmark_all.sh / benchmark_quality.sh  # 基准/质量对比脚本
│
├── regression_baseline/{tiny,small,medium,large}/  # 各档回归基线快照
├── regression_reports/       # 分层回归报告（Markdown）+ trend_history.csv 趋势
├── regression_snapshots/     # 指标快照
├── regression_tiered.conf    # 分层回归配置
│
├── CMakeLists.txt            # 构建配置（ELK_SOURCES 统一源文件列表）
└── PLAN.md                   # 完整 Java→C++ 移植计划（含各 Phase 细节）
```

## 二、核心模块说明

### 1. 数据流

```
netlistparser.h ──► CircuitGraph (circuitgraph.h)
                          │  elk_circuit_adapter.hpp（网表→ELK 图）
                          ▼
                    ElkGraph (elk_graph.cpp)
                          │  applyElkLayout()（elk_circuit_layout.cpp 主流程）
                          ▼
        ┌──────────────┬───────────────┬──────────────┐
        ▼              ▼               ▼              ▼
  分层 (layering)  交叉最小化      BK Y坐标放置     正交路由
  (elk_layered)    (barycenter/   (4-pass median,   (hyperedge segment,
                   transpose/     Brandes-Koepf)    依赖图+slot 着色)
                   greedy switch)
                          │
                          ▼
             布局结果写回 CircuitGraph（节点坐标、边 bend points）
                          │
                          ▼
              Qt 画布渲染（mainwindow.cpp） / 指标计算（test_metrics.cpp）
```

### 2. 各测试程序用途

| 程序 | 用途 |
|------|------|
| `circuit-demo` | 主程序：Qt 界面显示布局结果 |
| `test_regression` | 回归主测试：hard invariants（重叠/穿模/断线）+ soft metrics，已多线程化 |
| `test_metrics` | 计算 C++ 布局的质量指标（交叉数、边长、绕路率、拥塞等） |
| `test_metrics_elkjs` | 计算 elkjs（JS 参考实现）的同类指标，用于对比 |
| `test_compare_elk` | C++ vs elkjs 逐项对比（坐标、拐点、交叉数） |
| `test_1_2_yosys` | 专门验证 OpenROAD 的 1_2_yosys.v 大网表 |
| `test_simple_check` | 快速基础正确性检查 |

### 3. 回归体系

- **硬性不变量**（必须为 0，失败即退出非 0）：
  `instanceOverlaps`、`inputXVariants`、`outputXVariants`、`leftViolations`、`rightViolations`、`brokenEdges`、`badConnectivity`、`wirePassesInstance`、`wireOverlapPairs`
- **软指标**（相对基线 >5% 变差即 FAIL）：交叉数、总边长、绕路率 P50/P90/P95/Max、拥塞、清晰度等
- **分层回归**（`run_regression_tiered.sh`）：按网表规模分五档，xlarge 直接跑 OpenROAD 大设计（swerv_wrapper、ariane136、bp_quad），捕获只在规模下才出现的问题（O(N²) 超时、栈溢出、内存峰值）

## 三、Place 算法详解（Y 坐标 + X 坐标）

> **注意两套实现并存**：真正生效的主路径是 `applyElkLayout()`（[elk_circuit_layout.cpp](src/elk/elk_circuit_layout.cpp#L437)），其中 BK 放置实现为 `runBkPass`；[elk_layered.cpp](src/elk/elk_layered.cpp#L1160) 中的 `brandesKoepfPlace` 是独立的"参考移植"（`elk::layout()` 流水线用，未接入电路图，`orthogonalRoute` 还是占位符）。两者算法逻辑一致，但参考版多了 type-1 conflict 的**近似**实现。

### 3.1 整体流程

```
交叉最小化后的层序
      │
      ▼
① 物化 BK dummy 节点（长边拆出的零尺寸节点，__bk_dummy_<edgeIdx>_<step>）
      │
      ▼
② runBkPass × 4（TopDown/BottomUp × LeftToRight/RightToLeft，std::async 并行）
      │
      ▼
③ 4 pass 结果做 balanced median 合并 → 初步 Y 坐标
      │
      ▼
④ 后处理：bkVerticalStretch=1.25 垂直拉伸 + 同层防重叠扫描
      │
      ▼
⑤ 端口放置（placePorts）+ 模块端口按远端连接 Y 重排
      │
      ▼
⑥ X 坐标：layerX 两遍累加（路由前粗算 / slot 分配后精算）+ 层内水平居中
```

### 3.2 BK 4-pass median 放置（Brandes–Koepf）

标准的 BK 算法分 5 步：markConflicts → verticalAlignment → insideBlockShift → horizontalCompaction → 选布局。本项目的实现如下。

#### ① markConflicts（type-1 conflict）— 仅参考版有，且为近似

[elk_layered.cpp](src/elk/elk_layered.cpp#L325) 的 `bk::markConflicts`：
- 需要 ≥3 层才执行；
- 遍历中间层，对每个节点**只取左邻居的第一个**判定 inner segment 区间 `[k0, k1]`（标准算法会遍历所有邻居对）；
- 层内不在 inner segment 上的节点，凡其左邻居位置落在区间外即标记该边为 conflict（`markedEdges` 集合）；
- **⚠️ 近似实现**：只检查每个节点的第 1 个左邻居，`k1` 初始化为层大小-1，未遍历全部相邻段对。

**主路径 `runBkPass` 完全没有 markConflicts**（type-1 conflict 未处理，与 PLAN.md 自述一致）。

#### ② verticalAlignment（4-pass median 对齐）

4 个 pass 由 `HDirection × VDirection` 组合生成：RIGHTDOWN / RIGHTUP / LEFTDOWN / LEFTUP。

伪代码（主路径 [elk_circuit_layout.cpp](src/elk/elk_circuit_layout.cpp#L1463)，参考版 [elk_layered.cpp](src/elk/elk_layered.cpp#L397) 相同逻辑）：

```
layerOrder ← 按 hdir 决定（RIGHT 正序 / LEFT 反序）
for L in layerOrder:
    adjLayer ← hdir==RIGHT ? L-1 : L+1
    vdir==UP 时节点列表反转，r ← +∞；否则 r ← -1
    for v in 层L的节点:
        if align[v] != v: continue            # 已在块中，跳过（即 unmark）
        neighbors ← hdir==RIGHT ? 前驱 : 后继（仅限 adjLayer）
        d ← |neighbors|；lo ← (d-1)/2；hi ← d/2   # 双中位数
        vdir==UP 时交换 lo/hi，从高到低尝试；DOWN 从低到高
        for mi in [lo, hi]:
            if align[v] != v: break            # 已对齐即终止
            u ← neighbors[mi]
            if edge ∈ markedEdges: continue    # type-1 conflict 跳过（仅参考版）
            if 单调性: DOWN 要求 ui > r；UP 要求 ui < r
            align[u] = v; root[v] = root[u]; align[v] = root[v]
            r ← ui; break                      # 每节点只对齐一个 median 邻居
```

- **median 选择**：`lo=(d-1)/2, hi=d/2`（下/上中位数），UP 方向从高到低、DOWN 从低到高逐个尝试，第一个满足条件即对齐；
- **blocker（阻断点）语义**：无显式 blocker 数据结构，由**单调性约束**（`ui > r` / `ui < r`）+ `align[v]==v` 检查隐式实现——`r` 记录本层已处理邻居位置，阻止块交叉；
- **⚠️ 差异**：标准 BK 的 type-2/3/4 conflict 与 Class 2/3/4 边标记均未实现。

#### ③ insideBlockShift（块内偏移）

沿块环（`align[]` 指针链）遍历（参考版 [elk_layered.cpp](src/elk/elk_layered.cpp#L657)，主路径 [elk_circuit_layout.cpp](src/elk/elk_circuit_layout.cpp#L1525)）：

```
innerShift[next] = innerShift[curr] + (srcPort.anchorY - tgtPort.anchorY)
```

无端口时退化为 `高度/2`。主路径用**真实端口 Y**（`p.y + p.height/2`），且 LEFT 方向取反。

#### ④ horizontalCompaction（水平压缩）

参考版 [elk_layered.cpp](src/elk/elk_layered.cpp#L795)，主路径 [elk_circuit_layout.cpp](src/elk/elk_circuit_layout.cpp#L1569)：
- 先算每块 `blockSize`（块内节点高度和）与 `od`（是否全为 dummy）；
- 递归 `placeBlockRec(rootIdx)`：沿块环对每个节点找同层上/下邻居（vdir 决定），先递归放置邻居块，再按约束累加 `max/min`：
  - DOWN：`blockY[neighbor] + innerShift + height + sep ≤ blockY[my] + innerShift`
  - UP：反向约束
  - `sep` = dummy 邻接 ? 0 : `nodeSpacingY`（参考版 10.0 / 主路径 60.0）
- 最终 `y[node] = blockY[root] + innerShift[node]`，整体平移到 `minY ≥ 0`；
- **⚠️ 差异**：标准 BKCompactor 用 sink/shift 双类两趟压缩，这里用单一递归 + 记忆化（`std::set placed`）近似；`su`（straighten）字段已声明但从未赋值。

#### ⑤ 选布局（balanced median 合并）

[elk_layered.cpp](elk_layered.cpp#L1108) 的 `bk::createBalancedLayout` / 主路径 [elk_circuit_layout.cpp](src/elk/elk_circuit_layout.cpp#L1662)：
- 计算每个 pass 的 Y 跨度，DOWN pass 对齐顶（`shift = minY[基准]-minY[i]`），UP pass 对齐底；
- 每节点取 4 个平移后 Y 的**中位数**（第 2、3 小值的平均）作为最终 Y；
- `produceBalancedLayout = true` 硬编码（走 median 合并而非选最小高度布局）。

#### ⑥ 主路径特有后处理

1. `bkVerticalStretch = 1.25` 垂直拉伸（注释称匹配 Java ELK 的 Y 自然分布）；
2. 同层相邻节点防重叠前向/后向扫描（以 `nodeSpacingY` 保证不重叠）；
3. BK dummy 的 Y 记入 `dummyYByStep`，供路由阶段使用。

### 3.3 端口放置

[elk_circuit_layout.cpp](src/elk/elk_circuit_layout.cpp#L1787) 的 `placePorts`：
- **输入/输出端口**：按"连接节点在 orderIndex 中的平均位置"（barycenter）排序，然后垂直堆叠：`y 从 0 起，间隔 = 节点高 + 25.0`；
- **模块内端口重排**（L1817–1885）：按侧边分组，同侧端口按"远端连接节点 Y"（`portFarEndY`）排序；WEST/EAST 侧用 `portSpacing = node->height/(端口数+1)` 等距重排；NORTH/SOUTH 端口归位到边。

### 3.4 X 坐标（水平方向）

**未使用 Brandes–Koepf 水平算法**（PLAN.md 自述 ❌），采用两遍 `layerX` 累加：

- **第一遍**（路由前粗算，L602–635）：
  ```
  gapWidth(L) = max(minGap, 2*edgeNodeSpacingBL + (edgesPerGap[L]-1)*edgeEdgeSpacingBL)
  layerX[L] = Σ gapWidth(0..L-1)
  ```
  参数：`edgeEdgeSpacingBL=10.0`、`edgeNodeSpacingBL=10.0`、`minGap=60`；`edgesPerGap[L]` 为跨越间隙 L↔L+1 的**边数**。
- **第二遍**（slot 分配后精算，L2371–2386）：
  ```
  gapWidth(L) = max(minGap, 2*edgeNodeSpacingBL + (slotsPerGap[L]-1)*slotEdgeSpacingCompact)
  ```
  用 `slotsPerGap[L]`（路由阶段算出的槽数）替换边数，`slotEdgeSpacingCompact = 6.0`（压缩间距以逼近 Java ELK 的 gap 宽度）。
- **层内水平居中**：`n->x = layerX[L] + 0.5*(layerWidths[L] - n->width)`，`layerWidths[L]` = 层内最大节点宽。

### 3.5 已知差异小结（vs 标准 BK / Java ELK）

| 项 | 本项目 | 标准/Java |
|----|--------|-----------|
| type-1 conflict | 主路径无；参考版近似（仅查首邻居） | 完整遍历 inner segment |
| type-2/3/4 + Class 2/3/4 | ❌ 未实现 | 有 |
| X 坐标 | `layerX` 两遍累加 | Brandes–Koepf 水平算法 |
| 压缩 | 单递归 + 记忆化 | sink/shift 双类两趟 |
| 垂直拉伸 | `bkVerticalStretch=1.25`（特有） | 无 |
| 同层防重叠 | 前后向扫描（特有） | 由 BK 天然保证 |

## 四、Route 算法详解（正交路由）

> 主路由代码 [elk_circuit_layout.cpp](src/elk/elk_circuit_layout.cpp#L2070) 至文件尾。`elk_layered.cpp` 中的 `orthogonalRoute` 仍是占位符（[L1358](src/elk/elk_layered.cpp#L1358)）。

### 4.1 完整流程

```
① 路由顺序：routeEdges 稳定排序（span 升序 → 源层 → 目标层 → 端点 Y 中点 → 指针）
      │
      ▼
② 端口引出 stub（sourceAnchor / targetAnchor）
      │
      ▼
③ 每层间隙 GapSeg 建模（每条边在每个穿越间隙生成一个段）
      │
      ▼
④ HyperEdgeSeg 分组（同 源节点×源端口 的多扇出边共享超边段）
      │
      ▼
⑤ 依赖图构建（critical vs normal conflict 加权比较）
      │
      ▼
⑥ 环打破（三色 DFS，关键边反转保留）
      │
      ▼
⑦ slot 分配（按 startCoord 排序 + first-fit 区间着色，最优）
      │
      ▼
⑧ 水平段 bus lane X 坐标（startPos + slot*6.0，clamp 到间隙内）
      │
      ▼
⑨ 垂直段逐边路由（按边类型分 5 分支）+ 模块碰撞修复
```

### 4.2 各步骤细节

#### ① 路由顺序
`routeEdges` 稳定排序（L2062）：**短边先路由、占据中央通道**，长边后路由绕外侧。

#### ② 端口引出（stub）
锚点 `sourceAnchor`/`targetAnchor`（L318/L357）：有命名端口的取端口中心（EAST 加 `port.width`，NORTH/SOUTH 贴边）；无端口时 input port 取右侧中点、output 取左侧中点、NetJoint 取中心。

#### ③ GapSeg 建模
`struct GapSeg {edgeIdx, step, inY, outY}`（L2089）。每条边按 `span` 在每个穿越的间隙 L 生成一个段：中间间隙的 `inY/outY` 由源/目标锚点 **Y 线性插值**，端点间隙用真实锚点 Y。

#### ④ HyperEdgeSeg 分组
`struct HyperEdgeSeg`（L2132）。按 `(源节点, 源端口)` 分组（L2146–2176），同源端口的多扇出边共享一个超边段；`startCoord/endCoord` = 组内所有 in/out 坐标的 min/max。

#### ⑤ 依赖图构建（critical vs normal conflict）
L2198–2269，`useTwoTier = (n ≤ 100)`：
- **两 tier 模式**（小/中间隙）：`evalOrdering(a,b)` 对 a 区间内穿过的 b 端点坐标计数，按距离分级：
  | 距离 d | 级别 | 权重 |
  |--------|------|------|
  | `d < critThresh (1.2)` | **critical** | +100 |
  | `d < confThresh (3.0)` | 接近 | +10 |
  | 其余 | 普通 | +1 |
- 决策规则（L2243–2258）：**关键边单向强制**（`critAB && !critBA` → a→b）；`critAB && critBA` 歧义跳过；否则比较权重；再按 `startCoord` 破平。
- **大间隙降级**（n > 100）：回到简单交叉数比较（`countCross`），避免 O(n²·m) 开销。

#### ⑥ 环打破
`dfsBreak` 三色 DFS（L2273）：发现回边 `u→v` 时——
- 若是 **critical 边且无反向边**：**反转保留**（`dag2[v].push_back(u)`），保住关键约束；
- 否则直接删除回边。

⚠️ 非 Tarjan，也非标准 ELK 的"删最多边"启发，是"DFS 删边 + 关键边优先"。

#### ⑦ slot 分配（first-fit 区间着色）
L2293–2325：按 `startCoord` 升序扫描，维护活动段列表——先剔除 `endCoord < lo` 的过期槽，收集已用槽号集合，取**最小空闲槽号**。区间图着色的 first-fit 保证**槽数 = 最大重叠数（最优）**。`slotsPerGap[L] = maxSlot+1` 存档。

#### ⑧ 水平段（bus lane）X 坐标
L2371–2412：`startPos = 左层右边界 + edgeNodeSpacingBL(10)`；`segX = startPos + slot * slotEdgeSpacingCompact(6.0)`，clamp 到间隙内。存入 `laneXByGapSeg[(L, edgeIdx, step)]`。

#### ⑨ 垂直段路由（按边类型 5 分支，L2539 主循环）

| 边类型 | 路径形状 | 说明 |
|--------|----------|------|
| **直线捷径**（端点 Y 差 < 0.5） | 直接连线 | 经 `findSafeHorizontalChannelY` 验证无冲突 |
| **span=1 前向** | `start → (gX,sY) → (gX,tY) → end` 4 点 | `gX` = 槽位 X（无槽则 `gapMidX`） |
| **span>1 前向（bus 路由）** | `start → (gX1,sY) → (gX1,busY) → (gX2,busY) → (gX2,tY) → end` | busY 三候选取优（见下） |
| **span=1 后向** | 同前向 4 点 | 走共享间隙 |
| **span>1 后向** | 经 `backChannelX` 右侧环形通道 | `backwardLaneCounter % 24` 分配 24 条并行通道之一 |

**busY 三候选取优**（L2761–2770）：对 mid / start / end 三个候选 Y 分别调用 `findSafeHorizontalChannelY` 求安全值，再取"到端点垂直距离之和"（`|startY-y|+|y-endY|`）最小者；随后经 `countVCross`（垂直段穿越计数）+ `isSafe`（模块 + 占用水平段双检查）在 ±60·step 候选内最小化穿越。

**模块碰撞修复**（L2825–2880）：`countPolylineModuleCollisions`（margin=2.0）> 0 时，用 `buildRepairPath` 生成顶/底/中间 Y 的备选路径，按 `collisions*100 + bends` 打分取优。

### 4.3 障碍物避免

- **`findSafeHorizontalChannelY`**（L245）：`conflictCountAt(y)` = 模块相交数（经 `ModuleNodeIndex` Y 索引预过滤，O(log N + k)）+ 与占用水平段在 `trackGap` 内且 X 重叠数（`SortedHSegs` 区间查询）。preferred 无冲突直接用；否则 ±`delta·step` **最多 120 步**找第一个零冲突，否则记录最少冲突位置。
- **`findSafeVerticalChannelX`**（L179）：对称逻辑，±**80 步**。
- **`chooseVerticalChannelX`**（L1947）：加权评分——模块碰撞 100、邻近垂直段 5、跨水平段 3；在 ±80·step 内取最低分且最近者（后向边通道微调用）。
- **空间索引**：`ModuleNodeIndex`（按 yMid 的 multimap，`maxHalfH = 高/2+4`）、`SortedHSegs`（按 y 排序）。
- **大图开关**：`skipExpensiveRouteOpts = routeEdges.size() > 10000`，跳过全部精细搜索与占用记录。

### 4.4 全局路由参数汇总

| 参数 | 值 | 含义 |
|------|----|----|
| `nodeNode` / `nodeNodeBetweenLayers` / `portPort` | 60.0 / 60.0 / 10.0 | 节点间距 / 跨层间距 / 端口间距 |
| `routeStep` | `max(8, portPort)` = 10 | 搜索步长 |
| `trackGap` | `max(20, routeStep*2)` = 20 | 并行轨道最小间距 |
| `lanesPerGap` | `clamp(60/max(8,20), 2, 6)` = 3 | 每间隙通道数（当前未实际消费） |
| `backwardLaneWindow` | 24 | 后向环形通道数 |
| `edgeNodeSpacingBL` / `edgeEdgeSpacingBL` | 10.0 / 10.0 | 边-节点 / 边-边间距（第一遍 gap 用） |
| `slotEdgeSpacingCompact` | 6.0 | slot 间距（第二遍 gap 用，压缩值） |
| `minGap` | 60 | 最小间隙宽度 |
| `backChannelX` | 最右层右边界 + 60 | 后向通道 X |
| `safeMinX/safeMaxX/safeMinY/safeMaxY` | 包围盒 ±3·60 / ±4·60 | 安全区边界（X 上限含 24 通道） |
| `confThresh` / `critThresh` / `CRIT_PENALTY` | 3.0 / 1.2 / 100 | 冲突分级阈值 |
| 相交 margin | 4.0（段-矩形）/ 2.0（碰撞统计） | 几何容差 |
| 搜索步数 | 水平 ±120 / 垂直 ±80 / bus ±60 | 通道搜索范围 |
| `bkVerticalStretch` | 1.25 | 放置后垂直拉伸 |
| 端口堆叠间隔 | 端口高 + 25.0 | placePorts 用 |

### 4.5 与 Java ELK 的已知差异

| 项 | 本项目 | Java ELK |
|----|--------|----------|
| critical 冲突阈值 | 绝对固定值 1.2 / 3.0 | 相对值（`0.2 × minimumDistance`） |
| 依赖图决策 | critical 单向强制 | 权重比较 |
| 环打破 | DFS 删边 + 关键边保留 | 删最多边的启发 |
| slot 间距 | 6.0（压缩补偿） | `edgeEdgeSpacing` = 10 |
| gap 宽度第一遍 | 用边数 `edgesPerGap` | 用 `routingSlots` 计数 |
| 长边 dummy | 按复杂度截断（≤4 个） | 每长边全链 dummy |
| bus 路由启发 | `countVCross` / `isSafe` 微调 + 模块碰撞 repair | 无对应 |

## 五、Instance Pin 处理对比（C++ vs Java ELK）

> 基于 Java ELK 源码（`~/elk/plugins/org.eclipse.elk.alg.layered/src`）分析。ELK Java 中 instance pin 对应 `LPort` / `IPort`，节点对应 `LNode`。

### 5.1 核心相同点

| 方面 | Java ELK | C++ 实现 |
|------|----------|----------|
| **多扇出共享 slot** | 同端口所有出边聚合到同一个 `HyperEdgeSegment`（[OrthogonalRoutingGenerator.java L295](https://github.com/eclipse/elk/blob/main/plugins/org.eclipse.elk.alg.layered/src/org/eclipse/elk/alg/layered/p5edges/orthogonal/OrthogonalRoutingGenerator.java#L295)） | ✅ 完全相同：按 `(源节点, 源端口)` 分组（[elk_circuit_layout.cpp L2146](src/elk/elk_circuit_layout.cpp#L2146)） |
| **端口侧边分组** | WEST/EAST/NORTH/SOUTH 由输入模型决定，`setSide()` 设置 anchor | ✅ 相同：`port.side` 同上 |
| **锚点计算** | `port.anchor = owner.position + port.position + anchor_offset` | ✅ 相同：`sourceAnchor()` / `targetAnchor()` 精确按端口名查找 |
| **端口分布策略** | NodeRelative 等距 / LayerTotal 按量分配 | ✅ 部分相同：模块内端口 WEST/EAST 等距分布 |

### 5.2 核心差异

| 方面 | Java ELK | C++ 实现 | 影响 |
|------|----------|----------|------|
| **端口 barycenter 传播** | 完整：端口 barycenter = 相邻端口 ranks 均值，循环迭代传播权重（[AbstractBarycenterPortDistributor.java L175](https://github.com/eclipse/elk/blob/main/plugins/org.eclipse.elk.alg.layered/src/org/eclipse/elk/alg/layered/p3order/AbstractBarycenterPortDistributor.java#L175)） | ❌ **未实现**：`portBiasWeight = 0.0`（[L781](src/elk/elk_circuit_layout.cpp#L781)），端口权重被禁用 | 端口顺序优化不完整，扇出交叉可能多于 Java |
| **端口级交换优化** | `GreedyPortDistributor`：相邻端口交换后调用 `countCrossingsBetweenPortsInBothOrders()` 精确计算交叉数变化（[GreedyPortDistributor.java L75](https://github.com/eclipse/elk/blob/main/plugins/org.eclipse.elk.alg.layered/src/org/eclipse/elk/alg/layered/p3order/GreedyPortDistributor.java#L75)） | ❌ 无对应：只在节点级做 barycenter + 交换，端口级无独立优化 | 端口顺序固定为 `portFarEndY` 排序，未做局部交换改善 |
| **BK 块内偏移** | **无 insideBlockShift 概念**：Java ELK 用 `NetworkSimplexPlacer` 做节点级 Y 放置（不依赖端口位置差） | ✅ 有：`innerShift` 用 `srcCY - tgtCY`（端口锚点 Y 差）驱动（[L1566](src/elk/elk_circuit_layout.cpp#L1566)） | C++ 的 portDiff 机制是 Java 没有的特有逻辑 |
| **端口顺序迭代更新** | 每轮 sweep 后调用 `portDistributor.distributePortsWhileSweeping()` 重新分布端口（[LayerSweepCrossingMinimizer.java L475](https://github.com/eclipse/elk/blob/main/plugins/org.eclipse.elk.alg.layered/src/org/eclipse/elk/alg/layered/p3order/LayerSweepCrossingMinimizer.java#L475)） | ❌ 无：端口顺序只在最后 `placePorts` 阶段一次性计算 | 端口顺序与交叉最小化脱耦，无法联合优化 |
| **North/South 端口分布** | NORTH 按 `1/(n+1)` 等距递减（[NodeRelativePortDistributor.java L70](https://github.com/eclipse/elk/blob/main/plugins/org.eclipse.elk.alg.layered/src/org/eclipse/elk/alg/layered/p3order/NodeRelativePortDistributor.java#L70)） | ❌ 简单归位到边上（`port.y = 0`），未做等距分布 | NORTH/SOUTH 端口可能重叠 |
| **PortConstraints** | 支持 `FIXED_ORDER / FIXED_SIDE / FIXED_POS` 等约束，算法尊重用户指定 | ❌ 无对应：端口顺序完全由算法决定 | 无法保持用户指定的端口顺序 |

### 5.3 关键结论

1. **Java 的端口处理是"分层耦合"**：每轮 sweep 后端口顺序跟着更新（`portDistributor` + `crossMinimizer` 交替执行），端口顺序是交叉优化的一部分
2. **C++ 的端口处理是"后置独立"**：交叉最小化只管 instance 顺序，端口顺序在最后一次性用 `portFarEndY` 排，端口与交叉最小化完全解耦
3. **C++ 多一个 Java 没有的机制**：`insideBlockShift` 的 `portDiff` 让端口锚点 Y 差影响 BK 块内偏移，这是移植特有、Java ELK 无对应物的设计

### 5.4 Java ELK 关键源码文件索引

| 功能 | 文件 |
|------|------|
| 端口数据结构 | `graph/LPort.java` |
| Barycenter 计算 | `p3order/AbstractBarycenterPortDistributor.java` |
| 端口等距分布 | `p3order/NodeRelativePortDistributor.java` |
| 端口贪心交换 | `p3order/GreedyPortDistributor.java` |
| sweep + 端口协同 | `p3order/LayerSweepCrossingMinimizer.java` |
| 超边 slot 分配 | `p5edges/orthogonal/OrthogonalRoutingGenerator.java` |
| 超边段建模 | `p5edges/orthogonal/HyperEdgeSegment.java` |

## 六、当前状态（2026-08）

### 已完成 ✅
- ELK 数据结构移植（ElkGraph/ElkNode/ElkPort/ElkEdge/LGraph）
- 分层算法、交叉最小化（barycenter + transpose + greedy switch）
- BK Y 坐标放置（4-pass median，含阻断点对齐）
- 正交路由（超边段、依赖图、环打破、interval 着色 slot 分配）
- 回归测试框架 + 分层回归 + elkjs 对比
- 大网表检查多线程化（wirePassesInstance / wireEndpointStubCrossing / wireOverlapPairs），解决 xlarge 超时
- `CMakeLists.txt` 统一 `ELK_SOURCES`，elk_layered 接入全部 target
- 布局质量调优（交叉最小化分级、two-tier 冲突检测、紧凑 slot 间距、busY 三候选取优）

### 待办 🔄
- **crossingMinimization 提取**：从 `applyElkLayout` 中拆出独立阶段函数（todo #2）
- **orthogonalRouting 提取**：从 `applyElkLayout` 中拆出（todo #3）
- **Java processor 占位符**：LABEL_DUMMY_INSERTER、SELF_LOOP_PROCESSOR、HYPEREDGE_DUMMY_MERGER、NORTH_SOUTH_PORT_PREPROCESSOR（todo #4）
- 未提交的 `elk_circuit_layout.cpp` 调优改动尚未做完整回归验证

## 七、改进方向

### 方向 A：代码结构（当前 todo 主线）
1. **拆分 `applyElkLayout`** —— 目前约 2800 行单函数，按阶段拆出：
   - `crossingMinimization(graph, options)`
   - `orthogonalRouting(graph, options)`
   - 与 Java ELK 的 Phase 结构一一对应，便于逐阶段对比调试
2. **补齐 14 种 intermediate processor 占位符**，先空实现保持调用链，再逐个填充
3. **统一选项传递**：目前 `skipExpensiveRouteOpts`、`graphComplexity` 等以布尔/硬编码分散传递，建议收敛为 `LayoutOptions` 结构

### 方向 B：布局质量（对 Java 基线）
1. **分层算法对齐**：PLAN 指出 Bellman-Ford 迭代 vs Java DFS 递归后序，需统一为后序 DFS
2. **BK X 坐标**：目前是简单 `layerX` 累加，未用 Brandes-Koepf 水平算法 → 节点水平位置质量（对称性、边短）有提升空间
3. **type-1 conflict marking**：BK Y 坐标的 4-pass median 缺少 type-1 conflict 标记，跨层对齐质量略差
4. **正交路由依赖图**：two-tier 冲突检测已加入，可继续对齐 Java 的 critical cycle 打破策略（随机 seed 一致性）
5. **slot 间距 / gap 宽度**：已压到 6.0，可结合 xlarge 报告继续微调以贴近 Java 的 ~250u gap

### 方向 C：性能与规模
1. **xlarge 回归耗时**：swerv_wrapper（2156 节点/4571 边）已不超时，但 ariane136、bp_quad 仍需验证；可对 `edgeCrossings` 等剩余 O(N²) 段继续多线程化
2. **JSON 序列化开销**：`toElkJson()` 已加 MB 级调试输出，大网表下 elkjs 对比路径的序列化/Node 往返可考虑裁剪（仅输出必要字段）
3. **内存峰值**：run.sh 限制 8GB，dummy 节点（1_2_yosys 有 3757 个）是主要来源，可调研按需物化

### 方向 D：工程化
1. **CI 化分层回归**：`run_regression_tiered.sh all compare` 可接入 CI，防止规模回归
2. **基线演进**：`trend_history.csv` 已存在，可加自动回滚提示（某指标连续 N 次变差 → 告警）
3. **golden 快照**：把 elkjs 输出固化为 golden 文件，`test_compare_elk` 直接对比，减少运行时 Node 依赖

## 八、常用命令

```bash
# 构建
cmake --build build --target test_regression -j

# 跑全部内置网表回归
./run_regression.sh

# 分层回归（tiny/small/medium/large/xlarge/all）
./run_regression_tiered.sh all compare

# 捕获某档基线
./run_regression_tiered.sh small baseline

# 对比 C++ vs elkjs
./build/test_compare_elk complex.v

# 主程序可视化
./run.sh
```
