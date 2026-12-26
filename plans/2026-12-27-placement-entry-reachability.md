# P0 低位过门与 P1 落位可达性

让低位引导根据门槛、门楣和所持箱的实际包络选择过门高度。在落位占用候选名额前，检查同一抓取能否完成进位、释放和撤回。保留原生路径认证与执行前复核。

| 合入顺序 | 依赖和分支起点 | 可修改范围 | 交付和合入条件 |
|---|---|---|---|
| P0 | 从含 P3 的集成主线单独分支 | 竖直策略、引导、前瞻、回执及复判 | 在新策略下恢复合法低位引导。旧配置行为不变，先评审再合入 |
| P1a | 从已通过 P0 的版本分支 | 落位和绑定枚举、端点预检、前瞻及计数 | 不让已证实越界的组合占用名额。先影子比较，再评审启用 |
| P1b | P1a 后按失败证据二选一，也可取消 | 局部候选生成或绑定调度及其对照测试 | 只处理仍有证据的瓶颈。单独评审，禁止顺带改变选箱 |

本 PR 只提交计划。实验基线为 `df819a13e`，文档分支基于 `56b1c3ece`。下文路径和命令指实验基线。实施前确认目标分支已有 P3 的候选提示、工作范围和复判接口，记录实际基线 SHA。两个必做 PR 串行，P1a 必须使用 P0 的同一组合法引导。默认配置切换另行评审。

## 证据和可证伪的假设

`truth-hint-05` 采用五箱窗口、`preview_fifo`、`floor` 和 `rank`。1 至 3 号已执行。4 至 6 号没有达到搜索截止时间，未请求原生证书。5 号在释放绑定前后由 48 个几何通过点次降为零，未调用 IK。它是负对照，禁止放宽支撑、腕部或碰撞约束来提高生成数。

| 冻结后三箱的当前地图 | 4 号 | 6 号 |
|---|---:|---:|
| 正式候选中通过释放检查的绑定数 | 1 | 8 |
| 其中通过上抬 20 mm 进位腕部检查的绑定数 | 0 | 0 |
| 同一枚举器在通道裁剪前可通过 20 mm 检查的绑定数 | 0 / 3 | 72 / 80 |
| 5 mm 地板网格上通过 20 mm 检查的绑定数 | 128 / 174 | 288 / 398 |
| 原场超臂展的失败端点次数 | 5 | 24 |
| 原场携箱碰撞次数 | 1 | 16 |

4 号的合适点可能根本没被枚举。6 号在裁剪前已有较近位置。5 号在 3 号当时的八个备选落位之后都没有可用位置。保持当前箱序，另行研究第三轮的选箱，不把后者并入 P0 或 P1。

### 设计前的离线对照

对当前地图按四个正交朝向、5 mm 地板网格枚举。对 572 个可释放绑定各试两档低位引导。原配置的箱底绝对高度为 0.535 和 0.540 m，门槛为舱内绝对高度 0.597 m。1,144 次均失败。以下高度均沿舱内上轴，单位为毫米。

| 过门提案 | 原门洞 | 门槛抬高 60 的几何对照 | 对正式路径的含义 |
|---|---|---|---|
| 固定相对落稳高度 87、117 | 572 组绑定至少一档通过 | 0 组 | 只适用于部分布局 |
| 固定 135、165 | 572 组 | 572 组 | 两档都可能碰已有箱体或体素 |
| 按真实包络求区间，净空分别试 20、50 | 1,144 次引导通过 | 1,144 次引导通过 | 净高缩到 180 时 0 次通过。仅检验门洞几何 |

进一步在原门洞分别使用固定 87/117、135/165、300/350 三组高度。每组固定同样的 16 个 4 号、34 个 6 号有向网格落位和 6 个 6 号裁剪前点次，逐个独立给搜索预算。共 168 次搜索，草案 0，截止 0。前两组在网格上各有 2,096 次低位尝试止于端点碰撞。最高组有 1,123 次网格尝试通过端点后仍在携箱段失败。各组含重复位置和不同绑定，不能当作独立装箱场次。

因此 P0 采用显式可选的投影计算，保留固定模式作对照。P1a 仅做必要条件检查。门洞通过、腕点在界内、IK 成功、草案、原生认证、执行落稳分别计数。当前没有装箱收益证据。

**设计取舍**　采用 Neon 提出的“显式模式、先筛必要条件、后评估排序”。进一步收紧两点。签发时必须从冻结输入复算唯一高度，不能接受任意更高值。原场未访问的点不能直接计为节省的 IK 调用，需逐个复放原始失败端点。

## PR P0　让低位引导在合法高度过门

- [ ] **依赖和文件**　冻结当前版本和原始回执。在 `src/luggage_planning/config` 增加实验配置，保持 `vertical_adaptive.yaml` 不变。在 `luggage_planning/joint_operation` 检查 `vertical_policy.py`、`vertical_selection.py`、`runtime_ports.py`、`revalidation.py`。在 `src/luggage_decision_core` 修改 `types.hpp`、`carry_guide.hpp`、`json_adapter.cpp`、`joint_planner.cpp`、`workspace.cpp` 及需要的结果序列化。同步 `python/luggage_decision_tools/live.py`、`scripts/production/verify_live_decision.py` 和架构文档。
- [ ] **先复现**　冻结箱体包络、工具变换、门坐标系、策略摘要和逐次 guide 结果。先用原配置复现 1,144 次被门槛拒绝，固定高度不可偷偷上调。只改固定配置的试验作为对照，不能直接修改部署默认值。
- [ ] **配置**　新配置显式启用 `crossing_mode: min_feasible`，给定正的 `crossing_clearance_m`。旧配置缺省为 fixed，规范化输出不新增字段，摘要逐字节不变。拒绝未知模式、非有限值和矛盾配置。新字段进入 Python、C++ 白名单及策略摘要。不同计算语义不得共享摘要。
- [ ] **高度求解**　以落稳时的工具位姿和保守碰撞箱八角为输入。在门坐标系计算相对落稳提升 h 时每个角的 V 坐标 `v_i(h) = v_i(0) + h · dot(up_container, V_opening)`，两个方向先变到同一坐标系。求所有角落入 `[Vmin + clearance, Vmax - clearance]` 的交集，再与 `h >= requested` 相交。选最小合法 h。斜率为负时交换上下界，接近零时单独判断常量是否在界内。空集、非有限值或横向无空间则拒绝该引导。保持门法向穿越、横向余量和偏心包络约束。垂直投影余量由所选策略唯一确定，禁止不同侧向引导暗改同一 profile 的高度。
- [ ] **统一构造**　固定一个接触点和间隙，过门相对释放高度只减一次 gap。进位和撤回仍相对释放点。前瞻的 `entry_targets` 与正式的 `guide_targets` 复用同一高度计算。分开记录请求、可行区间、所选名义过门高度、进位、实际撤回和拒绝原因。保留高位、侧向、绕障和短撤回分支。按改写后的路径去重。
- [ ] **认证与防篡改**　固定 profile 继续精确比对。动态 profile 在签发前及独立复判中，用冻结的门、载荷、抓取、间隙及策略重新计算唯一 h，误差限沿用 1e-9 m。只验 h 不小于请求值会误收篡改。V3 取回的选择必须与签发记录一致。旧 V2 与历史回执保持原语义。实测抓姿变化后再查整段过门扫掠和当前场景。保留 `require_opening_knot`、原生认证、工具臂余量及真空检查。名义引导高度不充当实际最小净空。
- [ ] **单测与离线**　覆盖原门洞、抬高门槛、低门楣、上层、旋转 TF、偏心抓取、各 gap、无水平通道、箱尾未清门就下探、篡改摘要和高度。固定旧配置重放已认证的 1 至 3 号，比较实际选择、路径摘要和拒绝原因。上述区间对照在新配置下复现，非法场景零派发。
- [ ] **闭环**　先在单箱空舱选择一条确实使用新低位 profile 的路径。要求 V3 复核通过、门面相交采样存在、全部样本满足现有净空标准、原生认证和执行落稳通过。再跑六箱原序，前三箱均须复判成功。若仅高位回退成功，低位验证仍未完成。
- [ ] **性能与回退**　按下文测 `core_dispatch_s`、Prepare 和过门尝试数。旧模式不得新增 IK，实验模式超限或出现不一致则切回原 YAML 并重新启动。保留失败输入，禁止改写原场。

## PR P1a　按同一绑定检查多端点，在裁剪前保留可达位置

- [ ] **依赖和文件**　依赖 P0 的引导与回执测试。在决策核修改 `placement.hpp/.cpp`、`binding_rounds.hpp`、`joint_planner.cpp`、`workspace.hpp/.cpp`，以及 `test/placement_alignment_probe.cpp`、`scripts/production/placement_alignment.py` 和对应测试。复用工作范围配置，新增试验开关时同步解析、摘要、封存与历史回放。
- [ ] **同一组条件**　按地图、模型、工具、箱源号和代次固定上下文。对每个有向落位、实测接触点、释放间隙、合法引导和撤回分支求值。进位、释放、撤回必须来自同一组，禁止把不同抓取的通过项拼在一起。用当前模型的 `WristReach::permits`。只有 `enforce_bounds=true` 时才用基座系 TCP 盒硬裁剪，关节余量只对已求出的关节解和路径样本核验。
- [ ] **保留替代路径**　检查 20 mm 低位、150 mm 高位进位，250 mm 撤回及允许缩到 150 mm 的回退。引导可改写的中间点只在最终路径形成后检查。只有全部合法分支都被必要条件证伪才淘汰该绑定。用三态区分“可能通过、已证明失败、未判定”。单个绑定对固定档位列表做有界计算，不在枚举阶段复制场景或调用数值 IK。缺模型、未评估、预算截断和采样 IK 失败保留 unknown。异常输入按原接口拒收。
- [ ] **插入位置**　在 `generate` 调用 `keep_bindable_gaps` 时检查，早于区域配额、`lanes` 和候选池裁剪，保留通过的绑定身份，调度和提示重验不能重新混入已淘汰的组合。对正式当前箱、预测分支、`recheck_floor` 共用判定。没有真实抓取的预测不作否决。先只记录，再用同输入启用。首版不增加场景副本或 IK 排序。
- [ ] **最后一道预检**　在最终引导形成后、`probe_endpoint` 求 IK 前，对确定越界的目标短路。记录目标、上界、超限和跳过的调用。只拒绝该引导，继续尝试其他引导。不得把截止、碰撞或数值迭代上限改写成超界。
- [ ] **单测与离线**　覆盖首个接触失败而后续成功、首个间隙失败、低位成功而高位失败、短撤回成功、关闭硬界、未知模型、提示换代、不同源号同箱型及不足预算。将原 46 个目标直接喂给预检，29 个越界目标的 IK 调用为 0，其余 17 个不得按半径排除。三份历史成功绑定零误杀。重跑完整调度并独立报告实际到达的目标数，不能用未访问代替提前拒绝。
- [ ] **候选验收**　6 号原场需要在裁剪后保住至少一个通过全部必要条件的近侧绑定，检查 `(0.112, -0.340)` 附近及其 90°、270° 朝向。4 号裁剪前的三次原始枚举均不可行，应区分从未生成和生成后被拒。5 号仍应是零生成且无超时。保留失败箱，成功才补入下一个候选。
- [ ] **闭环与性能**　同一六箱序列比较 P0、P0 加影子检查、P0 加正式检查。影子模式选择与父版一致。正式模式前三箱均须复判落稳，无新增拒绝、超时或错误授权。记录候选、绑定、IK 调用和路径草案数，核验下文耗时门槛。不达标则关闭 P1a，保留通过验收的 P0。

## PR P1b　仅在复现明确瓶颈后启动

- [ ] **依赖及选择**　P1a 后仍有已证实能出草案的绑定未被访问，才开启相应分支。保留同图、同起始关节、同预算的首次丢失证据。当前 168 次位置对照没有正例，暂缓。
- [ ] **漏枚举**　若同图固定一个未生成的位置能通过完整路径，才在 `placement.cpp` 和 `placement_forecast_controls.cpp` 验证局部补点。首轮对照每个受限通道最多补一个内侧点，仍走原准入。5 mm 网格仅作离线参照。
- [ ] **错序**　若位置已生成且能出草案，却因绑定访问顺序错失，才在 `binding_rounds.hpp`、`joint_planner.cpp` 和相应控制测试中做限额排序。只在当前箱复用带载场景和端点缓存，固定尝试数，失败保持原顺序。禁止把无碰撞场景的单次 IK 解当通行证。
- [ ] **验证**　单测要有原版失败、试验版找回且不挤出已知成功项的对照。独立复判一个新增完整执行并落稳的箱子，配对完成数不下降，耗时满足下文门槛。若仍止于携箱碰撞，停止该分支，另案分析进舱通道或上游选箱。

## 验收操作单

以下门槛为拟定的合入条件。记录所有失败场，不按成功记录筛样本。

1. **基线**　先测含 P3 的集成主线，再测各 PR 的直接父版和试验版。记录提交、干净状态、安装清单、模型与 TF 摘要、策略和箱序哈希。先复放六份冻结请求，对当前场景之外另保留一个高门槛和一个过矮门洞夹具。
2. **计时**　使用各安装版同一个 `decide` 入口，固定 6 份输入，冷启动单列。每请求按 AB、BA 交替做 20 对，记录 n、中位、最近秩 P95 和范围。单独报 `core_dispatch_s`、Prepare 墙钟、IK 调用、引导数、首败和截止阶段。按请求分别与父版和集成基线比较，任一计时指标满足下式就暂停。判据为 `P95_new - P95_base > max(0.05 * P95_base, 0.005 s)`。新增超时、认证不一致和执行故障的容许数均为零。保持原总截止及原生认证预留时间。
3. **闭环**　按 `scripts/production/SIMULATION.md` 构建、检查安装。P0 增加受控实验策略选择和启动回执，沿用 `operation_vertical_policy_file` 的解析和摘要检查。若需透传，仅在 `scripts/production/simulation.py`、`newton_clock.py` 和 `src/luggage_sim_runtime/luggage_sim_runtime/operation_launch.py` 允许本次登记的试验，保留冻结配置校验。每次切换重新启动，核对 `operation/launch.json`，没有命中试验模式算缺测。
4. **配对**　先跑单箱过门正反例，再对六箱原序每组交替 3 对，最后对冻结留出序列用 RGB-D 复核至少 1 对。每个 PR 独立对照，保持五箱窗口、策略、时间步和输入一致，只有被测因素可以变化。分开报告草案、原生证书、实际落稳、完整场次和每小时落稳体积。不得将不完整场次当作装满。吞吐比较限双方完整的配对，缺测不计零。默认采用前另行评审收益。
5. **证据**　遵守 `.cursor/rules/sim-lifecycle.mdc`，一机一套 MuJoCo。启停使用 `scripts/stop_sim.sh` 的生命周期约定。每场独立目录，原场只读。单场上限 32 GiB，单批 96 GiB，按剩余容量分批。按 `.cursor/rules/debug-evidence.mdc` 留存摘要、每轮计数和首败回放包。无完整记录或清场不干净时停止该对，修复后整对重跑。

### 输入与检查命令

实验基线的证据根目录为 `docs/status/evidence/sim-mainline`，大文件留在实验机。使用 `p3_alignment_20261226/sim/cases/truth-hint-05` 及 `p3_rejection_456_20261227/ids.txt` 指向的同批请求。投影试验和逐位置结果见 `p01_entry_20261227` 下的 `interval.log`、`comparison.csv` 和 `replay.sh`。无权访问原场时用相同尺寸的合成夹具做单测，保留原场验证未完成的标记。

基线离线检查通过 11 项 CTest 和 201 项 pytest。生产构建没有注册 CTest，必须使用独立测试目录。两项历史回执测试依赖 `NEWTON_HISTORY`，未装归档时记作缺测。

在已构建的 P3 工作树中，令 `EVIDENCE` 指向上述实验机证据根目录，`OUT` 指向全新的场外输出目录，`NEWTON_HISTORY` 指向主工作树的 `docs/status/evidence/newton-migration`。分别运行以下检查。最后的对账脚本只核对已记录的尝试，不能替代独立验收。

```bash
set -e
source scripts/setup/env.sh
test -z "${CONDA_PREFIX:-}"
export NEWTON_HISTORY="${NEWTON_HISTORY:?}"
P="$PWD/scripts/production"
D=src/luggage_decision_core
J=src/luggage_planning
CASE="${EVIDENCE:?}/p3_alignment_20261226/sim/cases/truth-hint-05"
mkdir -p "${OUT:?}"
export CT="$OUT/decision-tests"
"$P/run.sh" cmake -S "$D" -B "$CT" -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  -Dfastcdr_DIR=/opt/ros/humble/lib/cmake/fastcdr
"$P/run.sh" cmake --build "$CT" -j6
"$P/run.sh" bash -c 'export LD_LIBRARY_PATH="$CT:$LD_LIBRARY_PATH"
  ctest --test-dir "$CT" --no-tests=error --output-on-failure'
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 "$P/run.sh" /usr/bin/python3 -m pytest -q -rs -p no:cacheprovider \
  "$D/test/test_live_decision.py" "$J/test/test_joint_operation_vertical_policy.py" \
  "$J/test/test_vertical_selection.py" "$J/test/test_certification_sampling.py" \
  "$P/test_placement_alignment.py" "$P/test_verify_live_decision.py"
"$P/run.sh" /usr/bin/python3 "$P/placement_alignment.py" "$CASE" --out "$OUT/alignment"
```

以下命令需要实施版本、实验输入和独占仿真资源。六箱闭环沿用 `mixed_strategy_20261226/order/profile.yaml`、`p3_alignment_20261226/sim/carry_hint.json` 和新构建的安装凭据。每次运行前按操作单核对启用的策略和进程独占。下例为真值组，RGB-D 组去掉 `--sim-pickup-truth`。复判必须在清场和封存后执行。

```bash
"$P/run.sh" /usr/bin/python3 "$P/simulation.py" --start --domain 88 \
  --build-receipt "${BUILD:?}" --newton-assets "${ASSETS:?}" \
  --profile-config "$EVIDENCE/mixed_strategy_20261226/order/profile.yaml" \
  --candidate-window 5 --mixed-policy preview_fifo --placement-policy floor \
  --operation-workspace "$EVIDENCE/p3_alignment_20261226/sim/carry_hint.json" \
  --sim-pickup-truth --driver-timeout-s 3600 --newton-clock-steps 360000 \
  --newton-dt-ms 10 --case-disk-limit-gib 32 --campaign-disk-limit-gib 96 \
  --campaign-root "${ROOT:?}" --evidence "${NEW_CASE:?}"
```

```bash
"$P/run.sh" /usr/bin/python3 "$P/accept_simulation.py" "$NEW_CASE" --output "$OUT/recheck.json"
"$P/run.sh" /usr/bin/python3 "$P/mixed_report.py" "${CONTROL:?}" "$NEW_CASE" --rejudge
```

每个 PR 同时提交单测、实跑复判、性能表和回退结果。缺任一项不得宣布验证完成。任何新策略默认启用前需人工评审。
