# 22/24/26 寸 ULD RL 训练、评测与可视化交接

适用工作区 `/home/adamliao/work/elfin_humble_ws`，research 基线提交
`c74b17eb74bf4f95fe8c4947d5d1b91a580faf43`。执行者先遵循 AGENTS.md，在自己的新线程登记任务。
本文件是运行说明，不代表已经启动或完成新训练。

当前链路是**纯几何仿真**：ULD 几何 → 真值放置状态 → occ / surface →
合法候选 → PPO 选箱、放置、暂存或拒绝 → 更新占据 → 体积奖励。
不需要 ROS、Gazebo、Isaac 或 MoveIt。没有接 CVAE/diffusion、机械臂可达性或物理抓放；
可视化显示的是箱体放置决策序列，不是机械臂运动。

## 1. 环境与证据目录

以下命令在同一 Bash 会话依次执行。任一步失败即停止，保留目录和日志；不要覆盖旧实验。
`set -e` 会让失败退出该 shell，建议在专用终端或脚本中执行。

```bash
set -euo pipefail
cd /home/adamliao/work/elfin_humble_ws
export ULD_ROOT="$PWD"
export ULD_PY="$ULD_ROOT/research/step-bpp-topk/_artifacts/venvs/topk-core/bin/python"
export ULD_RUN="$ULD_ROOT/docs/status/evidence/uld_inch_campaign_$(date +%Y%m%d_%H%M%S)"
mkdir "$ULD_RUN"
printf '%s\n' "$ULD_RUN" > "$ULD_RUN/run_path.txt"
git -C research/step-bpp-topk rev-parse HEAD > "$ULD_RUN/research_revision.txt"
git -C research/step-bpp-topk status --short > "$ULD_RUN/research_dirty.txt"
git -C research/step-bpp-topk diff --binary > "$ULD_RUN/research_dirty.patch"
"$ULD_PY" -m pip freeze > "$ULD_RUN/python_packages.txt"
"$ULD_PY" -c 'import torch,numpy,scipy,matplotlib,PIL,yaml; print(torch.__version__)' > "$ULD_RUN/import_check.log"
```

核对 revision；若不是上述基线，先审查差异，不要 reset 其他 agent 的改动。
训练至评测结束期间冻结 research 的训练代码、几何内核和输入数据。
既有无关 dirty 文件记录即可；涉及执行路径的修改需另立修订记录。
不要用旧连续箱体 checkpoint 恢复此次新分布训练。

## 2. 生成数据、冻结配置

只生成 inch22/24/26；三个完整尺寸分别为 (0.37,0.58,0.24)、
(0.40,0.63,0.26)、(0.42,0.68,0.28) 米，保持平躺局部 XYZ 语义。
默认在线权重 1:1:1；固定数据含 balanced / small_heavy / large_heavy /
small_first / large_first 五种压力场景，不代表机场实际频率。

```bash
"$ULD_PY" research/step-bpp-topk/scripts/topk/batch_campaign.py generate \
  --profile checked_in_22_26 --generation-seed 20261019 --tier-weights 1 1 1 \
  --out "$ULD_RUN/workload.json" > "$ULD_RUN/generate.log" 2>&1
"$ULD_PY" - <<'PY'
import json, os, shutil
from pathlib import Path
root, out = Path(os.environ['ULD_ROOT']), Path(os.environ['ULD_RUN'])
cfg = json.loads((root/'docs/status/evidence/uld_inch_20261020/training_config.json').read_text())
# Keep an immutable local copy of the ULD descriptor used by this campaign.
shutil.copy2(cfg['container_path'], out/'container.yaml')
cfg['container_path'] = str(out/'container.yaml')
cfg['workload']['manifest'] = str(out/'workload.json')
assert cfg['workload']['size_profile'] == 'checked_in_22_26'
assert cfg['runtime']['total_updates'] == 110 and cfg['runtime']['num_envs'] == 4
(out/'training_config.json').write_text(json.dumps(cfg, indent=2))
smoke = json.loads(json.dumps(cfg))
smoke['runtime'].update(num_envs=1, total_updates=1, checkpoint_every=1)
smoke['ppo'].update(rollout_steps=4, minibatch_size=4, epochs=1)
smoke['evaluation'].update(validation_every=0)
(out/'smoke_config.json').write_text(json.dumps(smoke, indent=2))
PY
```

输出 500 train / 100 val / 100 test，每批 40 或 60 箱，保存尺寸目录旁车文件。
`size_min_m/size_max_m` 是兼容旧模式的字段，在 checked_in_22_26 下不参与抽样。
manifest 已固定时，改 tier_weights 不会改变已有箱子；改变数据分布须重新生成 manifest。

## 3. 正式训练前的链路检查

```bash
"$ULD_PY" research/step-bpp-topk/scripts/topk/train_uld_rl.py preflight \
  --config "$ULD_RUN/training_config.json" > "$ULD_RUN/preflight.json" 2> "$ULD_RUN/preflight.stderr"
"$ULD_PY" research/step-bpp-topk/scripts/topk/train_uld_rl.py train \
  --config "$ULD_RUN/smoke_config.json" --out "$ULD_RUN/smoke_train" > "$ULD_RUN/smoke_train.log" 2>&1
"$ULD_PY" research/step-bpp-topk/scripts/topk/batch_campaign.py evaluate \
  --checkpoint "$ULD_RUN/smoke_train/last.pt" --split test --cases 1 \
  --out "$ULD_RUN/smoke_eval" > "$ULD_RUN/smoke_eval.log" 2>&1
"$ULD_PY" - <<'PY'
import importlib.util, json, os
from pathlib import Path
p=Path('docs/status/evidence/uld_batch_policy/audit_campaign.py')
s=importlib.util.spec_from_file_location('audit',p); m=importlib.util.module_from_spec(s); s.loader.exec_module(m)
out=Path(os.environ['ULD_RUN'])
result=m.audit_trace(out/'smoke_eval')
(out/'smoke_audit.json').write_text(json.dumps(result,indent=2))
print(result)
PY
```

必须全部 exit 0；smoke_audit 的 geometry/accounting/reward 三项均为 true。
失败先定位日志和失败阶段，不进入正式训练。该单案例不用于估计策略效果。

## 4. 完整训练与固定测试集评测

```bash
"$ULD_PY" -u research/step-bpp-topk/scripts/topk/batch_campaign.py run \
  --config "$ULD_RUN/training_config.json" --out "$ULD_RUN/campaign" \
  > "$ULD_RUN/campaign.log" 2>&1
"$ULD_PY" docs/status/evidence/uld_batch_policy/audit_campaign.py \
  "$ULD_RUN/campaign" --out "$ULD_RUN/audit.json" > "$ULD_RUN/audit.log" 2>&1
```

建议在 tmux 中执行长命令。此入口自动顺序完成：

1. seed0/1/2，各 4 worker × 128 rollout × 110 更新 = **56,320 transitions/seed**。
2. 每 36 更新及训练末尾进行验证；每个 seed 按验证集平均体积利用率保存 best.pt。
3. 每个 best.pt 在同一 100-case test 上评测；另跑 random 三个种子、low_deep、volume_greedy。
4. 共 8 × 100 = **800 个测试案例**，生成 results/report.md 与 report.json。
5. audit 重放全部测试转移，验证几何、计数、累计体积奖励，以及训练权重确实更新。

另一个终端可查看（先设置 ULD_RUN 为 run_path.txt 中的绝对路径）：

```bash
tail -n 20 "$ULD_RUN/campaign.log"
cat "$ULD_RUN/campaign/campaign.json"
tail -n 2 "$ULD_RUN/campaign/training/seed0/metrics.jsonl"
```

评测主指标为平均体积利用率，辅以中位数、P10、分场景成绩、平均放置数和决策耗时。
统计改进门槛为每个训练 seed 相对三个基线的配对差值 95% CI 下界均 > 0。
这是跨测试批次的区间，不是跨训练种子的泛化保证；不通过也应完整报告，不得挑 seed 改结论。
几何与记账要求全部案例通过，零容忍；案例缺失或 audit 失败标记 incomplete。

campaign 不支持直接对已有输出目录重跑或自动续跑。失败保留 campaign.json、日志、
checkpoint、failure.pt/failures（如生成）和转移记录，先由执行 agent 定位；
不要删除目录、重复消耗相同 scored case，或在修改模型后把两个版本成绩合并。

## 5. 完整可视化

旧 render.py 写死旧目录；下面显式覆盖其输入/输出，在新目录读取模板，
不修改旧脚本和旧结果。模型按**验证分数**选，不按 test 分数选。

```bash
"$ULD_PY" - <<'PY'
import importlib.util, json, os, shutil, sys
from pathlib import Path
root=Path(os.environ['ULD_ROOT']); run=Path(os.environ['ULD_RUN'])/'campaign'
sys.path.insert(0,str(root/'research/step-bpp-topk'))
import torch
source=root/'docs/status/evidence/uld_batch_policy/visualization'
scores={f'seed{i}':torch.load(run/'training'/f'seed{i}'/'best.pt',map_location='cpu',weights_only=False)['best_validation'] for i in range(3)}
selected=max(scores,key=scores.get)  # ties: seed0, then seed1, then seed2
s=importlib.util.spec_from_file_location('render',source/'render.py')
m=importlib.util.module_from_spec(s); s.loader.exec_module(m)
for seed in scores:
    out=run/'visualization'/seed
    out.mkdir(parents=True,exist_ok=False)
    shutil.copy2(source/'viewer.template.html',out/'viewer.template.html')
    m.RUN=run; m.OUT=out; m.SEED=seed
    m.main()
(run/'visualization'/'selection.json').write_text(json.dumps({'validation_scores':scores,'selected_seed':selected},indent=2))
print('Selected viewer:',run/'visualization'/selected/'packing_viewer.html')
PY
```

每个种子保存以下文件：

- `packing_viewer.html`：独立离线页面，含该模型全部 100 个测试批次，可选 case、拖动视角、缩放、播放/暂停、按决策或下一次放置前进。
- `scenes.json`：ULD 内部轮廓边、每箱尺寸、朝向、pose、到货序号、放置序号及暂存/拒绝事件。
- `placement_stages.png`：代表性批次的分阶段图。
- `placement_order.gif`：代表性批次逐箱放置动画。
- `manifest.json`：数据来源哈希、代表案例、平均放置数与校验信息。

PNG/GIF 代表案例按该 seed 的测试利用率中位数附近选择；HTML 包含全部案例。
渲染器 manifest 的 checks 文本带旧的“100 cases”，此流程每个模型恰有 100 cases；
不要把它当成适用于任意案例数量的审计。正式合法性以 audit.json 为准。
箱体显示训练采用的定向包围盒，而不是细节网格。pose 为 container_link 下箱体中心，
orientation 为 quaternion xyzw。放置编号和到货编号不同，缓冲区允许换序。

直接用浏览器打开打印出的 HTML 即可。远程机器可启动本地静态服务并通过 SSH 转发：

```bash
"$ULD_PY" -m http.server 8765 --bind 127.0.0.1 --directory "$ULD_RUN/campaign/visualization"
```

本地访问 `http://127.0.0.1:8765/seed0/packing_viewer.html`（按 selection.json 改种子）。
远程使用 `ssh -L 8765:127.0.0.1:8765 <host>` 后访问同一地址。
浏览器人工验收：起点空 ULD、终点箱数/利用率匹配 cases.jsonl；
播放、暂停、下一放置、case 切换、拖动与缩放正常。保存代表页面截图并记录浏览器版本。
HTML 绘图不是额外的轨迹/碰撞认证。

## 6. 执行 agent 最终交付

提供新证据目录、revision/dirty 记录、训练是否完整、audit 结果、report.md、
selection.json、三个 viewer 链接及截图。明确平均体积利用率和平均放置数，
对照基线和置信区间，如实报告 improvement_gate_passed。
本次链路已在前一轮完成 107 项测试及一更新/一案例 smoke；
以上完整新 campaign 和三模型新可视化尚未执行，不要提前声明完成。
