# CUDA 训练与仿真共用 GPU：执行 agent 指令

沿用 `docs/runbooks/uld-inch-rl-campaign.md` 的数据生成、配置冻结、审计和可视化。
本次只改变计算设备，不改变 reward、箱体分布、模型、训练步数或测试集。
已验证 topk-core 的 PyTorch 2.10.0+cu128 能在 RTX 5090 上完成 PPO 更新。
使用宿主机终端或获准的沙箱外执行；不要因为沙箱无法访问 NVML 而重装驱动。

## 资源约束

这些是本次保守的初始运行预算，不是硬件性能结论：

- 只启动一个 CUDA learner。三个训练 seed 顺序执行；不要同时启动多个 campaign。
- 保持 4 CPU 环境、threads=1、rollout=128、minibatch=128、epochs=4；先测再调整。
- PyTorch allocator 最多使用 GPU 总显存的 25%；训练进程总显存额外设监测上限 30%。
- 启动前至少留出 max(总显存的50%, 8 GiB) 的空闲空间，并额外留 1 GiB 上下文余量。
  仿真实测峰值若更大，增大留空预算并减小训练额度；额度不足则排队，不能自动提高占用上限。
- allocator 限额不覆盖所有 CUDA/第三方内存，也不预留显存给其他程序。
  显存限制不限制 SM、算力或带宽；不能承诺训练 GPU utilization 永远低于某百分比。
- 不修改整卡 power limit、时钟或 compute mode，不开启未验证的 MPS/MIG 配置。
  nice 只影响 CPU 调度，CUDA_VISIBLE_DEVICES 只选择设备，都不是 GPU 算力配额。
- 若必须硬隔离算力，应换独立 GPU 或串行安排训练/仿真；当前流程仅提供预算和实测保护门槛。

## 有显存上限的启动方式

先执行原 runbook 的环境与数据准备，确保 ULD_ROOT、ULD_PY、ULD_RUN 已定义。
在新的 ULD_RUN 内保存以下启动器；仅执行可信的仓库脚本。

```bash
cat > "$ULD_RUN/cuda_budget.py" <<'PY'
import json
import os
from pathlib import Path
import runpy
import sys


def main():
    import torch
    if not torch.cuda.is_available():
        raise RuntimeError('CUDA unavailable: verify host access before changing environment')
    device = 0
    free, total = torch.cuda.mem_get_info(device)
    gib = 1024 ** 3
    reserve = max(total * 0.50, 8 * gib)
    budget = min(total * 0.25, free - reserve - gib)
    if budget < gib:
        raise RuntimeError('Insufficient GPU headroom; queue training instead of raising budget')
    torch.cuda.set_per_process_memory_fraction(budget / total, device)
    record = {'pid': os.getpid(), 'gpu': torch.cuda.get_device_name(device),
              'total_bytes': total, 'initial_free_bytes': free,
              'allocator_budget_bytes': int(budget), 'reserve_bytes': int(reserve)}
    print(json.dumps(record), flush=True)
    if len(sys.argv) < 2:
        raise ValueError('usage: cuda_budget.py SCRIPT [ARGS...]')
    script = str(Path(sys.argv[1]).resolve())
    sys.argv = [script, *sys.argv[2:]]
    try:
        runpy.run_path(script, run_name='__main__')
    finally:
        print(json.dumps({'cuda_peak_allocated_bytes': torch.cuda.max_memory_allocated(device),
                          'cuda_peak_reserved_bytes': torch.cuda.max_memory_reserved(device)}), flush=True)


if __name__ == '__main__':
    main()
PY
```

先执行预算内 smoke；使用独立输出目录：

```bash
CUDA_VISIBLE_DEVICES=0 "$ULD_PY" -u "$ULD_RUN/cuda_budget.py" \
  research/step-bpp-topk/scripts/topk/train_uld_rl.py train \
  --config "$ULD_RUN/smoke_config.json" --set runtime.device=cuda \
  --out "$ULD_RUN/cuda_smoke" > "$ULD_RUN/cuda_smoke.log" 2>&1
```

通过后仍需完成下方对比与共存测试，才能启动完整训练：

```bash
CUDA_VISIBLE_DEVICES=0 "$ULD_PY" -u "$ULD_RUN/cuda_budget.py" \
  research/step-bpp-topk/scripts/topk/batch_campaign.py run \
  --config "$ULD_RUN/training_config.json" --set runtime.device=cuda \
  --out "$ULD_RUN/campaign_cuda" > "$ULD_RUN/campaign_cuda.log" 2>&1
```

评测与可视化复用原 runbook，把 campaign 路径统一替换为 campaign_cuda。
预算在 learner 进程中、创建模型前设置，同一进程内的验证/评测也受约束。
peak 指标是整个进程累计峰值，不是各 seed 的独立峰值。
不要把预算设置放在另一个 Python 进程后再启动训练，那样不会生效。

## 测量方案

所有性能对比使用相同 revision、geometry hash、数据 manifest、4 环境、模型与超参数。
CPU/CUDA 数值路径可能导致采样轨迹不同，不声称逐步 bitwise 一致。

1. CPU 与预算 CUDA：各 seed=0/1/2，共六次短训练，每次12更新，前2更新作为预热；
   关闭 validation，checkpoint_every=12，其他参数保持原值，目录分别独立。
   命令基于 train_uld_rl.py train，增加 --set runtime.seed=N、
   --set runtime.total_updates=12、--set evaluation.validation_every=0、
   --set runtime.checkpoint_every=12；CPU 直接启动，CUDA 用预算启动器。
2. 每次以10次稳态更新的中位数为单位，计算三个配对seed的 CPU/CUDA wall-time 比值；
   同时报告 p95，原始样本不丢弃。加速门槛：三个比值的中位数 >=1.10，
   且无 seed 低于0.95。该门槛是运行选择标准，不是统计显著性声明。
3. 共存评估：仿真单独运行与仿真+CUDA训练各3个匹配窗口，每窗口预热60秒、采样300秒。
   同一仿真场景、相机/传感器频率、渲染设置和任务负载，记录实际启动命令、配置和版本。
   窗口中必须覆盖 PPO 更新；若训练提前结束，该窗口不合格，增加短跑更新预算后重做。
   每次300秒窗口至少270条1Hz GPU样本、100条仿真时序样本；否则 not_evaluated。
4. 每对窗口分别计算影响，三个配对窗口均须通过下面共存门槛。
   这是3次窗口的AND，不是对长期单帧可靠性的证明。
5. 确认没有其他已有 Gazebo stack；只能一个世界。对已有他人仿真不得重启或终止。
   使用获准的真实仿真工作负载；仅空场景的结果不能代表生产仿真。
   无法获取仿真指标则共存状态记 not_evaluated，禁止宣称可安全并行；改成串行运行。

## 记录哪些指标

| 类别 | 指标与采集方式 | 目的/门槛 |
|---|---|---|
| 总体训练 | update wall-time p50/p95、transitions/s、含验证和存盘的总wall-time | 实际端到端加速，不只比矩阵运算 |
| 阶段耗时 | performance.jsonl 的 collect_s、optimize_s、observation_mean_s | 判断环境采样还是PPO瓶颈；collect包含推理、IPC和环境，不能等同纯CPU时间 |
| GPU | 每秒 utilization、used/free显存、power、温度；训练PID显存；torch allocated/reserved峰值 | 监测训练总显存<=30%总量；GPU总利用率不能直接归因训练 |
| CPU | learner和worker CPU%、RSS、系统内存、负载 | 几何环境仍在CPU，避免争抢仿真CPU |
| 数值 | loss、actor_loss、value_loss、entropy、grad_norm；NaN/Inf和OOM | 全程有限、OOM=0；KL/clip fraction当前未输出，不能编造 |
| 仿真 | real-time factor p50/p95及p10、物理step/渲染帧延迟p95、实际传感器Hz、丢帧、任务超时 | 共存时RTF中位数和传感器Hz均>=单独运行90%；延迟p95<=基线110%；新增任务超时=0 |
| 策略质量 | 100固定test的体积利用率mean/median/P10、分场景利用率、平均放置数、拒绝数、决策延迟p50/p95 | 完整训练后与基线比较，箱数不是主奖励 |
| 正确性 | audit全案例几何、记账、累计体积reward一致性；身份hash | 全案例通过；缺样或失败不能按成功计 |

CUDA是异步执行。现有performance.jsonl是host wall-clock，不能直接称为精确GPU kernel耗时。
若阶段归因仍不清楚，执行 agent 应在单独非计分诊断run加同步边界或CUDA events，
记录拷贝、推理、GAE、反向/optimizer等时间；不要把加同步profiling结果当作原速率。
新增计时应先实现验证并冻结版本，再开始正式计分。

建议在独立终端采集，测试后 Ctrl-C 只停止自己启动的监控：

```bash
nvidia-smi --query-gpu=timestamp,index,utilization.gpu,memory.total,memory.used,memory.free,power.draw,temperature.gpu \
  --format=csv -l 1 > "$ULD_RUN/gpu.csv"
```

同时每秒采集 --query-compute-apps=pid,process_name,used_gpu_memory 保存PID显存；
图形仿真可能不出现在compute-apps，仍须记录整卡显存。记录采集起止时间、训练PID和仿真PID。
如查询字段/权限不支持，保留错误并修复监控，不得把缺失值当0。
CPU可用pidstat（若已安装）或psutil，必须包含worker而非只统计主进程。

## 共存保护与降载

执行 agent 在正式并行前实现并验证监控控制，监控PID由启动器首行JSON取得。
当以下任一条件持续10个1秒采样：训练PID显存>30%总量、整卡free<20%总量、
或连续10秒仿真吞吐低于匹配基线90%，应终止本次训练并保存证据。
CUDA OOM、仿真任务超时或严重丢帧则立即停止训练，不杀仿真。
只向自己持有的训练PID发SIGINT；不得pkill全部Python或GPU进程。
现有trainer在更新边界响应停止，不能视为即时资源释放；测量停止到退出的时间。
若长时间不退出先保留日志、状态/失败工件，再按所属进程进行升级处理。
不要用SIGSTOP作为显存释放手段，也不要期望empty_cache释放仍被tensor占用的内存。

触发保护后不自动放宽门槛或增大显存配额。降低负载、定位竞争点，或改用仿真空闲时段。
若CUDA未达到加速门槛，保留CPU方案并报告原因；不要为了GPU利用率好看而扩大模型/批次。
当前campaign入口没有完整自动恢复编排：被停止的campaign不能简单重复同一命令续跑；
保留checkpoint并由agent制定明确的恢复/未完成seed处理方案，禁止覆盖原证据。

## 最终交付

提交 resource_budget.json（实际额度、设备、PID、门槛）、完整命令、revision/dirty状态、
performance与资源原始记录、三个seed的加速比、三组共存影响、保护机制测试结果、
完整训练report/audit和可视化链接。区分 observed / inferred / not_evaluated。
此文档尚未执行限额启动器、性能对比或仿真共存测试；此前仅通过普通CUDA最小训练。

参考：PyTorch allocator限额只约束缓存分配器，超过额度会OOM：
https://docs.pytorch.org/docs/stable/generated/torch.cuda.memory.set_per_process_memory_fraction.html
