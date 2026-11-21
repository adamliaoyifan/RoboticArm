# 重放入口与保存边界

在主workspace执行。原G11证据仍保存在 `docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1/`；这些raw文件没有复制进Git。仅clone代码而没有该归档，不能重放历史事实，必须标missing input。

当前产品提交 `16769c75cd68f25bb17417f1753bd3cee4e9494b`；既有dirty源字节另由 `production_build_final/manifest.json` 绑定，不能将该提交单独当作整个受测树身份。正式当前版本命令、退出码、标准输出/错误、时间、RSS分别在 `commands/*/result.json` 与同目录streams中。

## 静态核对，不执行准入或采集

```bash
python3 docs/status/evidence/packing_admission_repair/20261122/engineering/seal_evidence.py --verify
sha256sum --check --quiet docs/status/evidence/packing_admission_repair/20261122/engineering/external_inputs.sha256
```

第一条检查本次本地完整证据树；Git仅保存报告、程序与紧凑结果，不包含全部raw，因此缺本地大工件时应报缺失，不能跳过。第二条检查原运行输入，没有启动ROS或仿真。

## 软件行为与安装

构建和测试的精确argv见 `commands/production_build_final/result.json`、`commands/final_regression/result.json`、`commands/install_check_final/result.json`。如新运行必须选新的evidence/output目录，不覆盖这些结果。测试所用 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 隔离了宿主无关pytest插件；生产import由 `scripts/production/run.sh` 的实际install环境提供。

原生测量输入的独立构建参数为 `-DOBSERVER_WITH_ROS=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release`，源目录 `src/uld_occ_observer`；只构建需要的 `observer_cli` target即可运行保存的控制。不要为了重放单个反例无预算运行完整CTest。`src/uld_occ_observer/test/test_observation_cli.py <native-cli>` 是实际C++输入/转换控制；它不是实机测量。

## 有限域审计

唯一入口是 `scripts/production/run.sh /usr/bin/python3 scripts/production/audit_placement_admission.py`，参数schema见该CLI帮助。

- `--store`：上面的G11 `runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0`。
- `--domain`：本证据 `measured_grid_audit/domain.json`，为14677点×128绑定。
- `--output`：新的不存在的目录。
- `--max-calls`：必须由新任务明确给出；本域完整需要1878656次，不能从旧任务借用预算。
- `--max-seconds`：新任务显式冻结。

退出0仅表示该离散域已完成；3为额度/时间耗尽，矩阵保留未尝试项；错误为非零。`verdicts.npz` 的二维codes按domain点行/summary绑定列解释，原因由summary.reason_codes映射，65535永远不是“不可达”。本次不需要也没有再次运行该大域。

## 生产链与历史源码

`replay_nominal_chain.py` 会先核对11个kernel源文件与G11 receipt的SHA；在优化后当前树直接运行会拒绝，不能去掉检查。原执行时的kernel身份保存在 `nominal_chain_replay/kernel_identity.json`，原程序及源码版本在 `program_objects/` 和 `program_captures.jsonl`。需要复放时，应在隔离的归档版本环境恢复这些精确字节，再使用 `commands/nominal_chain_replay/result.json` 的argv；不得把当前代码结果回写为历史结果。

原始过大域生成器的第一版代码没有完整保存，该次只生成输入、没有执行扫描。保存的域文件可以检查，不能声称其生成历史已完全复原。所有控制/失败尝试、部分结果及修正版本均保留；不要将早期失败目录替换为后来通过版本。
