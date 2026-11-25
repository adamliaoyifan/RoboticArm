# Claude：空 ULD 进场验证 g1

Owner：test / claude / glm-5.3。产品 `27f53afd8b0d52cb816ca23f9f8a2b38dc7e1dc4`，隔离工作树 `/home/adamliao/.cache/elfin-entry-survey-20261125`。本任务零产品箱、零 carry solver 实验，仅新鲜空舱的一次 survey；验收指标和失败 dump 矩阵以 `../entry_validation_plan/PLAN.md` 为准。

## 可执行阶段与放行边界

当前即可认领并执行 E0 只读核对、E1 非运动预演。它们不需要进场运动许可。E2 survey 是独立条件阶段：E0/E1 通过后，将 E0.json、实际 rehearsal summary/identity/成功 attempt manifest 的 SHA 和本 bundle SHA 回帖，提交 reviews 独立放行。等待 `reviews_live_release.json`，收到后重新核对 `commands.live_check`，exit0 才可使用 `commands.survey`。文件未到可按 blocked/等待独立放行留回帖，不能自建放行、改 bundle 或直接绕过门运行 simulation。一次启动失败不消耗任何产品箱；只有原协调器已有可重试签名可在其900s预算内重试。

reviews 放行须由独立于本轮受测实现的复核者作出；产品作者及执行验收的 Claude 不得创建该文件。本次派发侧准备资产与合同，没有冒充独立放行。

## 操作步骤

1. 在主工作区用 `scripts/agent_start.sh` 认领本线程新代。只读受测工作树、build/install、配置、依赖、权重链接、测试与判官；允许输出本任务 evidence/role note/线程回复。不修产品，不 rebuild，不改哈希，不重评历史结果。排除的未跟踪 native-cycle 测试不复制进受测工作树。
2. 从 `dispatch_bundle.json` 读取 `cwd` 和命令数组，通过 subprocess.run(argv,cwd=...) 执行，禁止手抄替换参数或以 shell join 执行。新建 `evaluation` 根目录，保存每条命令 argv/cwd/起止时间/exitcode/stdout/stderr；已有同名输出即停止，不覆盖。固定输出目录从 bundle 取。
3. E0：`commands.verify` exit0；`commands.install` passed=true，checks数300、failures=[]。核对 FREEZE 的 bundle/list 哈希；`protected.sha256`逐项复算。检查源树干净、受测 HEAD正确、BUILD source_after一致；记录资源（空闲磁盘≥84GiB、MemAvailable≥20GiB）。assets四链接及137文件、semantic DEPLOYED inventory均复核。保存 E0.json，独立列明实现回归已有351通过的工程证据，本任务不把它称为Claude独立重跑。
4. E1：按 sim-lifecycle 清洁房/独占槽位，等待他人仿真退出；只有自己的 PID/PGID 可 teardown。执行 `commands.rehearsal`。要求 STARTUP_READY、zero scored_units、子 manifest capture_complete=true、missing=[]、start_authorized=false、residuals_after=[]；核对实际加载的 bounded URDF库、控制器配置与当前源码，及唯一/clock。保存所有启动尝试，不从最后一次覆盖失败。若不通过：保全T2并收口，不额外手动重启。
5. 将 E0/E1 与当前 bundle 哈希回帖给 reviews，等独立放行。放行只涵盖本 bundle 的 one-unscored-entry-survey，不沿用历史 T1/T2或G12 live文件；不需要重复旧P1/P2/P3机制战役。
6. E2：放行后确保槽位干净，重新 `commands.live_check` exit0，并核资源/身份。执行 `commands.survey` 恰一次；外层 watchdog1200s不能延长内部600s。不管通过与否都不自动接单箱、原三箱或混合箱序，不补跑第二次survey。若live_check失败，在进场未启动时停下保留诊断，不消耗survey单位。
7. E3：runner已经执行 observation snapshot、failure_window、reference、LiDAR官方审计；保存manifest里的实际argv（LiDAR应为consumer=entry-survey并显式allow-priors，但本案不得有P2free）。按原始CDR/完整ReadCells页独立重算coverage，保存可复现脚本后再处理案例。不从终态摘要直接信任100%。每条几何计算用自己的实际scene与attachment。拒绝点/剩余unknown画三维图，输出逐view数据表和时间账。
8. 任意失败先落盘边界输入/输出、前10s后5s传感器窗及真实跨度，再停止归属栈；无样本/不足窗口如实not_evaluated或incomplete。结束后复核protected/资产/依赖零漂移，所属栈残留0。留REPORT.md、summary.json、metrics.json、commands.jsonl、manifest.sha256并按规范Result收口。

## 判定和样本规则

五列分判：task_execution、entry_coverage、guarded_motion、capture、product。coverage最终U=0/C=N且完整身份域，成功返回，capture_complete=true且required missing=[]，Prepare/spawn/产品execute全0，才允许进场PASS。已知occupied计已知，不计free。unknown未清、时限到或动作不确定不能判覆盖通过。正确拒绝可表示流程执行正确，但不表示能力成功。无论进场结果如何product=not_evaluated。

一次case只证明该次有限行为，无可靠性估计/成功率承诺。单视角没有最低收益门；每次新增确认、丢失确认、剩余unknown与source计数必须报告。未出现的具名故障分支live=not_evaluated，引用离线控制需写来源，不能冒充本次采样。

## 带前提的后续

若进场通过，本线程仍不发射产品测试；下一任务须先取得绑定当前场景/地图的合法native carry见证，再冻单箱。若未通过，报告首失败边界与盲区，不自行扩大视角/时间/容差，不声明ULD满或物理不可行。

共享vendor/权重链接是用户已授权资产形式。profile内容仍是原版本，其中历史rgbd注释不改；本任务通过两条命令共同显式 `--observation-sources rgbd_lidar` 覆盖，必须从 launch.json核对真实selected和integrated_sensors。不能仅凭profile文字认定实际输入。
