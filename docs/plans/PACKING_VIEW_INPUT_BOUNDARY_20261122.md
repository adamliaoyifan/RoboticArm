# 启动视点输入边界收尾与工程验证

本任务是八小时准入定位与必要优化的第9代窄范围续项。原截止2026-11-22T07:55:05+08:00不变，不新增八小时。Owner eng/codex/gpt-6；parent PACKING-SEARCH-20261119；subtask ADMISSION-ROOT-REPAIR；generation9；base 05684b29206e5bc03f0700aafd4b930b25e7310f；depends_on none。原代次及封存证据不改写。

## 待验证问题与修改边界

新启动视点输入将有限非零畸变归为预测模型不支持，允许保留原几何目标与原生准入。这是有意兼容策略。当前对畸变数组缺少非有限值检查，NaN/Inf可能同样进入兼容回退。先经实际OperationSimDriver.observe_pose入口用真实CameraInfo、完整产品快照fixture及既有原生IK/action替身验证：损坏输入是否仍提交IK/运动请求。该控制是离线行为反例，不是历史现场故障或实际运动。

反例若成立，在StartupViewInputs拥有者增加有限数校验，拒绝STARTUP_VIEW_INVALID_INTRINSICS。保留有限畸变不支持时的显式基线回退，不改变候选数、预算、动作数、原生IK/全臂守卫、安全语义、地图更新、IDL。修改近旁契约及聚焦测试。不得扩展为新日志平台或未测量的观测策略。

## 决策完整的验证矩阵

1. 前置反例：同一正式driver入口分别传NaN、+Inf、-Inf畸变，期望具名ValueError且IK请求数0、action数0。每输入一次；修复前保存实际失败日志和测试程序，不能用源文本断言替代。
2. 修复后重复同一矩阵，每输入一次，全部满足拒绝及0请求。另加直接输入边界控制验证该错误不是UnsupportedPrediction，以免selector误捕。
3. 健康兼容对照：有限非零畸变通过实际driver入口，明确non_pinhole_optical_model回退，仅1次原生IK请求、1次有守卫action；空/全零D继续支持。实际服务/action替身，不宣称原生规划成功。
4. 定向回归：源码环境和纯安装环境各执行startup visibility/view inputs/view intent/observation/joint target/seed refinement、operation initialization/sim driver、driver executor既有完整聚焦套件，0 fail/error。源码和安装两次是相同测试，不相加为独立样本。用生产run.sh、PYTEST_DISABLE_PLUGIN_AUTOLOAD=1、PYTHONDONTWRITEBYTECODE=1、OPENBLAS_NUM_THREADS=1；源码pythonpath为src/luggage_gazebo及两包test目录，安装仅两包test目录。保留每次命令、退出码和原程序。
5. 产品提交后官方production build.sh --evidence NEW_DIR：15包成功、无并发源变化；check_install.py --output NEW_JSON：全部声明安装项匹配。只补本次必要构建和安装测试，不重跑大范围原生采集。
6. 最多一次最终安装版归档selector fixture：复用第8代11项精确归档读/显式身份与CameraInfo，最多4次本地refine；目标/hint、unknown lattice及预测mask/配对收益与第8代逐字段相等，实耗<10s且remaining>0；不调用新原生服务。复用第8代精确guarded endpoint身份，不能称新路线验证或实际观察收益。
7. 所有已封存祖先目录只做manifest校验；当前工程状态另记。交付REPORT、summary、代码/输入/命令/输出SHA、失败与正控工件、构建/安装收据、role note和精确提交。

所有有限控制均为一次性确定性AND：任何失败都拒绝本代工程通过；不设或推断总体成功率。缺失测试/fixture或超预算为not_evaluated，不借前代通过替代。最小样本是每个声明输入至少1次。

## 资源、版本与停止

零Gazebo/物理运动/计分/新原生acquisition/准入扫描；最多2个CPU worker、RSS8GiB、新证据256MiB。回归出现新失败才针对修复复验，不机械重复已绿套件。工程输入变更后重新绑定真实源码/安装字节，不能改写旧验收哈希。归档fixture若失败停止保存，需新声明预算后才可另行执行。依旧未知的近地物理来源、真实视点收益、完整周期与容量保持未完成；本代通过不等于总goal完成。

## 证据与命令入口

新证据根：docs/status/evidence/packing_admission_repair/20261122/view_input_boundary/。复用第8代run_command.py和seal_evidence.py的副本，所有执行记录写新根。

定向命令程序清单由冻结的test_paths.json保存（上述10个test模块）；构建scripts/production/build.sh；安装scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py；归档入口为第8代archived_fixture.py的本代副本 --installed --output NEW_JSON。只导入封存ArchivedTransport，不调用旧脚本main。所有预期按本计划与真实原始字段核对。
