# 独立物理输入盘点：已有外参，仍缺当前地板事实

本轮是有界只读盘点，不是新传感器采集、标定求解或产品行为修改。程序inventory_physical_inputs.py与PHYSICAL_INPUT_INVENTORY.json保存路径、命令、SHA、时间、范围和判读边界。

## 新核实的事实

1. **已有锁定外参记录。** docs/architecture/eef_sensor_frames.md将src/luggage_perception/config/livox_d555_table_icp_frozen.yaml列为canonical。文件记录revision=2026-09-14_xy_balanced_corners_edges、status=accepted、locked/applied_to_urdf=true，来源是2026-09-11的D555/Livox桌面配准。这里核实的是记录内容与身份，不是重新验证历史标定精度。
2. **G11归档模型与这份记录相符。** 归档robot.urdf的5个直接固定关节xyz/rpy逐值等于记录；camera_link→d555_link为固定恒等。不能再借旧D435 GUI或2026-09-08残差计划，推断当前G11用了那份旧错误外参。反过来，参数一致也不能证明实际装配/传感器/场景在当前时刻仍无误差。
3. **原始标定目录不在当前文件系统中。** 文档指向的docs/status/evidence/d555_bringup/20260908_2036_hb3与/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xy_balanced_urdf均不存在。没有把文档里的历史数值当作可重放原始数据。
4. **现存外部包不是测量集。** /home/adamliao/work/robotarm_bags下仅发现orin_perception_pack_20260921。20个现存文件是部署/话题/时间戳资料和2个小型文档归档；只读列出归档成员，没有提取或运行程序，未发现db3/mcap/pcd/ply/npz/bag/csv候选。它们不能替代地板测量。
5. **扩大到被忽略证据后的文件名盘点仍没有提供当前地板证据。** 对docs/status、docs/architecture、src/luggage_description/config、deployment_ws用rg --files --hidden --no-ignore列名，再按metrology/empty-floor/hand-eye/calibration/survey及数据后缀过滤，41条命中逐路径/文件SHA保留。release_calibration样本是研究释放工作负载和case enrollment，不是独立物理标定。文件名发现不等于语义全库完备搜索，也不证明其他机器或未指明目录中没有资料。

## 对根因和下一步的影响

缺件应准确表述为：**当前ULD地板/局部不平度的独立测量、经核实空场、测量不确定度和适用当前实机的身份连接**。不应笼统要求“重做所有标定”，也不能从历史ICP的平面RMSE推导当前地板的最大误差门限。

现有外参身份可以作为后续采集的来源之一；地板事实和空场状态仍需独立建立。8个近地格的兼容命中/量化机制不因此变成真凸起或假占据的证明。没有新的依据可以清occupied、把unknown当free、缩安全包络或修改支撑/release语义。

已通过文本问题请求现有地板/空场/误差资料的路径；若没有，应明确缺失，后续按FIELD_EVIDENCE_REQUIREMENTS另行冻结有界采集。当前不启动Gazebo、运动或计分。单纯重放同一快照、更多几何扫描或追加通用日志模块都不能补出该独立物理事实。

本盘点得到新的来源连接证据，但总goal仍未完成。实际新视点收益与整链验证是另一个缺口，可在单独冻结的验收范围内保持原安全规则验证；不能让其中任何一项冒充另一项闭合。
