# 2026-11-27 -- 放后地图及刚体更新的数据所有权设计

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

只读核查O现行链路；G是可选替代owner，不是同一流程另一张并行权威图。
G7 seed0 launch.json实际observer分辨率0.02m、水平碰撞margin0.02m、垂直0；
共享部署默认yaml为0.01m，不能拿默认值替换归档配置。ULD外接范围
1.49×1.97×1.48m，按2cm推算75×99×74格，实际active由hull/chamfer裁剪。
2.5D surface为同一快照的XY投影，不是独立观测地图；top_z是体素上表面。

O OccupancyGrid/ObservationStore负责真实hit/miss增量融合；CellBlock按8³存储，
BlockUpdateBatch复制触及块后提交，旧Snapshot共享const块保持旧证据。
map_revision、observed_revision、传感器时间戳各有独立含义；即使只有融合
概率变化也可推进map_revision，不能把revision增加直接当可规划体积变化。
Python MapSnapshot/MapVolume为frozen dataclass，ConfirmedSurface为只读JSON。
读者不应修改快照或表面；分辨率不支持同epoch在线重网格。
底层OccupancyGrid.apply明示不是异常回滚事务，不能把快照不可变夸大成
任意写失败后自动恢复。现有异常处理能力此次未作运行资格化。

build_private_snapshot从当前MapVolume生成blocked体素障碍（包含unknown），
给生成障碍加现行margin一次，替换自有COLUMN_PREFIX对象，保留其他世界对象。
所以放后传感器融合和体素重建不会自动删掉joint-operation-placed旧包络。
MoveIt CollisionObject及PlanningScene diff支持按ID几何更新；缺的是有测量
资格/关联证据的静态箱模型更新者，不是底层完全没有修改能力。
CellValue保存log_odds/occupied/证据标记，无cargo ID；不能按预测箱ROI批量
删除occupied或把旧包络区域置free，可能伤及邻箱、结构及unknown。

推荐接口和修改边界（设计、未实施）：
1. 放后沿用原传感器融合；图owner生成新体积和同源surface，规划不写图。
2. 窄职责静态箱建模函数消费新鲜观测、当前箱关联、已实测尺寸及其误差、
   标定和坐标变换，输出带source身份的静态保守几何或证据不足。看到所有
   六面不是机械前提，但未见部分必须仍有有效边界；顶部覆盖单独不够。
3. 当前箱撤离完成后的边界，按明确旧对象ID替换已认证静态几何；成功后
   下一次prepare统一用新O快照与核验后的场景构建私有场景。保持正常并发
   传感器更新和既有新图重新认证，不建立跨地图/MoveIt双写事务。
4. 新/旧同箱刚体不要永久叠加；体素证据不因此删除。更新失败、旧帧、关联
   歧义保留旧界；传输结果未确认先核对实际场景，不能声称旧状态必定未变。
5. 临时搬运包络、静态模型与其证据分开描述；复用现有对象ID/场景版本和
   生命周期日志，不复制整张地图、不另建巨型状态机、不新增无需要的ROSIDL。

验证应覆盖传感器occupied/free更新及unknown保留、体积与surface同源、
旧快照不可变、身份错误/旧帧拒绝、替换不删除邻箱、重复更新无重复对象、
提交不确定性对账和旧计划需复验。此处未运行这些控制，未授权缩减余量。

## Pointers

- `src/uld_occ_observer/include/uld_occ_observer/occupancy_grid.hpp`
- `src/uld_occ_observer/include/uld_occ_observer/snapshot.hpp`
- `src/uld_occ_observer/src/observer.cpp`
- `src/uld_occ_observer/src/block_storage.cpp`
- `src/uld_occ_observer/src/snapshot.cpp`
- `src/luggage_mapping/luggage_mapping/snapshot.py`
- `src/luggage_mapping/luggage_mapping/source.py`
- `src/luggage_planning/luggage_planning/placement_prior/snapshot.py`
- `src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py`
- `docs/status/evidence/compact_capacity_exploration/20261126/evaluation_g7/seed0/runtime/launch.json`
- `docs/architecture/cargo_grid.md`
