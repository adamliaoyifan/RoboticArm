# 平面每侧1cm，高度不膨胀

用户在ab5114c9之后明确修订默认：平面每侧外扩1cm，高度不膨胀。
分支 feat/placement-policy-priority-20261203，未合入master或推送。

## 合同与实现

- 配置 `src/luggage_planning/config/attachment_geometry.yaml`：
  `planar_padding_m: 0.01`，沿感知箱体局部X/Y每面1cm，W/D各+2cm。
- 保留感知中心、四元数和局部高度；不做工具轴AABB重新包盒、不做yaw扫掠。
  倾斜箱体仍按实测旋转变换，世界AABB高度不能与局部高度混为一谈。
- 在共同构造入口一次解析为绑定原尺寸的增长比例，沿用原消息字段、摘要、
  相位重建和旧CDR解码；不是固定百分比，消费者不再次扩张。
- measured_dimensions保持原测量，支撑与名义目标合成不使用膨胀高度。
- 新旧placement policy都使用共同配置。显式旧四字段误差配置仍可回放；
  不允许新旧配置混合，避免不明确叠加。原有growth上限仍拒绝超出100%的配置。
- 独立碰撞间距、unknown、释放上抬、完整认证保持不变。既有货物不静默缩小。

例如49.6×37.0×24.7cm变为51.6×39.0×24.7cm（碰撞盒），
感知记录本身仍是49.6×37.0×24.7cm。使用新安装并重启后对新请求生效。

## 验证

主工作区 `docs/status/evidence/planar_payload/20261203/`：
- build01：安装构建通过。
- install01：375项检查通过。
- regression01：159项通过，全部从安装导入。覆盖4种朝向的传输、
  placement/相位/MoveIt场景同几何，3种尺寸固定1cm，非法参数，
  旧扫掠包络、误差记账、碰撞/unknown与priority控制。
- 没有运行Gazebo或实际运动；没有重放125次绑定；容量收益未评估。

本配置是用户指定的工程裕度，不是1cm统计误差界的校准证明。
