# G10 首箱只读选面

## 现场边界

这组入口供获准的首箱复核使用。它只接受原生预扫描、当前实测上料和唯一观测来源。生产支撑、签发与运动入口保持原样。研究结果不能执行。两箱只在隔离测试中开放。操作员验收前不要切换现场安装。

使用本分支的独立 Humble Release 安装。三个终端采用同一工作树、同一用户和同一个 ROS_DOMAIN_ID。前两端的 B 指向同一份核准原生目录。Web 默认端口 8789，仅限本机。旧被动 Web 和旧 local 不能代替选面服务，出现冲突不会替你停止已有实例。

1. 在第一个终端先运行 `./deployment_ws/scripts/acceptance.sh g10 "$B" --plane-study --dry-run`。核对配置。现场获准后去掉 `--dry-run`。同一预扫描的选面实例由既有进程管理器持有。核对恢复后的版本，禁止无声切换到在线图。
2. 第二个终端运行 `./deployment_ws/scripts/web_lite.sh --prescan "$B" --plane-study`。手动打开 [Web Lite](http://127.0.0.1:8789/)。在等待上料阶段不显示旧箱。
3. 第三个终端运行 `./deployment_ws/scripts/packing.sh g10 1 --plane-study --check`。检查失败时先解决输出的首个原因。该命令只做发现、来源与静止检查，不发布上料或发起求解。普通 `packing.sh g10 1` 保留原流程。
4. 获准的操作员上料后在同一终端去掉 `--check`。核对操作员、场景、标定、启动关节、预扫描和空载状态。输入终端挑战码。两幅图的面号和位置一致后，在页面确认一次。若目标消失或发生版本变化，旧确认作废。保留失败记录，不能换面重试计分。
5. 核对重采、方向表、已选方向、落位与释放位、吸取偏移、生产判定和六段认证。位置与偏移单位为米。确认后的观察记录在 `plane-review-*`，仅内部可读的求解证据在启动目录的 `plane-study/`。按 Ctrl+C 退出各自拥有的终端。不得用旧复核记录触发新请求。

## 隔离复跑

按 G7 VERIFICATION.md 设置 TROOT、PROOT、PARENT、G7_PLAN。启用 ROS_LOCALHOST_ONLY=1，给 169 和 171 留出空闲域。用下列命令逐阶段执行，OUT 必须是新目录。

```bash
export ROS_DOMAIN_ID=169 ROS_LOCALHOST_ONLY=1
for phase in unit live perf rollback
do
  bash scripts/g10_planes/f06g/verify.sh --phase "$phase" --parent "$PARENT" --out "$OUT/$phase" || break
done
```

Unit 跑旧 F05C 回归，另用实际 G10 参数单独启动只读服务。Live 覆盖六项旧原生测试、原始 R1948 A/B 归档和 J+ 浏览器连续两箱。J+ 采用种子 7 和动态检测配置，真实检测器的输入来自渲染深度和实例掩码。页面用带标记的深度伪彩代替缺失的现场彩色帧。使用真实 Web Lite、同用户本机套接字、C 会话、D 同帧关联、O、独立求解进程和原生复验。启动观察位、连续性样本和 ROS 时间由夹具提供。现场的相机粗标、手动上料和控制器反馈只可由单独的现场验收证明。

Perf 的 J 参考记录和 J+ 两箱分别评分。脚本不提供独立 cgroup 峰值认证。用 `bash replay.sh session` 复核目录摘要、四类事件、两次独立六段复验和两张图的身份。现场首箱缺授权或有效样本时记录 not_evaluated。
