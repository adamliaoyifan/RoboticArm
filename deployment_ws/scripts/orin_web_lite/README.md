# Orin 轻量监视器

在 Orin 仓库根目录运行，浏览器打开 <http://127.0.0.1:8789>。网页只读取已有 ROS 数据。运行时使用系统 Python、ROS 2 Humble、已构建的本仓库、aiohttp、NumPy、OpenCV 和 PyYAML。默认 ROS 域为 7。

```bash
./deployment_ws/scripts/web_lite.sh
```

可用 `--port` 更换端口。非默认场景要传与建图一致的 `--scene` 和 `--observer` 文件。默认使用现场场景 `scene_tf_site_20261210.yaml` 和 `observer.yaml`。用 Ctrl+C 退出。装有本地会话管理脚本时，同样登记为 web，`acceptance.sh stop web` 会停止本仓库当前域的所有登记网页。

## 读取方式

- 状态每秒刷新一次，切换到后台或暂停时停止轮询。服务常驻订阅关节反馈、检测框、雷达过滤状态、OCC 健康状态、有效性和融合回执。频率为近两秒收到的消息频率，雷达过滤包括拒绝记录。网页连接成功只代表 HTTP 可达。
- 感知视图默认在空白坐标平面画检测框。选彩色、YOLO 标注、深度、原始或过滤雷达后按「取一帧」。服务临时订阅对应 ROS 源，收到一帧或 3 秒超时就退订。图像缩至最多 720 像素宽，雷达最多取 3000 点。采样在 Orin 网页进程内完成，单次 ROS 传输仍需接收原尺寸消息。最近一秒的同类预览可复用。
- 「读取高程」按需获取同一 OCC 快照的 ReadSurface 分页并释放句柄。两次请求至少间隔 3 秒。页面保留该次读取的版本和时间。地图版本卡显示最新健康消息。超过 2 秒的快照标为过期，仅供查看。深色区域不能证明空闲。轻量版不读 ReadCells，不提供完整三维体素。
- 出现 JOINT_GAP 时先检查规划端的关节反馈和时间对齐。只有传感器进程时，关节或地图卡片可能显示等待。不要同时开旧查看器来评估轻量版负载。

## 离线检查

```bash
source scripts/setup/env.sh
python3 -B deployment_ws/scripts/orin_web_lite/test_lite.py
```
