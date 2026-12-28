# 巡检 YOLO11 人员检测（Ascend 310B4）

## 范围与限制

巡检检测器运行 Ultralytics YOLO11n，只检测 COCO `person` 类（class 0）。设备把人员出现转换为一次巡检 `detection` 事件，消息示例：

```text
发现疑似陌生人员：检测到 1 人，最高置信度 0.87
```

它检测“画面中是否有人”，不是人脸识别，也没有已登记人员白名单。因此当前实现会把所有入镜人员都作为“疑似陌生人员”上报，不能区分同事与访客。若要识别特定人员，需要另加人脸检测/特征比对模型和登记流程，不应仅靠 YOLO11 的 `person` 类。

巡检路线的 `patrol_points` 仍需按现场确认后写入导航配置；本部署不擅自选定路线。

## 模型与转换

- 权重：Ultralytics `yolo11n.pt`（v8.3.0 资产）
- 本地环境：Ultralytics 8.4.254、torch 2.14.1、onnx 1.23.2
- 导出命令（无内置 NMS）：

```bash
yolo export model=yolo11n.pt format=onnx imgsz=640 opset=12 \
     simplify=True dynamic=False nms=False device=cpu batch=1
```

ONNX 输入 `images:1x3x640x640`，输出 `output0:1x84x8400`（4 个 xywh + 80 个类别分数）。NMS 在车端用 OpenCV 完成。

```bash
# 在香橙派上，用 CANN 7.0 的 ATC 转为 Ascend 310B4 离线模型
source /usr/local/Ascend/ascend-toolkit/set_env.sh
atc --model=yolo11n.onnx --framework=5 --output=yolo11n \
    --soc_version=Ascend310B4 --input_shape="images:1,3,640,640" \
    --precision_mode=allow_fp32_to_fp16
```

可用仓库内的 `deploy/convert-yolo11-atc.sh` 执行同一转换。CANN 7.0 的 ATC 使用系统 Python，首次转换前系统 Python 需要已有 `decorator`、`sympy`、`mpmath`、`scipy`、`psutil`；本车系统 Python 原先缺少这些包，本次从离线 wheel 安装后补齐（decorator 5.1.1、sympy 1.12、mpmath 1.3.0、scipy 1.10.1、psutil 7.2.2，保留在系统 Python 中供后续转换使用）。运行 `python3 -c "import decorator, sympy, scipy, psutil"` 可用于预先检查。

本机为 7.5 GB 内存且原先没有 swap，ATC 编译峰值超过 6 GB，使用 6 GB 内存上限时会被 OOM 终止。本次临时增加了 3 GB swap，并限制为 6.5 GB 内存 + 3 GB swap、3.5 个 CPU 核后完成转换，转换结束后已移除临时 swap。在内存相同但无 swap 的车辆上重转前应先准备交换空间或使用内存更大的机器。

转换产物为 `python/weights/yolo11n.om`，运行时不需要 torch、ultralytics、onnx 或 onnxruntime。

## 运行时

`python/yolo11_detector.py` 使用 pyACL 直接加载 OM，完成 letterbox、RGB/NCHW 预处理、YOLO11 解码和 NMS。`patrol_person_detector(config)` 是现有 `patrol_detection.load_detector` 使用的工厂函数。

导航配置加入：

```json
"detector": {
  "factory": "yolo11_detector:patrol_person_detector",
  "model_path": "weights/yolo11n.om",
  "conf_threshold": 0.50,
  "iou_threshold": 0.45,
  "class_ids": [0],
  "label": "person",
  "message": "发现疑似陌生人员"
}
```

人员检测的默认置信度阈值为 `0.50`。车端导航配置中的 `detector.conf_threshold` 优先于默认值。已部署的车辆如需采用新阈值，请将该字段改为 `0.50` 或删除该字段，并在车辆静止时重启 `astra-phone` 服务。

`model_path` 为相对路径时相对 `python/` 目录解析。检测线程复用 `CameraBroadcaster` 的彩色帧。连续出现的同一 `label` 由 `DetectionWorker` 去重，事件通过 `/api/v1/status` 的 `detection` 字段上报给 HarmonyOS 巡检页。

双摄网页 `http://<小车地址>:8080/` 会读取 `/api/v1/detection`，在 Astra+ 前向画面上叠加归一化坐标的人物框，并显示人数与置信度。该接口只读取同一个检测线程的最新结果，不会额外运行一次推理；USB 辅助画面仅显示视频。当前 `/api/v1/detection` 还会返回 `available`、`ready`、`age_ms` 和 `messages`，没有检测目标时 `boxes` 为空。

巡检地图的人体估计位置需要启用已有的 `depth_assist` 并实测配置 `camera_to_base`。定位使用同组 Astra+ 彩色和原始深度帧，检查设备帧时间差不超过 50 ms、深度帧与车体位姿偏差不超过 200 ms。车端将检测框内有足够深度支持的躯干样本投影到地图，使用 `mapId` 和 `boxes[].position` 上报。无有效深度、配准或定位时保留检测框和告警。该投影独立于车端避障。SDK 的相机参数约定见 [OrbbecSDK](https://orbbec.github.io/OrbbecSDK/doc/api/English/structOBCameraParam.html)。

## 验证记录

### 离线（开发机，ONNX Runtime CPU）

- `python/test/offline/test_yolo11_detector.py`：letterbox、RGB/NCHW、YOLO11 解码、类别过滤、NMS 共 9 项通过。
- bus.jpg：4 个 person（最高置信度 0.90）；zidane.jpg：2 个 person（最高置信度 0.90）。
- 实拍无人员空场景 `live-capture.jpg`：0 个 person。

### 实车（Orange Pi AI Pro，Ascend 310B4）

- 运行环境：CANN 7.0 / pyACL；`astra-phone` 使用 `/usr/local/miniconda3/bin/python` 3.9.2、OpenCV 4.10.0、NumPy 1.22.4。OM 输入/输出为 `1×3×640×640` / `1×84×8400`。
- OM：`python/weights/yolo11n.om`，7.2 MB，SHA-256 `2d4513450f798fe2d6baa01c76e7c4a36ccdb5f4908c23b4d347accc12112b34`。
- 设备加载与事件：在 `python/` 目录先 `source /usr/local/Ascend/ascend-toolkit/set_env.sh`，再执行 `PYTHONPATH=. /usr/local/miniconda3/bin/python test/live_yolo11_detector.py --model weights/yolo11n.om --image /home/HwHiAiUser/yolo11-deploy/test-images/bus.jpg --expect-event`，返回 `ready=true`，事件 `["person", "发现疑似陌生人员：检测到 4 人，最高置信度 0.90"]`，最后一次检测耗时 61.5 ms。
- 设备基准（主服务停止，20 次重复）：bus.jpg 检测 4 人，平均 77.41 ms（最小 60.72 ms，最大 96.13 ms，ACL 推理约 33.73 ms）；实车空场景 `live-capture.jpg` 检测 0 人，平均 76.77 ms（ACL 推理约 33.67 ms）。
- 服务集成：`/etc/astra-navigation-field-test.json` 已加入 detector 配置，原文件备份为 `/etc/astra-navigation-field-test.json.bak-yolo11`。`astra-phone` 启动后 `/api/v1/status` 返回 `modelReady=true`、`camera.status=live`、`lidar.health=OK`、`moving=false`、`controlBusy=false`；运行日志未出现 patrol/detector 错误。
- 实车抓帧 `live-after-deploy.jpg` 的第一次抓帧只拍到人的腿部且未检测到；随后实车画面在右侧人员进入时返回 person 框，检测接口报告 1 人、置信度约 0.58–0.60；无头 Chrome 截图确认 Astra+ 画面叠加了 `person 58%` 框和“发现疑似陌生人员”消息，USB 画面仅显示视频。真实巡检任务中的 detection 事件仍未验证。
- 本次部署期间未发送任何车辆运动指令。巡检路线 `patrol_points` 仍未配置，启动巡检会因路线未配置而被拒绝；需要现场确认坐标后加入配置。
- 平台注意：部署前后 `npu-smi info -t health -i 0` 均显示 `Health: Alarm`（未看到更具体原因），YOLO11 推理在上述测试中正常工作，但该告警尚未定位。
