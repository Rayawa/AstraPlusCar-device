# 手机自然语言语音控制

手机继续使用 HarmonyOS Core Speech Kit 本地中文识别。明确的原有指令直接使用本地语法；本地未理解的完整句子发送给本接口。开始解析前，App 取消旧计划并等待停车确认。接口只生成计划，不创建控制会话或操作底盘、云台、相机。

## 配置

默认未启用模型调用，原有本地指令仍可用。配置三个环境变量：

| 变量 | 含义 |
| --- | --- |
| `ASTRA_VOICE_API_URL` | 完整 Chat Completions URL，须支持 `response_format: {"type":"json_object"}` |
| `ASTRA_VOICE_MODEL` | 服务商实际提供的模型标识，选择支持 JSON 输出的非思考模式文本模型 |
| `ASTRA_VOICE_API_KEY` | Bearer 密钥，无鉴权的本机服务可留空 |

URL 支持 HTTPS；HTTP 仅允许 `localhost`、`127.0.0.1`、`::1`。禁止 URL 中嵌入用户名、密码、查询参数或片段，不跟随重定向。密钥仅保存在设备进程环境中，不进入 App、不返回给手机，也不写入源码。

示例文件为 `deploy/voice.env.example`。部署时可复制到 `/etc/astra-phone-voice.env`，限制文件权限后填写；`deploy/astra-phone.service` 已声明可选的 `EnvironmentFile`。已有服务文件需要更新并重启后才能读取配置。直接启动 `main.py --mode phone` 时通过进程环境传入变量。本次未自动安装文件、更新设备或重启服务。

请求格式参考[阿里云官方 Chat Completions 文档](https://help.aliyun.com/en/model-studio/qwen-api-via-openai-chat-completions)及 [JSON 输出文档](https://help.aliyun.com/en/model-studio/qwen-structured-output)。其他兼容服务须确认支持相同请求与响应字段。

## HTTP 契约

`POST /api/v1/voice/parse`，Content-Type 为 `application/json`，沿用现有 4096 字节请求体上限。

```json
{
  "requestId": "voice-2-7",
  "text": "帮我慢慢往前开两秒，然后拍照",
  "context": "",
  "currentSpeed": 40
}
```

`requestId` 为 1–80 个英文字母、数字、下划线或连字符，原样回传。`text` 为非空、最多 240 字符的识别文本；`context` 为可选、最多 480 字符的未完成追问文本，默认空。`currentSpeed` 必须是 0–100 的整数。

可执行计划返回 HTTP 200：

```json
{
  "ok": true,
  "requestId": "voice-2-7",
  "status": "ready",
  "question": "",
  "commands": [
    { "kind": "speed", "key": "", "value": 20, "label": "速度 20" },
    { "kind": "move", "key": "w", "value": 2000, "label": "前进 2 秒" },
    { "kind": "capture", "key": "", "value": 0, "label": "截图" }
  ]
}
```

需要追问或能力不支持也返回 HTTP 200，例如“往前挪一点”：

```json
{
  "ok": true,
  "requestId": "voice-2-7",
  "status": "clarify",
  "question": "请问前进几秒？",
  "commands": []
}
```

App 展示问题，并在下一句无法由本地语法独立理解时附带前句 `context`。独立本地指令、取消、急停、退出、页面切换会清除追问上下文。

| kind | key | value |
| --- | --- | --- |
| `move` | `w/s/a/d/q/e/left/right` | 500–10000 的整数毫秒 |
| `speed` | 空字符串 | 0–100 的整数 |
| `speedStep` | 空字符串 | 20 或 -20 |
| `capture/stop/exit` | 空字符串 | 0 |
| `navigate` | `glass_room/window_desk/open_area/entrance/corner/home` | 0 |

运动键沿用 Phone API 语义：`a/d` 转弯，`q/e` 原地旋转，`left/right` 平移。慢速/中速/快速定义为 20/40/60。自然表达中的运动必须明确时长，缺少时长时让模型追问；距离、转角、跟随和无限运动不转换为猜测的持续时间。模型理解的语义正确性仍需接入实际服务后评估。

地点使用 `python/maps/voice_places.json`，与手机端 `services/voice_places.json` 保持一致。用户标注的玻璃房、窗边工位、空地、门口、角落和固定回家点绑定地图 `704sdi-final-v1` 的米制坐标。常见句式由手机本地语法解析，复杂自然语言由模型根据地点名称、别名和位置描述理解。模型仅返回已知地点 ID；App 校验并转换成地图导航目标。多步计划依据实际 `arrived` 状态再执行拍照或下一地点。

服务端严格检查模型 JSON，包括重复字段、未知字段、类型、动作白名单、最多 8 步、总运动最多 30 秒、停车后不得运动或调速、退出只能在最后。标签由服务端生成。手机再次校验并自行生成标签，复用现有动作队列的限制。

所有模型计划均先预览，由用户点击“执行以上步骤”或说“确认执行”后执行；15 秒未确认则过期，重复确认不会重新提交或启动第二次运动。模型计划不追加到旧运动中。本地已支持的组合和即时调速行为保持原有语义。

## 错误与取消

错误沿用 `{"ok":false,"code":"...","message":"..."}`：

| HTTP | code | 含义 |
| --- | --- | --- |
| 400 | `invalid_voice_request` | 请求参数非法 |
| 503 | `voice_not_configured` | 缺少模型 URL 或模型名称 |
| 503 | `voice_bad_config` | 模型 URL 配置非法 |
| 429 | `voice_busy` | 两个解析槽位均被占用 |
| 503 | `voice_unavailable` | 上游网络、鉴权或超时失败，详情不会泄露到手机 |
| 502 | `invalid_voice_plan` | 上游响应过大、截断或计划校验失败 |

上游使用 6 秒套接字超时、64 KiB 响应上限，不自动重试。最多两个并发解析，请求在 HTTP 工作线程中完成，不进入底盘队列或主循环。手机请求读超时为 8 秒，另有 9 秒总时限；取消时销毁独立 HTTP 请求并使 Promise 失败，不影响控制、续期、停车请求。

急停与可识别的停车语句在手机本地处理。新指令、急停、取消、旋转、退出、后台、断线会使旧解析失效。即使旧 HTTP 响应迟到，也不能产生可执行计划；相机新鲜度、会话序号及设备 600 ms 控制失联看门狗保持。手机取消后上游调用可能继续到其超时或完成，但其结果无法执行。

## 离线验证与边界

```bash
cd python
python3 -m unittest test.offline.test_voice_semantics test.offline.test_phone_mode -v
python3 -m py_compile voice_semantics.py phone_mode.py
```

测试使用模拟模型响应与假硬件，覆盖 JSON/限值、错误脱敏、并发槽位和 HTTP 不执行控制。鸿蒙端 `node tools/check-voice-control.cjs` 覆盖真实 ArkTS 方法中的追问、预览、确认、过期、网络超时、重复确认和迟到结果隔离。横竖屏卡片允许滚动，计划与追问完整显示，急停按钮在卡片滚动区域外。

2026-10-29 离线记录：设备端 Python 3.12 环境下 57 项离线测试通过；新增回环 HTTP 检查确认阻塞语义解析期间仍能停车，迟到的计划不会执行动作。本机 macOS 系统 Python 3.9 下两个既有进程相机测试出现新鲜度失败，在 Python 3.12 下通过；未修改相机实现。语义与控制相关的 14 项测试也在 Python 3.9 下通过。

离线测试和 HAP 构建不能证明真实 ASR 准确率、模型语义质量、端到端延迟、光场显示或实车安全行为；本次不做模型付费请求、手机安装、真机或实车测试。
