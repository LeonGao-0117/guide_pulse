# 原厂 Agent（运控板）TTS/动作 触发点与记录点调研结论

> 调研日期：2026-10-15。目标：找到原厂唤醒触发动作和 TTS 播报的记录点/触发点，
> 作为 guide_pulse 的输入源，衔接自有代码流程。
>
> **归档说明（2026-10-15）**：本文档原为 agent_bridge_runtime 调研工程的
> README，该工程已合并进本工程（`AgentMonitor` 组件 +
> `src/aimdk_msgs/agent/` 消息），原目录已删除。本文保留调研结论与
> 运控板日志回溯方法备查。

## 一、核心结论

原厂语音链路全部在**运控板**（`run@10.1.1.100`，出厂密码 `1`）上的
`aima-agent-app` 进程（即 DDS 域里的 `/aimrt_agent_node`）。
该板与 Jetson 同处一个 FastDDS 域（多播自动发现），
**Jetson 上可以直接订阅 agent 发布的全部话题，无需运控板做任何改动。**
消息运行时已拷贝到本目录并验证可用（见第四节）。

## 二、触发点：Jetson 可直接订阅的 DDS 话题

均由运控板 `aimrt_agent_node` 发布。QoS：BEST_EFFORT + TRANSIENT_LOCAL。

| 话题 | 消息类型 | 用途（衔接价值） |
| --- | --- | --- |
| `/aima/agent/interaction_state` | `AgentConversationState` | **唤醒/对话状态机**：IDLE(0)→LISTENING(1)→THINKING(2)→SPEAKING(3)。唤醒即变 LISTENING，子状态 VOICE_ACTIVE(2)/INTERRUPTED(3) |
| `/interaction/tts_status` | `TtsStatus` | **TTS 播报事件**：BEGIN(1)/PLAYING(2)/END(3)/STOP(4)/ERROR(5)，含 `text` 话术原文、`trace_id`、`domain`、优先级 |
| `/aima/agent/asr_result` | `AsrResult` | 用户说的话（识别文本、is_final、置信度、语言） |
| `/aima/agent/greeting_state` | `GreetingState` | 迎宾触发事件（face_id、name） |
| `/aima/agent_show_text` | `AgentShowText` | 流式字幕文本（START/CONTENT/END/SINGLE），与屏幕显示同源 |
| `/aima/agent/semantic_intent` | `SemanticIntent` | 语义意图（确认/取消等 type+value） |
| `/agent/task_operation` | `TaskOperation` | agent 任务操作（创建/完成等，msg_content 为 JSON） |
| `/agent/process_audio_output` | `ProcessedAudioOutput` | TTS 合成后的音频流（VAD 状态 + audio_data） |

动作类（运控板 task_engine/rc 发布）：

| 话题 | 消息类型 | 用途 |
| --- | --- | --- |
| `/aima/mc/body_pose` | `McBodyPose` | 身体姿态/动作指令 |
| `/aima/interaction/state` | `InteractionState` | 动作执行状态（McPlayerState、McActionInfo 等） |
| `/aima/motion/intelligent_task_state` | `IntelligentMotionTaskState` | 智能动作任务状态 |

已验证的消息定义见本文件同目录 `msg_defs/`（从运控板导出的 .msg 原文）。

## 三、记录点：运控板日志（历史话术/动作回溯）

SSH 访问：`SSHPASS=1 sshpass -e ssh run@10.1.1.100`

- **agent 日志**：`/robot/persist/log/agent/agent.log`（含轮转 agent.log_1）
  - TTS 话术：`grep -a 'TTSManager received request' ... | grep -o 'text=.*domain'`
  - TTS 状态：`TTSManager dispatching status ... text="..."`
  - 唤醒：`wakeup_manager.cpp`、`iflytek_engine_wrapper.cpp [Wakeup]`、`wakeup_doa_*`
  - 交互状态机：`publishInteractionState, main_state: kIdle/kListening/...`
  - 动作技能：`skill_manager.cpp RebuildSkillCacheLocked`（wave_hands=1、shake_hands=2、
    laugh=26、proud=25、raise_hand_both=34、hands_down_both=37 等）
  - 注意：日志含二进制字符，grep 需加 `-a`
- **TTS 音频缓存**：`/robot/data/var/agent/tts_cache/*.opus`（按话术文本+MD5 命名）
- **讯飞引擎日志**：`/robot/persist/log/agent/iflytek_log/`
- 其他相关：`/robot/persist/log/{audio_manager,lumina,mc,rc,scene_engine,task_engine}/`

## 四、Jetson 侧运行时（本目录，已验证）

运控板 `/robot/software/aimrt_pulsecore/` 的 aimdk_msgs（201 个消息，aarch64+Py3.10+Humble，
与 Jetson 完全兼容）已拷贝到：

```
/opt/liwei/agent_bridge_runtime/
├── lib/        # libaimdk_msgs__*.so（8 个 typesupport 库）
├── python/     # aimdk_msgs Python 包（201 个消息）
├── test_agent_topics.py   # 长期订阅演示脚本
├── verify_e2e.py          # 端到端验证脚本（已通过）
└── README.md   # 本文档
```

使用方法：

```bash
source /opt/ros/humble/setup.bash
export LD_LIBRARY_PATH=/opt/liwei/agent_bridge_runtime/lib:$LD_LIBRARY_PATH
export PYTHONPATH=/opt/liwei/agent_bridge_runtime/python:$PYTHONPATH
python3 /opt/liwei/agent_bridge_runtime/test_agent_topics.py
```

**2026-10-15 10:56 实测记录**（`verify_e2e.py`，通过 PlayTts 服务触发）：

```
[对话状态] main_state=3(SPEAKING)
[TTS] tts_status=1(BEGIN)  trace_id=liwei_test_1792032989710_...
[TTS] tts_status=2(PLAYING)
[TTS] tts_status=4(STOP)
[对话状态] main_state=0(IDLE)
```

说明：经 PlayTts 服务触发的播报，TtsStatus.text 为空（文本在请求侧已知）；
agent 自身产生的话术（唤醒回复、交互应答）TtsStatus.text 携带完整话术原文。

注意：`AsrResult/GreetingState/TaskOperation` 的 .msg 原文在
`/robot/software/scene_engine/share/aimdk_msgs/msg/`（运控板），
本运行时包（aimrt_pulsecore 版）未包含这三个消息的 Python 类；
如需订阅它们，可从运控板 scene_engine 对应 Python 包补充，或以 .msg 重建。

## 五、衔接建议

1. **输入源选择**：
   - 只想知道"机器人正在说话/说了什么"：订阅 `/interaction/tts_status`（话术+状态）。
   - 想知道"被唤醒了"：订阅 `/aima/agent/interaction_state`（main_state 变 LISTENING 即唤醒，
     回 IDLE 即一轮结束）。
   - 想知道"用户说了什么"：订阅 `/aima/agent/asr_result`。
2. **guide_bridge 集成**：在 guide_pulse 里加一个 ROS2 sub 节点，把上述事件桥接到
   现有 MQTT 流程（如占用检测：agent SPEAKING 期间抑制自有播报，避免撞音）。
3. **主动触发**：`/aimdk_5Fmsgs/srv/PlayTts` 服务（SDK 正式接口，已验证可用）。

## 六、2026-10-15 11:03 唤醒实测记录（真机验证通过）

用户实机唤醒一轮对话（话术"腾势D9是辆好车"），Jetson 订阅与运控板日志完全对上：

| 时刻 | Jetson DDS 订阅收到 | 运控板 agent.log 对应记录 |
| --- | --- | --- |
| 11:03:46 | `main_state=LISTENING`（唤醒） | `[Wakeup] wake keyword=yuan2 zai3 yuan2 zai3 doa=321` / `Wakeup detected` |
| 11:03:49-53 | `sub=VOICE_ACTIVE → THINKING` | ASR/对话处理 |
| 11:03:53 | `SPEAKING + TTS BEGIN/PLAYING` trace=`event_y9MqLg0ei8IhKJ3RBQcXU_tts_1_61GB...` | `TTSManager received request ... text=腾势D9是辆好车 domain=agent` |
| 11:03:56 | `TTS STOP → LISTENING` | `dispatching status ... status=4 text="腾势D9是辆好车"` |

### 关键结论（修正此前推测）

1. **TtsStatus.text 恒为空**：原厂 `tts_action_impl.cpp:191 ReceiveAndPublishTTSStatus: text=`
   发布到 DDS 前就没填话术文本（内部 tts_manager 有，转发时丢弃）。
2. **trace_id 是关联键**：DDS 事件里的 trace_id（如 `event_xxx_tts_1_61GB...`）与运控板日志
   `TTSManager received request item_id=... text=...` 的 item_id 完全一致，
   可实现「DDS 实时事件 → 按 trace_id 查日志取话术」的近实时衔接。
3. **/aima/agent_show_text 本轮未发布**（全程零消息），字幕话题在该场景不可用。
4. 唤醒词（拼音 yuan2 zai3 yuan2 zai3）、声源方位 doa、对话轮次均可在日志回溯。

## 七、2026-12-03 固件升级日志体系突变（guide_pulse 已适配）

**现象**：2026-12-01 15:34 运控板 agent 固件升级后，语音触发导航（要去看X，没问题
→ navigate）全部失效——DDS 订阅正常（唤醒/TtsStatus 终态都有），但
`AgentMonitor::fetch_tts_text` 按旧路径查不到话术，静默查空（仅 DEBUG 日志）。

**根因**：agent 日志体系整体迁移，旧 `/robot/persist/log/agent/agent.log`
冻结不再写入（12-01 15:34 后恒定不变），六条旧 grep 路径全部落空。

**新日志结构**（实测 2026-12-03）：

| 位置 | 内容 | 备注 |
| --- | --- | --- |
| `/robot/persist/log/logging/<boot_id>/<stamp>_<boot_id>-N-0_main.log.zst` | **统一日志（含 agent 全部模块）** | `<boot_id>` 为开机递增序号目录（0/1/2/…，**每次重启 +1，不能写死**）；zstd 压缩 ~5 分钟一卷、实时 flush；agent 行格式 `... I agent: [file.cpp:line] 消息` |
| `/robot/persist/log/logging/<boot_id>/*_kernel.log.zst` | 内核日志 | 勿混 |
| `/robot/persist/log/agent/voice_trace.jsonl` | 结构化事件（wakeup/asr_cloud/nlu/nlu_result/dialog/vad） | **无 TTS 回复文本** |
| `/robot/persist/log/agent/tts_cache/<文本前缀>_<md5>_*.opus` | TTS 音频缓存（文件名含话术前缀） | 仅覆盖本地合成；云端音频直推不落 |
| `/robot/persist/log/agent/logs/RunInfo_*.txt`、`trrodaily_*.txt` | TRRO 远程网关日志 | 与 agent 话术无关 |

**TTS 话术可用的四条提取路径**（旧 text.done/audio.done JSON 行随旧日志消亡）：

1. `TTSManager received request item_id=<trace> event_id=<event> ... text=话术 domain=xxx`
   （本地/自产 + agent 本地合成；自产 domain=guide_pulse，agent 为 omnissdk）
2. `received the last nlg result: 话术, event_id: <event_id>`（event_id = trace 剥
   `item_0_` 前缀；NLG 流式按句分段一行一段，须全部分段拼接）
3. `TTSManager dispatching status item_id=<trace> ... text="话术" domain="xxx" ...`
   （同一 item 多次转发，前几行 text=""，末尾非空行最全）
4. `DispatchManager::handle_nlg_result event_id: <event_id>, nlg_text: 话术, done: true`
   （与 2 同内容不同打印路径，折行断点互补）

**DDS 侧探针复核**（2026-12-03 真机）：

- `TtsStatus.text` **仍然恒为空**，无法绕过日志回查；
- `interaction_state` SPEAKING 的 trace_id 仍是 `item_0_event_xxx` 形态（剥前缀即
  新日志 event_id），agent TTS 只发 PLAYING(2)+END(3/STOP 4)，不发 BEGIN；
- guide_pulse 自产 PlayTts 的 trace 形如 `讲解:H_<uuid>`（含 CJK/冒号，过不了
  safe_trace_id 白名单，fetch 静默跳过，等效自产过滤）；
- `TtsStatusType` 新增枚举值 6/7（guide_pulse 自产播报路径观测到），终态仍为
  3/4/5，现判定逻辑不受影响。

**guide_pulse 适配**（`agent_monitor.cpp fetch_tts_text`）：动态定位最新 boot 目录
`ls -dt logging/[0-9]*`，取最新 3 卷按时间正序（tac）单次 `zstd -dc | grep -aF
<event_id>` 滤入临时文件（实测 <200ms）后跑四条路径；无 logging 目录（旧固件）
自动回退旧 `agent.log*`。

## 八、2026-12-03 字幕流直读：`/aima/agent_show_text` 新固件已激活（方案一复活）

2026-10-15 调研时该话题零发布（§3 结论"不可用"），**新固件已反转**：探针实测
每轮应答都发布 `AgentShowText`，`text` 字段携带**完整话术**（含固定语句、唤醒
应答「哎，我在！」；msg_type=1 START 与 3 CONTENT 均带全文，重复携带无妨），
`session_id` = 轮次 event_id（= TTS trace 剥 `item_0_` 前缀形态）。

新固件话术流动路径：`agent --DDS(/aima/agent_show_text)--> task_engine
（agent_text_plugin）--HTTP /PlayTextStream--> display_ui`（统一日志可见
task_engine 侧 `创建AgentShowTxt task` 行）。guide_pulse 自产 PlayTts **不**
产生该话题（无自产回环风险）。

**guide_pulse 适配**（分层：直读为主、日志回查兜底，新旧固件通吃）：

- `AgentMonitor` 新增 `/aima/agent_show_text` 订阅（`AgentShowText`，需把该
  .msg 补进 src/aimdk_msgs——已从板端 scene_engine 拷入，另带
  TaskOperation/BusinessAgentControlState 备查）；
- 任一非空 text 直接喂 `match_phrases`（归一化子串匹配 + 冷却天然幂等）；
  命中即把该 session 两种 trace 形态标记 `fetched_traces_`，抑制日志回查
  重复跑；未命中或旧固件零发布 → 原日志回查路径兜底不变；
- 新增 `strip_item0_prefix()`（幂等）：字幕流 session_id 与 TTS 终态 trace
  归一到同形态，延迟挂起（match_phrases）与终态落地（on_tts_finished）即时
  配对，不再等 15s 超时兜底；
- 参数 `agent_monitor.show_text_topic` 置空串禁用直读（回退纯方案二）。

