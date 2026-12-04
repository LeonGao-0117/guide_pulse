// ============================================================================
// 原厂 agent（运控板 aima-agent-app，DDS 域 /aimrt_agent_node）事件监控组件。
// 来源：agent_bridge_runtime 调研工程（2026-10-15 真机验证通过），
// 结论与话题清单见 docs/agent_bridge_notes.md。
//
// 架构：与 TtsClient/McTransform 同款——非独立节点，订阅挂在所属节点
//（桥接节点）上，由其 executor 驱动（launch 注入的 __node remap 会把
// 同进程手动创建的节点全部改名导致 rosout 同名冲突，故不做子节点）。
//
// 订阅轻量话题（QoS BEST_EFFORT，与发布端匹配）：
//   /aima/agent/interaction_state  AgentConversationState  对话状态机
//   /interaction/tts_status        TtsStatus               TTS 播报事件
//   /aima/agent/asr_result         AsrResult               ASR 识别结果
//   /aima/agent_show_text          AgentShowText           字幕流（话术文本）
//（ASR 仅作观测；字幕流 2026-12-03 新固件起携带完整话术，直读匹配，
//  日志回查兜底）
// 并转为业务回调（构造后注入，在内部工作线程串行执行，不阻塞收包）：
//   on_wakeup          唤醒触发（IDLE -> LISTENING）
//   on_user_voice      用户说话中（sub_state=VOICE_ACTIVE）
//   on_speaking        机器人开始播报（SPEAKING + TTS BEGIN）
//   on_speaking_end    播报结束（TTS END/STOP/ERROR）
//   on_tts_event       原始 TTS 事件（状态码 + trace_id）
//   on_idle            整轮对话结束（回 IDLE）
//   on_user_utterance  用户一句完整识别文本（is_final，观测）
//   on_phrase          语料命中（action + 航点名 + 命中时的 agent 话术）
//   on_tts_text        TTS 话术原文查得（trace_id, 话术）
//
// 语料检测：agent 云端 TTS 应答话术（按 trace_id 回查运控板日志所得
// 原文，TtsStatus.text 恒空）按规则表做归一化子串匹配（normalize_
// phrase_text：去空白与中英文标点、ASCII 转小写），命中触发 on_phrase。
// 同一动作冷却 cooldown_seconds 内不重复触发（agent 可能重复复读）。
// navigate/relocate 动作延迟触发（2026-10-17 现场需求）：命中时 agent
// 正在说这句话（「请稍等」/「开始重定位」），立即执行体验差——挂起等
// 该 trace 的 TTS 终态（END/STOP/ERROR）再触发；兜底：对话状态机回
// IDLE（肯定说完）或超时（15s，TtsStatus 丢失时）。ASR 订阅仅作观测
//（on_user_utterance），不参与语料匹配。
//
// 资源设计：订阅回调轻量（只入队），业务逻辑在工作线程串行执行；
// 不订音频流等大流量话题。
// ============================================================================
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <aimdk_msgs/msg/agent_conversation_state.hpp>
#include <aimdk_msgs/msg/agent_show_text.hpp>
#include <aimdk_msgs/msg/asr_result.hpp>
#include <aimdk_msgs/msg/tts_status.hpp>

namespace guide_pulse
{

// 语料归一化：去空白与中英文标点（含全角），ASCII 字母与拉丁扩展/
// IPA 字母（如车型名音标 ætəʊ）转小写保留，数字保留（CJK 表意文字/
// 扩展）。ASR 的标点与分词不稳定，语料匹配前两侧都过本函数，配置语料
// 无需关心标点/空格写法
std::string normalize_phrase_text(const std::string & text);

// 语料匹配：归一化后的识别文本包含归一化后的语料即命中（用户在语料
// 前后夹语气词属正常；识别文本是语料子串不算命中，防短词误触发）
bool phrase_matches(const std::string & asr_text, const std::string & phrase);

// DDS trace 形态归一：剥掉原厂 tts 事件 item_id 的 "item_0_" 前缀（幂等，
// 无前缀原样返回）。同一轮 TTS 的 trace 在不同来源形态不同：TtsStatus/
// interaction_state 携带 "item_0_event_xxx"，字幕流 AgentShowText 的
// session_id 携带 "event_xxx"。延迟语料挂起（match_phrases）与 TTS 终态
// 落地（on_tts_finished）分属两来源，比对前须归一——否则终态对不上
// 挂起，navigate 等延迟语料要等 15s 超时兜底才触发
std::string strip_item0_prefix(const std::string & trace_id);

// trace 与基准 ID（字幕流 session_id 或自产播报 trace 前缀）归属判定：
// trace 先经 strip_item0_prefix 归一，命中全等或「base + '_' + 后缀」即
// 返回 true（base 为空返回 false）。统一覆盖三种真实形态：
//   1) 云端对话：trace="item_0_event_xxx" vs base="event_xxx"（全等）
//   2) 本地技能/唤醒：trace="event_xxx_405W5..." vs base="event_xxx"（前缀+_）
//   3) 自产 PlayTts：trace="navigate_depart_46hF..." vs base="navigate_depart"
// 要求 '_' 分隔边界，避免短前缀误吞无关 ID（如 event_abc 不匹配 event_abcdef）
bool trace_matches_session_or_prefix(
  const std::string & trace_id, const std::string & base);

// 字幕流同 session_id 文本累加合并（纯函数，防流式分片拆包 & 重复包）：
//   - accumulated 为空：直接写入 chunk，返回 true（有更新）
//   - chunk 已包含于 accumulated（如 START/CONTENT 重复带全文）：不变，返回 false
//   - accumulated 已包含于 chunk（上游发累计全文）：替换为更全的 chunk，返回 true
//   - 增量分片：追加 chunk 到 accumulated，返回 true
bool merge_show_text_chunk(std::string & accumulated, const std::string & chunk);

// 回查日志布局门控的版本比较（dinner D-033 同款）：从 raw 混杂串提取
// 首个 v<数字>[.<数字>]{2,3} 版本 token（与前后缀无关，跳过 v2d2 之类
// 「v 后非数字段」的假前缀——如 qy2501_2_v2d2-soc1-v1.1.10.3-R-... 取
// v1.1.10.3），与 minimum 做四段数值序比较（缺段补 0，按数值而非字典
// 序，9 < 10）。任一侧提取失败返回 false（保守判旧，旧实现原样保留）
bool firmware_version_at_least(const std::string & raw, const std::string & minimum);

// TTS 话术回查（fetch_tts_text）多源候选的匹配决策结果
enum class FetchVerdict
{
  kConsumed,     // 候选命中语料（或自产播报过滤）：本轮已消化，无需重查
  kMissRecheck,  // 有候选但全部未命中：允许 TtsStatus 终态重查（候选可能残缺）
  kEmpty         // 无任何候选文本：调用方按落空处理（attempt 重试/解除标记）
};

// 多源候选统一匹配决策：按优先级逐个候选调用 matcher（内含语料匹配/
// 冷却/延迟触发），任一命中即消化返回 kConsumed；全部未命中取最长候选
// 作为观测文本（五条日志源里最全的那份，信息不降级）返回 kMissRecheck；
// 无候选返回 kEmpty。
// 2026-10-27 现场需求：分波长话术 audio.done/dispatching 只剩前半句、
// 全量在 NLG 分段拼接源——旧逻辑逐路径「未命中即 return 且保留去重
// 标记」堵死后续路径与终态重查，navigate 漏触发；改为全候选尝试后
// 统一收尾（单测覆盖：test_agent_monitor.cpp ConsumeFetchedTexts）
FetchVerdict consume_fetched_texts(
  const std::vector<std::string> & candidates,
  const std::function<bool(const std::string &)> & matcher,
  std::string & observe_text);

class AgentMonitor final
{
public:
  // 语料规则：agent TTS 应答话术命中任一语料 -> 触发 action
  struct PhraseRule
  {
    std::string action;                // 动作名："welcome" -> scene=welcome 迎宾；
                                       // "show_qr" -> 屏幕显示默认二维码 2 分钟
                                       //   （2026-10-22 现场需求：全流程统一时长）；
                                       // "cancel_qr" -> 取消二维码显示（撤屏，
                                       //   未显示 no-op，2026-10-17 现场需求；
                                       //   与 show_qr 同为互斥业务占 20s 窗口）；
                                       // "relocate" -> 在 point 航点上重定位；
                                       // "navigate" -> point 经点位映射表解析取
                                       //   code 后导航（2026-10-17 车型导览）；
                                       // "welcome_prep" -> 迎宾准备（2026-10-18
                                       //   现场需求：导航去 point 迎宾点，到达
                                       //   变四足收摄像头，播就位语）
    std::string point;                 // relocate 专用：触发后重定位的航点名
                                       //（t1_slam_nav_ws 航点文件点位名，如 A）；
                                       // 其他动作空。冷却按 action+point 独立计时
    std::vector<std::string> phrases;  // 触发语料表（匹配 agent 说的 TTS 话术）
  };

  // 语料检测配置（main.cpp 从 yaml guide_bridge 段读取注入）
  struct Config
  {
    std::string asr_topic{"/aima/agent/asr_result"};  // ASR 识别结果话题
    // 字幕流话题（2026-12-03 现场验证：新固件 agent 应答话术经此话题
    // 携带完整文本 DDS 直达，TTS 开播前后即达，优先于日志回查；旧固件
    // 零发布，fetch 日志回查兜底仍工作。空串 = 禁用直读）
    std::string show_text_topic{"/aima/agent_show_text"};
    int cooldown_seconds{10};          // 同一动作触发冷却秒数（防一轮对话重复触发）
    std::vector<PhraseRule> rules;     // 语料规则表（空 = 语料检测关闭）
    // 按 trace_id 回查 TTS 话术原文：TtsStatus.text 恒为空（原厂发布前
    // 丢弃，docs/agent_bridge_notes.md §6），话术只在运控板 agent.log；
    // SSH 目标/密码复用 display_remote_* 配置
    bool fetch_tts_text{true};
    std::string ssh_target{"run@10.1.1.100"};  // 运控板 SSH 目标
    std::string ssh_password{"1"};             // SSH 密码（shell 前缀环境变量传递）
    // 自产播报过滤：domain 等于本值的 TTS 事件不回查话术（自己发的
    // PlayTts 回流事件，话术在请求侧已知且运控板日志无对应记录）；
    // 空 = 不过滤
    std::string self_domain;
    // 回查日志布局门控阈值（dinner D-033 同款）：构造读本机
    // /robot/software/firmware_version 提取版本段与该阈值做四段数值
    // 比较，≥阈值 = 新布局（logging/*/*_main.log.zst zstd 桶），否则
    // 旧布局（agent.log 平铺）——现场新旧固件机器并存按此分流，勿删
    // 旧路径。缺省 v1.1.10.0 = 新 SDK 自身版本号（与 deploy 口径一致）
    std::string firmware_version_new_log_min{"v1.1.10.0"};
  };

  // ---- 业务回调（构造后注入，在工作线程串行执行；未设置则忽略）----
  std::function<void()> on_wakeup;
  std::function<void(const std::string &)> on_user_voice;      // event_id
  std::function<void(const std::string &)> on_speaking;        // trace_id
  std::function<void(const std::string &)> on_speaking_end;    // trace_id
  std::function<void(std::uint8_t, const std::string &)> on_tts_event;  // 状态码, trace_id
  std::function<void()> on_idle;
  std::function<void(const std::string &)> on_user_utterance;  // final 识别原文
  std::function<void(const std::string &, const std::string &, const std::string &)> on_phrase;
    // action, point（relocate 航点名，其他动作空）, 命中时的 agent 话术
  std::function<void(const std::string &, const std::string &)> on_tts_text;  // trace_id, 话术

  // node: 所属节点（桥接节点），订阅挂其默认回调组
  AgentMonitor(rclcpp::Node::SharedPtr node, const Config & config);
  ~AgentMonitor();

  // 动态更新导航语料规则（2026-10-19 现场需求：点位设置下发后，除
  // 迎宾点外每个点位按映射表 name + 模板生成匹配语料——语料随表走，
  // 改表即生效，无需改 yaml 重启）。整表替换 navigate 动态规则
  //（空表 = 清空动态规则，回退 config_.rules 里的静态 navigate 条目）。
  // 线程安全：经 emit 队列投递到工作线程串行执行，与 match_phrases
  //（同在工作线程）天然互斥免锁
  void set_navigate_rules(std::vector<PhraseRule> rules);

  // 登记本进程自产 PlayTts 发出的 trace 前缀（如 "navigate_depart"、
  // "navigate_chatter"、stop 的 UUID 等）：运控板回流 TtsStatus 时携带
  // "<prefix>_<随机后缀>" 且 domain 恒为空；在此提前登记后，回查入口直接
  // 跳过自产播报，省去每趟导航 4~6 次注定丢弃的 SSH 回查。
  // 线程安全：经 emit 队列投递到 worker 串行记录（在 PlayTts 发出前调用，
  // FIFO 顺序早于回流的 TtsStatus，零竞态）
  void register_self_trace_prefix(const std::string & prefix);

private:
  // 回查线程与 worker 的结果交换槽（一次 SSH 的六条提取路径产出）。
  // FetchLines 定义在类内供 consume_tts_text_fetch 签名使用；回查线程
  // 只触碰值捕获状态与本槽（shared_ptr 保活），零 this 依赖
  struct FetchLines
  {
    std::string local_line;   // =1= 请求行输出：形如 " text=话术 domain=xxx"
    std::string cloud_line;   // =2= text.done 输出：纯话术文本（旧固件）
    std::string stream_line;  // =3= 状态流输出：形如 "text=\"话术\" domain=\"xxx\""
    std::string audio_line;   // =4= audio.done 输出：全量话术（旧固件，
                              //   \n 转义已还原为空格）
    std::string nlg_line;     // =5= nlg 分段话术拼接（可能不全，折行分段取不到）
    std::string nlg2_line;    // =6= handle_nlg_result 话术拼接（=5= 折行互补源）
  };
  struct FetchResult
  {
    std::string trace_id;
    FetchLines lines;
  };
  struct FetchShared
  {
    std::mutex mutex;
    std::deque<FetchResult> results;  // 上限 16，满丢新（防长期断连积压）
  };

  // 回调投递到工作线程（队列上限 64，防积压）
  void emit(std::function<void()> task);
  void on_conv_msg(const aimdk_msgs::msg::AgentConversationState::SharedPtr msg);
  void on_tts_msg(const aimdk_msgs::msg::TtsStatus::SharedPtr msg);
  void on_asr_msg(const aimdk_msgs::msg::AsrResult::SharedPtr msg);
  void on_show_text_msg(const aimdk_msgs::msg::AgentShowText::SharedPtr msg);
  // 字幕流话术直读匹配（工作线程串行，按到达态智能兜底）：
  //   1) 按 session_id 累加合并文本（merge_show_text_chunk，防流式拆包与
  //      START/CONTENT 重复带全文）；
  //   2) 未曾命中时尝试 match_phrases：命中即标记 matched=true；未命中且
  //      文本有更新则直接触发 on_tts_text 观测行；
  //   3) 无论命中与否，收到非空字幕的 session_id 均登记在 show_text_sessions_，
  //      使 queue_tts_text_fetch 跳过该轮 SSH 回查（日常 0 SSH）；若发生
  //      UDP 丢包 / 本地技能不发字幕 / 旧固件零发布，该 session_id 不在表内，
  //      方案二异步回查自动兜底
  void handle_show_text(const std::string & text, const std::string & session_id);
  // 判定 trace_id 是否已被字幕流覆盖（已收到对应 session_id 的非空字幕）
  // 或属于本进程自产 PlayTts（仅工作线程调用，免锁）
  bool is_covered_by_show_text(const std::string & trace_id) const;
  bool is_self_tts_trace(const std::string & trace_id) const;
  // TTS 话术回查，异步三段式（dinner D-029 同款：SSH 移出 worker——
  // 其 2026-11-17 真机实录一次全量扫描阻塞 worker ~3.5s、唤醒即停随之
  // 晚 3.5s；教训为 SSH 阻塞绝不入工作线程）：
  //   queue_tts_text_fetch（工作线程）：trace 去重 + 白名单守卫 + 挂入
  //     5 秒决策窗待决队列（不立刻派 SSH——真机实测 SPEAKING 常比字幕
  //     流早到 0.1~4s，立刻派会白跑；等字幕先到即撤单）；
  //   process_pending_fetches（worker 200ms 周期）：逐条检查待决——
  //     字幕流已覆盖该 trace（命中或普通观测已处理）→ 撤单零 SSH；
  //     到期仍未覆盖（真丢包/本地技能不发字幕/旧固件零发布）→ 派发
  //     detached 回查线程（值捕获零 this，析构置 fetch_alive_ 后线程
  //     自行退出，共享槽经 shared_ptr 保活无 UAF）；
  //   回查线程：两次尝试（600ms 间隔）跑 SSH 命令——按固件门控选窗口
  //     源（新版 logging/*/*_main.log.zst zstd 桶 / 旧版 agent.log 平铺，
  //     各截 32MB/文件尾窗成本恒定，不随日志滚到 100MB 恶化——dinner
  //     D-029 同款窗口），单次 grep -aF <event_id> 滤入临时文件后跑
  //     六条提取路径（=1= received request 请求行 / =2= text.done JSON /
  //     =3= dispatching status 状态流 / =4= audio.done JSON / =5= nlg
  //     result 分段拼接 / =6= handle_nlg_result 拼接。=2=/=4= 为旧固件
  //     路径——新固件桶内无该两类行自然落空，全路径并存新旧版本机器人
  //     兼容，勿删）；
  //   consume_tts_text_fetch（工作线程）：候选解析 + 统一决策
  //     （consume_fetched_texts：任一候选命中即消化；全未命中打最长
  //     候选观测行并解除去重标记，允许终态重查——候选可能残缺，分波/
  //     折行场景 2026-10-27 现场需求）+ 语料匹配。
  // 旧固件机器人的兜底回查因此固定晚 3 秒（后台异步，无体感）；新固件
  // 常态 0 次 SSH
  void queue_tts_text_fetch(const std::string & trace_id);
  void process_pending_fetches();
  void spawn_fetch_thread(const std::string & trace_id);
  void consume_tts_text_fetch(const std::string & trace_id, const FetchLines & lines);
  void drain_fetch_results();
  // 回查线程侧：跑一次 SSH 合并命令（pop 阻塞读），按 =1=..=6= 标记
  // 分段回收各路径首条输出。静态成员：FetchLines 为私有嵌套类型，匿名
  // 命名空间自由函数无法命名（值捕获零 this 纪律由调用侧 lambda 保证）
  static FetchLines ssh_fetch_lines(const std::string & cmd);
  // agent TTS 话术的语料匹配（含冷却），工作线程执行。trace_id = 话术
  // 来源 TTS（navigate/relocate 延迟触发挂起时等其终态用）。
  // 返回 true = 话术已被语料规则消化（命中，含冷却中/挂起），调用方
  // 据此跳过 on_tts_text 打印（「agent 事件」行与「语料命中」行不双打）
  bool match_phrases(const std::string & text, const std::string & trace_id);
  // TTS 终态（END/STOP/ERROR）落地（工作线程）：记录已结束 trace；
  // 挂起中的延迟语料 trace 匹配则触发
  void on_tts_finished(const std::string & trace_id);
  // 触发挂起的延迟语料（无挂起 no-op）。why = 触发路径（日志用）。
  // 在工作线程直接调 on_phrase（不经队列，调用点已串行）
  void fire_deferred(const char * why);
  // 延迟语料超时兜底（worker 空转周期调用）：挂起到期仍未等来终态
  //（TtsStatus 丢失）强制触发
  void check_deferred_deadline();

  rclcpp::Node::SharedPtr node_;  // 所属节点（订阅与日志）
  Config config_;                 // 语料规则（构造后不变；navigate 动态
                                   // 规则另存 navigate_rules_）
  // 动态生成的导航语料规则（点位映射表下发/加载后由 set_navigate_rules
  // 更新，main.cpp 按模板生成）。仅工作线程访问（set 经 emit 队列投递、
  // match_phrases 工作线程读），免锁
  std::vector<PhraseRule> navigate_rules_;

  std::atomic<std::uint32_t> last_main_{0};  // AgentConversationMainState::IDLE
  std::atomic<bool> speaking_{false};
  std::atomic<bool> idle_fired_{true};      // 抑制启动时初始 IDLE 状态的误报
  // 动作 -> 冷却截止时刻。仅工作线程（TTS 话术匹配）访问，无需加锁
  std::unordered_map<std::string, std::chrono::steady_clock::time_point> cooldown_until_;
  // 已回查过话术的 trace_id（去重，每条 TTS 只查一次；超限清理防长跑
  // 无限增长）。仅工作线程访问
  std::set<std::string> fetched_traces_;
  // ---- 字幕流按 session_id 累加拼接与到达态登记（仅工作线程访问，免锁）----
  struct ShowTextSession
  {
    std::string text;      // 该 session 已收到的累加话术
    bool matched{false};   // 是否已命中语料（防后续分片重复打观测行）
  };
  std::unordered_map<std::string, ShowTextSession> show_text_sessions_;
  std::deque<std::string> show_text_order_;  // FIFO 淘汰顺序（上限 64）
  // ---- 本进程自产 PlayTts trace 前缀（仅工作线程访问，免锁）----
  std::unordered_set<std::string> self_trace_prefix_set_;
  std::deque<std::string> self_trace_prefix_order_;  // FIFO 淘汰顺序（上限 64）
  // ---- navigate/relocate 语料延迟触发挂起（2026-10-17 现场需求：等
  // agent 把命中语料的这句话说完——导航动身 / 重定位发定位。仅工作
  // 线程访问，免锁 ----
  struct DeferredPhrase
  {
    std::string action;               // "navigate" / "relocate" / "welcome_prep"
    std::string point;                // 目标点位名（车型名/航点名/迎宾点名）
    std::string text;                 // 命中时的 agent 话术（日志/回调透传）
    std::string trace_id;             // 话术来源 TTS 的 trace（终态比对用）
    std::chrono::steady_clock::time_point deadline;  // 超时兜底到期时刻
  };
  std::optional<DeferredPhrase> deferred_;
  // 已到终态的 TTS trace（话术回查慢于 END 的乱序判定：挂起前该 trace
  // 已结束则立即触发）。有界防增长：超限整体清空（丢的只是乱序判定，
  // 兜底由 deadline 承担）。仅工作线程访问
  std::unordered_set<std::string> finished_traces_;

  rclcpp::Subscription<aimdk_msgs::msg::AgentConversationState>::SharedPtr sub_conv_;
  rclcpp::Subscription<aimdk_msgs::msg::TtsStatus>::SharedPtr sub_tts_;
  rclcpp::Subscription<aimdk_msgs::msg::AsrResult>::SharedPtr sub_asr_;
  rclcpp::Subscription<aimdk_msgs::msg::AgentShowText>::SharedPtr sub_show_text_;

  std::thread worker_;
  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::queue<std::function<void()>> queue_;
  std::atomic<bool> running_{true};

  // ---- 异步话术回查（dinner D-029 同款）：回查线程写、worker 读。
  // shared_ptr 保活：析构只置 fetch_alive_ 不 join（阻塞 SSH 流读无法
  // 可靠唤醒），在飞线程结束后自行退出，期间触碰的槽经 shared_ptr
  // 无 UAF。use_new_agent_log_ / firmware_version_ 构造解析一次，之后
  // 只读（回查线程值捕获）----
  std::shared_ptr<FetchShared> fetch_shared_;
  std::shared_ptr<std::atomic<bool>> fetch_alive_;
  bool use_new_agent_log_{false};       // 构造时固件门控判定的布局
  std::string firmware_version_;        // 本机 firmware_version 原文（日志用）
  // ---- 5 秒决策窗待决回查（仅工作线程访问，免锁）：SPEAKING 常比字幕
  // 流早到 0.1~4s（2026-12-04 真机实测），立刻派 SSH 会白跑——先挂待决，
  // 字幕先到即撤单，到期仍未覆盖才真派发 ----
  struct PendingFetch
  {
    std::string trace_id;
    std::chrono::steady_clock::time_point deadline;  // 5s 决策窗到期时刻
  };
  std::deque<PendingFetch> pending_fetches_;  // 上限 32，满丢最旧
};

}  // namespace guide_pulse
