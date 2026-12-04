// ============================================================================
// AgentMonitor 实现：话题订阅、状态机判定与语料匹配，见 agent_monitor.hpp
// 文件头。
// ============================================================================
#include "guide_pulse/agent_monitor.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <utility>

namespace guide_pulse
{

using aimdk_msgs::msg::AgentConversationMainState;
using aimdk_msgs::msg::AgentConversationState;
using aimdk_msgs::msg::AgentConversationSubState;
using aimdk_msgs::msg::AgentShowText;
using aimdk_msgs::msg::AsrResult;
using aimdk_msgs::msg::TtsStatus;
using aimdk_msgs::msg::TtsStatusType;

// ---------------------------------------------------------------------------
// 语料归一化与匹配（纯函数，单测覆盖：test_agent_monitor.cpp）
// ---------------------------------------------------------------------------
namespace
{

// 回查窗口字节（dinner D-029 同款 32MB/文件：旧 agent.log 滚到 100MB
// 全量 grep 线性恶化事故的解法；新布局 5 分钟桶本身就小，截尾仅为最坏
// 情况兜底）。置于文件头匿名区：构造函数（布局门控 INFO）即需引用
constexpr long kFetchWindowBytes = 33554432L;  // 32MB/文件

// 3/5 秒决策窗（2026-12-04 真机实测）：SPEAKING 常比字幕流早到，陪伴/
// 短应答类语句字幕迟到 3.7~4s（云端大模型回复则即时到达）——决策窗取
// 5s 覆盖实测最大迟到；到期仍未见字幕才真派 SSH（真丢包/旧固件/本地
// 技能不发字幕的兜底，旧固件兜底回查固定晚 5s 无体感）
constexpr int kShowTextDecisionWindowSeconds = 5;

constexpr char kFirmwareVersionPath[] = "/robot/software/firmware_version";

// UTF-8 解码一个码点；失败返回 false（非法序列，调用方终止处理）
bool decode_utf8(const std::string & s, std::size_t & i, std::uint32_t & cp)
{
  const auto b0 = static_cast<unsigned char>(s[i]);
  std::size_t len = 0;
  std::uint32_t val = 0;
  if ((b0 & 0xE0) == 0xC0) { len = 2; val = b0 & 0x1F; }
  else if ((b0 & 0xF0) == 0xE0) { len = 3; val = b0 & 0x0F; }
  else if ((b0 & 0xF8) == 0xF0) { len = 4; val = b0 & 0x07; }
  else { return false; }
  if (i + len > s.size()) { return false; }
  for (std::size_t k = 1; k < len; ++k) {
    const auto bk = static_cast<unsigned char>(s[i + k]);
    if ((bk & 0xC0) != 0x80) { return false; }
    val = (val << 6) | (bk & 0x3F);
  }
  i += len;
  cp = val;
  return true;
}

void append_utf8(std::string & out, std::uint32_t cp)
{
  if (cp < 0x80) {
    out.push_back(static_cast<char>(cp));
  } else if (cp < 0x800) {
    out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
    out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
  } else if (cp < 0x10000) {
    out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
    out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
    out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
  } else {
    out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
    out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
    out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
    out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
  }
}

}  // namespace

std::string normalize_phrase_text(const std::string & text)
{
  std::string out;
  out.reserve(text.size());
  std::size_t i = 0;
  while (i < text.size()) {
    const auto b = static_cast<unsigned char>(text[i]);
    if (b < 0x80) {
      // ASCII：仅保留字母数字（转小写），空白与标点丢弃
      if (std::isalnum(b) != 0) {
        out.push_back(static_cast<char>(std::tolower(b)));
      }
      ++i;
      continue;
    }
    std::uint32_t cp = 0;
    if (!decode_utf8(text, i, cp)) {
      break;  // 非法 UTF-8：保守终止（防御，ASR 文本应为合法 UTF-8）
    }
    // 保留 CJK 表意文字（含扩展 A/兼容表意）；CJK 标点/全角符号/
    // 各类空白外的其他符号一律丢弃
    if ((cp >= 0x3400 && cp <= 0x4DBF) || (cp >= 0x4E00 && cp <= 0x9FFF) ||
      (cp >= 0xF900 && cp <= 0xFAFF))
    {
      append_utf8(out, cp);
    } else if (cp >= 0x00C0 && cp <= 0x02FF && cp != 0x00D7 && cp != 0x00F7) {
      // 拉丁扩展/IPA 字母（À..ɏ，2026-10-19 现场需求：点位名含车型
      // 音标如「比亚迪ætəʊ 1」——æ/ə/ʊ 在此区间；丢弃会使语料缺字符
      // 被截短，过短易误命中其他「比亚迪..N」话术，必须保留参与匹配；
      // ×(00D7)/÷(00F7) 是符号非字母，仍丢弃）。拉丁扩展-1 大写
      //（00C0..00DE）+0x20 转小写，与 ASCII 同口径；0x0100 起的
      // 大小写映射复杂不做（音标车型名实际全小写）
      if (cp >= 0x00C0 && cp <= 0x00DE) {
        cp += 0x20;
      }
      append_utf8(out, cp);
    }
  }
  return out;
}

bool phrase_matches(const std::string & asr_text, const std::string & phrase)
{
  const auto normalized_asr = normalize_phrase_text(asr_text);
  const auto normalized_phrase = normalize_phrase_text(phrase);
  if (normalized_phrase.empty()) {
    return false;  // 语料归一化后为空（纯标点）不作为有效触发词
  }
  return normalized_asr.find(normalized_phrase) != std::string::npos;
}

std::string strip_item0_prefix(const std::string & trace_id)
{
  constexpr char kPrefix[] = "item_0_";
  if (trace_id.rfind(kPrefix, 0) == 0) {
    return trace_id.substr(sizeof(kPrefix) - 1);
  }
  return trace_id;
}

bool trace_matches_session_or_prefix(
  const std::string & trace_id, const std::string & base)
{
  if (base.empty() || trace_id.empty()) {
    return false;
  }
  const std::string norm = strip_item0_prefix(trace_id);
  if (norm == base) {
    return true;
  }
  return norm.size() > base.size() &&
         norm.compare(0, base.size(), base) == 0 &&
         norm[base.size()] == '_';
}

bool merge_show_text_chunk(std::string & accumulated, const std::string & chunk)
{
  if (chunk.empty()) {
    return false;
  }
  if (accumulated.empty()) {
    accumulated = chunk;
    return true;
  }
  if (accumulated.find(chunk) != std::string::npos) {
    return false;  // 重复包或已被包含（如 START/CONTENT 重复携带全文）
  }
  if (chunk.find(accumulated) != std::string::npos) {
    accumulated = chunk;  // 上游发的是更全的累计全文，直接替换
    return true;
  }
  accumulated += chunk;  // 增量分片：累加拼接防跨片切开固定语料
  return true;
}

bool firmware_version_at_least(const std::string & raw, const std::string & minimum)
{
  // 提取首个 v<数字>[.<数字>]{2,3} token：从每个 'v'/'V' 处尝试解析
  // 三~四段全数字版本（v2d2 之类 v 后非纯数字段的假前缀解析失败自然
  // 跳过继续找——qy2501_2_v2d2-soc1-v1.1.10.3-R-... 取到 v1.1.10.3）
  const auto extract = [](const std::string & s, long out[4]) {
      for (std::size_t i = 0; i < s.size(); ++i) {
        if (s[i] != 'v' && s[i] != 'V') {
          continue;
        }
        long seg[4] = {0, 0, 0, 0};
        std::size_t pos = i + 1;
        int got = 0;
        bool ok = true;
        for (int k = 0; k < 4; ++k) {
          if (k > 0) {
            if (pos < s.size() && s[pos] == '.') {
              ++pos;
            } else {
              break;  // 无下一段：三段也合法
            }
          }
          if (pos >= s.size() || s[pos] < '0' || s[pos] > '9') {
            ok = false;
            break;
          }
          long v = 0;
          while (pos < s.size() && s[pos] >= '0' && s[pos] <= '9') {
            v = v * 10 + (s[pos] - '0');
            ++pos;
          }
          seg[k] = v;
          ++got;
        }
        if (ok && got >= 3) {
          for (int k = 0; k < 4; ++k) {
            out[k] = seg[k];
          }
          return true;
        }
      }
      return false;
    };
  long a[4] = {0, 0, 0, 0};
  long b[4] = {0, 0, 0, 0};
  if (!extract(raw, a) || !extract(minimum, b)) {
    return false;  // 提取失败保守判旧（旧实现原样保留，dinner D-033 同款）
  }
  for (int k = 0; k < 4; ++k) {
    if (a[k] != b[k]) {
      return a[k] > b[k];
    }
  }
  return true;  // 全等
}

FetchVerdict consume_fetched_texts(
  const std::vector<std::string> & candidates,
  const std::function<bool(const std::string &)> & matcher,
  std::string & observe_text)
{
  if (candidates.empty()) {
    return FetchVerdict::kEmpty;
  }
  for (const auto & text : candidates) {
    if (matcher(text)) {
      return FetchVerdict::kConsumed;  // 命中即消化（冷却/延迟触发在 matcher 内收尾）
    }
  }
  // 全部未命中：观测行取最长候选（各日志源里最全的那份，信息不降级）
  observe_text = *std::max_element(
    candidates.begin(), candidates.end(),
    [](const std::string & a, const std::string & b) {return a.size() < b.size();});
  return FetchVerdict::kMissRecheck;
}

// ---------------------------------------------------------------------------
// 节点实现
// ---------------------------------------------------------------------------
AgentMonitor::AgentMonitor(rclcpp::Node::SharedPtr node, const Config & config)
: node_(std::move(node)), config_(config)
{
  // QoS 与发布端匹配：BEST_EFFORT
  rclcpp::QoS qos(10);
  qos.best_effort();
  sub_conv_ = node_->create_subscription<AgentConversationState>(
    "/aima/agent/interaction_state", qos,
    [this](AgentConversationState::SharedPtr msg) { on_conv_msg(msg); });
  sub_tts_ = node_->create_subscription<TtsStatus>(
    "/interaction/tts_status", qos,
    [this](TtsStatus::SharedPtr msg) { on_tts_msg(msg); });
  if (!config_.rules.empty()) {
    RCLCPP_INFO(
      node_->get_logger(), "语料检测开启: 规则 %zu 组 冷却 %ds（匹配 agent TTS 应答话术）",
      config_.rules.size(), config_.cooldown_seconds);
  }
  // ASR 订阅仅作观测（打印用户原话，排查用），不参与语料匹配
  sub_asr_ = node_->create_subscription<AsrResult>(
    config_.asr_topic, qos,
    [this](AsrResult::SharedPtr msg) { on_asr_msg(msg); });
  // 字幕流订阅（2026-12-03 现场验证：新固件 agent 应答话术含完整文本，
  // TTS 开播前后即达，DDS 直读匹配；旧固件零发布，日志回查兜底仍工作）
  if (!config_.show_text_topic.empty()) {
    sub_show_text_ = node_->create_subscription<AgentShowText>(
      config_.show_text_topic, qos,
      [this](AgentShowText::SharedPtr msg) { on_show_text_msg(msg); });
    RCLCPP_INFO(
      node_->get_logger(), "字幕流话术直读开启: %s（未发布时回查日志兜底）",
      config_.show_text_topic.c_str());
  }
  // ---- 异步话术回查设施（dinner D-029 同款）：槽与 alive 旗标用
  // shared_ptr 保活——析构置 alive 不 join（阻塞 SSH 流读无法可靠唤醒），
  // 在飞回查线程结束后自行退出，期间触碰的槽无 UAF ----
  fetch_shared_ = std::make_shared<FetchShared>();
  fetch_alive_ = std::make_shared<std::atomic<bool>>(true);
  // ---- 回查日志布局门控（dinner D-033 同款）：读本机固件版本与阈值
  // 做四段数值比较分流；解析失败保守旧版。现场新旧固件机器并存，勿删
  // 旧布局路径 ----
  {
    std::ifstream fw_file(kFirmwareVersionPath);
    std::getline(fw_file, firmware_version_);
  }
  use_new_agent_log_ =
    firmware_version_at_least(firmware_version_, config_.firmware_version_new_log_min);
  RCLCPP_INFO(
    node_->get_logger(), "回查日志布局: %s（固件「%s」阈值 %s）",
    use_new_agent_log_ ? "新版 logging/*/*_main.log.zst zstd 桶" :
    "旧版 agent.log 平铺",
    firmware_version_.c_str(), config_.firmware_version_new_log_min.c_str());
  // 回调工作线程：慢逻辑不阻塞 DDS 收包。空转唤醒周期顺带做延迟语料
  // 的超时兜底检查与回查结果槽抽干（锁外执行，不碰队列锁）
  worker_ = std::thread([this] {
    while (running_.load()) {
      std::function<void()> task;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait_for(lock, std::chrono::milliseconds(200), [this] { return !queue_.empty(); });
        if (!queue_.empty()) {
          task = std::move(queue_.front());
          queue_.pop();
        }
      }
      if (task) {
        task();
      } else {
        check_deferred_deadline();
      }
      drain_fetch_results();
      process_pending_fetches();  // 5 秒决策窗复查：字幕覆盖即撤单，到期派 SSH
    }
  });
}

AgentMonitor::~AgentMonitor()
{
  running_.store(false);
  fetch_alive_->store(false);  // 在飞回查线程（detach 不 join）见旗标自行退出
  queue_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
}

void AgentMonitor::emit(std::function<void()> task)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  if (queue_.size() < 64) queue_.push(std::move(task));
  queue_cv_.notify_one();
}

void AgentMonitor::on_conv_msg(const AgentConversationState::SharedPtr msg)
{
  const std::uint32_t main = msg->main_state.value;
  const std::uint32_t sub = msg->sub_state.value;
  const std::uint32_t prev = last_main_.exchange(main);
  idle_fired_.store(main == AgentConversationMainState::IDLE);  // 离开 IDLE 重置结束标志

  // 唤醒：空闲 -> 聆听（区别于播报完回聆听）
  if (prev == AgentConversationMainState::IDLE && main == AgentConversationMainState::LISTENING) {
    auto cb = on_wakeup;
    emit([cb] { if (cb) cb(); });
  }
  // 用户开口
  if (main == AgentConversationMainState::LISTENING && sub == AgentConversationSubState::VOICE_ACTIVE) {
    std::string event_id = msg->event_id;
    auto cb = on_user_voice;
    emit([cb, event_id] { if (cb) cb(event_id); });
  }
  // 开始播报（SPEAKING 状态携带 trace_id，比 TtsStatus 终止态早整个
  // 播报时长——云端链路话术回查从这里提前触发；text.done 日志在开播
  // 前已写入，与 TtsStatus 触发点靠 fetched_traces_ 去重。注：对话状态
  // 无 domain 字段，自产播报也会触发一次回查，落空即止）
  if (main == AgentConversationMainState::SPEAKING && !speaking_.load()) {
    speaking_.store(true);
    std::string trace_id = msg->trace_id;
    auto cb = on_speaking;
    emit([cb, trace_id] { if (cb) cb(trace_id); });
    if (config_.fetch_tts_text && !trace_id.empty()) {
      emit([this, trace_id] { queue_tts_text_fetch(trace_id); });
    }
  }
  // 整轮对话结束（回 IDLE 且不在播报）
  if (main == AgentConversationMainState::IDLE && !speaking_.load() && !idle_fired_.exchange(true)) {
    auto cb = on_idle;
    emit([cb] { if (cb) cb(); });
    // 延迟语料兜底：整轮对话结束 = 话肯定说完了（TtsStatus 终态丢失
    // 场景；正常路径该 trace 终态早已触发，此处 no-op）
    emit([this] { fire_deferred("对话结束"); });
  }
}

void AgentMonitor::on_tts_msg(const TtsStatus::SharedPtr msg)
{
  const std::uint8_t status = msg->tts_status.value;
  std::string trace_id = msg->trace_id;
  const bool finished = status == TtsStatusType::TTS_STATUE_TYPE_END ||
                        status == TtsStatusType::TTS_STATUS_TYPE_STOP ||
                        status == TtsStatusType::TTS_STATUS_TYPE_ERROR;

  // 原始事件（BEGIN/END/STOP/ERROR）
  if (status == TtsStatusType::TTS_STATUS_TYPE_BEGIN || finished) {
    auto cb = on_tts_event;
    emit([cb, status, trace_id] { if (cb) cb(status, trace_id); });
  }
  // 状态事件触发异步回查话术原文（一轮对话可含多条 TTS，trace 各异）。
  // 2026-10-15 22:51 真机实测：云端流式链路的 TtsStatus 只发 END(3)，
  // 不发 BEGIN(1)（本地 TTS 链路两者都发）——BEGIN 与终止态均触发，
  // 同一 trace 由 fetched_traces_ 去重。
  // 注：实测原厂/自产 TtsStatus.domain 恒为空，self_domain 过滤当前
  // 不生效，保留待原厂填充 domain 后自行起效
  if (config_.fetch_tts_text && !trace_id.empty() &&
    (status == TtsStatusType::TTS_STATUS_TYPE_BEGIN || finished) &&
    msg->domain != config_.self_domain)
  {
    emit([this, trace_id] { queue_tts_text_fetch(trace_id); });
  }
  // 播报结束：END/STOP/ERROR
  if (finished) {
    if (speaking_.exchange(false)) {
      auto cb = on_speaking_end;
      emit([cb, trace_id] { if (cb) cb(trace_id); });
    }
    // 终态落地（无条件，不依赖 speaking_ 标志）：记录已结束 trace，
    // 挂起中的延迟语料（navigate 等说完再触发）trace 匹配则触发
    emit([this, trace_id] { on_tts_finished(trace_id); });
  }
}

void AgentMonitor::on_asr_msg(const AsrResult::SharedPtr msg)
{
  if (!msg->is_final) {
    return;  // 只上报最终结果（中间结果不稳定）
  }
  const std::string text = msg->text;
  if (text.empty()) {
    return;
  }
  // 每句最终识别文本上报（观测/排查：语料未命中时先看识别原文）
  auto utter_cb = on_user_utterance;
  emit([utter_cb, text] { if (utter_cb) utter_cb(text); });
}

void AgentMonitor::on_show_text_msg(const AgentShowText::SharedPtr msg)
{
  if (msg->text.empty()) {
    return;  // 无文本消息（如部分 END）无匹配面
  }
  std::string text = msg->text;
  std::string session_id = msg->session_id;
  emit([this, text, session_id] { handle_show_text(text, session_id); });
}

// ---------------------------------------------------------------------------
// 字幕流话术直读（工作线程串行执行，成员免锁，按到达态智能兜底）
// ---------------------------------------------------------------------------
void AgentMonitor::handle_show_text(const std::string & text, const std::string & session_id)
{
  // 空 session_id 兜底：无法按会话拼接或登记，直接单条尝试匹配
  if (session_id.empty()) {
    if (!match_phrases(text, "")) {
      auto cb = on_tts_text;
      emit([cb, text] { if (cb) cb("", text); });
    }
    return;
  }
  // 有界会话表（上限 64 轮，FIFO 淘汰防长跑内存增长）
  auto it = show_text_sessions_.find(session_id);
  if (it == show_text_sessions_.end()) {
    if (show_text_order_.size() >= 64U) {
      show_text_sessions_.erase(show_text_order_.front());
      show_text_order_.pop_front();
    }
    show_text_order_.push_back(session_id);
    it = show_text_sessions_.emplace(session_id, ShowTextSession{}).first;
  }
  auto & session = it->second;
  const bool updated = merge_show_text_chunk(session.text, text);
  if (session.matched) {
    return;  // 本轮已命中语料消化，后续重复/尾巴分片不再处理
  }
  if (match_phrases(session.text, session_id)) {
    session.matched = true;
    return;
  }
  // 普通闲聊/唤醒应答（未命中语料）：本轮已收到字幕，直接在毫秒级
  // 打印观测行；session_id 已登记在 show_text_sessions_，后续
  // SPEAKING/TtsStatus 会被 is_covered_by_show_text 拦下，省去 SSH
  if (updated) {
    auto cb = on_tts_text;
    const std::string observed = session.text;
    emit([cb, session_id, observed] { if (cb) cb(session_id, observed); });
  }
}

bool AgentMonitor::is_covered_by_show_text(const std::string & trace_id) const
{
  for (const auto & sid : show_text_order_) {
    if (trace_matches_session_or_prefix(trace_id, sid)) {
      return true;
    }
  }
  return false;
}

bool AgentMonitor::is_self_tts_trace(const std::string & trace_id) const
{
  for (const auto & prefix : self_trace_prefix_order_) {
    if (trace_matches_session_or_prefix(trace_id, prefix)) {
      return true;
    }
  }
  return false;
}

void AgentMonitor::register_self_trace_prefix(const std::string & prefix)
{
  if (prefix.empty()) {
    return;
  }
  emit([this, prefix] {
      if (!self_trace_prefix_set_.insert(prefix).second) {
        return;  // 已登记过
      }
      if (self_trace_prefix_order_.size() >= 64U) {
        self_trace_prefix_set_.erase(self_trace_prefix_order_.front());
        self_trace_prefix_order_.pop_front();
      }
      self_trace_prefix_order_.push_back(prefix);
    });
}

// ---------------------------------------------------------------------------
// agent TTS 话术的语料匹配（工作线程串行执行，成员免锁）
// ---------------------------------------------------------------------------
void AgentMonitor::set_navigate_rules(std::vector<PhraseRule> rules)
{
  RCLCPP_INFO(
    node_->get_logger(), "导航语料规则更新: %zu 条（随点位映射表生成）",
    rules.size());
  emit([this, rules = std::move(rules)]() mutable {
      navigate_rules_ = std::move(rules);  // 工作线程串行替换，与匹配免锁
    });
}

bool AgentMonitor::match_phrases(const std::string & text, const std::string & trace_id)
{
  const auto now = std::chrono::steady_clock::now();
  // trace 归一（幂等）：字幕流直读传入 session_id（event_xxx 形态），
  // 日志回查传入 TtsStatus/interaction_state 原文（item_0_event_xxx
  // 形态）——挂起与终态（on_tts_finished）比对须同形态，否则终态对
  // 不上挂起，延迟语料要等 15s 超时兜底才触发（见 strip_item0_prefix）
  const std::string trace = strip_item0_prefix(trace_id);
  // 单组规则表的匹配尝试：命中即按规则收尾（冷却/延迟/触发），返回
  // true = 该话术已被消化（调用方据此跳过 on_tts_text 打印）
  const auto try_rules = [&](const std::vector<PhraseRule> & rules) {
      for (const auto & rule : rules) {
        bool hit = false;
        for (const auto & phrase : rule.phrases) {
          if (phrase_matches(text, phrase)) {
            hit = true;
            break;
          }
        }
        if (!hit) {
          continue;
        }
        // 冷却键 = action+point：relocate 的 A~E 五点互不挤占（各点话术不同，
        // 不存在互相复读；冷却只为防同一点被 agent 复读重复触发）
        auto & until = cooldown_until_[rule.action + "@" + rule.point];
        if (now < until) {
          RCLCPP_DEBUG(
            node_->get_logger(), "语料命中但冷却中(%lds): action=%s",
            std::chrono::duration_cast<std::chrono::seconds>(until - now).count(),
            rule.action.c_str());
          return true;  // 一条话术至多触发第一个命中的规则（已被消化）
        }
        until = now + std::chrono::seconds(config_.cooldown_seconds);
        RCLCPP_INFO(
          node_->get_logger(), "语料命中: action=%s point=%s agent话术「%s」",
          rule.action.c_str(), rule.point.c_str(), text.c_str());
        // navigate/relocate/welcome_prep/send_off 延迟触发（2026-10-17 现场需求；
        // welcome_prep 2026-10-18 迎宾准备；send_off 2026-10-21 送客）：命中时 agent
        // 正在说这句话（「请稍等」/「开始重定位」/「整装待发」/
        // 「热情相送宾至如归」），立即执行体验差——navigate 边说边动身、relocate 话音未落就发「重定位成功」自产播报
        // 与 agent 话音相撞——挂起等该 trace 的 TTS 终态再触发。该 trace
        // 已结束（话术回查慢于终态的乱序，如本地链路 BEGIN 触发的回查落空
        // 重试）则立即触发不等待。15s 为 TtsStatus 丢失的兜底上限（话术
        // ~20 字 ≈ 5s 播完，宽裕；到期由 check_deferred_deadline 强制触发）
        const bool already_finished = std::any_of(
          finished_traces_.begin(), finished_traces_.end(),
          [&trace](const std::string & ft) {
            return trace_matches_session_or_prefix(ft, trace);
          });
        if ((rule.action == "navigate" || rule.action == "relocate" ||
            rule.action == "welcome_prep" || rule.action == "send_off") &&
          !trace.empty() &&
          !already_finished)
        {
          deferred_ = DeferredPhrase{
            rule.action, rule.point, text, trace,
            now + std::chrono::seconds(15)};
          return true;
        }
        auto cb = on_phrase;
        emit([cb, action = rule.action, point = rule.point, text] {
          if (cb) {cb(action, point, text);}
        });
        return true;  // 一条话术至多触发第一个命中的规则
      }
      return false;  // 本组规则未命中
    };
  // 先静态规则（yaml：welcome/qr/relocate/静态 navigate/...），再动态
  // 导航规则（点位映射表生成，表未下发时为空）；互不重叠（表下发后
  // 动态条目按表生成，与表同步）
  if (try_rules(config_.rules)) {
    return true;
  }
  return try_rules(navigate_rules_);
}

// ---------------------------------------------------------------------------
// navigate 延迟语料的挂起与触发（均工作线程串行执行，成员免锁）
// ---------------------------------------------------------------------------
void AgentMonitor::fire_deferred(const char * why)
{
  if (!deferred_.has_value()) {
    return;
  }
  const auto d = std::move(*deferred_);
  deferred_.reset();
  // 不打印触发行（2026-10-18 日志整理：挂起行已预告「说完再触发」，
  // 触发时刻由后续业务行体现）；why 仅调试期排查用
  (void)why;
  auto cb = on_phrase;
  if (cb) {
    cb(d.action, d.point, d.text);  // 调用点已在工作线程，直接调不经队列
  }
}

void AgentMonitor::on_tts_finished(const std::string & trace_id)
{
  // 归一后比对/入集：挂起侧（match_phrases）存的是 strip 后形态，TTS
  // 终态原文带 item_0_ 前缀（字幕流直读的挂起两侧形态本就不同）
  const std::string trace = strip_item0_prefix(trace_id);
  // 有界：超限整体清空防长期运行无限增长；丢的只是「挂起前已结束」
  // 的乱序判定，兜底由挂起超时承担
  if (finished_traces_.size() >= 128) {
    finished_traces_.clear();
  }
  finished_traces_.insert(trace);
  if (deferred_ && trace_matches_session_or_prefix(trace_id, deferred_->trace_id)) {
    fire_deferred("播报结束");
  }
}

void AgentMonitor::check_deferred_deadline()
{
  if (deferred_ && std::chrono::steady_clock::now() >= deferred_->deadline) {
    fire_deferred("超时兜底");
  }
}

// ---------------------------------------------------------------------------
// TTS 话术原文回查（异步两段式：SSH 在 detached 回查线程，解析匹配在
// worker——dinner D-029 同款，教训为其 2026-11-17 真机实录一次全量扫描
// 阻塞 monitor worker ~3.5s）。
// TtsStatus.text 恒为空（原厂转发时丢弃，2026-12-03 探针实测仍如此），话术
// 只在运控板日志。**2026-12-01 现场突变**：运控板 agent 固件升级后旧
// /robot/persist/log/agent/agent.log 冻结不再写入，日志迁移到统一日志系统
// /robot/persist/log/logging/<boot_id>/<stamp>_<boot_id>-N-0_main.log.zst
//（<boot_id> 为开机递增序号目录，每次重启 +1，不能写死；zstd 压缩、
// ~5 分钟一卷、实时 flush）。新日志里 agent 行格式
// `... I agent: [file.cpp:line] 消息`，六条提取路径并存（新旧固件机器人
// 兼容——旧固件桶内无 =2=/=4= 两类行自然落空，勿删）：
//   =1= 请求行（本地/自产 + agent 本地合成）：'TTSManager received request
//       item_id=<trace> event_id=<event> priority=N text_len=N text=话术
//       domain=xxx'——item_id 与 DDS trace_id 逐字相同（item_0_event_xxx
//       或 event_xxx_后缀 两种形态都在）；自产播报 domain=guide_pulse
//       （= tts_domain 配置），agent 为 omnissdk
//   =2= 云端流式 text.done JSON（旧固件主路径）："text":"话术"
//   =3= 状态流：'TTSManager dispatching status item_id=<trace> ... text="话术"
//       domain="xxx" ...'——同一 item 多次转发，text 前几行为空、末尾
//       非空行文本最全，故剔 text="" 后取最后一条
//   =4= 云端音频收尾 response.audio.done JSON（旧固件全量源，写入偏晚
//       靠终态重查兜底）
//   =5= 云端 NLG 结果：'received the last nlg result: 话术, event_id:
//       <event_id>'——NLG 流式按句分段一行一段，须全部分段拼接
//   =6= NLG 补强源：'DispatchManager::handle_nlg_result event_id: <event_id>,
//       nlg_text: 话术, done: true'——与 =5= 同内容不同打印路径（行前缀
//       长度不同，折行断点大概率错开），作 =5= 折行残缺时的额外候选
// 窗口（dinner D-029 成本恒定思想）：按文件截 32MB 尾窗物化一次六条
// grep 共享——检索键全锚定当前 trace（utterance 级新鲜度），成本不随
// 日志滚到 100MB 恶化；新布局解压后截尾、旧布局 tail -c。
// ---------------------------------------------------------------------------
namespace
{

// trace_id 白名单：DDS 外部数据拼 shell 命令，仅放行安全字符防注入
bool safe_trace_id(const std::string & trace_id)
{
  if (trace_id.empty() || trace_id.size() > 128) {
    return false;
  }
  for (const char c : trace_id) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
      (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.';
    if (!ok) {
      return false;
    }
  }
  return true;
}

// 简易 base64 编码（标准字母表，无换行）：远程命令编码后经单引号
// 传递，本地/远端两侧均零转义（多层引号转义在 dash/bash 下行为有
// 差异，2026-10-16 曾因此翻车——赋值路径被转义出非法字符导致快照
// 文件写失败、回查恒空）
std::string base64_encode(const std::string & in)
{
  static const char tbl[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve((in.size() + 2) / 3 * 4);
  std::uint32_t buf = 0;
  int bits = 0;
  for (const unsigned char c : in) {
    buf = (buf << 8) | c;
    bits += 8;
    if (bits == 24) {
      out += tbl[(buf >> 18) & 63];
      out += tbl[(buf >> 12) & 63];
      out += tbl[(buf >> 6) & 63];
      out += tbl[buf & 63];
      bits = 0;
      buf = 0;
    }
  }
  if (bits == 8) {
    buf <<= 16;
    out += tbl[(buf >> 18) & 63];
    out += tbl[(buf >> 12) & 63];
    out += "==";
  } else if (bits == 16) {
    buf <<= 8;
    out += tbl[(buf >> 18) & 63];
    out += tbl[(buf >> 12) & 63];
    out += tbl[(buf >> 6) & 63];
    out += '=';
  }
  return out;
}

}  // namespace

// 静态成员定义：跑一次 SSH 合并命令，按 =1=..=6= 标记分段回收各路径
// 首条输出行（空串 = 未查到/失败）。定义为类成员而非自由函数——
// FetchLines 为私有嵌套类型，匿名命名空间函数无法命名
// 注意 =5=/=6= 的 NLG 分段拼接是 `tr '\n' ' '` 拼成的一行（可能不全），
// 其余各路径取首条命中行
AgentMonitor::FetchLines AgentMonitor::ssh_fetch_lines(const std::string & cmd)
{
  FetchLines out;
  FILE * p = ::popen(cmd.c_str(), "r");  // NOLINT：命令由白名单校验的片段拼装
  if (p == nullptr) {
    return out;
  }
  char buf[1024];
  int section = 0;
  while (fgets(buf, sizeof(buf), p) != nullptr) {
    std::string line = buf;
    line.erase(line.find_last_not_of(" \r\n\t") + 1);
    if (line == "=1=") {section = 1; continue;}
    if (line == "=2=") {section = 2; continue;}
    if (line == "=3=") {section = 3; continue;}
    if (line == "=4=") {section = 4; continue;}
    if (line == "=5=") {section = 5; continue;}
    if (line == "=6=") {section = 6; continue;}
    if (line.empty()) {continue;}
    if (section == 1 && out.local_line.empty()) {
      out.local_line = line;
    } else if (section == 2 && out.cloud_line.empty()) {
      out.cloud_line = line;
    } else if (section == 3 && out.stream_line.empty()) {
      out.stream_line = line;
    } else if (section == 4 && out.audio_line.empty()) {
      out.audio_line = line;
    } else if (section == 5 && out.nlg_line.empty()) {
      out.nlg_line = line;
    } else if (section == 6 && out.nlg2_line.empty()) {
      out.nlg2_line = line;
    }
  }
  pclose(p);
  return out;
}

// worker 侧：trace 去重 + 守卫后挂入 3 秒决策窗待决队列（不立刻派发
// SSH——真机实录 SPEAKING 常比字幕流早到 0.1~3s，立刻派必白跑；到期
// 由 process_pending_fetches 复查：字幕先到即撤单，仍未覆盖才真派发）
void AgentMonitor::queue_tts_text_fetch(const std::string & trace_id)
{
  if (is_self_tts_trace(trace_id)) {
    return;  // 本进程自产 PlayTts：跳过回查（零浪费）
  }
  if (is_covered_by_show_text(trace_id)) {
    return;  // 本轮字幕流已直达处理（命中或普通观测已处理）：跳过回查；
             // 字幕丢包/未走字幕的技能/旧固件不在此列，3s 后自动放行兜底
  }
  if (fetched_traces_.size() >= 256U) {
    fetched_traces_.clear();  // 有界防长跑无限增长
  }
  if (!fetched_traces_.insert(trace_id).second) {
    return;  // 该 trace 已查过/已待决（SPEAKING 与 TtsStatus 双触发只查一次）
  }
  if (!safe_trace_id(trace_id) || config_.ssh_password.find('\'') != std::string::npos) {
    return;  // trace/密码含非法字符：静默跳过回查（防御，不打印）
  }
  if (pending_fetches_.size() >= 32U) {
    pending_fetches_.pop_front();  // 有界防积压，丢最旧
  }
  pending_fetches_.push_back(
    PendingFetch{trace_id,
      std::chrono::steady_clock::now() +
      std::chrono::seconds(kShowTextDecisionWindowSeconds)});
}

// worker 200ms 周期复查 5 秒决策窗：字幕先到即撤单（零 SSH），到期仍未
// 覆盖（真丢包/本地技能不发字幕/旧固件零发布）才派发 SSH 兜底
void AgentMonitor::process_pending_fetches()
{
  if (pending_fetches_.empty()) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  std::deque<PendingFetch> remaining;
  for (auto & pending : pending_fetches_) {
    if (is_self_tts_trace(pending.trace_id) ||
      is_covered_by_show_text(pending.trace_id))
    {
      fetched_traces_.erase(pending.trace_id);  // 字幕已覆盖：撤单（终态不再重查）
      continue;
    }
    if (now < pending.deadline) {
      remaining.push_back(std::move(pending));
      continue;
    }
    fetched_traces_.erase(pending.trace_id);  // 从去重表摘除：spawn 后的
    spawn_fetch_thread(pending.trace_id);     // 消费/重查语义与原实现一致
  }
  pending_fetches_.swap(remaining);
}

// 回查线程侧：派发 detached SSH 线程（两次尝试 600ms 间隔；值捕获零
// this，alive/槽经 shared_ptr 保活，析构置 alive 在飞线程自行退出无 UAF）
void AgentMonitor::spawn_fetch_thread(const std::string & trace_id)
{
  std::thread(
    [alive = fetch_alive_, shared = fetch_shared_, target = config_.ssh_target,
      password = config_.ssh_password, newlog = use_new_agent_log_, trace = trace_id]() {
      // 路径5/6 检索用的 event_id：trace 为 item_0_event_xxx 形态时剥
      // 前缀（白名单字符集剥前缀后仍安全；非该前缀原样参与匹配）。
      // 注意 =2=/=4= 按完整 trace 过滤的 JSON 行内含 event_id 子串，
      // 事件级预滤不丢行
      const std::string event_id = strip_item0_prefix(trace);
      const std::string win = std::to_string(kFetchWindowBytes);
      // 窗口物化一次、六条 grep 共享（dinner D-029 成本恒定：按文件截
      // 32MB 尾窗——旧 agent.log 滚到 100MB 全量 grep 线性恶化事故的
      // 解法；新布局 5 分钟桶本身小，截尾仅为最坏情况兜底）。新布局
      // 定位最新 boot 目录取最新 3 卷 tac 时间正序（跨卷 tail -1 取
      // 最新、NLG 拼接正序），再单次 grep -aF <event_id> 滤入临时
      // 文件（仅数十行）
      const std::string window_src =
        newlog
        ? "D=$(ls -dt /robot/persist/log/logging/[0-9]* 2>/dev/null | head -1); "
          "F=$(ls -t \"$D\"/*_main.log.zst 2>/dev/null | head -3 | tac); "
          "T=$(mktemp); trap 'rm -f \"$T\"' EXIT; "
          "if [ -n \"$F\" ]; then "
          "for f in $F; do zstd -dc \"$f\" 2>/dev/null | tail -c " + win + "; done "
          "| grep -aF '" + event_id + "' > \"$T\"; fi; "
        : "F=$(ls -t /robot/persist/log/agent/agent.log* 2>/dev/null | head -2 | tac); "
          "T=$(mktemp); trap 'rm -f \"$T\"' EXIT; "
          "for f in $F; do tail -c " + win + " \"$f\"; done "
          "| grep -aF '" + event_id + "' > \"$T\"; ";
      const std::string remote =
        window_src +
        "echo =1=; "
        "grep -a 'received request item_id=" + trace + " ' \"$T\""
        " | tail -1 | grep -ao ' text=.*'; echo; "
        "echo =2=; "
        "grep -a 'text.done' \"$T\" | head -1"
        " | grep -o '\"text\":\"[^\"]*\"' | cut -d'\"' -f4; "
        "echo =3=; "
        "grep -a 'dispatching status item_id=" + trace + " ' \"$T\""
        " | grep -ao 'text=\"[^\"]*\" domain=\"[^\"]*\"'"
        " | grep -av '^text=\"\"' | tail -1; "
        "echo =4=; "
        "grep -a 'response.audio.done' \"$T\""
        " | grep -a '\"item_id\":\"" + trace + "\"' | tail -1"
        " | grep -o '\"text\":\"[^\"]*\"' | cut -d'\"' -f4"
        " | sed 's/\\\\n/ /g; s/\\\\t/ /g'; "
        "echo =5=; "
        "grep -a 'received the last nlg result' \"$T\""
        " | grep -a \"event_id: " + event_id + "$\""
        " | sed 's/^.*nlg result: //; s/, event_id: [^,]*$//'"
        " | tr '\\n' ' '; echo; "
        "echo =6=; "
        "grep -a 'handle_nlg_result event_id: " + event_id + "' \"$T\""
        " | sed 's/^.*nlg_text: //; s/, done: .*$//'"
        " | tr '\\n' ' '; echo;";
      const std::string cmd =
        "SSHPASS='" + password + "' sshpass -e ssh "
        "-o StrictHostKeyChecking=accept-new -o ConnectTimeout=3 " + target +
        " 'echo " + base64_encode(remote) + " | base64 -d | sh'";
      // 两次尝试（600ms 间隔）兜底日志写入延迟；首次已有候选即止
      //（匹配决策在 worker，此处只判「有无候选」）
      FetchLines lines;
      for (int attempt = 0; attempt < 2; ++attempt) {
        lines = ssh_fetch_lines(cmd);
        const bool any = !lines.local_line.empty() || !lines.cloud_line.empty() ||
          !lines.stream_line.empty() || !lines.audio_line.empty() ||
          !lines.nlg_line.empty() || !lines.nlg2_line.empty();
        if (any || !alive->load()) {
          break;
        }
        if (attempt == 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(600));
        }
      }
      {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (shared->results.size() < 16) {  // 上限防长期断连积压，满丢新
          shared->results.push_back(FetchResult{trace, std::move(lines)});
        }
      }
    }).detach();
}

// worker 侧：候选解析 + 统一决策 + 语料匹配（串行免锁不变；SSH 阻塞
// 已移出本线程，回查在飞时 worker 照常派发指令/终态/字幕流事件）
void AgentMonitor::consume_tts_text_fetch(
  const std::string & trace_id, const FetchLines & out)
{
  if (is_covered_by_show_text(trace_id)) {
    // 竞态消重：若 SPEAKING 略早于 show_text 已发出异步回查，回流时
    // 字幕流已处理完毕（命中或打印观测行），直接丢弃防重复打印/匹配
    return;
  }
  // 各路径解析为候选文本（按优先级顺序收集，任一候选命中语料即消化
  // ——多源统一决策见 consume_fetched_texts。2026-10-27 现场需求：
  // 分波长话术只剩前半句、全量在 NLG 拼接源，旧逻辑逐路径「未命中即
  // return 且保留去重标记」堵死后续路径与终态重查，navigate 漏触发
  // ——改为全候选尝试后统一收尾）
  std::vector<std::string> candidates;
  // 路径 1：TTS 请求行 —— 取 "text=... domain=xxx" 的中间段。
  // 自产播报过滤（2026-10-18 日志整理）：日志行带 domain=<self_domain>
  // 即本进程发的 PlayTts（话术请求侧已知，「稍等，马上出发」等提示
  // 回查再打一遍纯冗余），整轮丢弃不进候选。新日志实测自产 domain=
  // guide_pulse、agent 为 omnissdk（2026-12-03）
  if (!out.local_line.empty()) {
    const auto a = out.local_line.find("text=");
    const auto b = out.local_line.rfind(" domain=");
    if (a != std::string::npos) {
      std::string text = out.local_line.substr(
        a + 5, b != std::string::npos && b > a ? b - a - 5 : std::string::npos);
      std::string domain;
      if (b != std::string::npos && b > a) {
        domain = out.local_line.substr(b + 8);
        const auto sp = domain.find(' ');
        if (sp != std::string::npos) {
          domain.resize(sp);
        }
      }
      if (!text.empty()) {
        if (!domain.empty() && domain == config_.self_domain) {
          return;  // 自产播报：不打不匹配（保留去重标记，自产 trace 不再重查）
        }
        candidates.push_back(std::move(text));
      }
    }
  }
  // 路径 2：云端流式 text.done —— 输出已是纯文本（旧固件主路径；新
  // 固件桶内无该类行自然落空）
  if (!out.cloud_line.empty()) {
    candidates.push_back(out.cloud_line);
  }
  // 路径 3：TTS 状态流——输出形如 text="话术" domain="omnissdk"
  //（同一 item 多次转发，剔 text="" 后末条文本最全；话术中可能夹
  // 折行空格，归一化匹配自然消解；引号内用 [^"]* 防跨段贪婪，domain
  // 与 self_domain 比对过滤自产播报）
  if (!out.stream_line.empty()) {
    const auto a = out.stream_line.find("text=\"");
    const auto b = out.stream_line.rfind("\" domain=\"");
    if (a != std::string::npos && b != std::string::npos && b > a) {
      std::string text = out.stream_line.substr(a + 6, b - a - 6);
      std::string domain = out.stream_line.substr(b + 10);
      if (!domain.empty() && domain.back() == '"') {
        domain.pop_back();  // 去尾部引号
      }
      if (!text.empty()) {
        if (!domain.empty() && domain == config_.self_domain) {
          return;  // 自产播报：不打不匹配（保留去重标记，自产 trace 不再重查）
        }
        candidates.push_back(std::move(text));
      }
    }
  }
  // 路径 4：云端音频收尾 audio.done 全量文本（旧固件全量源，内部换行
  // 转义已在命令侧 sed 还原为空格；写入偏晚，SPEAKING 早查落空靠
  // 终态重查兜底）
  if (!out.audio_line.empty()) {
    candidates.push_back(out.audio_line);
  }
  // 路径 5：云端 NLG 分段拼接文本——可能不全（折行分段取不到，
  // 2026-10-21 送客场景即缺「您这边请！热情相送，」折行段）
  if (!out.nlg_line.empty()) {
    candidates.push_back(out.nlg_line);
  }
  // 路径 6：handle_nlg_result 分段拼接文本（=5= 折行互补源，同上
  // 可能不全；未命中不消化，等终态重查）
  if (!out.nlg2_line.empty()) {
    candidates.push_back(out.nlg2_line);
  }
  // 多源统一决策：任一候选命中（含冷却/延迟触发在 match_phrases 内
  // 收尾）即消化；全未命中打观测行（取最长候选，信息不降级）并解除
  // 去重标记，允许 TtsStatus 终态重查拿更晚写入的全量源再匹配一次
  //（早查时状态流/NLG 全量行尚未写入）
  std::string observe_text;
  const auto verdict = consume_fetched_texts(
    candidates,
    [this, &trace_id](const std::string & t) {return match_phrases(t, trace_id);},
    observe_text);
  if (verdict == FetchVerdict::kConsumed) {
    return;  // 已命中消化（延迟触发挂起等说完）
  }
  if (verdict == FetchVerdict::kMissRecheck) {
    auto cb = on_tts_text;
    emit([cb, trace_id, observe_text] { if (cb) cb(trace_id, observe_text); });
    fetched_traces_.erase(trace_id);  // 候选可能残缺：不挡终态重查
    return;
  }
  // 落空：解除去重标记，允许后续触发点（TtsStatus END 等）重查——
  // 云端分句流式场景 SPEAKING 早于 text.done 写入，提前查会落空，
  // 不能挡住播完后的重查
  fetched_traces_.erase(trace_id);
  RCLCPP_DEBUG(
    node_->get_logger(), "TTS 话术未查到（日志可能未写入或自产播报）: trace=%s",
    trace_id.c_str());
}

// worker 周期抽干回查结果槽（回查线程经 FetchShared 投递）：解析 +
// 语料匹配留在 worker 串行做（成员免锁纪律不变），SSH 阻塞已移出
// 本队列；worker 200ms 周期唤醒即抽干，匹配滞后 ≤200ms 无感
void AgentMonitor::drain_fetch_results()
{
  std::deque<FetchResult> results;
  {
    std::lock_guard<std::mutex> lock(fetch_shared_->mutex);
    results.swap(fetch_shared_->results);
  }
  for (const auto & result : results) {
    consume_tts_text_fetch(result.trace_id, result.lines);
  }
}

}  // namespace guide_pulse
