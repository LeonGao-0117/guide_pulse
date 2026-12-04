// ============================================================================
// AgentMonitor 纯函数单测：语料归一化与匹配的不变式。
//（节点订阅/回调链路属真机集成，由 docs/agent_bridge_notes.md 现场验证）
// ============================================================================
#include <gtest/gtest.h>

#include <string>

#include "guide_pulse/agent_monitor.hpp"

namespace
{

using guide_pulse::normalize_phrase_text;
using guide_pulse::phrase_matches;
using guide_pulse::consume_fetched_texts;
using guide_pulse::strip_item0_prefix;
using guide_pulse::trace_matches_session_or_prefix;
using guide_pulse::merge_show_text_chunk;
using guide_pulse::firmware_version_at_least;
using guide_pulse::FetchVerdict;

// trace 归属判定：统一覆盖云端 item_0_event_xxx、本地带随机后缀
// event_xxx_405W5...、自产 PlayTts navigate_depart_xxx 三种真实形态，
// 且要求 '_' 边界防短前缀误吞无关 ID
TEST(TraceMatchesSessionOrPrefix, ExactAndUnderscorePrefix)
{
  // 云端对话（带 item_0_ 前缀）
  EXPECT_TRUE(trace_matches_session_or_prefix("item_0_event_abc123", "event_abc123"));
  // 本地技能 / 唤醒应答（带随机后缀）
  EXPECT_TRUE(trace_matches_session_or_prefix("event_abc123_405W5NNh", "event_abc123"));
  EXPECT_TRUE(trace_matches_session_or_prefix("item_0_event_abc123_s1", "event_abc123"));
  // 自产 PlayTts（前缀 + 随机后缀 / 原样）
  EXPECT_TRUE(trace_matches_session_or_prefix("navigate_depart_46hF4EoS", "navigate_depart"));
  EXPECT_TRUE(trace_matches_session_or_prefix("navigate_depart", "navigate_depart"));
  // 负例：无 '_' 边界不得误吞、空串不得命中、不相关 ID 不命中
  EXPECT_FALSE(trace_matches_session_or_prefix("event_abc1234", "event_abc123"));
  EXPECT_FALSE(trace_matches_session_or_prefix("item_0_event_other", "event_abc123"));
  EXPECT_FALSE(trace_matches_session_or_prefix("", "event_abc123"));
  EXPECT_FALSE(trace_matches_session_or_prefix("event_abc123", ""));
}

// 字幕流分片合并：重复全文不重拼、累计全文替换、增量分片累加防跨片截断
TEST(MergeShowTextChunk, DedupReplaceAndAppend)
{
  std::string acc;
  // 首包直接写入
  EXPECT_TRUE(merge_show_text_chunk(acc, "好嘞，您跟我来！"));
  EXPECT_EQ(acc, "好嘞，您跟我来！");
  // 空包与完全重复包不更新
  EXPECT_FALSE(merge_show_text_chunk(acc, ""));
  EXPECT_FALSE(merge_show_text_chunk(acc, "好嘞，您跟我来！"));
  // 增量分片累加拼接（跨片固定语料可完整匹配）
  EXPECT_TRUE(merge_show_text_chunk(acc, "要去看腾势 B5，没问题"));
  EXPECT_EQ(acc, "好嘞，您跟我来！要去看腾势 B5，没问题");
  EXPECT_TRUE(phrase_matches(acc, "要去看腾势 B5，没问题"));
  // 重复子串不重拼
  EXPECT_FALSE(merge_show_text_chunk(acc, "要去看腾势 B5，没问题"));

  // 累计全文模式（上游每次发从头累计的文本）：替换为更全版本而非重复拼
  std::string cumulative;
  EXPECT_TRUE(merge_show_text_chunk(cumulative, "要去看比亚迪"));
  EXPECT_TRUE(merge_show_text_chunk(cumulative, "要去看比亚迪M6，没问题"));
  EXPECT_EQ(cumulative, "要去看比亚迪M6，没问题");
}

// 回查日志布局门控的版本比较（dinner D-033 同款）：混杂前后缀提取
// 首 个 v 数字段 token、四段数值序（9 < 10 非字典序）、解析失败保守
// 判旧
TEST(FirmwareVersionAtLeast, ExtractsFromMixedStringAndCompares)
{
  // 本机实测格式：前缀含 v2d2 假 v 段（v 后非数字，必须跳过）
  EXPECT_TRUE(firmware_version_at_least(
      "qy2501_2_v2d2-soc1-v1.1.10.3-R-202611100925", "v1.1.10.0"));
  EXPECT_TRUE(firmware_version_at_least(
      "qy2501_2_v2d2-soc0-v1.1.10.3-R-202611100925", "v1.1.10.0"));
  // 相等即新布局
  EXPECT_TRUE(firmware_version_at_least("v1.1.10.0", "v1.1.10.0"));
  // 四段数值序：9 < 10（字典序会判错）；三段必需（dinner 同款
  // v<maj>.<min>.<patch>[.<build>]），缺省第四段补 0
  EXPECT_TRUE(firmware_version_at_least("v1.1.10.0", "v1.1.9.15"));
  EXPECT_FALSE(firmware_version_at_least("v1.1.9.15", "v1.1.10.0"));
  EXPECT_TRUE(firmware_version_at_least("v1.1.10", "v1.1.9"));
  EXPECT_FALSE(firmware_version_at_least("v1.1.9", "v1.1.10"));
  EXPECT_TRUE(firmware_version_at_least("v1.1.10", "v1.1.10.0"));
  EXPECT_TRUE(firmware_version_at_least("v1.1.10.0", "v1.1.10"));
  EXPECT_FALSE(firmware_version_at_least("v1.1", "v1.1.0.1"));
  // 前后缀（test- 等）无关
  EXPECT_TRUE(firmware_version_at_least("test-v1.1.11.2-rc", "v1.1.10.0"));
}

TEST(FirmwareVersionAtLeast, UnparsableIsConservativeOld)
{
  EXPECT_FALSE(firmware_version_at_least("", "v1.1.10.0"));
  EXPECT_FALSE(firmware_version_at_least("no-version-here", "v1.1.10.0"));
  EXPECT_FALSE(firmware_version_at_least("vabc-def", "v1.1.10.0"));
  EXPECT_FALSE(firmware_version_at_least("v1.1.10.0", ""));
  EXPECT_FALSE(firmware_version_at_least("v1.1.10.0", "nonsense"));
}

// trace 形态归一：剥 item_0_ 前缀（幂等）；字幕流 session_id（无前缀）
// 与 TtsStatus/interaction_state trace（带前缀）须归一到同形态才能
// 在挂起/终态间比对（2026-12-03 字幕流直读需求）
TEST(StripItem0Prefix, StripsAndIsIdempotent)
{
  EXPECT_EQ(strip_item0_prefix("item_0_event_abc123"), "event_abc123");
  EXPECT_EQ(strip_item0_prefix(strip_item0_prefix("item_0_event_abc123")),
            "event_abc123");
  EXPECT_EQ(strip_item0_prefix("event_abc123_xyz"), "event_abc123_xyz");
  EXPECT_EQ(strip_item0_prefix(""), "");
  EXPECT_EQ(strip_item0_prefix("item_0_"), "");
}

// 归一化：中文标点/空白剔除，文字保留
TEST(NormalizePhraseText, RemovesCjkPunctuationAndSpaces)
{
  EXPECT_EQ(normalize_phrase_text("恭候光临，倒屣相迎"), "恭候光临倒屣相迎");
  EXPECT_EQ(normalize_phrase_text("恭候光临， 倒屣相迎！"), "恭候光临倒屣相迎");
  EXPECT_EQ(normalize_phrase_text("  好 嘞 。 马上　开始  "), "好嘞马上开始");  // 含全角空格
}

// 归一化：ASCII 字母转小写、数字保留、标点剔除
TEST(NormalizePhraseText, AsciiLowercaseAndDigits)
{
  EXPECT_EQ(normalize_phrase_text("OK, Start 3!"), "okstart3");
  EXPECT_EQ(normalize_phrase_text("Robot-Car v0.9"), "robotcarv09");
}

// 归一化：纯标点/空白归一化为空（不作为有效触发词）
TEST(NormalizePhraseText, PunctuationOnlyToEmpty)
{
  EXPECT_EQ(normalize_phrase_text("，。！？…—  "), "");
  EXPECT_EQ(normalize_phrase_text(""), "");
}

// 匹配：识别文本包含语料即命中（语气词前后夹不影响）
TEST(PhraseMatches, SubstringAfterNormalize)
{
  EXPECT_TRUE(phrase_matches("嗯，恭候光临，倒屣相迎哈", "恭候光临，倒屣相迎"));
  EXPECT_TRUE(phrase_matches("恭候光临倒屣相迎", "恭候光临，倒屣相迎！"));
  EXPECT_TRUE(phrase_matches("OK Start 3", "ok, start 3"));
}

// 匹配：不同语句/短于语料不命中（识别文本是语料子串不算，防误触发）
TEST(PhraseMatches, NoFalsePositive)
{
  EXPECT_FALSE(phrase_matches("今天天气不错", "恭候光临，倒屣相迎"));
  EXPECT_FALSE(phrase_matches("倒屣相迎", "恭候光临，倒屣相迎"));
  EXPECT_FALSE(phrase_matches("随便说点什么", "，。！"));  // 空语料不命中
}

// 匹配：二维码话术命中（2026-10-16 语料触发二维码：agent 云端应答
// 话术经归一化后匹配，标点/空白写法差异不影响；截断话术不命中）
TEST(PhraseMatches, QrShowPhrase)
{
  const std::string phrase = "收到，这就给您显示二维码，您可以扫描二维码留下您的个人信息哦。";
  EXPECT_TRUE(phrase_matches(phrase, phrase));                       // 原句
  EXPECT_TRUE(phrase_matches(                                        // 前后夹语气词
    "嗯，收到这就给您显示二维码您可以扫描二维码留下您的个人信息哦，谢谢", phrase));
  EXPECT_TRUE(phrase_matches(                                        // 配置省略句尾标点
    "收到，这就给您显示二维码，您可以扫描二维码留下您的个人信息哦", phrase));
  EXPECT_FALSE(phrase_matches("收到，这就给您显示二维码", phrase));  // 话术截断不命中
  EXPECT_FALSE(phrase_matches("您可以扫描二维码哦", phrase));        // 短语重叠不命中
}

// 匹配：取消二维码话术命中（2026-10-17 现场需求：agent 说「好的，这就
// 取消二维码显示」-> 撤屏；与显示语料互不误触——「取消」二字是区分点）
TEST(PhraseMatches, QrCancelPhrase)
{
  const std::string phrase = "好的，这就取消二维码显示";
  EXPECT_TRUE(phrase_matches(phrase, phrase));                 // 原句
  EXPECT_TRUE(phrase_matches("好的，这就取消二维码显示。", phrase));  // 尾标点
  EXPECT_TRUE(phrase_matches(                                  // 前后夹语气词
    "嗯好的这就取消二维码显示啦", phrase));
  EXPECT_FALSE(phrase_matches("这就取消二维码", phrase));      // 话术截断不命中
  // 与显示语料互不误触（两条语料归一化后互不为子串）
  const std::string show_phrase =
    "收到，这就给您显示二维码，您可以扫描二维码留下您的个人信息哦";
  EXPECT_FALSE(phrase_matches(show_phrase, phrase));
  EXPECT_FALSE(phrase_matches(phrase, show_phrase));
}

// 匹配：送客话术命中（2026-10-21 现场需求：agent 说「热情相送，宾至
// 如归」-> 变人形导航送顾客回迎宾点，到达变四足播感谢语；与迎宾
// 准备/开始迎宾话术整句子串判定互不误触）
TEST(PhraseMatches, SendOffPhrase)
{
  const std::string phrase = "热情相送，宾至如归";
  EXPECT_TRUE(phrase_matches(phrase, phrase));                 // 原句
  EXPECT_TRUE(phrase_matches("热情相送，宾至如归。", phrase));  // 尾标点
  EXPECT_TRUE(phrase_matches(                                  // 前后夹语气词
    "嗯热情相送宾至如归啦", phrase));
  EXPECT_FALSE(phrase_matches("热情相送", phrase));    // 话术截断不命中
  EXPECT_FALSE(phrase_matches("宾至如归", phrase));    // 缺「热情相送」不命中
  // 与另外两条迎宾话术互不误触（整句子串判定，字面无重叠）
  const std::string prep_phrase = "整装待发，即刻就位";      // 迎宾准备
  const std::string welcome_phrase = "恭候光临，倒屣相迎";  // 开始迎宾
  EXPECT_FALSE(phrase_matches(prep_phrase, phrase));
  EXPECT_FALSE(phrase_matches(welcome_phrase, phrase));
  EXPECT_FALSE(phrase_matches(phrase, prep_phrase));
  EXPECT_FALSE(phrase_matches(phrase, welcome_phrase));
}

// 匹配：重定位话术命中（2026-10-16 语料触发重定位：展厅 A~E 五点各一条
// 语料；点位字母不同互不误触，缺「开始重定位」不命中）
TEST(PhraseMatches, RelocatePhrase)
{
  const std::string phrase_a = "好的，这就在展厅A点开始重定位";
  EXPECT_TRUE(phrase_matches("好的，这就在展厅A点开始重定位。", phrase_a));  // 原句+尾标点
  EXPECT_TRUE(phrase_matches(                                                // 前后夹语气词+大小写
    "嗯，好的这就在展厅a点开始重定位哈", phrase_a));
  EXPECT_FALSE(phrase_matches("好的，这就在展厅B点开始重定位", phrase_a));  // B 点话术不命中 A
  EXPECT_FALSE(phrase_matches("好的，这就带您去展厅A点", phrase_a));        // 缺「开始重定位」
}

// 归一化：拉丁扩展/IPA 字母保留（2026-10-19 动态导航语料：
// 车型名含音标如「比亚迪ætəʊ 1」，æ/ə/ʊ 属拉丁扩展区间——丢弃会使
// 语料缺字符被截短，过短易误命中其他「比亚迪..N」话术，须完整参与
// 匹配）；拉丁扩展-1 大写（À..Þ）+0x20 转小写，×/÷ 是符号非字母仍丢弃
TEST(NormalizePhraseText, LatinExtendedPreserved)
{
  EXPECT_EQ(normalize_phrase_text("比亚迪ætəʊ 1"), "比亚迪ætəʊ1");
  EXPECT_EQ(normalize_phrase_text("比亚迪Æ 3"), "比亚迪æ3");       // 拉丁扩展-1 大写转小写
  EXPECT_EQ(normalize_phrase_text("2×3÷4"), "234");               // ×÷ 丢弃
}

// 匹配：动态生成的导航语料（点位映射表 name 按模板生成，2026-10-19
// 现场需求）与 agent 话术写法差异（空格/标点/大小写）归一化后命中；
// 车型名相近（M9 与 M9 DM-i、ætəʊ 1 与 2）互不误触
TEST(PhraseMatches, NavigateDynamicPhrase)
{
  const std::string phrase = "要去看比亚迪ætəʊ 1，没问题";
  EXPECT_TRUE(phrase_matches("要去看比亚迪ætəʊ 1，没问题。", phrase));   // 尾标点
  EXPECT_TRUE(phrase_matches("嗯，要去看比亚迪ætəʊ 1，没问题哈", phrase));  // 前后夹语气词
  EXPECT_TRUE(phrase_matches(                                             // 语料侧带空格/大小写差异
    "要去看比亚迪 Ætəʊ 1，没问题", phrase));
  EXPECT_TRUE(phrase_matches(                                             // sea lion 大小写（现场实测 agent 说小写）
    "要去看比亚迪sea lion 7，没问题", "要去看比亚迪Sea Lion 7，没问题"));
  EXPECT_FALSE(phrase_matches("要去看比亚迪ætəʊ 3，没问题", phrase));   // 相邻车型不误触
  EXPECT_FALSE(phrase_matches("要去看比亚迪M9，没问题", "要去看比亚迪M9 DM-i，没问题"));
  EXPECT_FALSE(phrase_matches("要去看比亚迪，没问题", phrase));         // 缺车型名不命中
}

// 匹配：固定指令居句尾、前面带自由发挥长内容也命中（2026-10-20 现场
// 实话术：agent 应答「安排！…看看越野模式的中控界面～要去看腾势 B5，
// 没问题」，指令在句尾且「腾势 B5」带空格）；另覆盖当时未命中的真实
// 原因——2 条测试表生成的「要去看腾势，没问题」缺 b5，不是该句的
// 子串，正确不命中（防退化回归）
TEST(PhraseMatches, NavigatePhraseAtTailWithFreeText)
{
  const std::string phrase = "要去看腾势B5，没问题";  // 点位表 name=腾势B5 按模板生成
  // 2026-10-20 21:36 现场 agent 原话（指令在句尾+自由发挥前缀+空格差异）
  EXPECT_TRUE(phrase_matches(
    "安排！这就带您到腾势B5旁边，摸一摸NAPPA皮座椅，看看越野模式的中控界面～"
    "要去看腾势 B5，没问题", phrase));
  // 2 条测试表场景（当时未命中的根因）：「要去看腾势，没问题」缺 b5
  EXPECT_FALSE(phrase_matches(
    "安排！这就带您到腾势B5旁边，摸一摸NAPPA皮座椅，看看越野模式的中控界面～"
    "要去看腾势 B5，没问题", "要去看腾势，没问题"));
  // 相邻车型不误触
  EXPECT_FALSE(phrase_matches("要去看腾势 B5，没问题", "要去看腾势B8，没问题"));
}

// 匹配：空语料/空识别不命中
TEST(PhraseMatches, EmptyInputs)
{
  EXPECT_FALSE(phrase_matches("", "恭候光临，倒屣相迎"));
  EXPECT_FALSE(phrase_matches("好嘞", ""));
}

// 多源候选决策：任一候选命中即消化；全未命中取最长候选观测并允许
// 终态重查；空候选返回 kEmpty 走 attempt 重试
//（2026-10-27 现场：仰望U9 导览话术分两波下发——=3=/=4= 只剩前半句
// 「…这可是全场」、全量在 =5= 分段拼接源，旧逻辑逐路径未命中即
// return 且保留去重标记，堵死 =5= 与终态重查，navigate 漏触发）
TEST(ConsumeFetchedTexts, AnyCandidateHitConsumes)
{
  const std::string phrase = "要去看仰望U9，没问题";
  const auto matcher = [&phrase](const std::string & t) {return phrase_matches(t, phrase);};
  std::string observe;
  // 现场实录：=3= 残缺前半句 + =5= 全量分段拼接，语料只在第二个候选
  EXPECT_EQ(
    consume_fetched_texts(
      {"在哦！是有什么需要帮忙的吗？好嘞，这可是全场",
       "在哦！是有什么需要帮忙的吗？好嘞，这可是全场 "
       "在哦！是有什么需要帮忙的吗？好嘞，这可是全场超吸睛的纯电超跑，"
       "您跟我来！要去看仰望U9，没问题"},
      matcher, observe),
    FetchVerdict::kConsumed);
  // 单波完整话术（=3= 直接全量）：第一个候选即命中
  EXPECT_EQ(
    consume_fetched_texts(
      {"没问题，这就带您去看这台科技感拉满的超跑！要去看仰望U9，没问题"},
      matcher, observe),
    FetchVerdict::kConsumed);
}

// 多源候选决策：命中即停止尝试后续候选（不重复匹配）
TEST(ConsumeFetchedTexts, StopsAtFirstHit)
{
  int calls = 0;
  const auto matcher = [&calls](const std::string &) {++calls; return true;};
  std::string observe;
  EXPECT_EQ(
    consume_fetched_texts({"a", "b", "c"}, matcher, observe),
    FetchVerdict::kConsumed);
  EXPECT_EQ(calls, 1);
}

// 多源候选决策：全未命中取最长候选为观测文本（信息不降级——排查时
// 看到的是各源里最全的一份），并允许终态重查
TEST(ConsumeFetchedTexts, AllMissPicksLongestAndAllowsRecheck)
{
  const auto matcher = [](const std::string &) {return false;};
  std::string observe;
  EXPECT_EQ(
    consume_fetched_texts(
      {"在哦！是有什么需要帮忙的吗？好嘞，这可是全场",  // =3= 残缺（短）
       "在哦！是有什么需要帮忙的吗？好嘞，这可是全场 "
       "在哦！是有什么需要帮忙的吗？好嘞，这可是全场超吸睛的纯电超跑，"
       "您跟我来！要去看仰望U9"},  // =5= 折行缺尾段（长）
      matcher, observe),
    FetchVerdict::kMissRecheck);
  EXPECT_EQ(observe, "在哦！是有什么需要帮忙的吗？好嘞，这可是全场 "
    "在哦！是有什么需要帮忙的吗？好嘞，这可是全场超吸睛的纯电超跑，"
    "您跟我来！要去看仰望U9");
  observe = "不应被改写";
  EXPECT_EQ(consume_fetched_texts({"残缺段"}, matcher, observe), FetchVerdict::kMissRecheck);
  EXPECT_EQ(observe, "残缺段");  // 单候选观测 = 该候选本身
}

// 多源候选决策：空候选（日志尚未写入/自产无记录）返回 kEmpty，
// 观测文本不改动（调用方按落空重试收尾）
TEST(ConsumeFetchedTexts, EmptyCandidatesReturnsEmpty)
{
  const auto matcher = [](const std::string &) {return false;};
  std::string observe = "保持原值";
  EXPECT_EQ(consume_fetched_texts({}, matcher, observe), FetchVerdict::kEmpty);
  EXPECT_EQ(observe, "保持原值");
}

}  // namespace
