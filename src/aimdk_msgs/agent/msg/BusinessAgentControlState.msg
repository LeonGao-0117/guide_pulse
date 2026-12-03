# --------------------------------------------------------------------------------------------------------------
# 通用业务智能体控制异步状态
# topic: /aima/agent/business_agent_control_state
# --------------------------------------------------------------------------------------------------------------

MessageHeader header

# 交互云业务智能体名称，例如 "ai_enlightenment"
# "graphical_programming" 为端侧业务智能体，不发布本 topic。
string agent_name

# 交互云响应 payload 的原始 JSON 对象，直接透传。
# {"state": "started" | "updated" | "stoped" | "failed"} 
# {"state": "updated", "chapter": 1, "chapter_action": "begin" | "progress" | "end"}
string payload_json

