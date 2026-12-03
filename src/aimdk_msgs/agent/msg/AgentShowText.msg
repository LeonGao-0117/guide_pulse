# -----------标识文本传输状态-----------
uint8 msg_type

# -----------文本传输开始-----------
uint8 MSG_TYPE_START = 1

# -----------文本传输结束-----------
uint8 MSG_TYPE_END = 2

# -----------文本内容-----------
uint8 MSG_TYPE_CONTENT = 3

# -----------独立消息（单字/单词/短句，无需配对START/END）-----------
uint8 MSG_TYPE_SINGLE = 4

# --------流式编号 (tts-001)----------------------
string session_id

# --------语言类型 (tts-001)----------------------
string language

# -----------文本内容-----------
string text