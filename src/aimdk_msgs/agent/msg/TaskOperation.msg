# 消息头
MessageHeader header

# 消息类型，例如 schedule_task
string msg_type

# 动作：创建、查询、更新、删除
int32 operator_type

int32 OPERATOR_UNKNOWN = 0 # 未知
int32 OPERATOR_CREATE  = 1 # 创建
int32 OPERATOR_READ    = 2 # 查询
int32 OPERATOR_UPDATE  = 3 # 更新
int32 OPERATOR_DELETE  = 4 # 删除
int32 OPERATOR_COMPLETED  = 5 # 完成

# 任务 ID
string agentflow_id

# 任务内容
# {
#   "trigger": {
#     "type": "time_condition",
#     "trigger_time": "2026-08-04 21:00:00",
#     "timezone": "Asia/Shanghai",
#     "expire_window_minutes": 1440
#   },
#   "recipient": {
#     "user_id": "AGI1407256043D8197B190C3",
#     "user_name": "姐姐"
#   }
# }
string msg_content
