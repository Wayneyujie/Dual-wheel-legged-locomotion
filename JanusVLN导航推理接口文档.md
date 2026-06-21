# JanusVLN 导航推理服务 WebSocket接口文档

## 服务信息

- **地址**: `ws://10.24.99.217:9527`
- **协议**: WebSocket
- **数据格式**: JSON

---

## 接口: 导航推理

### 请求

```json
{
  "instruction": "go to the kitchen",
  "image": "base64编码的图像数据"
}
```

### 请求参数

| 参数 | 类型 | 必需 | 说明 |
|-----|------|------|------|
| instruction | String | 是 | 导航任务指令 |
| image | String | 是 | 当前观察图像的base64编码数据 |

**可选参数**:
- `step_id` (Integer): 步骤ID，默认 0
- `session_id` (String): 会话ID，不提供则自动生成
- `use_history` (Boolean): 是否使用历史帧，默认 true
- `temperature` (Float): 生成温度，默认 0.0
- `max_new_tokens` (Integer): 最大生成token数，默认 24

### 响应（成功）

```json
{
  "status": "success",
  "action": "MOVE_FORWARD",
  "history_len": 5,
  "session_id": "550e8400-e29b-41d4-a716-446655440000",
  "step_id": 0,
  "inference_time": 2.765,
  "request_timestamp": "20251120_162345_123"
}
```

### 响应参数

| 参数 | 类型 | 说明 |
|-----|------|------|
| status | String | 请求状态 `"success"` 或 `"error"` |
| action | String | 预测的导航动作: `MOVE_FORWARD` / `TURN_LEFT` / `TURN_RIGHT` / `STOP` |
| history_len | Integer | 使用的历史帧数量 |
| session_id | String | 会话ID |
| inference_time | Float | 推理耗时（秒） |
| request_timestamp | String | 请求时间戳，用于日志定位 |

### 响应（失败）

```json
{
  "status": "error",
  "message": "图片解码失败: Invalid base64 string"
}
```

---

## 接口: 清除会话

### 请求

```json
{
  "command": "clear_session",
  "session_id": "550e8400-e29b-41d4-a716-446655440000"
}
```

### 响应

```json
{
  "status": "success",
  "message": "会话已清除"
}
```

---

## 接口: 列出会话

### 请求

```json
{
  "command": "list_sessions"
}
```

### 响应

```json
{
  "status": "success",
  "sessions": {
    "550e8400-e29b-41d4-a716-446655440000": {
      "instruction": "go to the kitchen",
      "history_length": 5
    }
  }
}
```

