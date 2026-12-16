# MavKit 日志接口

在 BT 节点中传入 `name()` 作为来源，其他调用方可以直接传入模块名。
五个接口均为 const 成员函数，返回 void，无需单独初始化日志对象。

```cpp
mav_.debug(name(), "Received %zu entries", entries.size());
mav_.info(name(), "Waiting for connection");
mav_.warn(name(), "Retrying in %.1f s", delay);
mav_.error(name(), "%s", message.c_str());
mav_.fatal("MaxtCore", "Initialization failed");
```

第一个参数为来源字符串，第二个参数为 printf 格式串，后续参数与格式串匹配。
传入动态文本时使用 `"%s"`，避免文本中的百分号被解析为格式指令。

消息正文统一为 `[来源] 内容`，例如 `[ConnectCheck] Waiting for connection`。
日志等级、时间戳和输出过滤由 ROS 控制。来源只用于正文前缀。
`fatal()` 只记录日志，退出或任务失败由调用方处理。接口不做节流。
