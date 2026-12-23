1. TRACE 默认关闭，按模块开启

3. 有颜色和format
SYSTEM      系统运行
BEHAVIOR    行为树状态
NODE        业务节点
MAVKIT      飞控交互
DEVICE      外部设备

|  |  |
|---|---|
| TRACE | 灰色 |
| DEBUG | 青色 |
| INFO | 绿色 |
| WARN | 黄色 |
| ERROR | 红色 |
| FATAL | 红底白字 |

| 类别 | 职责 |
|---|---|
| BT | 行为树执行状态 |
| BB | 黑板数据变化 |
| PORT | 节点端口数据 |
| NODE | 节点主动业务日志 |

4. 层级
TRACE   细节        具体的计算过程
DEBUG   调试        参数的读取
INFO    正常消息    一般信息
WARN    警告        警告信息
ERROR   错误        错误信息
FATAL   失败        失败信息

5. 业务
SYS     系统
BT-B    行为树黑板
BT-IP   行为树输入端口
BT-OP   行为树输出端口
NODE    节点
MAV     飞控
DEV     设备
DEV-V   虚拟设备
UNKNOWM 未知业务

6. 举例
```
[117111.111111] [INFO:NODE:ConnectCheck] wait connect ... 
```
7. 类型
正常型
节流型//暂不考虑
调试型
传值型

8. 函数
类：Tlogger
函数: T_TRACE/DEBUG/INFO/WARN/ERROR/FATAL()
功能函数:   T_Lset(enmu 业务,string name)
            T_Lunset 清理设置 重置为 UNKNOWM 未知业务

9. 结构

