# feature_ScanNav_guide

本模块用来进行边飞行边扫描

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 请修改 qr_center.py 
    修改内容：
    1. 为其添加 /qr_center/trigger 话题 bool 类型，负责触发 qr_center.py
        true 打开 qr_center 的识别
        false 关闭 qr_center.py 的识别

2. 请添加bt节点 QrDetectorCheck 用来启动 qr_center.py 
    关于 QrDetectorTrigger：
    1. input: bool qr_trigger 
        true    打开
        false   关闭
    2. 是一个有状态节点
    3. 当 qr_trigger==true 时，等待 qr_center.py 发出第一组数据
        超时后失败退出
    4. qr_trigger==false 时，发出 /qr_center/trigger 然后直接成功，无需检查是否真正关闭

3. 请添加bt节点 QrCenterReciver 用来接收 qr_center 的消息
    关于 QrCenterReciver：
    1. 每个 Qrcode 被检测到后 记录当前的飞机的local_x/y，并将多组数据放在一起取平均滤波
        注意：是飞机的 local_x/y 而不是二维码的center_pix
    2. 维护一个名单 将收到的  Qrcode ID 与上述处理后的 local 坐标对应起来

4. 请添加bt节点 QrInfo 用来将 QrCenterReciver 维护的列表打印到info

5. 创建一个子树 PatrolNavTree 
    关于 PatrolScan:
    1. input: target_x/y/z 航行的目标点
    2. 创建一个并行的:
        < Parallel >
            < QrCenterReciver >
            < NavRaw >
