# modify_TargetServo_guide

修改 TargetServo 使其能够进行多个目标的伺服

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 当前 TargetServoTree 仅能实现一个的伺服，我现在希望其可以多组伺服
    /home/a/catkin_ws/src/maxt_pkg/config/nav.yaml 中提到的 target_id 和 report_id 均要被伺服确定坐标
2. 新建一个节点 TargetList 
    关于TargetList：
    1. output:  target_num 需要伺服的目标数量
    2. 维护一个需要伺服的目标列表
3. 修改 TargetSelect 
    关于 TargetSelect:
    1. 根据当前的位置 在需要伺服的目标列表中选择一个最近的目标
    2. 选出后输出TargetQr_x/y
    3. 被选择出的点清理出需要伺服的目标列表
4. 最后修改: TargetServoTree
    1. TargetList 列出需要伺服的目标
    2. 构建一个 target_num 次的 Repeat
    3. 在一轮 Repeat 中
        1. TargetSelect 选择点
        2. NavRaw 航行到附件
        3. Guidance 伺服目标
        4. 最后 SendGeoPose 发送目标
