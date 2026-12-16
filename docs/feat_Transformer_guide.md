# feat_Transformer_guide
暗号翻译和航点再组织

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. Transformer 暗号翻译和航点再组织
2. input: TargetString 暗号
            WPlib 航点库
3. 暗号示例:
    "QHB" "TMFQ" 等字母
4. 将LoadWaypointsNode已经导入的来自于/home/a/catkin_ws/src/maxt_pkg/config/waypoint_list.yaml的 WPlib 航点组
    按照暗号顺序重新排序并计数
5. output: MissonWPs 任务航点组； MissionWPnum任务航点数