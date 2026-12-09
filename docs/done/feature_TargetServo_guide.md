# feature_TargetServo_guide

本模块用来实现对目标的视觉伺服

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 构建新节点 TargetSelect
    关于 TargetSelect:
    1. 根据 QrCenterReciver 维护的 records_->entries 名单,选择需要伺服伺服的二维码
        取出需要伺服二维码的位置
    2. output:TargetQr_x/y，供NavRaw使用

2. 构建子树 TargetServoTree
    关于 TargetSelect:
    1. 使用TargetSelect选择点
    2. NavRaw到那个点
    3. Guidance进行视觉伺服
    4. 伺服成功后SendGeoPoseNode发送点

3. 不用考虑多点情况，仅仅考虑一个目标的情况

    
