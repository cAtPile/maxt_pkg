# feat_paramManager_guide

本模块用来进行统一的参数管理

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 在mavkit中统一管理参数
2. 建立结构体 MavParams 内部按功能对参数进行分组
3. mavkit中建立loadParams导入参数
4. mavInit()中导入参数
5. 具体到每个模块使用暂时不做修改