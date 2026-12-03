# modify_ConnectCheck_guide

当前 ConnectCheck 节点既然负责标定又负责起飞前检查功能，根据要求对本节点进行解耦

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 新建一个节点 MapAlignmentNode 用来执行原有的标定任务
2. 清理原来的标定内容