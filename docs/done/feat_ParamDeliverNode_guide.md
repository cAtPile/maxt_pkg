# feat_ParamDeliverNode_guide
本节点主要做到从launch中输入的参数写入到黑板

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 参数传递节点 ParamDeliverNode
    关于本节点的实现方式:
    1. 本节点主要做到从launch中输入的参数写入到黑板
    2. input:
        输入端口:
        1. launch_param: launch中传入的ros参数名称
        2. blackboard_param：需要写入黑板的参数