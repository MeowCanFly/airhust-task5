# mission_msgs — Agent 规则

共享消息包，属于接口资产。任何字段改动都必须先开接口评审 issue 并 @ 受影响的包负责人，与 docs/interfaces.md 在同一 PR 中同步修改，合入后在 issue 里提醒受影响方更新实现。禁止添加没有 issue 记录的消息或字段。新增消息后在 CMakeLists.txt 的 add_message_files 中登记，并本机 catkin_make 验证消息生成。
