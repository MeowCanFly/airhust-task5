# mission_msgs — Agent 规则

共享消息包，属于接口资产。任何字段改动都必须先有接口评审 issue 并经相关包负责人同意，与 docs/interfaces.md 在同一 PR 中同步修改。禁止为图方便添加未经评审的消息或字段。新增消息后在 CMakeLists.txt 的 add_message_files 中登记，并本机 catkin_make 验证消息生成。
