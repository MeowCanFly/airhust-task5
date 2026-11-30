# pad-yolo26n.onnx

第五关三分类图片检测的首选发布模型，由 `training/pad` 流程训练并导出。

## 文件信息

- 文件名：`pad-yolo26n.onnx`
- 格式：ONNX，opset 12
- 文件大小：9,853,987 字节
- SHA-256：`6f157fea7bf0c9d5c90d27db91ce84491b82730f7439c52596531cf4664a70a9`
- 输入：640×640，BGR 图像由 Ultralytics 预处理
- 类别顺序：`doubao`、`pangu`、`qianwen`

## 验证摘要

- 独立测试 precision：0.999355
- 独立测试 recall：1.000000
- 独立测试 mAP50：0.995000
- 独立测试 mAP50-95：0.993273
- VM CPU ONNX 平均每批 4 张耗时：109.49 ms
- 三类图片 ROS 集成测试和空地面测试通过

完整训练参数和 YOLOv8n 对照见 `training/pad/model-comparison.md`。

## 使用

```bash
python3 -m pip install -r src/perception_vision/requirements-yolo.txt
roslaunch perception_vision pad.launch
```

`pad.launch` 默认加载本文件。YOLOv8n 仅作为本地备用，不随仓库发布。
