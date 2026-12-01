# 第三方来源与许可

本交付包含 MANTA 当前实验的自定义头部配对、选点及封装代码，并依赖 Ultralytics 的 YOLOv8 与 ByteTrack 实现。随包 `LICENSE` 保留了已安装 Ultralytics 8.4.59 发行包附带的 GNU AGPL v3 许可证全文；不是为整个 MANTA 项目重新指定许可证。

- Ultralytics 8.4.59：YOLOv8 网络、letterbox、NMS、框坐标映射、ByteTrack/Kalman 与模型序列化类型。运行时通过固定依赖安装，未复制完整第三方源码树。[官方源码与 LICENSE](https://github.com/ultralytics/ultralytics)。
- ByteTrack 算法来源：[作者仓库](https://github.com/ifzhang/ByteTrack)。本交付调用的是 Ultralytics 中的实现，不能因作者原仓库的许可而将 Ultralytics 实现改称 MIT。
- 模型从官方 COCO YOLOv8n 预训练权重初始化，并用项目自有整理数据训练。便携权重沿用原 checkpoint 的 license/docs/version 归属字段；本目录 `manifest.json` 记录所接收 `source.pt` 的模型标识与文件校验值。
- PyTorch、torchvision、NumPy、OpenCV、SciPy、lap、PyYAML、Pillow、imageio-ffmpeg 通过各自发行包安装；各依赖许可证由对应发行包提供。requirements 不会把它们的许可证变成 MANTA 自有许可。

对本封装的新增与修改在包内提供可读源码。使用/分发时应保留上游许可和归属，并遵循适用的 AGPL 或已有 Ultralytics 商业授权；本交付未为接收方购买商业授权。

训练图片、用户录屏、YouTube/Pexels 测试视频和派生识别视频均未随包公开。数据集和模型公开范围由项目拥有方按其授权确定；包内历史结果说明不赋予原素材的再分发权。
