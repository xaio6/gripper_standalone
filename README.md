# Mark Gripper Standalone

独立夹爪控制与双目视觉联调子项目。

## 功能

- 夹爪力度电流调节：0~2000 mA
- 夹爪闭合/张开控制
- 实时遥测显示：温度、电压、电流
- 双目相机预览：左目、右目、深度图
- 双目标定参数加载、双目相机信息扫描、视差图/深度图计算
- 点击左目画面测量局部深度

## 目录结构

- `src/gripper_standalone/sdk.py`：夹爪 SDK
- `src/gripper_standalone/ui.py`：Tkinter 夹爪 + 双目视觉联调界面
- `src/gripper_standalone/core/`：夹爪串口 UCP 控制核心
- `src/gripper_standalone/vision/`：从原机械臂打包项目中抽出的双目视觉算法
- `src/gripper_standalone/config/calibration_parameter.json`：双目标定参数
- `run_ui.py`：本地直接启动 UI

## 安装

```bash
python -m pip install -e .
```

视觉功能需要 `opencv-python` 和 `numpy`；夹爪串口控制需要 `pyserial`。

## 启动 UI

```bash
python run_ui.py
```

或安装后执行：

```bash
gripper-ui
```

## 双目视觉说明

当前独立项目已内置以下能力：

- 双目标定：`gripper_standalone.vision.calibrate_stereo_camera`
- 相机扫描：`gripper_standalone.vision.list_camera_devices`
- 双目并排帧拆分：`gripper_standalone.vision.split_stereo_frame`
- 深度估计：`gripper_standalone.vision.StereoVision`

默认双目相机输入按左右并排图像处理，例如 `1280x480` 会拆成左右两个 `640x480` 图像。标定文件默认使用：

```text
src/gripper_standalone/config/calibration_parameter.json
```

UI 的“双目视觉”页默认显示“默认内置标定文件”，运行时会自动使用程序包内置的 `calibration_parameter.json`，不会绑定开发电脑上的绝对路径。

如果现场重新标定，可以用新 JSON 替换内置文件，也可以在 UI 的“双目视觉”页填写新的标定文件路径。该路径支持：

- 绝对路径，例如 `D:\calib\calibration_parameter.json`
- 相对当前运行目录的路径，例如 `config\calibration_parameter.json`
- 相对内置配置目录的文件名，例如 `calibration_parameter.json`

