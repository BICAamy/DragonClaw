# 腕部 D455 和全局 D457 收发测试

- `rs_receive`：开启彩色和深度流，打印帧字段、像素字节和设备元数据。
- `rs_send`：读取相机参数，写入一个参数，再读回确认。

- [腕部 D455](../../docs/correspondence/D455.md) 装上机械臂前也能测试收发。
- [全局 D457](../../docs/correspondence/D457.md) 首次单独连接，切到 USB 模式，按下方命令读取序列号。

## 1. 编译

在仓库根目录执行：

```bash
cmake -S tools/realsense -B tools/realsense/build \
  -DCMAKE_PREFIX_PATH="$(brew --prefix librealsense)"
cmake --build tools/realsense/build --parallel 2
```

## 2. 收数据

关闭 RealSense Viewer。两台相机在 USB 模式下都可能显示为 D455。第一次请分开连接，分别记下腕部和全局相机的 `serial`。

```bash
sudo ./tools/realsense/build/rs_receive --list
```

把第一行的 `实际序列号` 换成刚才读到的数字，读取 3 组帧。

```bash
SN=实际序列号
sudo ./tools/realsense/build/rs_receive "$SN" 3
```

使用彩色 **RGB8** 和深度 **Z16**，都是 **640×480、30 fps**。

双流读取超时时，可以用 `--stream` 分别测试彩色和深度。

```bash
sudo ./tools/realsense/build/rs_receive "$SN" 1 --stream color
sudo ./tools/realsense/build/rs_receive "$SN" 1 --stream depth
```

## 3. 发控制命令

沿用上一步的 `SN`。不带数值时只读取参数。

```bash
sudo ./tools/realsense/build/rs_send "$SN" color
```

下面的命令打开彩色自动曝光。

```bash
sudo ./tools/realsense/build/rs_send "$SN" color auto_exposure 1
```

把 `color` 换成 `depth` 即可查询深度传感器的参数。

```bash
sudo ./tools/realsense/build/rs_send "$SN" depth
```
