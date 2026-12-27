# 双 D455 收发测试

- `rs_receive`：开启彩色和深度流，打印帧字段、像素字节和设备元数据。
- `rs_send`：读取相机参数，写入一个参数，再读回确认。

两台 [D455](../../docs/correspondence/D455.md) 可以同时接入 Mac。腕部用 `252222300139`，全局用 `262522300430`。

## 1. 编译

在仓库根目录执行：

```bash
cmake -S tools/realsense -B tools/realsense/build \
  -DCMAKE_PREFIX_PATH="$(brew --prefix librealsense)"
cmake --build tools/realsense/build --parallel 2
```

## 2. 收数据

退出 RealSense Viewer，停止正在占用相机的 bridge。按 `serial` 区分相机。

```bash
sudo ./tools/realsense/build/rs_receive --list
```

读取全局相机的 3 组帧。测腕部时改用上面的腕部序列号。

```bash
SN=262522300430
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
