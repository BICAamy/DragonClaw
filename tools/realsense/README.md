# D455 / D456 收发测试

- `rs_receive`：开启彩色和深度流，打印帧字段、像素字节和设备元数据。
- `rs_send`：读取相机参数，写入一个参数，再读回确认。

D455 序列号为 `252222300139`

D456 序列号为 `336222301008`

## 1. 编译

在仓库根目录执行：

```bash
cmake -S tools/realsense -B tools/realsense/build \
  -DCMAKE_PREFIX_PATH="$(brew --prefix librealsense)"
cmake --build tools/realsense/build --parallel 2
```

## 2. 收数据

先关闭 RealSense Viewer，再列出设备：

```bash
sudo ./tools/realsense/build/rs_receive --list
```

把下面的 `SERALNUM` 换成打印出的序列号，读取 3 组帧：

```bash
sudo ./tools/realsense/build/rs_receive SERALNUM 3
```

使用彩色 **RGB8** 和深度 **Z16**，都是 **640×480、30 fps**。

如果双流读取超时，用 `--stream` 分别测试，依次运行：

```bash
sudo ./tools/realsense/build/rs_receive 336222301008 1 --stream color
sudo ./tools/realsense/build/rs_receive 336222301008 1 --stream depth
```

这两条分别只开启彩色、只开启深度。省略 `--stream` 或使用 `--stream both` 时开启双流。运行前关闭 Viewer，避免两个程序占用同一台相机。

## 3. 发控制命令

先看彩色相机可用的参数；不带数值时只读取：

```bash
sudo ./tools/realsense/build/rs_send SERALNUM color
```

例如打开彩色自动曝光：

```bash
sudo ./tools/realsense/build/rs_send SERALNUM color auto_exposure 1
```


也可以读取某一个参数，或把 `color` 换成 `depth`：

```bash
sudo ./tools/realsense/build/rs_send SERALNUM depth
```
