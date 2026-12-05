# 澳典 M8 本机投影测试

测试应用在 M8 上预载 OpenCV 的 1280 × 720 格雷码。Windows 使用 ADB 的 USB 端口转发向应用发送编号。应用的控制端口只监听 M8 自己的回环地址。

## 操作台

在操作台的「相机参数 → 投影方式」选择「澳典 M8 USB」。M8 需要保持 USB 调试授权，电脑会启动配套应用并建立 ADB 转发。调焦、标定、手动和自动转台采集都可使用此投影方式。使用传统投影时，选择「HDMI 扩展屏」。

海康软件触发且锁定曝光不超过 56 ms 时，物体采集和单海康标定会让后续切图与当前相机读出重叠。命令之间至少间隔 200 ms，海康在发图至少 130 ms 后触发，后一张图还会等到当前触发后至少 70 ms 才发送。触发或传输偶尔变慢时，后续图案随之顺延。双相机标定、较长曝光和连续取流仍逐张完成。

「实测采集时序」使用操作台当前的海康曝光和增益。把被照物体摆稳后点击，程序先采一组慢速参考，再用粗、细条纹和黑白图筛选候选周期，最后要求同一候选连续两组 44 张图都通过光学对照。测试图只在内存中使用，设置文件仅保留测得的时序和验证结果。通过的结果自动用于相同曝光和增益的 USB 物体采集、单海康标定；现场测试失败时，当前参数回到逐张等待。

用能运行操作台的 Python 环境执行以下命令。构建还需要 JDK、Android SDK 的 Build Tools 36.0.0 和 Android 36 平台。

```powershell
python tools/hik-preview/m8-projector/build.py
adb -d install -r data/sync_tests/m8_android/structured-light-projector.apk
adb -d shell am start -W -n org.structuredlight.projector/.PatternActivity
adb -d forward --no-rebind tcp:18765 tcp:8765
```

转发建立后，可在同一条 TCP 连接发送多条 ASCII 命令，每条以换行结尾。 `SHOW 0` 显示黑色，`SHOW 1` 显示白色，`SHOW 2` 到 `SHOW 43` 显示操作台对应顺序的 42 张格雷码，`SHOW 44` 和 `SHOW 45` 分别显示灰度 64 和 96，`SHOW 46` 和 `SHOW 47` 显示调焦用的竖条纹和横条纹。 `OK 1` 表示应用界面线程已接受编号 1。物理画面由海康确认。

## 光学对照

停下操作台的海康预览或调焦。相机和投影仪固定，保持同一个被照场景、光圈和增益。让 Windows 以 1280 × 720 扩展到 M8，并保留 HDMI 与 USB 调试两根线。

```powershell
python tools/hik-preview/m8-projector/measure.py compare --stripes
```

这台 M8 的 Android 固件支持通过 ADB 切换输入。 `compare` 会在同一次相机连接中完成两路测试，并在退出时恢复原先的输入。汇总文件里的 `all_frames_settled_from_ms` 取该延迟及所有更长的测试延迟都通过的最早一档。若没有这样的档位，值为 `null`。单独运行以下命令时，需要手动选择对应输入。

```powershell
python tools/hik-preview/m8-projector/measure.py hdmi --stripes
python tools/hik-preview/m8-projector/measure.py usb --stripes
```

测试交替投白黑画面及一对互补格雷码，在不同延迟下软件触发海康。每张投影图都有稳定参考，测量程序用未饱和且亮暗差异足够的像素判断这一帧是否接近新图。结果保存到 `data/sync_tests/m8_android`。 `capture_call_ms` 是从电脑开始提交到调用海康软件触发的时间。相机在曝光期间积分，触发命令也有少量延迟，因此结果用于选择可靠的触发等待时间。

## 无 HDMI 的完整序列

断开 HDMI 后，将 M8 的输入切到安卓并让测试应用保持在前台。保留 M8 和海康的 USB 线。全序列测试会先拍较长等待的参考图，再用同一根 USB 线分别执行逐帧等待和定时投图两种采集。全组包含 42 张格雷码和两张黑白参考，光学核对会报告每帧亮度差异，以及有足够对比度的像素中，互补图案的格雷码位是否与参考一致。

```powershell
python tools/hik-preview/m8-projector/measure_sequence.py
```

默认以 200 ms 为投图周期，每次发图后等待 130 ms 再触发对应曝光，重复 5 组。周期要容纳相机的曝光、读出和传输。如果相机落后，定时投图仍会继续，脚本会保留误配数据并报告该轮未通过。此测试入口独立于操作台的正式标定和物体采集。
