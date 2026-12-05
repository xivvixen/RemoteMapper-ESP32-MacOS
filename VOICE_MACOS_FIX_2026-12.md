# 语音键链路修复说明（2026-12-05 / 12-06）

本文记录「小米蓝牙语音遥控器 2 Pro → ESP32-S3 → macOS 豆包输入法」链路上定位到的 6 个问题、对应修改与实测结论。
固件基线 `ebdd29a`；验证平台 macOS 26 + Arduino core 2.0.17（ESP-IDF 4.4）+ TinyUSB（预编译 `libarduino_tinyusb.a`）。

最终结果：遥控器按键 → 豆包能正常录音出字（试听无倍速、无变调），**唯一可用配置是 16000 Hz + 64 字节 ISO 包**。

---

## 0. 现象

- 遥控器语音键按下后，设备日志有 `[ATVV] >>> Voice button PRESSED`、`MIC_OPEN`、`[AUDIO] Session ended`，但豆包「根本没录到声音」。
- macOS 拿到声音后又是「倍速 + 掉字」：录到的 5 秒音频实际只有 2.5 秒的内容。
- 设备日志里 `[UAC] SET_INTERFACE itf=4 alt=1` / `alt=0` 成对反复抖动，伴随 `usbd_edpt_open(0x83) failed`。

---

## 1. 根因一：语音键被两路上报，一次按键触发两次切换

同一次物理按键会通过两条通道各报一次：

| 通道 | 特征 | 键码 |
| --- | --- | --- |
| ATVV 控制通知（ATVV Char 0x04） | `op=0x04, pData[1]=0x03` 按下；`op=0x00` 松开 | 语音键 `0x04` |
| HOGP 键盘报告 | `raw_key` = 语音键 | `0x3E` |

两路都调用 `key_engine_feed_key()`，于是「瞬开瞬关」，等于没有录音。

**修改**：`src/ble/ble_remote_client.cpp` 新增 `voice_event_is_duplicate()`，对语音键做 400ms 去重，只转发先到的那一路：

```
[VOICE] Duplicate voice report 0x3E (DOWN) from the second transport, dropped
```

## 2. 根因二：切换模式在松手时又 tap 了一次热键

`ACTION_VOICE_TOGGLE_RELEASE` 原来在松手时再 tap 一次热键并 `audio_pipeline_stop_session()`，而豆包 macOS 版免按模式是「单击右 Option 开始、再单击结束」，松手这一下正好把刚开始的录音关掉。

**修改**（`src/usb/usb_composite.cpp`）：

- `ACTION_VOICE_TOGGLE`：真切换 —— 第一次按下 `start_session()` + tap 热键 + `ble_remote_mic_control(true)` + 蓝灯；第二次按下打会话统计 + tap 热键 + 关麦 + `stop_session()` + 绿灯。
- `ACTION_VOICE_TOGGLE_RELEASE`：no-op。
- `ACTION_VOICE_HOLD` / `ACTION_VOICE_RELEASE` 行为不变（长按说话仍可用）。

## 3. 根因三：麦克风生命周期归主机（遥控器不支持 host-driven 推流）

- 新增 `ble_remote_mic_control(bool)` / `ble_remote_mic_is_open()`；GATT 写统一在 BLE 任务里执行（`s_pending_mic_req`），不从 HTTP/主任务直接写特征值。
- 语音键松开时不再无条件发 `MIC_CLOSE`；主机侧会话打开而遥控器仍发 `op=0x00` 时限速重发 `MIC_OPEN`（最多 5 次、间隔 >400ms）。
- **实测结论**：`/api/test/mic?open=1` 后 `voice_mic_open=1` 且保持，但 `frames_decoded` 不增长 —— 遥控器只在物理按住期间推流，host-driven 续流不可用。因此 toggle 模式下「按下→松手」之间的音频就是全部可录内容。

## 4. 根因四：alt=0 时关掉等时端点 → DWC2 再也打不开（无限 alt 抖动）

`AppleUSBAudio` 打开声卡时会在 `alt=1 → alt=0` 之间反复探测。原代码在 `alt=0` 时 `usbd_edpt_close()` 并把 `s_uac_ep_opened` 置 false —— 但 DWC2 **一旦关闭 ISO IN 端点就无法再 open**，于是之后每次 `alt=1` 都 `usbd_edpt_open(0x83) failed` 并直接 return，主机一包数据都收不到；`alt=0` 只是「主机暂停轮询」，并不需要销毁端点。

**修改**（`src/usb/uac_microphone.cpp`）：`alt=0` 只清 `s_uac_streaming`，保持端点打开；`xfer_cb` 在 `!streaming` 时本来就不 rearm，下一次 `alt=1` 立刻续流。

同一轮还修掉两个会让 macOS 直接放弃流的问题：

- 所有 class 控制请求原先一律用 mute 那 1 字节回答；`GET_CUR SAMPLING_FREQ` 应回 3 字节小端，长度错了 macOS 会认为格式不可用并在启动 IO 后立刻请求重新配置。现在按 `cs/r` 分派（采样率 3 字节、音量 2 字节、mute 1 字节、`GET_MEM` 1 字节），并把 `SET_INTERFACE`/控制请求改成「前几次详细 + 之后每秒一行汇总」，避免刷爆日志环。
- 端点 `bmAttributes` 用 `0x01`（isochronous + adaptive）。`0x05`（asynchronous）在 UAC 1.0 无反馈端点时 macOS `AudioOutputUnitStart` 直接返回 `OSStatus 35`。

## 5. 根因五：吞吐只有一半 → 主机按 16 kHz 播 8 kHz 的数据 = 倍速

这是「倍速 + 掉字」的真正原因，也是最花时间的一条。

**取证**：`xfer_cb` 里加了完成间隔直方图（`uac_gap1ms/2ms/4ms/big`，bin 边界 1.5 / 2.5 / 4 ms）。32 字节包时 **100% 落在 1.5~2.5 ms 桶** —— 控制器每 2 帧才完成一次传输，即 500 包/秒而不是主机要求的 1000 包/秒。

**算术**：吞吐 = 500 次/秒 × 每包样本数。32 字节 = 16 样本 ⇒ 8000 样本/秒，正好是 16 kHz 源速率的一半；macOS 按声明的 16 kHz 播放，于是音高 ×2、语速 ×2。

**修改**：`UAC_EP_WMAX` 从 32 改为 **64**（每包两个 1 ms 帧的音频）⇒ 500 × 32 = 16000 样本/秒，与源速率 1:1，零重采样。

- 描述符 Format Type I 与 `GET/SET_CUR SAMPLING_FREQ` 由硬编码 `{0x80,0x3E,0x00}` 改成 `UAC_SAMPLE_RATE` 派生的 `UAC_RATE_B0/B1/B2`。
- 1 kHz 测试音原来是「16 项表 @ 16 kHz」，改成 `UAC_TONE_DECIM = 16000 / UAC_SAMPLE_RATE` 抽取，改速率后仍是 1 kHz。
- `include/app_config.h`：`AUDIO_SAMPLE_RATE 16000`（附注释：120 字节 IMA-ADPCM 帧 / 240 样本 / ~15.4 ms = 16 kHz；USB 需每包 32 样本）。

### 5.1 为什么不是「让端点每帧都发」

DWC2 的 ISO IN 只在 `DIEPCTL.SODDFRM` / `SEVNFRM` 与当前帧奇偶匹配的帧发送。TinyUSB 在入队时用 `DSTS.SOFFN`（**刚刚送走上一包的那一帧**）决定奇偶，于是新包要等于同奇偶的下一帧 —— 中间必然空一帧。两种强行对齐都被实测否决（见 §9）。

### 5.2 判断源速率的正确姿势（踩过的坑）

`atvv_gap_avg_us` 一开始显示 30364 µs，我据此把声明速率改成 8000 Hz —— **错**。该平均值被一个 5.1 s 的异常间隔污染（336 个 gap 里 1 个 5.1 s），去掉后是 15.3 ms。
可靠算法是「帧数 / 起止时间戳」，例如日志 `[0085.842] Voice button PRESSED` → `[0090.019] Frames: 270` → `[0091.070] RELEASED` → `[0094.019] Frames: 339`：4.18 s 270 帧 = 64.6 帧/秒 × 240 样本 = 15.6 kHz ≈ 16 kHz。ATVV CAPS 的 `frame_size=120` 也正是 16 kHz 的 IMA-ADPCM（4 bit × 240 样本）。

## 6. 根因六：macOS 默认输入根本不是这块声卡（宿主配置）

系统默认输入原是 `MiRemoteV 2ch`（BlackHole 派生的虚拟声卡），豆包输入法没有独立麦克风设置、跟随系统默认 ⇒ 录到的只是虚拟声卡静音。

```bash
# 列出音频设备与当前默认输入，并切换（本仓库外的临时工具）
./audiodev list
./audiodev set RemoteMapper
```

设备侧显示：`RemoteMapper Wireless Microphone`，1ch / 16000 Hz / USB，`system_profiler SPAudioDataType` 的 `Current SampleRate = 16000` 与固件声明一致。

## 7. 诊断接口

| 接口 | 作用 |
| --- | --- |
| `GET /api/status` | `uac_streaming/uac_alt/uac_ep_in/uac_tx_ok/uac_tx_zero/uac_tx_err/uac_tx_fail/uac_gap1ms/uac_gap2ms/uac_gap4ms/uac_gapbig/uac_test_tone/voice_toggle_active/voice_mic_open/atvv_frames/atvv_bytes/atvv_gap_*/aud_peak_last/aud_peak_max/aud_nz/aud_ring_drop/frames_decoded/samples_pushed` |
| `GET /api/test/tone?on=1|0` | 注入 / 停止 1 kHz 正弦音，隔离验证 ESP32→主机 UAC 通路 |
| `GET /api/test/mic?open=1|0` | 主机直接下发 ATVV `MIC_OPEN` / `MIC_CLOSE`，验证是否支持 host-driven 推流 |
| `GET /api/logs` | 环形日志（`[ATVV]`、`[AUDIO]`、`[VOICE]`、`[UAC]` 前缀） |
| `POST /api/ota/upload` | multipart 字段名 `firmware`，唯一的升级入口 |

判读：

- `uac_gap2ms ≈ uac_tx_ok` 且其它桶≈0 → 仍是 500 包/秒（正常现象，靠 64 字节包补齐速率）；
- `uac_alt=1` 且 `uac_tx_ok` 持续增长 → 主机真的在拉数据；
- `frames_decoded × 240 == samples_pushed` → 端到端样本数不丢；`aud_ring_drop > 0` 说明主机没在读（环缓冲写满丢弃），此时豆包没开录音；
- `voice_mic_open=1` 但 `frames_decoded` 不动 → 遥控器不支持 host-driven，需要按住说话；
- `[HOGP_RAW]` / `Duplicate voice report` → 双通道去重是否生效。

## 8. 实测验证结果

测试音（不碰遥控器，`/api/test/tone?on=1` + 主机侧录 3 s）：`peak 0.366 / rms 0.238`，Goertzel 1 kHz 功率 12890226，对比 500 Hz 55723、250 Hz 24067、2000 Hz 20688、4000 Hz 4854（差 2~3 个数量级），时长 3.01 s —— 采样率、声道、格式、时长全部正确。

真实语音（64 字节包 + 16 kHz，一次 5.5 s 会话）：

```
frames_decoded=361  samples_pushed=86640   # 361 × 240，一帧不差
aud_nz=358/361      aud_ring_drop=0       # 解码正常、无丢弃
underruns=0         atvv_gap_avg_us=15260 # 源侧 65 帧/秒
主机侧 3 s ≈ 48128 样本（16000/s），peak 27343（0.83 FS）
```

改成 64 字节包之前，同一段录音只能拿到约 8000 样本/秒、听起来倍速；改完后用户试听确认「正常」并验收。

## 9. 失败的实验（别重做）

| 尝试 | 结果 |
| --- | --- |
| 入队后用 `DSTS.SOFFN` 改写 `SODDFRM/SEVNFRM`（`uac_aim_at_next_frame`） | 2~3 次完成后端点彻底停摆（主机满速跑但全静音）。注意两个奇偶位必须先清再置，同置是非法组合 |
| 绕过驱动裸写 `DIEPDMA/DIEPTSIZ/DIEPCTL` 自行 arm（`/api/test/raw`） | `USB0.gahbcfg` bit5 `DMAEN=0`：ESP32-S3 的 DWC2 跑在 slave/FIFO 模式，`DIEPDMA` 完全不生效 |
| `128B@4ms` / `64B@2ms` 几何 | macOS `AudioDeviceStart → 35`，`HandlePlugIn_RequestConfigChange` 刷屏；AudUSBAudio 只接受 `bInterval=1` 这一种几何 |
| 单次传输塞多包（`PKTS=8/16`） | 预编译 TinyUSB 只完成 2 次传输，之后停摆；主机侧「满速但全静音」是主机自己补的静音 |
| 把声明速率改成 8000 Hz | 误判（见 §5.2），会得到半速播放的另一种错误 |

## 10. 构建环境

原 `platformio.ini` 写的是裸 `platform = espressif32`，会拉到 9.x（Arduino core 4.x / IDF 5.x），而这份代码按 core 2.x 写的，编不过（NimBLE-Arduino 1.4.3 在 core 4.x 上报 `struct ble_npl_event has no member named event`）。

1. **锁定平台**：`platform = espressif32@^6.9.0` → 实际 6.13.0（framework-arduinoespressif32 3.20017 / core 2.0.17 / IDF 4.4）。
2. **`include/idf_compat.h`**：用 `ESP_IDF_VERSION_MAJOR` 包住两处 IDF 5.x 写法 —— `USB_EDPT_XFER(rhport, ep, buf, len)`（IDF5 的 `usbd_edpt_xfer` 多一个 `bool retry`）、`NVS_ITER_BEGIN/VALID/NEXT/END(it)`（IDF5 改成出参迭代器）。
3. **OTA 只能走 HTTP**：设备没有 ArduinoOTA 服务，`pio run -t upload` 会 `No response from the ESP`。

```bash
/tmp/pioenv/bin/pio run -e esp32s3_n16r8
curl -sS -F 'firmware=@.pio/build/esp32s3_n16r8/firmware.bin;filename=firmware.bin' \
     http://<device-ip>/api/ota/upload
```

升级后设备自动重启（20~40 s）。

## 11. 已知限制

- `Voice` 键是「按住说话」：松手后遥控器自己停流，主机侧无法续流。toggle 模式在松手后录到的是静音尾巴，需要用户按第二次结束。
- 遥控器麦克风频响偏闷（能量峰 ~300 Hz，800 Hz −20 dB、4 kHz −40 dB）。豆包能识别；若要提升识别率可加预加重/高通补偿。
- 吞吐靠「每包两个 1 ms 帧的音频」维持，若将来换控制器（真 DMA 模式）可以改回 32 字节包。
- 录音缓冲固定 6 秒；语音键按住超过 6 秒时只保留最后 6 秒（网页里会提示时长）。

## 12. 网页端音质调参 + 录音测试（2026-12-06）

控制器页面新增页签 **「语音音质与录音测试」**（`src/web/web_ui.h` 里的 `#tab-audio`），不用改固件就能调 EQ、现场试听。

### 12.1 均衡器（EQ）

链路位置：`adpcm_decode_frame → declip → 3-tap lowpass → dc_block → **EQ** → lead_mute → AGC → fade_in → ring buffer → USB`。
放在 AGC **之前**是有意的：ADPCM 解出来的原始峰值只有约 0.07 FS，抬 9 dB 也不会削波；放到 AGC 之后则会顶到限幅。

两个 RBJ biquad 级联（`src/audio/audio_filter.c`）：

| 参数 | 范围 | 默认 | 作用 |
| --- | --- | --- | --- |
| 低切（高通）频率 `hp_hz` | 40–400 Hz | 120 Hz | 压掉空调/呼吸/桌面震动，Q=0.7071 |
| 高架转折 `shelf_hz` | 800–7000 Hz | 2000 Hz | 从这个频率往上整体抬升 |
| 提升量 `gain_db` | −12…+18 dB | +9 dB | 咬字清晰度（齿音、辅音） |
| 斜率 `slope` | 0.3–2.0 | 0.9 | 越大过渡越陡，只抬最高一段 |

实测（同一句话，相对基频归一化谱）：3–6 kHz 从「比基频低 33–42 dB」变成「低 16–24 dB」，低频只让出 1.5 dB；豆包识别不受影响。

参数写入 NVS 命名空间 `audio_eq`（key：`saved/en/hp/sh/gn/sl`），每次语音会话 `audio_filter_init()` 会按保存值重新设计系数，所以会话之间不会丢设置。

### 12.2 录音测试（设备侧回放）

`src/audio/audio_recorder.c` 在 PSRAM 里开一个 **6 秒 / 187 KB** 的环形缓冲，抽头放在 `uac_driver_xfer_cb()` 填充完 `s_tx_buf` **之后** —— 也就是说录到的就是主机真正收到的字节（已过 EQ 与 AGC），网页里听到什么，语音输入就收到什么。

`GET /api/audio/recording.wav` 直接以 `setContentLength()` + `sendContent()` 分块写 socket，避免把 180 KB 拼成 `String` 打碎堆。

### 12.3 新增接口

| 方法与路径 | 说明 |
| --- | --- |
| `GET /api/audio/eq` | 读取当前曲线，返回 `curve_hz/curve_db`（48 点，50 Hz–8 kHz，由设备**真实**系数算出） |
| `GET /api/audio/eq?en=1&hp=120&sh=2000&gn=9&sl=0.9[&save=1]` | 立即生效；`save=1` 才写 NVS |
| `GET /api/audio/eq?reset=1[&save=1]` | 恢复出厂曲线 |
| `GET /api/audio/rec[?clear=1]` | 清空/读取缓冲统计（样本数、时长、峰值、RMS） |
| `GET /api/audio/recording.wav` | 6 秒缓冲回放（16 kHz / 单声道 / 16 bit） |

网页交互细节：滑块松开 450 ms 自动下发（立刻能听出来），角标提示「已生效（未保存）」；点「应用并保存」才落 NVS。预设四档：关闭 / 温和（3 kHz +4 dB）/ 标准（2 kHz +9 dB）/ 明亮（1.8 kHz +13 dB）。

自检（不需要遥控器，用 1 kHz 测试音验证抽头与 WAV 封装）：

```bash
curl -sS 'http://<ip>/api/audio/rec?clear=1'
/tmp/halwav 103 5 /tmp/tt.wav &      # 让 macOS 打开 UAC 流
curl -sS 'http://<ip>/api/test/tone?on=1'; sleep 2; curl -sS 'http://<ip>/api/test/tone?on=0'
curl -sS -o /tmp/ring.wav 'http://<ip>/api/audio/recording.wav'
```

实测 `peak=12000`（满幅 1 kHz）、Goertzel 1000 Hz 功率远高于 250/500/2000 Hz 三个对照点 ⇒ 抽头位置与 WAV 头都正确。

