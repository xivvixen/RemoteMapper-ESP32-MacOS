# 语音键链路修复说明（2026-12-05）

本文记录「小米蓝牙语音遥控器 2 Pro → ESP32-S3 → macOS 豆包输入法」链路上定位到的 4 个问题、对应修改与验证方法。
固件基线版本：`ebdd29a`。

---

## 0. 问题现象

- 遥控器语音键按下后，设备日志能看到 `[ATVV] >>> Voice button PRESSED`、`MIC_OPEN`、`[AUDIO] Session ended`，但 macOS 上的豆包输入法「根本没录到声音」。
- 设备日志里 `[UAC] SET_INTERFACE itf=4 alt=1` / `alt=0` 成对反复抖动约 22 次后彻底停止。
- 语音会话统计长期是 `frames=0` 或 `frames>0 但 uac_stream=0`。

---

## 1. 根因一：语音键被两路上报，一次按键触发两次切换（固件）

遥控器同一次物理按键会通过两条通道各报一次：

| 通道 | 特征 | 键码 |
| --- | --- | --- |
| ATVV 控制通知（ATVV Char 0x04） | `op=0x04, pData[1]=0x03` 按下；`op=0x00` 松开 | 语音键 `0x04` |
| HOGP 键盘报告 | `raw_key` = 语音键 | `0x3E` |

两路都会调用 `key_engine_feed_key()`。`0x04` 在用户键位表里被显式绑定为 `click_type=15`（切换），`0x3E` 走默认绑定同样是切换动作。
于是一次按键会连续 emit 两次 `ACTION_VOICE_TOGGLE`：第一次开麦并 tap 热键，第二次立刻关麦并再 tap 一次热键 —— 对豆包就是「瞬开瞬关」，等于没有录音。

**修改**：`src/ble/ble_remote_client.cpp` 新增 `voice_event_is_duplicate()`，对语音键做 400ms 去重：一次按下/松开只把**先到的那一路**转发给按键状态机，另一路记日志并丢弃。

```
[VOICE] Duplicate voice report 0x3E (DOWN) from the second transport, dropped
```

---

## 2. 根因二：切换模式的语义是「按下即 tap、松开也 tap」（固件）

原 `ACTION_VOICE_TOGGLE_RELEASE` 分支在松手时又 tap 一次热键并 `audio_pipeline_stop_session()`。
豆包 macOS 版免按模式是「单击一次右 Option 开始录音，再单击一次结束」，所以松手时的第二次 tap 与关麦直接结束了刚开始的录音；
即使目标 App 是长按模式，松手关麦也会让录音窗口里只剩静音。

**修改**：`src/usb/usb_composite.cpp`

- `ACTION_VOICE_TOGGLE`：真切换。第一次按下 → `audio_pipeline_start_session()` + tap 热键 + `ble_remote_mic_control(true)` + 蓝色录音灯；第二次按下 → 打印会话统计 + tap 热键 + `ble_remote_mic_control(false)` + `stop_session()` + 恢复绿灯。
- `ACTION_VOICE_TOGGLE_RELEASE`：**改为 no-op**，只打印 `Voice toggle release ignored (toggle session active=%d)`。

`ACTION_VOICE_HOLD` / `ACTION_VOICE_RELEASE`（长按说话模式）行为不变，只是补上了开麦/关麦调用。

---

## 3. 根因三：遥控器松手会自己停流，主机需要重新拉起（固件）

ATVV 日志显示松手时是**遥控器自己**发 `op=0x00` 结束会话（顺序：`[AUDIO] Session ended` → `[ATVV] <<< Voice button RELEASED (op=0x00)` → `Triggered MIC_CLOSE`），
说明它对语音键是「按住说话」行为。切换模式要在松手后继续有声音，只能由主机侧保持麦克风会话。

**修改**：`src/ble/ble_remote_client.cpp`

- 新增 `ble_remote_mic_control(bool open)` / `ble_remote_mic_is_open()`；GATT 写入统一在 BLE 任务里执行（`s_pending_mic_req`），不从 HTTP/主任务直接写特征值。
- 语音键松开时**不再无条件发 `MIC_CLOSE`**，麦克风生命周期交给上层调用决定。
- 主机侧会话处于打开状态（`s_host_mic_open`）而遥控器仍发来 `op=0x00` 时，限速重发 `MIC_OPEN`（最多 5 次、间隔 >400ms）尝试把流续上。

该策略是否真能让遥控器在松手后继续推流，取决于遥控器固件是否支持 host-driven 会话，需用下面的 `/api/test/mic` 实测。

---

## 4. 根因四：macOS 上 UAC 流反复 SET_INTERFACE 却拿不到数据（固件）

`AppleUSBAudio` 打开我们声卡时会在约 760ms 内 `alt=1 → alt=0` 反复 22 次、每次约 12ms 后放弃。
原因在 `src/usb/uac_microphone.cpp`：枚举时 `uac_driver_open()` 已经把等时端点 `usbd_edpt_open()` 打开，但**没有排队任何传输**；
`alt=1` 时 `uac_rearm_iso_endpoint()` 只有在 `!s_uac_ep_opened` 时才重新开端点，而 `alt=0` 时什么都不做。
于是端点状态在多次 alt 切换间残留，后续 `alt=1` 要么认为端点忙、要么帧奇偶位错位，始终发不出数据，主机 12ms 内收不到包就撤销。

**修改**：

- `alt=0` 时 `usbd_edpt_close()` 并复位 `s_uac_ep_opened`，保证下一次 `alt=1` 是干净重开（日志 `Closed EP 0x%02X on alt=0 for a clean reopen`）。
- `uac_driver_xfer_cb()` 记录 `result` / `xferred_bytes`：新增 `s_tx_ok` / `s_tx_zero` / `s_tx_err` / `s_tx_fail` 计数，前 3 次完成打印 `TX #n: result=... bytes=... streaming=...`，每 1000 次打印 `USB TX alive: ok=...`。
- 新增 1kHz 测试音（16 点查表，幅值 12000），用于在**完全不碰遥控器**的情况下验证 ESP32 → macOS 的 UAC 通路。

---

## 5. 根因五：macOS 侧录的根本不是这块声卡（宿主配置，非固件问题）

`system_profiler SPAudioDataType` / CoreAudio 枚举显示：

- 系统默认输入 = `MiRemoteV 2ch`（BlackHole 派生的虚拟声卡，`/Library/Audio/Plug-Ins/HAL/MiRemoteV2ch.driver`），**不是**我们的 `RemoteMapper Wireless Microphone`；
- 豆包输入法的偏好设置里没有单独指定输入设备，默认跟随系统默认输入。

因此即使固件侧一切正常，豆包录到的也只是虚拟声卡的静音，这足以单独解释「根本没录到声音」。

**处理**：把系统默认输入切到 `RemoteMapper Wireless Microphone`：

```bash
# 列出音频设备与当前默认输入
swiftc -O audiodev.swift -o audiodev && ./audiodev list
# 切换默认输入（本仓库外的临时工具，见下节说明）
./audiodev set RemoteMapper
```

---

## 6. 新增诊断接口

| 接口 | 作用 |
| --- | --- |
| `GET /api/status` | 新增 `uac_streaming`、`uac_alt`、`uac_ep_in`、`uac_tx_ok`、`uac_tx_zero`、`uac_tx_err`、`uac_tx_fail`、`uac_test_tone`、`voice_toggle_active`、`voice_mic_open` |
| `GET /api/test/tone?on=1` / `?on=0` | 向 UAC 注入 / 停止 1kHz 正弦音，验证 ESP32→主机音频通路 |
| `GET /api/test/mic?open=1` / `?open=0` | 由主机直接下发 ATVV `MIC_OPEN` / `MIC_CLOSE`，验证遥控器是否支持 host-driven 推流 |

判读方法：

- `uac_alt=1` 且 `uac_tx_ok` 持续增长 → 主机真的在拉数据，UAC 通路 OK；
- `uac_alt` 在 0/1 之间抖动而 `uac_tx_ok` 不动 → 仍然是端点/描述符问题（下一步试 `bInterval=1 + wMaxPacketSize=32`）；
- `voice_mic_open=1` 但 `frames_decoded` 不再增长 → 遥控器不支持 host-driven 会话，需要退回「按住说话」模式。

---

## 7. 验证步骤

1. 编译并 OTA：

```bash
pio run -e esp32s3_n16r8
curl -F "firmware=@.pio/build/esp32s3_n16r8/firmware.bin" http://192.168.0.219/api/ota/upload
```

2. 确认声卡通路（不需要遥控器）：

```bash
curl "http://192.168.0.219/api/test/tone?on=1"
curl -s http://192.168.0.219/api/status   # 看 uac_alt / uac_tx_ok
```

3. 确认遥控器是否支持 host-driven 推流：`curl "http://192.168.0.219/api/test/mic?open=1"`，隔 3 秒看 `frames_decoded` 是否增长。

4. 端到端：macOS 默认输入设为 `RemoteMapper Wireless Microphone`，点开豆包语音输入，按一次遥控器语音键（`voice_toggle_active` 应为 1 且保持），说话，再按一次结束。

---

## 8. 尚未验证 / 仍存在的风险

- 上述固件修改尚未在真机上编译、OTA、实测（本机首次拉取 PlatformIO 工具链受限）。
- 遥控器是否支持 host-driven `MIC_OPEN` 未知；若不支持，切换模式只能在按住期间有声音。
- 若 `alt` 仍抖动，可能需要把等时端点改成 `bInterval=1` + `wMaxPacketSize=32`（会与 `USB_UAC_BUG_POSTMORTEM.md` 里 DWC2 1ms 边界结论冲突，需要重新权衡）。

---

## 9. 构建环境（2026-12-05 补齐）

原仓库 `platformio.ini` 写的是裸 `platform = espressif32`，会拉到最新平台（9.x / Arduino core 4.x / ESP-IDF 5.x），而这份代码是按 core 2.x 写的，结果是编不过。已做如下固定与兼容：

1. **锁定平台**：`platform = espressif32@^6.9.0`（实际解析到 6.13.0 → framework-arduinoespressif32 3.20017 / core 2.0.17 / ESP-IDF 4.4）。
   - 原因：NimBLE-Arduino 1.4.3 在 core 4.x 上编不过 —— `ble_hs_periodic_sync.c: 'struct ble_npl_event' has no member named 'event'`；要留在 core 4.x 就得把整个 BLE 层改成 NimBLE-Arduino 2.x 的 API（数百行）。
   - 也因此：`-include esp_timer.h` 只在 core 4.x 有用，core 2.x 下无副作用。

2. **新增 `include/idf_compat.h`**：用 `ESP_IDF_VERSION_MAJOR` 把两处 IDF 5.x 专属写法包成宏，使代码在新旧 core 上都能编：
   - `USB_EDPT_XFER(rhport, ep, buf, len)`：IDF 5.x 的 `usbd_edpt_xfer()` 多一个 `bool retry` 参数；
   - `NVS_ITER_BEGIN/VALID/NEXT/END(it)`：IDF 4.4 的 `nvs_entry_find()` 直接返回迭代器、`nvs_entry_next()` 按值传入；IDF 5.x 两者都改成出参。

3. **OTA 只能用 HTTP 接口**：设备上没有 ArduinoOTA 服务，`pio run -t upload --upload-port <ip>` 会 `[ERROR]: No response from the ESP`。正确做法：

```bash
pio run -e esp32s3_n16r8
curl -F 'firmware=@.pio/build/esp32s3_n16r8/firmware.bin;filename=firmware.bin' http://192.168.0.219/api/ota/upload
```

   升级后设备自动重启（约 20~40 秒），`/api/status` 里 `version` 变为构建时的 git short hash。

