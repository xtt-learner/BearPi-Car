# 第二块 BearPi 的离线语音命令上报

烧录目标为手持端 BearPi-HM Nano（Hi3861）。SEN0539（DF2301Q）离线识别口令，手持板约每 100 ms 通过 I²C 读取命令 ID。默认固件会自己执行前进/后退/左右转（向车端 `/control` 发指令），其余口令通过 Wi-Fi 上报给小车，由电脑按映射表决定导航或宏动作——所以**不接电脑也能做五个基本动作**。关闭 `VOICE_LOCAL_CONTROL` 则回到“全部交给电脑”的旧行为。

短按手持板的 **F1** 可以通过 I²C 唤醒模块。等 ASR 灯亮起或唤醒提示播完，就能直接说“前进”之类的口令。长按 F1 只发送一次唤醒。

## 接线

断电后将语音模块拨到 **I²C**，按引脚丝印接到第二块板。使用 3.3 V I²C 信号，供电方式和电流余量见[语音遥控交接](../docs/voice-handoff.md)。

| SEN0539 | 第二块 BearPi |
| --- | --- |
| D/T（SDA） | IO00 |
| C/R（SCL） | IO01 |
| GND | GND |
| VCC | V3.3，先核对供电余量 |

## 配置手持板和电脑

从样例创建或更新 `voice_remote/wifi_local.h`。若文件已存在，保留已配置的口令并核对下表中的字段。Git 忽略此文件。旧配置中已有 `CAR_AP_PASSWORD` 时，可以把 `VOICE_WIFI_PASSWORD` 定义为 `CAR_AP_PASSWORD`。

```bash
cp -n voice_remote/wifi_local.example.h voice_remote/wifi_local.h
```

| 配置项 | 填写值 |
| --- | --- |
| `VOICE_WIFI_SSID`、`VOICE_WIFI_PASSWORD` | `BearPi-Car` 和小车当前热点口令 |
| `VOICE_BACKEND_IP` | `192.168.4.1` |
| `VOICE_BACKEND_PORT` | `80` |
| `VOICE_LEFT_ID`、`VOICE_RIGHT_ID`、`VOICE_BLUE_CUP_ID` | 对应自学习口令的实测 ID（1–255，避开 22/23/24），非零值须不同；`0` 表示暂未启用 |
| `VOICE_FORWARD_ALL` | `1`（默认）除 0 外全部上报，新词只改电脑映射表；`0` 回到只报六类 ID |
| `VOICE_LOCAL_CONTROL` | `1`（默认）手持端直接执行基础动作；`0` 全部交给电脑 |
| `VOICE_FORWARD_MS`、`VOICE_TURN_MS` | 本地前进/后退与原地转的时长，默认 500 / 300 ms |
| `VOICE_LOCAL_LEVEL` | 本地动作轮速，默认 20（车端映射为 30% 占空比） |
| `VOICE_VOLUME`、`VOICE_WAKE_SECONDS` | 模块音量 1–7（默认 7）与唤醒时长（默认 15 秒） |
| `VOICE_REPLY_AUDIO` | `1`（默认）每识别到一条口令播放模块应答音；`0` 关闭 |
| `VOICE_BOOT_PROMPT` | `1`（默认）上电播一次唤醒提示音，用作扬声器自检 |
| `VOICE_TOKEN` | 可选共享口令；车端在 `wifi_local.h` 配同名值后生效 |

电脑和手持板都访问小车的固定 IP。电脑在热点上分配到的地址可以变化。

## HTTP 接口和上报规则

手持板向 `http://192.168.4.1/voice/command` 发送以下请求。车端 v13 返回 `200` 和队列状态；旧固件返回 `204` 也能识别。

```http
POST /voice/command HTTP/1.1
Content-Type: application/json

{"command_id":24,"event_id":17}
```

- 固定 ID 为前进 `22`、后退 `23`、停车 `24`。其余 ID 默认原样上报；`VOICE_FORWARD_ALL=0` 时恢复只报六类。
- 第一次成功的 I²C 读数用作基线。同一个 ID 连续读到时只上报一次；成功读到 `0` 或其他 ID 后，可识别下一次相同口令。I²C 读取失败保留上一个成功 ID。
- 停车优先：清空队列里等待上报的移动和导航口令。车端收到 `24` 后停车并释放轮控会话，电脑取到 `24` 后取消当前路线并发出 `stop`。
- 事件号 `event_id` 每个事件递增，车端用它丢弃重试造成的重复；`GET /voice/status` 可查 `queue`、`polling`、`owner`。
- 离线读到的事件、掉线时排队的事件、等待超过约 500 ms 的事件都会丢弃。HTTP 请求只尝试一次，失败日志带命令 ID 和失败阶段或 HTTP 状态码。

电脑每约 100 ms 请求 `GET /tasks/next`，请求头为 `X-Car-Control: 1`。有任务时返回 `200` 和 JSON，空时返回 `204`。车端邮箱最多排 4 条、每条约 2 秒有效；待取停车优先，期间新移动指令会收到 `409`（`code` 为 `stop_pending`）。这条链路使用单个轮询进程。

## 声音反馈

模块识别成功后不会自己说话，必须由固件写播放寄存器。当前固件：

- 启动时写 `0x04=0` 取消静音、`0x05` 设音量、`0x06` 设唤醒时长，然后播一次唤醒提示音作为自检；串口打印 `[VOICE] volume=… wake=…` 和 `[VOICE] boot prompt`。
- 每识别到一条口令（0 和 1 除外），写 `0x03=该 ID`，播放模块内置的对应应答音；`VOICE_REPLY_AUDIO=0` 可关闭。
- 若上电仍没有提示音，先检查 SPK2 扬声器接线和 `VOICE_VOLUME`，再看串口读回的音量；模块只认本地音频，不能播放任意文本。

## 本地执行（不接电脑）

`VOICE_LOCAL_CONTROL=1` 时，手持端自己完成基础动作：向车端 `/control` 发 `arm` 取得会话，再以 100 ms 间隔发 `drive`，到时发 `stop`。这些口令不再上报，避免和电脑重复执行；`24` 仍会上报，让电脑取消正在跑的路线。

- 需要先连上小车热点；连不上时打印 `[LOCAL] arm refused` 或由上报链路丢弃。
- 左右转需要配置 `VOICE_LEFT_ID`/`VOICE_RIGHT_ID`，时长由 `VOICE_TURN_MS` 决定；前进/后退由 `VOICE_FORWARD_MS` 决定。
- 电脑上的映射表只负责扩展口令（导航、组合动作、急速、调速）；基础动作不会出现在电脑日志里，除非把 `VOICE_LOCAL_CONTROL` 设为 0。
- 串口会打印 `[LOCAL] ID=22 wheels=(20,20) 500ms` 和 `[LOCAL] ID=22 stopped`，可用 `tools/voice_monitor.py` 观察。

## 训练左右转并启用

本节介绍兼容旧启动命令的短转方式。显式指定 --left-id、--right-id 后，电脑使用独立轮值和时长执行短转，优先于映射表中相同 ID 的配置。未指定这些参数时，按 tools/voice_map.json 处理，表内默认的 5/6 是需要标定的角度转向。

左右转使用模块的自学习词，不预设为 `5`、`6`，也不使用内置“左转九十度”等词代替角度标定。请先核对映射表和实测 ID，再启用实车控制。

1. 训练时断开电机电池，保持语音板和模块供电。以 **115200、8N1** 查看手持板串口。现有固件会打印所有变化的 `[VOICE] ID=数字`，未启用的学习词也能观察。
2. 短按 F1 唤醒模块，说“学习命令词”，按提示重复“左转”，通常需要三遍；下一条学习“右转”，同样按提示重复，最后说“退出学习”。如果已有“去蓝杯”等学习词，先登记需要保留的词；厂家说明新一轮学习前需清除旧学习词，因此需要把要保留的词一起重新学习，并重新核对全部 ID。详见[厂家学习与删除说明](https://wiki.dfrobot.com.cn/SKU_SEN0539_Gravity_Voice_Recognition_I2C_UART)。
3. 重新唤醒，分别说“左转”“右转”，记录实际 `[VOICE] ID=...`。两个 ID 应在 **5–21** 内且互不相同，也不能与“去蓝杯”冲突。学习顺序不作为最终 ID 的依据。
4. 把实测值填入 `voice_remote/wifi_local.h` 的 `VOICE_LEFT_ID`、`VOICE_RIGHT_ID`，按下文重新编译并烧录**手持板**。未启用的词保持 `0`。小车已运行带语音邮箱的 v12 固件时，这一步不需要重烧小车。
5. 电脑加入小车热点，关闭另一个取任务进程及桌面驾驶台。先在仓库根目录启动预演。下面的变量必须填实测值：

   ```powershell
   $leftId = [int](Read-Host '左转实测 ID')
   $rightId = [int](Read-Host '右转实测 ID')
   python tools/voice_gateway.py --poll-car --left-id $leftId --right-id $rightId
   ```

   启动日志会列出两个 ID、轮值和时长。说左转应看到 `turn left`、`wheels=(-15,+15)`，右转为 `turn right`、`wheels=(+15,-15)`，末尾是 `motion state: previewed`。此时不会发电机控制指令。
6. 退出预演进程，先架空车轮，再启动实车短转测试：

   ```powershell
   python tools/voice_gateway.py --poll-car --left-id $leftId --right-id $rightId --voice-turn-level 15 --voice-turn-seconds 0.3 --live
   ```

   每次口令只执行一次短转，约每 100 ms 续发，结束后发送 `stop`；运动中说“停车”会提前中止。确认架空方向后再落地测试。轮值 15 不保证底盘一定起转，若起转不足再逐步调整。使用 USB 控车时在同一命令追加 `--car-serial-port 实际COM口`；语音 ID 仍通过小车热点邮箱传入。

| 后端参数 | 含义 |
| --- | --- |
| `--left-id`、`--right-id` | 与手持端相同的实测学习 ID；省略即不启用该方向 |
| `--voice-turn-level` | 左右转独立轮值，1–30，默认 15；不改变前后行驶或导航档位 |
| `--voice-turn-seconds` | 单次短转时长，默认 0.3 秒；实际角度需另行测量 |

原有 `--blue-cup-id` 和路线参数可以保留，三个自学习 ID 须互不相同。手动转向后，实车导航位置会标为未确认，需摆回起点并重置后再执行场景导航。

离线回归测试不连接小车：`python -m unittest discover -s verification -p "voice*.py" -v`。

## 在 Ubuntu 中编译

使用编译车端 v12 时用的完整 BearPi-HM Nano SDK。下面假设已进入 `BearPi-Car` 仓库根目录。把 `sdk` 改成 Ubuntu 中实际含有 `build.py` 的 SDK 根目录。命令使用 SDK 默认的 `lite_component("app")`，在子 shell 内临时选择语音示例，退出时恢复原有的 `sample/BUILD.gn`。

```bash
(
  set -e
  sdk="$HOME/project/bearpi-hm_nano"
  sample="$sdk/applications/BearPi/BearPi-HM_Nano/sample"
  artifact=Hi3861_wifiiot_app_allinone.bin
  export PATH="$HOME/gcc_riscv32/bin:$HOME/gn:$HOME/ninja:$PATH"

  test -f "$sdk/build.py"
  test -f "$sample/BUILD.gn"
  test -f voice_remote/wifi_local.h
  mkdir -p "$sample/my_tasks/voice_remote"
  cp voice_remote/*.c voice_remote/*.h voice_remote/BUILD.gn "$sample/my_tasks/voice_remote/"
  backup=$(mktemp "$sample/BUILD.gn.voice.XXXXXX")
  cp -p "$sample/BUILD.gn" "$backup"
  trap 'mv -f -- "$backup" "$sample/BUILD.gn"' EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  cat > "$sample/BUILD.gn" <<'GN'
import("//build/lite/config/component/lite_component.gni")

lite_component("app") {
  features = [ "my_tasks/voice_remote:voice_id_reader" ]
}
GN

  cd "$sdk"
  python3 build.py BearPi-HM_Nano
  test -s "out/BearPi-HM_Nano/$artifact"
  mkdir -p out/voice_remote/voice-events
  cp "out/BearPi-HM_Nano/$artifact" "out/voice_remote/voice-events/$artifact"
  printf '\nVoice firmware: %s/out/voice_remote/voice-events/%s\n' "$sdk" "$artifact"
)
```

编译成功后，从 SDK 的 `out/voice_remote/voice-events/` 取固件烧录。同一个 SDK 的 `sample/BUILD.gn` 是共享的，请等当前构建结束再启动其他任务。

## 烧录和联调

1. 按[车端编译说明](../README.md#从源码编译)生成小车固件。两块板的 `Hi3861_wifiiot_app_allinone.bin` 同名，复制到 Windows 时保留各自的目录或分别重命名为 `car-mailbox.bin` 和 `handset.bin`。
2. 先断开电机电池，再把车端固件烧进小车板，把手持端固件烧进第二块板。每次先核对 COM 口、关闭占用该口的串口工具。在 HiBurn 选择 **Auto burn → Connect** 后短按对应板的 **RESET**，下载波特率可沿用 921600。等写入结束后断开 HiBurn，以 **115200、8N1** 查看日志并复位对应板。车端应出现 `[CAR] VOICE MAILBOX READY`。
3. 电脑加入 `BearPi-Car`。在仓库根目录用 Python 3.7 或更新版本运行 `python tools/voice_gateway.py --poll-car`。这是预演模式。手持板应打印 `[REMOTE] Connected to BearPi-Car; DHCP ready` 和 `http://192.168.4.1:80/voice/command`。轮询若一直返回 `404`，核对小车板是否烧进了带任务接口的固件。
4. 短按 F1，等 ASR 灯亮或提示播完，说已登记的前进和停车口令。手持板应打印例如 `[VOICE] ID=22` 和 `[REMOTE] ID=22 reported HTTP=204`，电脑应打印 `[car poll] ID=22: accepted (202)` 以及前进预演。停车应看到 `ID=24`。待串口出现 `ID=0` 后，可以再说同一条口令，确认电脑收到新事件。
5. 在模块上训练“去蓝杯”，说一次口令并查看 `[VOICE] ID=<数字>`。把实测值写进手持端 `VOICE_BLUE_CUP_ID`，重新编译、烧录手持板。电脑运行 `python tools/voice_gateway.py --poll-car --plan 路线文件.json --blue-cup-id 实测数字`，看到同一个 ID 和转向、前进预演。
6. 确认预演后，先架空车轮，再用 `python tools/voice_gateway.py --poll-car --live` 联调基本前进、后退和停车。蓝杯路线实跑时，另加 `--plan`、`--blue-cup-id` 和对应路线动作需要的实测 `--forward-cm-per-sec`、`--turn-deg-per-sec`。用现有[标定脚本](../tools/run_car_route.py)测量，保持标定和运行时的 `--wheel-level` 一致。

手持端扫描后使用匹配热点的 BSSID 连接。扫描日志仍显示频率，但连接配置的 `freq` 保持 `0`，使用普通异步连接，并沿用连接状态等待与 DHCP 超时机制。启动连接时应看到 `[REMOTE] Joining BearPi-Car (standard connect)`。

此版 SDK 将非零 `freq` 转为阻塞式快速连接；现场曾出现 `CONNECTED` 后约 5 秒返回 `code=-9`，随后应用主动断开并反复重连。`-9` 在此 SDK 中表示未知错误，不能直接判断为密码错误。普通连接用于绕开这条异常路径，烧录后以出现 `Connected to BearPi-Car; DHCP ready` 及后续 HTTP 成功作为实机验证依据。

`not found` 表示此次扫描未找到配置的热点。出现 `found` 后仍超时，可查看信号强度和 `disconnect reason`。原因码为 0 表示这轮没有收到非零原因码。
