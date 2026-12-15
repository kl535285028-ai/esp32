# PET CUP ESP32-B — 上电初始化与传感器诊断

固件：`pet_cup_b.ino`　模拟测试：`sim/sim_test.cpp`（结果见 `sim/results.txt`）

## 状态机

```
            ┌─────────────────────────────────────────────┐
 上电 ─────▶│ POWER_ON_INITIALIZATION                     │
            │  阶段1 SAMPLING   每 10 ms 采样，每路需连续 │
            │                   30 次一致；不动作          │
            └───────┬──────────────────────┬──────────────┘
          全部稳定(≥0.5s)             3 s 仍不稳定 / HIGH+HIGH
                    │                      │
                    ▼                      ▼
            阶段2 HOMING             FAULT（具体 GPIO）
         仅释放继电器(回 HOME 方向)     ▲        │
         MOVE_TIMEOUT 10 s 监控        │        │ 操作员“故障复位”
                    │ 稳定 HOME         │        │ (条件已消除才受理；
                    ▼                  │        │  清除验证记录，重新归位)
            阶段3 AWAITING → TRIAL_RUN │        └──▶ 回到 阶段2
         已归位；HOME 稳定后倒计时 3 s， │
         自动试运行（K1-K3 按原顺序一轮， │ 超时 / 传感器丢失 / 冲突
         再 K4 伸出回位），证明 HOME/EXT │
         均可变化。仅试一次，失败即故障  │
                    ▼                  │
            阶段4 CONFIRMED ───────────┘
         POSITION_CONFIRMED（全部 K1–K3）
                    │
                    ▼
                  READY ──START──▶ STEP1 ─▶ STEP2 ─▶ STEP3 ─▶ READY
```

四个独立概念：

| 概念 | 判据 |
|---|---|
| INPUT_DETECTED | 原始电平 = 有效电平（HIGH） |
| INPUT_STABLE | 连续 30 次采样（10 ms）电平一致 |
| SENSOR_FUNCTION_VERIFIED | 上电后同一输入既观察到稳定 ACTIVE，也观察到稳定 INACTIVE |
| POSITION_CONFIRMED | 运动状态 AT_HOME + HOME 稳定有效 + EXT 稳定无效 + 两个传感器均已功能验证 |

HOME/EXT 组合：HIGH+LOW=HOME；LOW+HIGH=EXT；LOW+LOW=未知（自动安全归位）；HIGH+HIGH=`SENSOR_COMBO_BOTH_ACTIVE` 故障。
旧的 `HOME_AND_EXT_ACTIVE_AT_BOOT` 已删除。

## GPIO 对照（未改动）

| 功能 | K1 | K2 | K3 | K4 | 电平 / 上拉 |
|---|---|---|---|---|---|
| 继电器 | 16 | 17 | 18 | 19 | 低电平吸合，ON=伸出 |
| HOME | 32 | 34 | 36 | 22 | HIGH=ACTIVE；K1/K4 内部上拉，K2/K3 无上拉 |
| EXT | 33 | 35 | 39 | 23 | 同上 |

START=GPIO21（低有效，上拉）；UV PWM=GPIO27（1 kHz，8 bit）。
上拉配置（已确认）：GPIO32/33/22/23 使用内部上拉（INPUT_PULLUP）；GPIO34/35/36/39 为仅输入、无内部上拉，使用外接电阻。
注意：输入为高有效，若外接电阻是上拉，则传感器断线/未接会读成 ACTIVE（K1/K4 内部上拉同理），可能造成 HIGH+HIGH。该推测**未在硬件上验证**，程序不会掩盖该现象，会直接报具体 GPIO。

## 互锁与安全
- 开机默认试运行（`AUTO_VERIFY_ON_BOOT`，默认 true）：因为待机时 HOME 恒为 HIGH、EXT 恒为 LOW，上电采样无法证明传感器能变化，所以必须动一次。HOME 稳定后倒计时 `AUTO_VERIFY_DELAY_MS`=3 s（页面显示倒计时），无人工确认；可用“中止回 HOME”打断，打断后不会自动重试，可在页面手动验证。故障复位后会重新自动试运行。试运行不计产量，记录 `TEST_OK`。
- 上电阶段不伸出任何气缸；归位只释放继电器。
- 未 POSITION_CONFIRMED 禁止自动生产与 K1–K3 手动。故障不会自动清除。
- 终止命令优先处理；Wi-Fi/HTTP 不参与控制逻辑，loop 不阻塞。
- 通信中断（5 s 无请求）：UV 关、网页发起的循环中止回 HOME、手动伸出的气缸回 HOME；物理 START 发起的循环不受影响。
- 固件中**没有**急停输入和步进电机；急停仍依赖硬件回路（页面显示 HARDWARE_INTERLOCK）。若需软件急停需增加输入引脚。

## 测试报告（主机模拟，48/48 通过；**不是硬件测试**）
模拟：气缸/传感器行程模型 + Arduino/WebServer 桩，编译 `g++ -std=c++17 -I stub sim_test.cpp`。

| 场景 | 结果 |
|---|---|
| T1 正常上电 | 采样 → 归位 → 倒计时；未验证不进入 READY，/auto/start、手动均 409；继电器从未吸合 |
| T2 开机自动试运行 + 生产 | 倒计时内无动作；自动试运行后 READY（K1–K4 均确认）；不计产量；记录 TEST_OK；生产一轮正常 |
| T2b 试运行中止 | 回 POWER_ON_INIT，不自动重试，仍可手动验证 |
| T3 K2 HIGH+HIGH | 报 `SENSOR_COMBO_BOTH_ACTIVE`，含 GPIO34/35；不自动清除；冲突存在时复位 409；消除后复位需重新验证 |
| T4 LOW+LOW | 仅靠释放继电器归位 |
| T5 卡住 | `HOME_TIMEOUT`，含 GPIO32 |
| T6 输入抖动 | `INPUT_UNSTABLE`，含 GPIO32 |
| T7 EXT 传感器损坏 | 自动试运行报 `EXTEND_TIMEOUT`，GPIO33，继电器释放 |
| T8 通信中断 | 网页循环中止回 HOME |
| T9 K4 | 验证伸出、停留、回 HOME、确认 |

**未验证（需硬件）**：真实传感器极性与悬空读数、气缸行程时间/超时取值、继电器与气阀实际动作、ESP32 编译（无工具链，仅主机编译）、手机浏览器渲染与触摸、Wi-Fi 实际断线表现、网页刷新对时序的影响（主循环无阻塞，但未实测抖动）。
**开机后气缸会自动伸出试运行，请确保每次上电时行程区域无人、无物。**
