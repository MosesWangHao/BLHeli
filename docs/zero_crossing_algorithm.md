# BLHeli 无感无刷电机过零检测算法分析

> 源码：`SiLabs/BLHeli.asm`（Rev 13.2）
> 目标 MCU：Silicon Labs C8051F330/310/390

---

## 1. 背景：无感 BLDC 控制原理

无感无刷电机（Sensorless BLDC）没有霍尔传感器，控制器必须通过检测**反电动势（Back-EMF，BEMF）的过零点**来判断转子位置，从而决定何时切换下一相（换相）。

一个电气周期分为 **6 个换相步骤**（每步 60°）。在每一步中，有一相悬空（不通电），该相的 BEMF 电压会从高变低或从低变高，穿越中间电压的瞬间即为**过零点**（Zero Crossing，ZC）。

```
电气角度:  0°   60°   120°  180°  240°  300°  360°
换相步骤:  1     2     3     4     5     6     (回到1)
          ↑换相  ↑换相  ↑换相  ↑换相  ↑换相  ↑换相
                ZC↑   ZC↓   ZC↑   ZC↓   ZC↑   ZC↓
              (过零发生在换相后30°)
```

---

## 2. 时序总览

BLHeli 将每一个换相周期（60°）划分为 **4 个时间段**（源码注释，`BLHeli.asm:242-246`）：

```
零点                                              下一零点
  │←──── Wt_Comm ────→│←── Wt_Advance ──→│← Wt_Zc_Scan →│←── 扫描窗口 ──→│
  │      (15°)        │     (15°)        │    (7.5°)     │    (22.5°)     │
  │                   │                  │               │                │
  ZC发生             换相执行          到达标称         开始扫描        下一ZC
  (t=0)             (t+15°)          换相中点          下一ZC
```

| 时间段 | 变量 | 电气角度 | 作用 |
|--------|------|----------|------|
| `Wt_Comm` | `Wt_Comm_L/H` | 15° | 从 ZC 等待到执行换相 |
| `Wt_Advance` | `Wt_Advance_L/H` | 15° | 等待到标称换相中点，用于采集下一周期时长 |
| `Wt_Zc_Scan` | `Wt_Zc_Scan_L/H` | 7.5° | 换相后的 BEMF 稳定等待（消隐期） |
| 扫描窗口 | `Wt_Zc_Timeout_L/H` | ~22.5° | 比较器轮询，等待下一个 ZC |

---

## 3. 六步换相循环

主运行循环（`BLHeli.asm:6691-6773`）按 6 步轮转，每步调用相同的函数序列：

```
run1 (B上桥 + C下桥 PWM，检测A相 BEMF 上升沿):
  ┌─ wait_for_comp_out_high   ← 等待比较器高电平（ZC发生）
  ├─ evaluate_comparator_integrity ← 检查ZC合法性
  ├─ setup_comm_wait          ← 启动 Wt_Comm 定时器
  ├─ wait_for_comm            ← 等待15°后执行换相
  ├─ comm1comm2               ← 切换FET（换相）
  ├─ calc_next_comm_timing    ← 记录并更新换相周期
  ├─ wait_advance_timing      ← 等待 Wt_Advance
  ├─ calc_new_wait_times      ← 重新计算三个时间窗口
  └─ wait_before_zc_scan      ← 等待 Wt_Zc_Scan，完成消隐

run2 (A上桥 + C下桥，检测B相 下降沿): wait_for_comp_out_low → ...
run3 (A上桥 + B下桥，检测C相 上升沿): wait_for_comp_out_high → ...
run4 (C上桥 + B下桥，检测A相 下降沿): wait_for_comp_out_low → ...
run5 (C上桥 + A下桥，检测B相 上升沿): wait_for_comp_out_high → ...
run6 (B上桥 + A下桥，检测C相 下降沿): wait_for_comp_out_low → ...
```

---

## 4. 核心模块详解

### 4.1 比较器扫描：`wait_for_comp_out_high/low`（`BLHeli.asm:5067-5221`）

这是过零检测的**核心函数**。它不是简单地读一次比较器，而是通过多层过滤机制来确认过零。

#### 4.1.1 入口参数设置

```asm
wait_for_comp_out_low:          ; 等待 BEMF 下降过零
    setb  Flags0.DEMAG_DETECTED ; 默认置去磁标志（保守策略）
    mov   Bit_Access, #00h      ; 目标比较器输出：低电平

wait_for_comp_out_high:         ; 等待 BEMF 上升过零
    setb  Flags0.DEMAG_DETECTED
    mov   Bit_Access, #40h      ; 目标比较器输出：高电平（CPT0CN bit6）
```

#### 4.1.2 自适应采样次数（速度相关）

低速时噪声影响大，需要更多连续采样才能确认过零（`BLHeli.asm:5096-5122`）：

```
Comm_Period4x_H 值  │ Temp1（需连续确认次数）│ Temp3（每次快速读次数）
──────────────────────┼────────────────────────┼───────────────────────
< 0x05（高速）        │         1              │        2
0x05 ~ 0x09（中速）  │         2              │        2
0x0A ~ 0x0E（中低速）│         3              │        2
≥ 0x0F（低速）        │         3              │        3
启动阶段              │        30              │        1
```

#### 4.1.3 PWM 噪声消隐（`BLHeli.asm:5134-5172`）

每次读比较器前，必须等待距 PWM 开关事件足够远，避免开关噪声干扰：

```asm
; 根据转速计算最小距离阈值（Temp2）
mov  A, Comm_Period4x_H
mov  Temp4, A
subb A, #0Fh
jc   ($+4)
mov  Temp4, #0Fh        ; 高速时限制上限

mov  A, Temp4
inc  A
jnb  Flags2.PGM_PWM_HIGH_FREQ, ($+4)
rl   A                  ; 高频PWM → 阈值×2

jb   Flags0.PWM_ON, ($+4)
rl   A                  ; PWM关断期间 → 再×2（噪声更大）

; 读 Timer1 低字节，判断距上次PWM事件的距离
mov  A, TL1
subb A, Temp2
jc   comp_wait_on_comp_able  ; 距离不够 → 继续等待
```

#### 4.1.4 多次连续读取确认（`BLHeli.asm:5174-5218`）

```
read_comp_loop:
    读比较器输出（CPT0CN）
    屏蔽 bit6
    与 Bit_Access 比较
    ├─ 不符 → comp_read_wrong（去磁处理或重新开始）
    └─ 符合 → 计数器 Temp4--，未到零继续读
               全部读取通过 → comp_read_ok

comp_read_ok:
    检查 DEMAG_DETECTED 标志
    ├─ 去磁状态 → 拒绝此次ZC，重新扫描
    └─ 正常     → Temp1-- 确认计数器
                  ├─ 未到零 → 继续扫描循环
                  └─ 到零  → ret（ZC 确认！）
```

#### 4.1.5 超时扩展机制

第一次比较器读取不符时（`BLHeli.asm:5184-5212`）：
- 若 `DEMAG_DETECTED` 已清零（第二次不符）→ 直接重置扫描
- 若 `DEMAG_DETECTED` 仍置位（首次不符）→ 判断为去磁，将 Timer3 超时扩展到 `Comm_Period4x`（约60°），给电机去磁更多时间

---

### 4.2 换相周期估计：`calc_next_comm_timing`（`BLHeli.asm:4696-4795`）

每次换相后调用，用于精确测量本次换相周期，并更新滑动平均值。

#### 4.2.1 时间戳差分

```asm
mov  TMR2CN, #20h       ; 暂停 Timer2
mov  Temp1, TMR2L       ; 读取当前时间戳（低字节）
mov  Temp2, TMR2H       ; 读取当前时间戳（高字节）
mov  TMR2CN, #24h       ; 恢复 Timer2

; 计算本次换相耗时 = 当前时间 - 上次换相时间
subb A, Temp3           ; Temp1 -= Prev_Comm_L
subb A, Temp4           ; Temp2 -= Prev_Comm_H
; 保存当前时间戳为 Prev_Comm
```

#### 4.2.2 自适应指数移动平均（EMA）

`Comm_Period4x` 保存**最近4次换相的总时长**，通过低通滤波更新（`BLHeli.asm:4726-4787`）：

```
速度判断（Comm_Period4x_H 值）：

  高速（< 0x04）:  Temp7=4, Temp8=2  → 旧值÷16，新值÷4，权重 ≈ 新:旧 = 1:3
  中速（< 0x08）:  Temp7=3, Temp8=1  → 旧值÷8，新值÷2，权重 ≈ 新:旧 = 1:3
  低速（≥ 0x08）:  Temp7=2, Temp8=0  → 旧值÷4，新值÷1，权重 ≈ 新:旧 = 1:3

更新公式（以高速为例）：
  new_period4x = (old_period4x - old_period4x/16) + current_comm_time/4
               ≈ old_period4x × (15/16) + current_comm_time × (1/4)
```

这保证了 **低速时收敛更快**（避免电机失步），**高速时滤波更平滑**（避免噪声引起换相抖动）。

---

### 4.3 时间窗口计算：`calc_new_wait_times`（`BLHeli.asm:4828-4995`）

根据 `Comm_Period4x` 和换相提前角设置，重新计算三个时间窗口。

#### 4.3.1 基础值计算

```asm
; 将 Comm_Period4x 除以16，得到约 15° 对应的 Timer 计数值
mov  Temp2, Comm_Period4x_H
mov  Temp1, Comm_Period4x_L
mov  Temp3, #4
divide_wait_times:
    rrc  Temp2          ; 右移（÷2）
    rrc  Temp1
    djnz Temp3          ; 循环4次，共÷16

; 此时 Temp1/2 = Comm_Period4x / 16 ≈ 15° 对应计数值
```

#### 4.3.2 去磁补偿（超前角自动调整）

```asm
mov  A, Demag_Detected_Metric
subb A, #130 → 若超过130，Temp8（提前角）+1  ; 轻度去磁
subb A, #160 → 若超过160，Temp8（提前角）再+1 ; 重度去磁
; 最大限制到 5（最大提前角）
```

#### 4.3.3 提前角级别对应的时间窗口

| `Pgm_Comm_Timing`（提前角） | Wt_Comm | Wt_Advance | Wt_Zc_Scan |
|---|---|---|---|
| 1（最滞后）| `T×1` | `T/2` | `T/2` |
| 2 | `T×1 + T/2` | `T/2` | `T/2` |
| 3（标称，默认）| `T×1` | `T×1` | `T/2` |
| 4 | `T/2` | `T×1` | `T/2` |
| 5（最提前）| `T_min` | `T×2 - T_min` | `T/2` |

其中 `T = Comm_Period4x / 16`（约 15°）

---

### 4.4 定时器架构

```
Timer2（自由运行，500ns/tick）
  └─ 用于换相周期测量（时间戳差分）
     每次换相时读取 TMR2L/H，计算Δt

Timer3（倒计时，500ns/tick）
  └─ 用于各时间窗口的精确定时
     采用两补数装载法（负数装载，溢出触发中断）:
       TMR3L = -Wt_Value_L
       TMR3H = -Wt_Value_H
     溢出 → T3 中断 → 自动装载 Next_Wt 值进入下一阶段

Timer1（自由运行）
  └─ 用于PWM消隐距离判断（TL1 读取）

T3 中断链（BLHeli.asm:2823-2852）:
  每次T3溢出时，自动加载 Next_Wt_L/H 进入下一等待:
    Wt_Comm → 溢出 → 装载 Wt_Advance
    Wt_Advance → 溢出 → 装载 Wt_Zc_Timeout
    Wt_Zc_Timeout → 溢出 → 置 T3_PENDING=0（超时标志）
```

---

### 4.5 去磁检测与保护：`wait_for_comm`（`BLHeli.asm:5302-5348`）

去磁（Demagnetization）是高速或大电流时，电感中储存的能量在换相后仍继续流动，导致比较器读取错误。

#### 4.5.1 滑动平均指标

```asm
; Demag_Detected_Metric 是一个 [120, 256] 范围的 EMA 指标
; 每次换相时更新：
;   若检测到去磁（DEMAG_DETECTED=1）：新值 = 256
;   若未检测到去磁：新值 = 0

Demag_Detected_Metric = (Demag_Detected_Metric × 7 + new_value) / 8
; 限制最小值为 120（不会归零，避免过度调整）
```

#### 4.5.2 过载保护

```asm
mov  A, Demag_Detected_Metric
subb A, Demag_Pwr_Off_Thresh   ; 若指标超过阈值
jc   wait_for_comm_wait
setb Flags0.DEMAG_CUT_POWER    ; 强制切断所有下桥FET
All_nFETs_off                  ; 瞬时断电，保护电机和ESC
```

---

### 4.6 比较器完整性检查：`evaluate_comparator_integrity`（`BLHeli.asm:5233-5251`）

```asm
; 若超时且非去磁、非刹车状态 → 退出运行模式，回到等待油门
eval_comp_check_timeout:
    jb   Flags0.T3_PENDING, eval_comp_exit  ; 未超时 → 正常
    jb   Flags0.DEMAG_DETECTED, eval_comp_exit ; 去磁 → 正常
    dec  SP                                  ; 弹出返回地址
    dec  SP
    ljmp run_to_wait_for_power_on            ; 丢失同步 → 安全停机
```

---

## 5. 完整算法流程图

```
                    ┌─────────────────────────────────┐
                    │          换相执行完毕             │
                    │     comm1comm2 / ... / comm6comm1│
                    └───────────────┬─────────────────┘
                                    │
                    ┌───────────────▼─────────────────┐
                    │    calc_next_comm_timing         │
                    │  · 读 Timer2 时间戳              │
                    │  · 计算本次换相周期 Δt           │
                    │  · 更新 Comm_Period4x（EMA）     │
                    └───────────────┬─────────────────┘
                                    │
                    ┌───────────────▼─────────────────┐
                    │    wait_advance_timing           │
                    │  · 等待 Wt_Advance（15°）       │
                    │  · T3 到期后装载 Wt_Zc_Timeout  │
                    └───────────────┬─────────────────┘
                                    │
                    ┌───────────────▼─────────────────┐
                    │    calc_new_wait_times           │
                    │  · 基于 Comm_Period4x 计算三窗口 │
                    │  · 根据去磁指标调整提前角        │
                    └───────────────┬─────────────────┘
                                    │
                    ┌───────────────▼─────────────────┐
                    │    wait_before_zc_scan           │
                    │  · 等待 Wt_Zc_Scan（7.5°）     │
                    │  · BEMF 稳定消隐期              │
                    └───────────────┬─────────────────┘
                                    │
                    ┌───────────────▼─────────────────┐
             ┌──── │  wait_for_comp_out_high/low      │
             │     │  （比较器扫描循环）               │
             │     └───────────────┬─────────────────┘
             │                     │
             │         ┌───────────▼──────────┐
             │         │  Timer1距离检查       │ 失败
             │         │  （PWM消隐）          ├──────────────┐
             │         └───────────┬──────────┘              │
             │                     │ 通过                     │
             │         ┌───────────▼──────────┐              │
             │         │  连续多次读比较器      │             │
             │         │  (Temp3 次快速读)     │             │
             │         └───────────┬──────────┘              │
             │                     │                          │
             │              ┌──────┴──────┐                  │
             │           匹配?           不匹配               │
             │              │              │                  │
             │    ┌─────────▼──────┐  ┌───▼────────────┐    │
             │    │  确认计数Temp1-- │  │ 去磁处理？     │    │
             │    └─────────┬──────┘  │ · 首次：扩展超时│    │
             │              │          │ · 再次：重置    │    │
             │        ┌─────┴──┐      └───────┬────────┘    │
             │      未归零    归零              │重新开始      │
             │        │        │               └─────────────┘
             │        │    ┌───▼────────┐
             └────────┘    │  ZC 确认！ │
                           │  evaluate_comparator_integrity
                           └───────────┬────────────┘
                                       │
                    ┌──────────────────▼──────────────────┐
                    │    setup_comm_wait                   │
                    │  · T3 装载 Wt_Comm（15°）           │
                    │  · Next_Wt = Wt_Advance             │
                    └──────────────────┬──────────────────┘
                                       │
                    ┌──────────────────▼──────────────────┐
                    │    wait_for_comm                     │
                    │  · 等待 T3 到期                      │
                    │  · 更新 Demag_Detected_Metric        │
                    │  · 如过载则临时切断下桥FET           │
                    └──────────────────┬──────────────────┘
                                       │
                    ┌──────────────────▼──────────────────┐
                    │    comm_X_commY（换相执行）          │
                    │  · 关断所有上桥FET                  │
                    │  · 等待 NFETON_DELAY（死区时间）    │
                    │  · 切换到新的相序                   │
                    └──────────────────┬──────────────────┘
                                       │
                                  （下一步run）
```

---

## 6. 关键变量汇总

| 变量 | 含义 | 更新时机 |
|------|------|----------|
| `Comm_Period4x_L/H` | 最近4次换相周期总时长（EMA滤波后） | 每次换相后 |
| `Prev_Comm_L/H` | 上次换相的 Timer2 时间戳 | 每次换相后 |
| `Wt_Comm_L/H` | ZC 到换相的等待时长（~15°） | `calc_new_wait_times` |
| `Wt_Advance_L/H` | 换相后到标称换相中点（~15°） | `calc_new_wait_times` |
| `Wt_Zc_Scan_L/H` | 换相后 BEMF 消隐等待（~7.5°） | `calc_new_wait_times` |
| `Wt_Zc_Timeout_L/H` | ZC 扫描超时时长（~15°） | `calc_new_wait_times` |
| `Next_Wt_L/H` | T3 中断中自动装载的下一段时长 | 各 wait 函数 |
| `Demag_Detected_Metric` | 去磁程度指标（EMA，范围120~256） | `wait_for_comm` |
| `Comparator_Read_Cnt` | 当前周期已读比较器次数 | `wait_for_comp_out` |
| `Bit_Access` | 期望的比较器输出值（0x00/0x40） | run1~run6 入口 |

---

## 7. 设计亮点总结

1. **纯估计，无传感器**：完全依赖 BEMF 比较器，无需霍尔传感器，降低成本和复杂度。

2. **三级噪声抑制**：
   - 换相后固定消隐（`Wt_Zc_Scan`）
   - PWM 开关时刻动态消隐（Timer1 距离检测）
   - 多次连续读取表决（`Temp1` × `Temp3` 次）

3. **自适应周期估计**：EMA 时间常数随转速自动调整，高速快响应，低速强滤波。

4. **去磁自愈**：检测到去磁时自动扩展超时窗口，超过阈值时临时断电，避免失步。

5. **可编程超前角**：`Pgm_Comm_Timing`（1~5级）可在运行时动态调整，通过重新分配三个时间窗口实现，无需修改底层逻辑。

6. **定时器中断链**：T3 中断自动串联各时间段（Wt_Comm → Wt_Advance → Wt_Zc_Timeout），主循环只需等待标志位，CPU 利用率高。
