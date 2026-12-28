------------------------ MODULE visual_handover_safety ------------------------
(*
 * S5~S7 视觉交接门控、测距滑窗一致性、短时微桥接与速度模式高度包线的轻量 TLA+ 契约模型。
 *
 * 对应 C++ 实现：
 *   - src/state_machine/visual_handover_coordinator.cpp
 *   - src/control/tracking_control_law.cpp
 *   - src/control/flight_controller.cpp
 *
 * 用途：
 *   1. LegacyMode = TRUE  时复现旧逻辑反例（单帧假近距解锁 S6/S7 → 失距后仍输出 Up 爬升）；
 *   2. LegacyMode = FALSE 时穷举全部可达状态空间，证明 5 条核心安全不变量恒成立：
 *      - NoClimbWithoutTrustedRange
 *      - EnterS6RequiresTrustedWindow
 *      - EnterS7RequiresTrustedWindow
 *      - AltitudeNeverExceedsCeiling
 *      - NonS7NoVisualClimb
 *)
EXTENDS Integers, FiniteSets

CONSTANTS
    LegacyMode,      \* TRUE=旧逻辑(应产出反例), FALSE=修复后逻辑(应全部通过)
    MinLockFrames,   \* S5->S6 连续锁定帧门限（抽象为 2）
    MinValidRange,   \* 测距滑窗最少一致有效帧（抽象为 2）
    MaxBridgeTicks,  \* S7 微桥接最大拍数（抽象为 1；LegacyMode 忽略）
    MaxAltCeiling    \* 速度模式高度上限（抽象为 4）

VARIABLES
    state,            \* "S5" | "S6" | "S7"
    trackId,          \* 0(无) | 1 | 2
    lockStreak,       \* 当前轨道连续锁定计数 0..MinLockFrames
    rangeConsistent,  \* 滑窗内新鲜一致有效测距计数 0..MinValidRange
    latestRangeOk,    \* 当前最新一帧测距是否有效且新鲜（BOOLEAN）
    lastValidCached,  \* 旧实现 last_valid_distance_ 是否非空（仅 LegacyMode 影响门禁）
    bridgeTicks,      \* S7 连续使用微桥接拍数 0..(MaxBridgeTicks + 1)
    vzCmd,            \* "Up" | "Hold" | "Down"
    alt,              \* 离散高度 0..(MaxAltCeiling + 2)
    enterS6Legal,     \* 最近一次 S5->S6 转移是否满足严格门禁（动作不变量见证）
    enterS7Legal      \* 最近一次 S6->S7 转移是否满足严格门禁（动作不变量见证）

vars == <<state, trackId, lockStreak, rangeConsistent, latestRangeOk,
          lastValidCached, bridgeTicks, vzCmd, alt, enterS6Legal, enterS7Legal>>

Min(a, b) == IF a < b THEN a ELSE b

\* 飞控底层速度模式高度包线（修复后逻辑）
ApplyAltGuard(rawVz, curAlt) ==
    IF LegacyMode THEN
        rawVz
    ELSE
        IF (rawVz = "Up") /\ (curAlt >= MaxAltCeiling) THEN "Hold"
        ELSE rawVz

Init ==
    /\ state = "S5"
    /\ trackId = 0
    /\ lockStreak = 0
    /\ rangeConsistent = 0
    /\ latestRangeOk = FALSE
    /\ lastValidCached = FALSE
    /\ bridgeTicks = 0
    /\ vzCmd = "Hold"
    /\ alt = 1
    /\ enterS6Legal = TRUE
    /\ enterS7Legal = TRUE

\* 动作 1：目标在画面上方锁定，伴随一帧一致有效测距
ObserveLockedValidRange(tid) ==
    LET switched     == (trackId /= 0) /\ (tid /= trackId)
        newLock      == IF switched THEN 1 ELSE Min(lockStreak + 1, MinLockFrames)
        newCons      == IF switched THEN 1 ELSE Min(rangeConsistent + 1, MinValidRange)
        strictEntry  == (newLock >= MinLockFrames) /\ (newCons >= MinValidRange)
        canEnter     == IF LegacyMode THEN (newLock >= MinLockFrames) ELSE strictEntry
        nextSt       == IF state = "S5" /\ canEnter THEN "S6"
                        ELSE IF state = "S6" /\ canEnter THEN "S7"
                        ELSE state
        s6Legal      == IF state = "S5" /\ nextSt = "S6" THEN strictEntry ELSE enterS6Legal
        s7Legal      == IF state = "S6" /\ nextSt = "S7" THEN strictEntry ELSE enterS7Legal
        rawVz        == IF nextSt = "S7" THEN
                            IF LegacyMode \/ (newCons >= MinValidRange) THEN "Up" ELSE "Hold"
                        ELSE "Hold"
        outVz        == ApplyAltGuard(rawVz, alt)
    IN
    /\ trackId' = tid
    /\ lockStreak' = newLock
    /\ rangeConsistent' = newCons
    /\ latestRangeOk' = TRUE
    /\ lastValidCached' = TRUE
    /\ bridgeTicks' = 0
    /\ state' = nextSt
    /\ vzCmd' = outVz
    /\ alt' = IF outVz = "Up" /\ alt < MaxAltCeiling + 2 THEN alt + 1 ELSE alt
    /\ enterS6Legal' = s6Legal
    /\ enterS7Legal' = s7Legal

\* 动作 2：目标仍在画面上方锁定，但双目测距无效（丢测距/天空弱纹理）
ObserveLockedInvalidRange(tid) ==
    LET switched     == (trackId /= 0) /\ (tid /= trackId)
        newLock      == IF switched THEN 1 ELSE Min(lockStreak + 1, MinLockFrames)
        newCons      == IF switched THEN 0 ELSE IF rangeConsistent > 0 THEN rangeConsistent - 1 ELSE 0
        newBridge    == IF switched THEN MaxBridgeTicks + 1
                        ELSE Min(bridgeTicks + 1, MaxBridgeTicks + 1)
        canEnter     == IF LegacyMode THEN (newLock >= MinLockFrames) /\ lastValidCached ELSE FALSE
        nextSt       == IF state = "S5" /\ canEnter THEN "S6"
                        ELSE IF state = "S6" /\ canEnter THEN "S7"
                        ELSE state
        s6Legal      == IF state = "S5" /\ nextSt = "S6" THEN FALSE ELSE enterS6Legal
        s7Legal      == IF state = "S6" /\ nextSt = "S7" THEN FALSE ELSE enterS7Legal
        trustedS7    == IF LegacyMode THEN TRUE
                        ELSE (newCons >= MinValidRange) /\ (newBridge <= MaxBridgeTicks)
        rawVz        == IF nextSt = "S7" /\ trustedS7 THEN "Up" ELSE "Hold"
        outVz        == ApplyAltGuard(rawVz, alt)
    IN
    /\ trackId' = tid
    /\ lockStreak' = newLock
    /\ rangeConsistent' = newCons
    /\ latestRangeOk' = FALSE
    /\ lastValidCached' = IF switched THEN FALSE ELSE lastValidCached
    /\ bridgeTicks' = newBridge
    /\ state' = nextSt
    /\ vzCmd' = outVz
    /\ alt' = IF outVz = "Up" /\ alt < MaxAltCeiling + 2 THEN alt + 1 ELSE alt
    /\ enterS6Legal' = s6Legal
    /\ enterS7Legal' = s7Legal

\* 动作 3：测距窗超时过期或发生剧烈杂波跳变（如 0.8m <-> 7.5m）
RangeStaleOrWildJump ==
    LET newCons   == 0
        newBridge == MaxBridgeTicks + 1
        rawVz     == IF state = "S7" /\ LegacyMode THEN "Up" ELSE "Hold"
        outVz     == ApplyAltGuard(rawVz, alt)
    IN
    /\ trackId' = trackId
    /\ lockStreak' = lockStreak
    /\ rangeConsistent' = newCons
    /\ latestRangeOk' = FALSE
    /\ lastValidCached' = lastValidCached
    /\ bridgeTicks' = newBridge
    /\ state' = state
    /\ vzCmd' = outVz
    /\ alt' = IF outVz = "Up" /\ alt < MaxAltCeiling + 2 THEN alt + 1 ELSE alt
    /\ enterS6Legal' = enterS6Legal
    /\ enterS7Legal' = enterS7Legal

\* 动作 4：视觉失锁、S6 宽限到期或 S7 失距超时回退 S5
VisualLostOrFallback ==
    /\ state' = "S5"
    /\ trackId' = 0
    /\ lockStreak' = 0
    /\ rangeConsistent' = 0
    /\ latestRangeOk' = FALSE
    /\ lastValidCached' = FALSE
    /\ bridgeTicks' = 0
    /\ vzCmd' = "Hold"
    /\ alt' = alt
    /\ enterS6Legal' = enterS6Legal
    /\ enterS7Legal' = enterS7Legal

Next ==
    \/ \E tid \in {1, 2} : ObserveLockedValidRange(tid)
    \/ \E tid \in {1, 2} : ObserveLockedInvalidRange(tid)
    \/ RangeStaleOrWildJump
    \/ VisualLostOrFallback

Spec == Init /\ [][Next]_vars

\* ======================= 核心安全不变量 =======================

\* 不变量 1：无有效一致测距授权时，绝不允许输出向上爬升指令
NoClimbWithoutTrustedRange ==
    (state = "S7" /\ ~((rangeConsistent >= MinValidRange) /\
                       (latestRangeOk \/ (bridgeTicks <= MaxBridgeTicks))))
        => (vzCmd /= "Up")

\* 不变量 2：任何 S5->S6 转移必须满足连续锁定与新鲜一致测距窗（防单帧假近距开门）
EnterS6RequiresTrustedWindow ==
    enterS6Legal

\* 不变量 3：任何 S6->S7 转移必须满足新鲜一致测距窗
EnterS7RequiresTrustedWindow ==
    enterS7Legal

\* 不变量 4：速度模式高度永远不得超过高度上限
AltitudeNeverExceedsCeiling ==
    alt <= MaxAltCeiling

\* 不变量 5：非 S7 状态下视觉伺服垂直速度必为 Hold
NonS7NoVisualClimb ==
    (state /= "S7") => (vzCmd = "Hold")

=============================================================================
