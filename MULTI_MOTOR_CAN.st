(*==============================================================================
    FILE:    MULTI_MOTOR_CAN.st
    PROGRAM: PLC_MULTI_MOTOR  (+ UDT T_AKMOTOR)
    PURPOSE: Drive MULTIPLE CubeMars AK-series actuators over ONE shared CAN
             bus (default: 2 motors - AK80-9 @ drive ID 0x68/104 and
             AK10-9 @ drive ID 0x69/105) with Modbus TCP integration.
             PLC port of the Python demo "drive_two_motors.py" from the
             CubeMars-AK80-9 project.

    STATUS:  NEW - test with your hardware before production use.
             WARNING: the AK80-9 develops up to ~22 N.m - secure the
             hardware BEFORE powering on!

    CAN PROTOCOL (CubeMars AK Series manual V3.2.0, ch. 4):
        All frames are EXTENDED (29-bit) with ID = (FunctionID << 8) | DriveID
        RX  0x29xx : periodic status feedback (8 bytes, configurable 1..2000 Hz)
        TX  0x06xx : Position-Velocity mode 6  (8 bytes - must be re-sent
                     continuously, this program sends at 20 Hz per motor)
        TX  0x05xx : Set origin mode 5         (1 byte: 0 = temp, 1 = flash)
        TX  0x0Fxx : Motor disable mode 15     (drive answers ONE 0x29xx frame
                     with DATA[7] = 0x77 to confirm the disable)
        NOTE: there is NO "enable" command in this protocol - the drives are
        enabled by default at power-up. (The old single-motor program's
        0x6040 "enable" write was a no-op: 0x60/0x40 is not a valid
        mode/drive-ID pair, so the drives simply ignored it.)

    MODBUS MAP (12 registers PER MOTOR, 2 motor blocks):
        Motor 1: input registers   30001-30012 / holding 40001-40012
        Motor 2: input registers   30013-30024 / holding 40013-40024
        see the README.md section "Multi-Motor Program" for the full map
===============================================================================*)


// ============================================================================
// UDT: one AK-series motor on the shared CAN bus
// ============================================================================
TYPE T_AKMOTOR
    // ---- configuration (set in the CONFIGURATION section) ----
    driveId            : INT  := 0;      // CAN drive ID 1..127 (low byte of all frame IDs)
    xEnabled           : BOOL := TRUE;   // per-motor master switch
    speedDefaultERPM   : REAL := 2000.0; // used while the Modbus speed register = 0
    accelDefaultERPMs2 : REAL := 2000.0; // used while the Modbus accel register = 0
    positionTolerance  : REAL := 2.0;    // arrival deadband (degrees)

    // ---- CAN receiver (0x29xx periodic feedback) ----
    hReceiver : DWORD := 0;
    rxMessage : DWORD;
    pRxData   : POINTER TO BYTE;
    rxData    : ARRAY[0..7] OF BYTE;

    // ---- parsed telemetry (0x29xx feedback frame) ----
    positionDeg   : REAL;   // raw int16 * 0.1  -> degrees (+-3200 deg)
    speedERPM     : REAL;   // raw int16 * 10   -> electrical RPM
    currentA      : REAL;   // raw int16 * 0.01 -> amps
    tempC         : INT;    // int8, -20..127 degC
    errorCode     : BYTE;   // 0 = no fault, 1..7 = faults, 119 = disabled ACK
    rxCounter     : DWORD;
    xFrameSeen    : BOOL;   // set when a frame arrives, consumed each cycle
    tWatchdog     : TON;
    alive         : BOOL;   // a frame was received within ALIVE_TIMEOUT
    driveDisabled : BOOL;   // latched when DATA[7] = 0x77 is seen
    faultLatched  : BOOL;   // any error 1..7 since power-up / last RESET

    // ---- motion parameters (live, from Modbus holding registers) ----
    targetDeg       : REAL := 0.0;  // target position (degrees)
    targetRaw       : DINT;         // targetDeg * 10000
    speedLimitERPM  : REAL;         // max speed for mode 6 (ERPM)
    accelERPMs2     : REAL;         // max accel for mode 6 (ERPM/s^2)
    speedRaw        : INT;          // speedLimitERPM / 10 (wire scale)
    accelRaw        : INT;          // accelERPMs2 / 10 (wire scale)

    // ---- state ----
    motionArmed   : BOOL := FALSE;  // set by START edge (control word bit 0)
    estopActive   : BOOL;
    moveTimedOut  : BOOL;
    xWantMove     : BOOL;           // internal: send a frame this tick?
    movingNow     : BOOL;           // internal: frame actually sent last tick
    targetReached : BOOL;
    tMoveTimeout  : TON;

    // ---- pending one-shot commands (raised by control word edges) ----
    xCmdSetOriginTemp : BOOL;
    xCmdSetOriginPerm : BOOL;
    xCmdDisable       : BOOL;

    // ---- statistics ----
    txCounter : DWORD;
END_TYPE


// ============================================================================
// PROGRAM: PLC_MULTI_MOTOR
// ============================================================================
PROGRAM PLC_MULTI_MOTOR
VAR
    // =========================================================================
    // CAN driver & shared TX buffer
    // =========================================================================
    hDriver  : DWORD;
    hMsg     : DWORD;
    eError   : DWORD;
    xInit    : BOOL := FALSE;
    txData   : ARRAY[0..7] OF BYTE;
    pData    : POINTER TO BYTE;
    msgCount : DWORD;

    // =========================================================================
    // Motor array - the first MOTOR_COUNT entries are active (max 4)
    // =========================================================================
    MOTOR_COUNT : INT := 2;
    motor : ARRAY[1..4] OF T_AKMOTOR;

    // =========================================================================
    // Shared timing
    // =========================================================================
    tSendTimer    : TON;
    SEND_INTERVAL : TIME := T#50MS;   // 20 Hz synchronized control loop
    MOVE_TIMEOUT  : TIME := T#15S;    // per-motor move timeout
    ALIVE_TIMEOUT : TIME := T#500MS;  // telemetry heartbeat watchdog

    // =========================================================================
    // Modbus register tables (bulk-link in the device configuration:
    //     mb_Telemetry -> input registers   30001..30024
    //     mb_Holding   -> holding registers 40001..40024
    // )
    // =========================================================================
    {attribute 'read-only' := 'true'}
    mb_Telemetry : ARRAY[0..23] OF WORD := [0,0,0,0,0,0,0,0,0,0,0,0,
                                             0,0,0,0,0,0,0,0,0,0,0,0];
    mb_Holding   : ARRAY[0..23] OF WORD := [0,0,0,0,0,0,0,0,0,0,0,0,
                                             0,0,0,0,0,0,0,0,0,0,0,0];

    // float <-> 2x16-bit big-endian register pairs
    convPos    : FloatDWordUnion;
    convSpd    : FloatDWordUnion;
    convCur    : FloatDWordUnion;
    convTarget : FloatDWordUnion;
    convSpeed  : FloatDWordUnion;
    convAccel  : FloatDWordUnion;

    // loop / parsing temporaries
    i          : INT;
    j          : INT;
    base       : INT;
    wTemp      : WORD;
    wFlags     : WORD;
    wAck       : WORD;
    dwTemp     : DWORD;
    ctrlWord   : WORD;
    prev_CtrlWord : ARRAY[1..4] OF WORD;

    // =========================================================================
    // DEBUG VARIABLES (CODESYS watch window)
    // =========================================================================
    debug_xInit : BOOL;
    debug_allReached : BOOL;              // every armed motor is at its target
    debug_lastError  : DWORD;             // last non-zero CL2 error (0 = ok)
    debug_m1_position : REAL; debug_m1_speed : REAL; debug_m1_current : REAL;
    debug_m1_temp : INT; debug_m1_error : BYTE; debug_m1_alive : BOOL;
    debug_m1_armed : BOOL; debug_m1_reached : BOOL; debug_m1_timeout : BOOL;
    debug_m1_target : REAL; debug_m1_txCount : DWORD; debug_m1_rxCount : DWORD;
    debug_m2_position : REAL; debug_m2_speed : REAL; debug_m2_current : REAL;
    debug_m2_temp : INT; debug_m2_error : BYTE; debug_m2_alive : BOOL;
    debug_m2_armed : BOOL; debug_m2_reached : BOOL; debug_m2_timeout : BOOL;
    debug_m2_target : REAL; debug_m2_txCount : DWORD; debug_m2_rxCount : DWORD;
END_VAR


// ============================================================================
// SECTION 0: CONFIGURATION (edit to match your CubeMars app setup)
// ============================================================================
// The drive IDs MUST match what you set in the CubeMars upper-computer app.
motor[1].driveId := 104;                  // 0x68 -> AK80-9
motor[1].speedDefaultERPM   := 1000.0;    // conservative for the 22 N.m AK80
motor[1].accelDefaultERPMs2 := 1000.0;
motor[2].driveId := 105;                  // 0x69 -> AK10-9
motor[2].speedDefaultERPM   := 2000.0;    // small, light, higher KV
motor[2].accelDefaultERPMs2 := 2000.0;
// To use a 3rd/4th motor: set MOTOR_COUNT := 3 (or 4) and configure motor[3].


// ============================================================================
// SECTION 1: INITIALIZATION - CAN driver + one single-ID receiver per motor
// ============================================================================
IF NOT xInit THEN
    hDriver := CL2.DriverOpenH(
        usiNetId := 0, uiBaudrate := 1000, xSupport29Bits := TRUE,
        ctMessages := 10, peError := ADR(eError)
    );
    IF hDriver <> 16#FFFFFFFF THEN
        FOR i := 1 TO MOTOR_COUNT DO
            // telemetry COB-ID = 0x2900 + driveId (e.g. 0x2968, 0x2969)
            motor[i].hReceiver := CL2.CreateSingleIdReceiver(
                hDriver := hDriver,
                cobId := TO_DWORD(16#2900) + TO_DWORD(motor[i].driveId),
                xRTR := FALSE, x29BitId := TRUE,
                xTransmit := FALSE, xAlwaysNewest := TRUE, eEvent := 0,
                xEnableSyncWindow := FALSE, peError := ADR(eError)
            );
        END_FOR
        xInit := TRUE;
    END_IF
END_IF
debug_xInit := xInit;


// ============================================================================
// SECTION 2: READ TELEMETRY - poll the 0x29xx receiver of every motor
// ============================================================================
IF xInit THEN
    FOR i := 1 TO MOTOR_COUNT DO
        IF motor[i].hReceiver <> 0 THEN
            msgCount := 1;
            WHILE msgCount > 0 DO
                motor[i].rxMessage := CL2.Read(motor[i].hReceiver, ADR(msgCount), ADR(eError));
                IF motor[i].rxMessage <> 16#FFFFFFFF THEN
                    motor[i].rxCounter := motor[i].rxCounter + 1;
                    motor[i].xFrameSeen := TRUE;

                    // grab the raw bytes
                    motor[i].pRxData := CL2.GetMessageDataPointer(motor[i].rxMessage, ADR(eError));
                    IF motor[i].pRxData <> 0 THEN
                        FOR j := 0 TO 7 DO
                            motor[i].rxData[j] := motor[i].pRxData^;
                            motor[i].pRxData := motor[i].pRxData + 1;
                        END_FOR
                    END_IF

                    // position: int16 big-endian, raw * 0.1 = degrees
                    wTemp := SHL(TO_WORD(motor[i].rxData[0]), 8) + TO_WORD(motor[i].rxData[1]);
                    motor[i].positionDeg := INT_TO_REAL(WORD_TO_INT(wTemp)) * 0.1;

                    // speed: int16 big-endian, raw * 10 = ERPM
                    wTemp := SHL(TO_WORD(motor[i].rxData[2]), 8) + TO_WORD(motor[i].rxData[3]);
                    motor[i].speedERPM := INT_TO_REAL(WORD_TO_INT(wTemp)) * 10.0;

                    // current: int16 big-endian, raw * 0.01 = A
                    wTemp := SHL(TO_WORD(motor[i].rxData[4]), 8) + TO_WORD(motor[i].rxData[5]);
                    motor[i].currentA := INT_TO_REAL(WORD_TO_INT(wTemp)) * 0.01;

                    // temperature: int8 (sign-extend)
                    motor[i].tempC := TO_INT(TO_WORD(motor[i].rxData[6]));
                    IF motor[i].tempC > 127 THEN
                        motor[i].tempC := motor[i].tempC - 256;
                    END_IF

                    // error code
                    motor[i].errorCode := motor[i].rxData[7];
                    IF motor[i].errorCode = 119 THEN
                        motor[i].driveDisabled := TRUE;    // 0x77 = "disabled OK"
                    ELSIF (motor[i].errorCode >= 1) AND (motor[i].errorCode <= 7) THEN
                        motor[i].faultLatched := TRUE;
                    END_IF

                    CL2.FreeMessage(motor[i].rxMessage);
                END_IF
            END_WHILE
        END_IF
    END_FOR
END_IF


// ============================================================================
// SECTION 3: TELEMETRY HEARTBEAT WATCHDOG (per motor)
// ============================================================================
FOR i := 1 TO MOTOR_COUNT DO
    motor[i].tWatchdog(IN := NOT motor[i].xFrameSeen, PT := ALIVE_TIMEOUT);
    motor[i].alive := NOT motor[i].tWatchdog.Q;
    motor[i].xFrameSeen := FALSE;   // consumed for this cycle
END_FOR


// ============================================================================
// SECTION 4: MODBUS HOLDING REGISTERS -> MOTION PARAMETERS (per motor)
// ============================================================================
FOR i := 1 TO MOTOR_COUNT DO
    base := (i - 1) * 12;

    // --- target position (float, big-endian register pair), +-36000 deg ---
    convTarget.dwVal := SHL(TO_DWORD(mb_Holding[base]), 16) + TO_DWORD(mb_Holding[base + 1]);
    motor[i].targetDeg := convTarget.rVal;
    IF motor[i].targetDeg > 36000.0 THEN motor[i].targetDeg := 36000.0; END_IF;
    IF motor[i].targetDeg < -36000.0 THEN motor[i].targetDeg := -36000.0; END_IF;
    motor[i].targetRaw := TO_DINT(motor[i].targetDeg * 10000.0);

    // --- max speed (float, ERPM); register = 0 -> keep the configured default
    convSpeed.dwVal := SHL(TO_DWORD(mb_Holding[base + 2]), 16) + TO_DWORD(mb_Holding[base + 3]);
    IF (convSpeed.rVal > 0.0) AND (convSpeed.rVal <= 327670.0) THEN
        motor[i].speedLimitERPM := convSpeed.rVal;
    ELSE
        motor[i].speedLimitERPM := motor[i].speedDefaultERPM;
    END_IF;
    motor[i].speedRaw := TO_INT(motor[i].speedLimitERPM / 10.0);

    // --- max acceleration (float, ERPM/s^2); register = 0 -> keep default
    convAccel.dwVal := SHL(TO_DWORD(mb_Holding[base + 4]), 16) + TO_DWORD(mb_Holding[base + 5]);
    IF (convAccel.rVal > 0.0) AND (convAccel.rVal <= 327670.0) THEN
        motor[i].accelERPMs2 := convAccel.rVal;
    ELSE
        motor[i].accelERPMs2 := motor[i].accelDefaultERPMs2;
    END_IF;
    motor[i].accelRaw := TO_INT(motor[i].accelERPMs2 / 10.0);

    // --- control word & edge detection
    ctrlWord := mb_Holding[base + 6];

    // START (bit 0, rising edge): arm this motor's motion
    IF (ctrlWord AND 16#0001) <> 0 AND (prev_CtrlWord[i] AND 16#0001) = 0 THEN
        motor[i].motionArmed := TRUE;
        motor[i].moveTimedOut := FALSE;
    END_IF;

    // RESET (bit 3, rising edge): clear PLC-side fault/timeout latches
    IF (ctrlWord AND 16#0008) <> 0 AND (prev_CtrlWord[i] AND 16#0008) = 0 THEN
        motor[i].faultLatched := FALSE;
        motor[i].moveTimedOut := FALSE;
    END_IF;

    // SET ORIGIN temporary (bit 4, rising edge)
    IF (ctrlWord AND 16#0010) <> 0 AND (prev_CtrlWord[i] AND 16#0010) = 0 THEN
        motor[i].xCmdSetOriginTemp := TRUE;
    END_IF;

    // DISABLE (bit 9, rising edge)
    IF (ctrlWord AND 16#0200) <> 0 AND (prev_CtrlWord[i] AND 16#0200) = 0 THEN
        motor[i].xCmdDisable := TRUE;
    END_IF;

    // SET ORIGIN permanent (bit 10, rising edge)
    IF (ctrlWord AND 16#0400) <> 0 AND (prev_CtrlWord[i] AND 16#0400) = 0 THEN
        motor[i].xCmdSetOriginPerm := TRUE;
    END_IF;

    prev_CtrlWord[i] := ctrlWord;

    // E-STOP (bit 8, level, self-clearing): stop this motor's motion NOW
    motor[i].estopActive := (ctrlWord AND 16#0100) <> 0;
    IF motor[i].estopActive THEN
        motor[i].motionArmed := FALSE;
        mb_Holding[base + 6] := mb_Holding[base + 6] AND 16#FEFF;  // clear bit
    END_IF;
END_FOR


// ============================================================================
// SECTION 5: ONE-SHOT COMMANDS (set origin / disable) - sent immediately
// ============================================================================
IF xInit THEN
    FOR i := 1 TO MOTOR_COUNT DO
        // mode 5: set origin (1-byte payload: 0 = temporary, 1 = permanent)
        IF motor[i].xCmdSetOriginTemp OR motor[i].xCmdSetOriginPerm THEN
            IF motor[i].xCmdSetOriginPerm THEN
                txData[0] := 1;
            ELSE
                txData[0] := 0;
            END_IF;
            hMsg := CL2.CreateMessage(
                hDriver := hDriver,
                cobId := TO_DWORD(16#0500) + TO_DWORD(motor[i].driveId),
                usiLength := 1, xRTR := FALSE, x29BitID := TRUE,
                peError := ADR(eError)
            );
            IF hMsg <> 16#FFFFFFFF THEN
                pData := CL2.GetMessageDataPointer(hMsg, ADR(eError));
                IF pData <> 0 THEN
                    pData^ := txData[0];
                END_IF;
                eError := CL2.Write(hDriver, hMsg, 1, FALSE);
                IF eError = 0 THEN
                    motor[i].txCounter := motor[i].txCounter + 1;
                ELSE
                    debug_lastError := eError;
                    CL2.FreeMessage(hMsg);
                END_IF;
            END_IF;
            motor[i].xCmdSetOriginTemp := FALSE;
            motor[i].xCmdSetOriginPerm := FALSE;
        END_IF;

        // mode 15: motor disable (no meaningful payload; the drive answers
        // one 0x29xx frame with DATA[7] = 0x77, latched in SECTION 2)
        IF motor[i].xCmdDisable THEN
            FOR j := 0 TO 7 DO
                txData[j] := 0;
            END_FOR;
            hMsg := CL2.CreateMessage(
                hDriver := hDriver,
                cobId := TO_DWORD(16#0F00) + TO_DWORD(motor[i].driveId),
                usiLength := 8, xRTR := FALSE, x29BitID := TRUE,
                peError := ADR(eError)
            );
            IF hMsg <> 16#FFFFFFFF THEN
                pData := CL2.GetMessageDataPointer(hMsg, ADR(eError));
                IF pData <> 0 THEN
                    FOR j := 0 TO 7 DO
                        pData^ := txData[j];
                        pData := pData + 1;
                    END_FOR
                END_IF;
                eError := CL2.Write(hDriver, hMsg, 1, FALSE);
                IF eError = 0 THEN
                    motor[i].txCounter := motor[i].txCounter + 1;
                ELSE
                    debug_lastError := eError;
                    CL2.FreeMessage(hMsg);
                END_IF;
            END_IF;
            motor[i].xCmdDisable := FALSE;
        END_IF;
    END_FOR
END_IF


// ============================================================================
// SECTION 6: SYNCHRONIZED MOTION CONTROL (shared 20 Hz tick)
//
// One Mode-6 frame per motor per tick, and feedback polled for every motor
// on the same tick -> all armed motors move in lockstep, exactly like the
// Python synchronized_move() demo.
// ============================================================================

// per-motor arrival check (a motor must be alive for its position to be valid)
FOR i := 1 TO MOTOR_COUNT DO
    motor[i].targetReached := motor[i].alive
        AND ABS(motor[i].positionDeg - motor[i].targetDeg) <= motor[i].positionTolerance;
END_FOR;

// per-motor move timeout (runs while the motor is actually in motion)
FOR i := 1 TO MOTOR_COUNT DO
    motor[i].tMoveTimeout(
        IN := xInit AND motor[i].motionArmed
             AND NOT motor[i].targetReached AND NOT motor[i].estopActive,
        PT := MOVE_TIMEOUT);
    IF motor[i].tMoveTimeout.Q THEN
        motor[i].moveTimedOut := TRUE;   // stop sending; needs a RESET to retry
    END_IF;
END_FOR;

// per-motor send decision
FOR i := 1 TO MOTOR_COUNT DO
    motor[i].xWantMove := motor[i].xEnabled
                          AND motor[i].motionArmed
                          AND NOT motor[i].estopActive
                          AND NOT motor[i].moveTimedOut
                          AND NOT motor[i].targetReached;
END_FOR;

// the shared tick - free-running so every motor stays phase-locked
tSendTimer(IN := xInit, PT := SEND_INTERVAL);
IF tSendTimer.Q THEN
    FOR i := 1 TO MOTOR_COUNT DO
        motor[i].movingNow := FALSE;
        IF motor[i].xWantMove THEN
            // command COB-ID = 0x0600 + driveId (e.g. 0x668, 0x669)
            hMsg := CL2.CreateMessage(
                hDriver := hDriver,
                cobId := TO_DWORD(16#0600) + TO_DWORD(motor[i].driveId),
                usiLength := 8, xRTR := FALSE, x29BitID := TRUE,
                peError := ADR(eError)
            );
            IF hMsg <> 16#FFFFFFFF THEN
                // 8 bytes big-endian: int32 position + int16 speed + int16 accel
                dwTemp := TO_DWORD(motor[i].targetRaw);
                txData[0] := TO_BYTE(SHR(dwTemp, 24));
                txData[1] := TO_BYTE(SHR(dwTemp, 16));
                txData[2] := TO_BYTE(SHR(dwTemp, 8));
                txData[3] := TO_BYTE(SHR(dwTemp, 0));
                txData[4] := TO_BYTE(SHR(TO_DWORD(motor[i].speedRaw), 8));
                txData[5] := TO_BYTE(SHR(TO_DWORD(motor[i].speedRaw), 0));
                txData[6] := TO_BYTE(SHR(TO_DWORD(motor[i].accelRaw), 8));
                txData[7] := TO_BYTE(SHR(TO_DWORD(motor[i].accelRaw), 0));

                pData := CL2.GetMessageDataPointer(hMsg, ADR(eError));
                IF pData <> 0 THEN
                    FOR j := 0 TO 7 DO
                        pData^ := txData[j];
                        pData := pData + 1;
                    END_FOR
                END_IF;

                eError := CL2.Write(hDriver, hMsg, 1, FALSE);
                IF eError = 0 THEN
                    motor[i].txCounter := motor[i].txCounter + 1;
                    motor[i].movingNow := TRUE;
                ELSE
                    debug_lastError := eError;
                    CL2.FreeMessage(hMsg);
                END_IF;
            END_IF;
        END_IF;
    END_FOR
END_IF;


// ============================================================================
// SECTION 7: TELEMETRY -> MODBUS INPUT REGISTERS (12 registers per motor)
// ============================================================================
FOR i := 1 TO MOTOR_COUNT DO
    base := (i - 1) * 12;

    // position (float, big-endian)
    convPos.rVal := motor[i].positionDeg;
    mb_Telemetry[base]     := TO_WORD(SHR(convPos.dwVal, 16));
    mb_Telemetry[base + 1] := TO_WORD(convPos.dwVal AND 16#FFFF);

    // speed (float, ERPM, big-endian)
    convSpd.rVal := motor[i].speedERPM;
    mb_Telemetry[base + 2] := TO_WORD(SHR(convSpd.dwVal, 16));
    mb_Telemetry[base + 3] := TO_WORD(convSpd.dwVal AND 16#FFFF);

    // current (float, A, big-endian)
    convCur.rVal := motor[i].currentA;
    mb_Telemetry[base + 4] := TO_WORD(SHR(convCur.dwVal, 16));
    mb_Telemetry[base + 5] := TO_WORD(convCur.dwVal AND 16#FFFF);

    // temperature (int8, high byte) + error code (low byte)
    mb_Telemetry[base + 6] := SHL(TO_WORD(motor[i].tempC), 8) + TO_WORD(motor[i].errorCode);

    // status flags
    wFlags := 0;
    IF motor[i].alive         THEN wFlags := wFlags OR 16#0001; END_IF;
    IF motor[i].targetReached THEN wFlags := wFlags OR 16#0002; END_IF;
    IF motor[i].faultLatched  THEN wFlags := wFlags OR 16#0004; END_IF;
    IF motor[i].motionArmed   THEN wFlags := wFlags OR 16#0008; END_IF;
    IF motor[i].moveTimedOut  THEN wFlags := wFlags OR 16#0010; END_IF;
    IF motor[i].estopActive   THEN wFlags := wFlags OR 16#0040; END_IF;
    IF motor[i].driveDisabled THEN wFlags := wFlags OR 16#0080; END_IF;
    mb_Telemetry[base + 7] := wFlags;

    // echo of the target the PLC is driving (float, big-endian)
    convPos.rVal := motor[i].targetDeg;
    mb_Telemetry[base + 8]  := TO_WORD(SHR(convPos.dwVal, 16));
    mb_Telemetry[base + 9]  := TO_WORD(convPos.dwVal AND 16#FFFF);

    // telemetry frame counter (rolling) + telemetry COB-ID
    mb_Telemetry[base + 10] := TO_WORD(motor[i].rxCounter AND 16#FFFF);
    mb_Telemetry[base + 11] := TO_WORD(16#2900) + TO_WORD(motor[i].driveId);
END_FOR


// ============================================================================
// SECTION 8: ACK/STATUS -> HOLDING REGISTERS + reserved clearing (per motor)
// ============================================================================
FOR i := 1 TO MOTOR_COUNT DO
    base := (i - 1) * 12;

    wAck := 0;
    IF xInit                 THEN wAck := wAck OR 16#0001; END_IF;
    IF motor[i].motionArmed  THEN wAck := wAck OR 16#0002; END_IF;
    IF motor[i].alive        THEN wAck := wAck OR 16#0004; END_IF;
    IF motor[i].targetReached THEN wAck := wAck OR 16#0008; END_IF;
    IF motor[i].faultLatched  THEN wAck := wAck OR 16#0010; END_IF;
    IF motor[i].moveTimedOut  THEN wAck := wAck OR 16#0020; END_IF;
    IF motor[i].estopActive   THEN wAck := wAck OR 16#0040; END_IF;
    IF motor[i].driveDisabled THEN wAck := wAck OR 16#0080; END_IF;
    mb_Holding[base + 7] := wAck;

    // reserved registers stay zero
    FOR j := 8 TO 11 DO
        mb_Holding[base + j] := 0;
    END_FOR;
END_FOR


// ============================================================================
// SECTION 9: DEBUG VARIABLES + synchronized-completion flag
// ============================================================================
// "all reached" = every ARMED motor is within its tolerance (the PLC
// equivalent of the Python synchronized_move() returning True)
debug_allReached := TRUE;
FOR i := 1 TO MOTOR_COUNT DO
    IF motor[i].motionArmed AND NOT motor[i].targetReached THEN
        debug_allReached := FALSE;
    END_IF;
END_FOR;

debug_m1_position := motor[1].positionDeg;
debug_m1_speed    := motor[1].speedERPM;
debug_m1_current  := motor[1].currentA;
debug_m1_temp     := motor[1].tempC;
debug_m1_error    := motor[1].errorCode;
debug_m1_alive    := motor[1].alive;
debug_m1_armed    := motor[1].motionArmed;
debug_m1_reached  := motor[1].targetReached;
debug_m1_timeout  := motor[1].moveTimedOut;
debug_m1_target   := motor[1].targetDeg;
debug_m1_txCount  := motor[1].txCounter;
debug_m1_rxCount  := motor[1].rxCounter;

debug_m2_position := motor[2].positionDeg;
debug_m2_speed    := motor[2].speedERPM;
debug_m2_current  := motor[2].currentA;
debug_m2_temp     := motor[2].tempC;
debug_m2_error    := motor[2].errorCode;
debug_m2_alive    := motor[2].alive;
debug_m2_armed    := motor[2].motionArmed;
debug_m2_reached  := motor[2].targetReached;
debug_m2_timeout  := motor[2].moveTimedOut;
debug_m2_target   := motor[2].targetDeg;
debug_m2_txCount  := motor[2].txCounter;
debug_m2_rxCount  := motor[2].rxCounter;
