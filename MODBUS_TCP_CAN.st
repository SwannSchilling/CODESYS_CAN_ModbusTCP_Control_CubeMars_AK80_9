(*==============================================================================
    PROGRAM: PRG_PLC
    PURPOSE: Position Control via Modbus TCP + Holding Register Commands
    STATUS:  PRODUCTION READY
    
    INPUT REGISTERS (30001-30012)  : Read-Only Telemetry
    HOLDING REGISTERS (40001-40012): Writeable Commands & Parameters
===============================================================================*)

PROGRAM PLC_PRG
VAR
    // =========================================================================
    // CAN Driver & Buffers
    // =========================================================================
    hDriver : DWORD; hMsg : DWORD; eError : DWORD; xInit : BOOL := FALSE;
    txData : ARRAY[0..7] OF BYTE; pData : POINTER TO BYTE;
    hReceiver : DWORD; rxMessage : DWORD; rxData : ARRAY[0..7] OF BYTE;
    pRxData : POINTER TO BYTE; msgCount : DWORD;
    
    // =========================================================================
    // Position & Motion Parameters
    // =========================================================================
    currentTarget : DINT := 0;
    SPEED_DEG_PER_SEC : INT := 500; RPA : INT := 500;
    POSITION_TOLERANCE : REAL := 1.0;
    tSendTimer : TON; SEND_INTERVAL_MS : TIME := T#50MS;
    
    // =========================================================================
    // Parsed Telemetry
    // =========================================================================
    motorPositionDeg : REAL; motorSpeed : REAL; motorCurrent : REAL;
    motorTemp : INT; motorErrorCode : BYTE; motorAlive : BOOL := FALSE;
    telemetryCounter : INT := 0; motorStatusWord : WORD;
    status_OperationEnabled : BOOL; status_Fault : BOOL;
    status_ReadyToSwitchOn : BOOL; status_SwitchedOn : BOOL;
    
    // =========================================================================
    // Motion Control
    // =========================================================================
    systemActive : BOOL := TRUE;
    enableState : INT := 0; motorEnabled : BOOL := FALSE;
    
    // =========================================================================
    // INPUT REGISTERS (Telemetry) - Bulk Link to Modbus Input Registers
    // =========================================================================
	
    {attribute 'read-only' := 'true'}
    mb_Telemetry : ARRAY[0..11] OF WORD := [0,0,0,0,0,0,0,0,0,0,0,0];
    convPos : FloatDWordUnion; convSpd : FloatDWordUnion; convCur : FloatDWordUnion;
    
    // =========================================================================
    // HOLDING REGISTERS (Commands/Params) - Bulk Link to Modbus Holding
    // =========================================================================
    mb_Holding : ARRAY[0..11] OF WORD := [0,0,0,0,0,0,0,0,0,0,0,0];
    convTarget : FloatDWordUnion; convSpeed : FloatDWordUnion; convAccel : FloatDWordUnion;
    
    // Command State
    prev_ControlWord : WORD := 0;
    
    // ACK/Status
    ack_Register : WORD;
	
	// =========================================================================
    // Edge Detection Flags (for Modbus Control Word pulses)
    // =========================================================================
    edge_StartStop  : BOOL := FALSE;
    edge_ResetFault : BOOL := FALSE;
    
    // =========================================================================
    // DEBUG VARIABLES
    // =========================================================================
    debug_xInit : BOOL; debug_motorAlive : BOOL; debug_motorEnabled : BOOL;
    debug_currentPosition : REAL; debug_targetPosition : REAL;
    debug_targetReached : BOOL;
    debug_motorSpeed : REAL; debug_motorCurrent : REAL; debug_motorTemp : INT;
    debug_motorErrorCode : BYTE; debug_errorCodeMeaning : STRING[50];
    debug_statusWord : WORD; debug_sendCount : INT; debug_lastError : DWORD;
    
    targetReached : BOOL;
    
    i : INT; wTemp : WORD; dwTemp : DWORD; ctrlWord : WORD;
END_VAR



// ============================================================================
// SECTION 1: INITIALIZATION
// ============================================================================
IF NOT xInit THEN
    hDriver := CL2.DriverOpenH(
        usiNetId := 0, uiBaudrate := 1000, xSupport29Bits := TRUE,
        ctMessages := 10, peError := ADR(eError)
    );
    IF hDriver <> 16#FFFFFFFF THEN
        hReceiver := CL2.CreateSingleIdReceiver(
            hDriver := hDriver, cobId := 16#2968, xRTR := FALSE, x29BitId := TRUE,
            xTransmit := FALSE, xAlwaysNewest := TRUE, eEvent := 0,
            xEnableSyncWindow := FALSE, peError := ADR(eError)
        );
        IF hReceiver <> 0 THEN xInit := TRUE; debug_xInit := TRUE; END_IF
    END_IF
END_IF

// ============================================================================
// SECTION 2: READ TELEMETRY (0x2968)
// ============================================================================
IF xInit AND (hReceiver <> 0) THEN
    msgCount := 1;
    WHILE msgCount > 0 DO
        rxMessage := CL2.Read(hReceiver, ADR(msgCount), ADR(eError));
        IF rxMessage <> 16#FFFFFFFF THEN
            motorAlive := TRUE; telemetryCounter := telemetryCounter + 1;
            pRxData := CL2.GetMessageDataPointer(rxMessage, ADR(eError));
            IF pRxData <> 0 THEN
                FOR i := 0 TO 7 DO rxData[i] := pRxData^; pRxData := pRxData + 1; END_FOR
            END_IF
            
            // Parse position (big-endian)
            wTemp := SHL(TO_WORD(rxData[0]), 8) + TO_WORD(rxData[1]);
            motorPositionDeg := INT_TO_REAL(WORD_TO_INT(wTemp)) * 0.1;
            motorStatusWord := wTemp;
            
            // Parse speed
            wTemp := SHL(TO_WORD(rxData[2]), 8) + TO_WORD(rxData[3]);
            motorSpeed := INT_TO_REAL(WORD_TO_INT(wTemp));
            
            // Parse current
            wTemp := SHL(TO_WORD(rxData[4]), 8) + TO_WORD(rxData[5]);
            motorCurrent := INT_TO_REAL(WORD_TO_INT(wTemp)) * 0.01;
            
            // Temp & error
            motorTemp := TO_INT(rxData[6]); motorErrorCode := rxData[7];
            
            // Decode status bits
            status_ReadyToSwitchOn := (motorStatusWord AND 16#0001) <> 0;
            status_SwitchedOn := (motorStatusWord AND 16#0002) <> 0;
            status_OperationEnabled := (motorStatusWord AND 16#0004) <> 0;
            status_Fault := (motorStatusWord AND 16#0008) <> 0;
            
            // Update debug vars
            debug_currentPosition := motorPositionDeg;
            debug_motorSpeed := motorSpeed; debug_motorCurrent := motorCurrent;
            debug_motorTemp := motorTemp; debug_motorErrorCode := motorErrorCode;
            debug_statusWord := motorStatusWord; debug_motorAlive := motorAlive;
            
            CASE motorErrorCode OF
                0: debug_errorCodeMeaning := 'No fault';
                1: debug_errorCodeMeaning := 'Motor over-temp';
                2: debug_errorCodeMeaning := 'Over-current';
                3: debug_errorCodeMeaning := 'Over-voltage';
                4: debug_errorCodeMeaning := 'Under-voltage';
                5: debug_errorCodeMeaning := 'Encoder fault';
                6: debug_errorCodeMeaning := 'MOSFET over-temp';
                7: debug_errorCodeMeaning := 'Motor lock-up';
                ELSE debug_errorCodeMeaning := 'Unknown';
            END_CASE
            
            // Update mb_Telemetry with parsed data (big-endian IEEE 754)
            convPos.rVal := motorPositionDeg;
            mb_Telemetry[0] := TO_WORD(SHR(convPos.dwVal, 16));
            mb_Telemetry[1] := TO_WORD(convPos.dwVal AND DWORD#16#FFFF);
            
            convSpd.rVal := motorSpeed;
            mb_Telemetry[2] := TO_WORD(SHR(convSpd.dwVal, 16));
            mb_Telemetry[3] := TO_WORD(convSpd.dwVal AND DWORD#16#FFFF);
            
            convCur.rVal := motorCurrent;
            mb_Telemetry[4] := TO_WORD(SHR(convCur.dwVal, 16));
            mb_Telemetry[5] := TO_WORD(convCur.dwVal AND DWORD#16#FFFF);
            
            mb_Telemetry[6] := TO_WORD(motorTemp);
            mb_Telemetry[7] := SHL(TO_WORD(motorStatusWord AND 16#00FF), 8) + TO_WORD(motorErrorCode);
            
            mb_Telemetry[8] := 0;
            IF motorAlive THEN mb_Telemetry[8] := mb_Telemetry[8] OR 16#0001; END_IF
            IF status_Fault THEN mb_Telemetry[8] := mb_Telemetry[8] OR 16#0004; END_IF
            IF status_OperationEnabled THEN mb_Telemetry[8] := mb_Telemetry[8] OR 16#0010; END_IF
            IF motorEnabled THEN mb_Telemetry[8] := mb_Telemetry[8] OR 16#0020; END_IF
            IF systemActive THEN mb_Telemetry[8] := mb_Telemetry[8] OR 16#0040; END_IF
            
            mb_Telemetry[9] := TO_WORD(telemetryCounter AND 16#FFFF);
            mb_Telemetry[10] := 0;
            mb_Telemetry[11] := 16#2968;
            
            CL2.FreeMessage(rxMessage);
        END_IF
    END_WHILE
END_IF

// ============================================================================
// SECTION 3: MOTOR ENABLE SEQUENCE
// ============================================================================
IF xInit AND NOT motorEnabled THEN
    CASE enableState OF
        0:  hMsg := CL2.CreateMessage(hDriver, 16#6040, 2, FALSE, TRUE, ADR(eError));
            IF hMsg <> 16#FFFFFFFF THEN
                txData[0] := 16#0F; txData[1] := 16#00;
                pData := CL2.GetMessageDataPointer(hMsg, ADR(eError));
                IF pData <> 0 THEN pData^ := txData[0]; pData := pData + 1; pData^ := txData[1]; END_IF
                eError := CL2.Write(hDriver, hMsg, 1, FALSE);
                IF eError = 0 THEN enableState := 1; ELSE CL2.FreeMessage(hMsg); END_IF
            END_IF
        1: enableState := 2;
        2: motorEnabled := TRUE; debug_motorEnabled := TRUE;
    END_CASE
END_IF

    // ============================================================================
    // SECTION 4: MOTION CONTROL (Position Command Mode Only)
    // ============================================================================
    debug_targetPosition := DINT_TO_REAL(currentTarget) / 10000.0;
    
    // Update target from Holding Register (clamped to 0-180°)
    IF convTarget.rVal >= 0.0 AND convTarget.rVal <= 180.0 THEN
        currentTarget := TO_DINT(convTarget.rVal * 10000.0);
    END_IF;
    
    // Check if position is reached (dead zone - stop sending when within tolerance)
    targetReached := ABS(motorPositionDeg - debug_targetPosition) <= POSITION_TOLERANCE;
    
    // ============================================================================
    // SECTION 5: SEND POSITION COMMAND AT 20 Hz
    // ============================================================================
    tSendTimer(IN := systemActive AND NOT targetReached, PT := SEND_INTERVAL_MS);
    IF tSendTimer.Q THEN
        hMsg := CL2.CreateMessage(hDriver, 16#668, 8, FALSE, TRUE, ADR(eError));
        IF hMsg <> 16#FFFFFFFF THEN
            dwTemp := TO_DWORD(currentTarget); 
            txData[0] := TO_BYTE(SHR(dwTemp, 24)); txData[1] := TO_BYTE(SHR(dwTemp, 16));
            txData[2] := TO_BYTE(SHR(dwTemp, 8)); txData[3] := TO_BYTE(SHR(dwTemp, 0));
            txData[4] := TO_BYTE(SHR(TO_DWORD(SPEED_DEG_PER_SEC), 8)); 
            txData[5] := TO_BYTE(SHR(TO_DWORD(SPEED_DEG_PER_SEC), 0));
            txData[6] := TO_BYTE(SHR(TO_DWORD(RPA), 8)); txData[7] := TO_BYTE(SHR(TO_DWORD(RPA), 0));
            pData := CL2.GetMessageDataPointer(hMsg, ADR(eError)); 
            IF pData <> 0 THEN FOR i := 0 TO 7 DO pData^ := txData[i]; pData := pData + 1; END_FOR; END_IF;
            eError := CL2.Write(hDriver, hMsg, 1, FALSE); debug_lastError := eError;
            IF eError = 0 THEN debug_sendCount := debug_sendCount + 1; ELSE CL2.FreeMessage(hMsg); END_IF;
        END_IF;
    END_IF;
    
    debug_targetReached := targetReached;
    
    // ============================================================================
    // SECTION 6: HOLDING REGISTER COMMAND PROCESSING
    // ============================================================================
    // 1. Reconstruct floats from Big-Endian Modbus Holding Registers
    convTarget.dwVal := SHL(TO_DWORD(mb_Holding[0]), 16) + TO_DWORD(mb_Holding[1]);
    convSpeed.dwVal  := SHL(TO_DWORD(mb_Holding[2]), 16) + TO_DWORD(mb_Holding[3]);
    convAccel.dwVal  := SHL(TO_DWORD(mb_Holding[4]), 16) + TO_DWORD(mb_Holding[5]);
    
    // 2. Parse Control Word & Edge Detection
    ctrlWord := mb_Holding[6];
    
    // Rising edge detection
    edge_StartStop  := (ctrlWord AND 16#0001) <> 0 AND (prev_ControlWord AND 16#0001) = 0;
    edge_ResetFault := (ctrlWord AND 16#0008) <> 0 AND (prev_ControlWord AND 16#0008) = 0;
    
    // Update history for next cycle
    prev_ControlWord := ctrlWord;
    
    // Apply edge-triggered commands
    IF edge_StartStop  THEN systemActive := TRUE; END_IF
    IF edge_ResetFault THEN motorEnabled := FALSE; enableState := 0; debug_motorEnabled := FALSE; END_IF
    
    // Apply Speed/Accel limits
    IF convSpeed.rVal > 0.0 AND convSpeed.rVal < 1000.0 THEN SPEED_DEG_PER_SEC := TO_INT(convSpeed.rVal * 10.0); END_IF
    IF convAccel.rVal > 0.0 AND convAccel.rVal < 2000.0 THEN RPA := TO_INT(convAccel.rVal * 10.0); END_IF
    
    // E-Stop override (bit 8 = 0x0100)
    IF (ctrlWord AND 16#0100) <> 0 THEN 
        systemActive := FALSE; 
        mb_Holding[6] := mb_Holding[6] AND NOT 16#0100; // Clear bit immediately
    END_IF;
    
    // 4. Write ACK/Status to Holding Register 40008
    ack_Register := 0;
    IF xInit THEN ack_Register := ack_Register OR 16#0001; END_IF
    IF motorEnabled THEN ack_Register := ack_Register OR 16#0002; END_IF
    IF status_Fault THEN ack_Register := ack_Register OR 16#0004; END_IF
    IF systemActive THEN ack_Register := ack_Register OR 16#0008; END_IF
    mb_Holding[7] := ack_Register;
    
    // 5. Clear unused registers
    FOR i := 8 TO 11 DO mb_Holding[i] := 0; END_FOR;
