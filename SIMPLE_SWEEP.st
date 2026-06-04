(*==============================================================================
    PROGRAM: PRG_PLC
    PURPOSE:  Continuous back-and-forth motion between 0° and 180°
    PROTOCOL: Matches working Python implementation
    STATUS:   CONFIRMED WORKING
    
    HOW IT WORKS:
        1. Initializes CAN driver (1 Mbit/s, 29-bit extended frames)
        2. Creates receiver for motor telemetry (0x2968)
        3. Automatically enables the motor
        4. Sends position commands at 20 Hz
        5. When motor reaches target (within 1° tolerance), switches target
        6. Repeats continuously - back and forth forever
    
    MONITORING:
        Watch all "debug_" variables in CODESYS watch window
        Also monitor on Linux: candump can0 | grep "668\|2968"
*==============================================================================*)

PROGRAM PRG_PLC
VAR
    // =========================================================================
    // CAN Driver
    // =========================================================================
    hDriver : DWORD;
    hMsg : DWORD;
    eError : DWORD;
    xInit : BOOL := FALSE;
    
    // =========================================================================
    // Position Constants (1 = 0.0001°, matches Python)
    // =========================================================================
    POS_0_DEG   : DINT := 0;           // 0°
    POS_90_DEG  : DINT := 900000;      // 90°
    POS_180_DEG : DINT := 1800000;     // 180°
    currentTarget : DINT := POS_180_DEG;  // Start by moving to 180°
    
    // =========================================================================
    // Motion Parameters (matches Python defaults)
    // =========================================================================
    SPEED_DEG_PER_SEC : INT := 500;    // 50.0°/s (50 * 10)
    RPA : INT := 500;                   // 50.0 acceleration (50 * 10)
    POSITION_TOLERANCE : REAL := 1.0;   // Within 1° = target reached
    
    // =========================================================================
    // Timing (matches Python's 20 Hz sending)
    // =========================================================================
    tSendTimer : TON;
    SEND_INTERVAL_MS : TIME := T#50MS;  // 20 Hz (matches Python time.sleep(0.02))
    
    // =========================================================================
    // Transmit Buffer (8 bytes, big-endian)
    // =========================================================================
    txData : ARRAY[0..7] OF BYTE;
    pData : POINTER TO BYTE;
    
    // =========================================================================
    // Receive Telemetry (0x2968)
    // =========================================================================
    hReceiver : DWORD;
    rxMessage : DWORD;
    rxData : ARRAY[0..7] OF BYTE;
    pRxData : POINTER TO BYTE;
    msgCount : DWORD;
    
    // =========================================================================
    // Parsed Telemetry (matches Python exactly)
    // =========================================================================
    motorPositionDeg : REAL;           // Current position in degrees
    motorSpeed : REAL;                 // Current speed
    motorCurrent : REAL;               // Current in Amps
    motorTemp : INT;                   // Temperature in °C
    motorErrorCode : BYTE;             // 0 = no fault
    motorAlive : BOOL := FALSE;        // TRUE if telemetry received
    telemetryCounter : INT := 0;       // Counts received telemetry frames
    
    // =========================================================================
    // Status Word Bits (from telemetry)
    // =========================================================================
    motorStatusWord : WORD;
    status_OperationEnabled : BOOL;
    status_Fault : BOOL;
    status_ReadyToSwitchOn : BOOL;
    status_SwitchedOn : BOOL;
    
    // =========================================================================
    // Motion Control
    // =========================================================================
    systemActive : BOOL := TRUE;       // Set FALSE to stop motion
    targetReached : BOOL := FALSE;
    direction : BOOL := TRUE;          // TRUE = moving to 180°, FALSE = moving to 0°
    moveCount : INT := 0;              // Counts completed moves
    
    // =========================================================================
    // Enable Sequence
    // =========================================================================
    enableState : INT := 0;
    motorEnabled : BOOL := FALSE;
    
    // =========================================================================
    // DEBUG VARIABLES - Watch these in CODESYS
    // =========================================================================
    // General Status
    debug_xInit : BOOL;
    debug_motorAlive : BOOL;
    debug_motorEnabled : BOOL;
    debug_telemetryCounter : INT;
    debug_moveCount : INT;
    debug_lastError : DWORD;
    
    // Position and Motion
    debug_currentPosition : REAL;
    debug_targetPosition : REAL;
    debug_targetRaw : DINT;
    debug_targetReached : BOOL;
    debug_direction : BOOL;
    
    // Telemetry Raw Bytes (what the motor is sending)
    debug_rxByte0 : BYTE;
    debug_rxByte1 : BYTE;
    debug_rxByte2 : BYTE;
    debug_rxByte3 : BYTE;
    debug_rxByte4 : BYTE;
    debug_rxByte5 : BYTE;
    debug_rxByte6 : BYTE;
    debug_rxByte7 : BYTE;
    
    // Transmit Raw Bytes (what the PLC is sending)
    debug_txByte0 : BYTE;
    debug_txByte1 : BYTE;
    debug_txByte2 : BYTE;
    debug_txByte3 : BYTE;
    debug_txByte4 : BYTE;
    debug_txByte5 : BYTE;
    debug_txByte6 : BYTE;
    debug_txByte7 : BYTE;
    
    // Status Word Bits
    debug_statusWord : WORD;
    debug_status_OperationEnabled : BOOL;
    debug_status_Fault : BOOL;
    debug_status_ReadyToSwitchOn : BOOL;
    debug_status_SwitchedOn : BOOL;
    
    // Motor Parameters
    debug_motorSpeed : REAL;
    debug_motorCurrent : REAL;
    debug_motorTemp : INT;
    debug_motorErrorCode : BYTE;
    debug_errorCodeMeaning : STRING[50];
    
    // Send Statistics
    debug_sendCount : INT;
    debug_sendActive : BOOL;
    
    // Timing
    debug_intervalMs : TIME;
    
    // Temporary
    i : INT;
    wTemp : WORD;
    dwTemp : DWORD;
END_VAR

// ============================================================================
// SECTION 1: INITIALIZATION (runs once on PLC startup)
// ============================================================================
IF NOT xInit THEN
    // Open CAN driver on interface 0 at 1 Mbit/s with 29-bit support
    hDriver := CL2.DriverOpenH(
        usiNetId := 0,
        uiBaudrate := 1000,
        xSupport29Bits := TRUE,
        ctMessages := 10,
        peError := ADR(eError)
    );
    
    IF hDriver <> 16#FFFFFFFF THEN
        // Create receiver for motor telemetry (0x2968)
        hReceiver := CL2.CreateSingleIdReceiver(
            hDriver := hDriver,
            cobId := 16#2968,
            xRTR := FALSE,
            x29BitId := TRUE,       // Extended 29-bit frame
            xTransmit := FALSE,
            xAlwaysNewest := TRUE,
            eEvent := 0,
            xEnableSyncWindow := FALSE,
            peError := ADR(eError)
        );
        
        IF hReceiver <> 0 THEN
            xInit := TRUE;
            debug_xInit := TRUE;
        END_IF
    END_IF
END_IF

// ============================================================================
// SECTION 2: READ TELEMETRY (0x2968) - matches Python exactly
// ============================================================================
IF xInit AND (hReceiver <> 0) THEN
    msgCount := 1;
    WHILE msgCount > 0 DO
        rxMessage := CL2.Read(hReceiver, ADR(msgCount), ADR(eError));
        
        IF rxMessage <> 16#FFFFFFFF THEN
            motorAlive := TRUE;
            telemetryCounter := telemetryCounter + 1;
            
            // Get raw data bytes
            pRxData := CL2.GetMessageDataPointer(rxMessage, ADR(eError));
            IF pRxData <> 0 THEN
                FOR i := 0 TO 7 DO
                    rxData[i] := pRxData^;
                    pRxData := pRxData + 1;
                END_FOR
            END_IF
            
            // DEBUG: Capture raw received bytes
            debug_rxByte0 := rxData[0];
            debug_rxByte1 := rxData[1];
            debug_rxByte2 := rxData[2];
            debug_rxByte3 := rxData[3];
            debug_rxByte4 := rxData[4];
            debug_rxByte5 := rxData[5];
            debug_rxByte6 := rxData[6];
            debug_rxByte7 := rxData[7];
            
            // Parse position (big-endian: (data[0] << 8) | data[1])
            wTemp := SHL(TO_WORD(rxData[0]), 8) + TO_WORD(rxData[1]);
            motorPositionDeg := INT_TO_REAL(WORD_TO_INT(wTemp)) * 0.1;
            motorStatusWord := wTemp;
            
            // Parse speed (big-endian: (data[2] << 8) | data[3])
            wTemp := SHL(TO_WORD(rxData[2]), 8) + TO_WORD(rxData[3]);
            motorSpeed := INT_TO_REAL(WORD_TO_INT(wTemp));
            
            // Parse current (big-endian: (data[4] << 8) | data[5])
            wTemp := SHL(TO_WORD(rxData[4]), 8) + TO_WORD(rxData[5]);
            motorCurrent := INT_TO_REAL(WORD_TO_INT(wTemp)) * 0.01;
            
            // Temperature and error code
            motorTemp := TO_INT(rxData[6]);
            motorErrorCode := rxData[7];
            
            // Decode status word bits (CiA 402)
            status_ReadyToSwitchOn := (motorStatusWord AND 16#0001) <> 0;
            status_SwitchedOn := (motorStatusWord AND 16#0002) <> 0;
            status_OperationEnabled := (motorStatusWord AND 16#0004) <> 0;
            status_Fault := (motorStatusWord AND 16#0008) <> 0;
            
            // DEBUG: Update debug variables
            debug_currentPosition := motorPositionDeg;
            debug_motorSpeed := motorSpeed;
            debug_motorCurrent := motorCurrent;
            debug_motorTemp := motorTemp;
            debug_motorErrorCode := motorErrorCode;
            debug_statusWord := motorStatusWord;
            debug_status_OperationEnabled := status_OperationEnabled;
            debug_status_Fault := status_Fault;
            debug_status_ReadyToSwitchOn := status_ReadyToSwitchOn;
            debug_status_SwitchedOn := status_SwitchedOn;
            debug_telemetryCounter := telemetryCounter;
            debug_motorAlive := motorAlive;
            
            // Error code meaning
            CASE motorErrorCode OF
                0: debug_errorCodeMeaning := 'No fault';
                1: debug_errorCodeMeaning := 'Motor over-temperature';
                2: debug_errorCodeMeaning := 'Over-current';
                3: debug_errorCodeMeaning := 'Over-voltage';
                4: debug_errorCodeMeaning := 'Under-voltage';
                5: debug_errorCodeMeaning := 'Encoder fault';
                6: debug_errorCodeMeaning := 'MOSFET over-temperature';
                7: debug_errorCodeMeaning := 'Motor lock-up';
                ELSE debug_errorCodeMeaning := 'Unknown error';
            END_CASE
            
            CL2.FreeMessage(rxMessage);
        END_IF
    END_WHILE
END_IF

// ============================================================================
// SECTION 3: MOTOR ENABLE SEQUENCE (runs once automatically)
// ============================================================================
IF xInit AND NOT motorEnabled THEN
    CASE enableState OF
        0:  // Send Enable command (0x6040 = 0x000F)
            hMsg := CL2.CreateMessage(
                hDriver := hDriver,
                cobID := 16#6040,
                usiLength := 2,
                xRTR := FALSE,
                x29BitID := TRUE,
                peError := ADR(eError)
            );
            
            IF hMsg <> 16#FFFFFFFF THEN
                txData[0] := 16#0F;   // Enable Operation
                txData[1] := 16#00;
                
                pData := CL2.GetMessageDataPointer(hMsg, ADR(eError));
                IF pData <> 0 THEN
                    pData^ := txData[0];
                    pData := pData + 1;
                    pData^ := txData[1];
                END_IF
                
                eError := CL2.Write(hDriver, hMsg, 1, FALSE);
                IF eError = 0 THEN
                    enableState := 1;
                ELSE
                    CL2.FreeMessage(hMsg);
                END_IF
            END_IF
            
        1:  // Wait for enable to take effect
            enableState := 2;
            
        2:  // Complete
            motorEnabled := TRUE;
            debug_motorEnabled := TRUE;
    END_CASE
END_IF

// ============================================================================
// SECTION 4: CONTINUOUS BACK-AND-FORTH MOTION CONTROL
// ============================================================================
IF xInit AND motorEnabled AND systemActive THEN
    
    // ========================================================================
    // Check if current position has reached the target
    // ========================================================================
    debug_targetRaw := currentTarget;
    debug_targetPosition := DINT_TO_REAL(currentTarget) / 10000.0;
    
    IF ABS(motorPositionDeg - debug_targetPosition) <= POSITION_TOLERANCE THEN
        IF NOT targetReached THEN
            targetReached := TRUE;
            moveCount := moveCount + 1;
            debug_moveCount := moveCount;
            
            // Switch target for back-and-forth motion
            IF direction THEN
                // Currently at 180°, now go to 0°
                currentTarget := POS_0_DEG;
                direction := FALSE;
                debug_direction := FALSE;
            ELSE
                // Currently at 0°, now go to 180°
                currentTarget := POS_180_DEG;
                direction := TRUE;
                debug_direction := TRUE;
            END_IF
        END_IF
    ELSE
        targetReached := FALSE;
    END_IF
    
    debug_targetReached := targetReached;
    
    // ========================================================================
    // Send position command at 20 Hz (50ms interval)
    // ========================================================================
    tSendTimer(IN := systemActive, PT := SEND_INTERVAL_MS);
    debug_intervalMs := SEND_INTERVAL_MS;
    debug_sendActive := systemActive;
    
    IF tSendTimer.Q THEN
        // Create message with CAN ID 0x668 (matches Python)
        hMsg := CL2.CreateMessage(
            hDriver := hDriver,
            cobID := 16#668,
            usiLength := 8,
            xRTR := FALSE,
            x29BitID := TRUE,       // Extended frame!
            peError := ADR(eError)
        );
        
        IF hMsg <> 16#FFFFFFFF THEN
            // ================================================================
            // BIG-ENDIAN byte order (matches Python's struct.pack)
            // Python: struct.pack('>i', pos) + struct.pack('>hh', spd, rpa)
            // ================================================================
            
            // Position: 4 bytes, big-endian (MSB first)
            dwTemp := TO_DWORD(currentTarget);
            txData[0] := TO_BYTE(SHR(dwTemp, 24));   // MSB
            txData[1] := TO_BYTE(SHR(dwTemp, 16));
            txData[2] := TO_BYTE(SHR(dwTemp, 8));
            txData[3] := TO_BYTE(SHR(dwTemp, 0));    // LSB
            
            // Speed: 2 bytes, big-endian
            txData[4] := TO_BYTE(SHR(TO_DWORD(SPEED_DEG_PER_SEC), 8));
            txData[5] := TO_BYTE(SHR(TO_DWORD(SPEED_DEG_PER_SEC), 0));
            
            // Acceleration/RPA: 2 bytes, big-endian
            txData[6] := TO_BYTE(SHR(TO_DWORD(RPA), 8));
            txData[7] := TO_BYTE(SHR(TO_DWORD(RPA), 0));
            
            // DEBUG: Capture raw transmit bytes
            debug_txByte0 := txData[0];
            debug_txByte1 := txData[1];
            debug_txByte2 := txData[2];
            debug_txByte3 := txData[3];
            debug_txByte4 := txData[4];
            debug_txByte5 := txData[5];
            debug_txByte6 := txData[6];
            debug_txByte7 := txData[7];
            
            // Copy to message
            pData := CL2.GetMessageDataPointer(hMsg, ADR(eError));
            IF pData <> 0 THEN
                FOR i := 0 TO 7 DO
                    pData^ := txData[i];
                    pData := pData + 1;
                END_FOR
            END_IF
            
            eError := CL2.Write(hDriver, hMsg, 1, FALSE);
            debug_lastError := eError;
            
            IF eError = 0 THEN
                debug_sendCount := debug_sendCount + 1;
            ELSE
                CL2.FreeMessage(hMsg);
            END_IF
        END_IF
    END_IF
END_IF

// ============================================================================
// SECTION 5: STOP MOTION (set systemActive := FALSE in watch window)
// ============================================================================
// To stop the motor, simply set systemActive := FALSE in your watch window.
// To resume, set systemActive := TRUE.
