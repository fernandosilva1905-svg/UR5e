(*==============================================================================
 PUENTE MODBUS TCP - NX102 (cliente) <-> Raspberry 192.168.250.220:5020  v4
 SktTCPConnect + ModbusTCPRead. Tarea PERIODICA PRIMARIA.
 Lee 6 holding registers (func 03, dir 0) y deduce los coils a partir de ellos.
==============================================================================*)

IF NOT Init THEN
    PARO_GLOBAL := TRUE;  Fallo_com := TRUE;  Datos_Validos := FALSE;
    Paso := 0;  Paso_ant := -1;  Init := TRUE;
END_IF;

// un paso no puede durar mas de 3 s sin completar ninguna lectura
Wd_Paso(IN := (Paso = Paso_ant) AND (Lecturas = Lecturas_ant) AND (Paso <> 95), PT := T#3S);
IF Wd_Paso.Q THEN
    IF Paso = 90 THEN
        Cls(Execute := FALSE, Socket := Sock);
        Paso := 95;
    ELSE
        Conn(Execute := FALSE, SrcTcpPort := UINT#0, DstAdr := '192.168.250.220',
             DstTcpPort := UINT#5020);
        Leer(Execute := FALSE, Socket := Sock, UnitIdentifier := USINT#1,
             ReadCmd := CmdRegs, ReadDat := RegsDat);
        Paso := 90;
    END_IF;
END_IF;

CASE Paso OF

  0: // conectar
     Conn(Execute := TRUE, SrcTcpPort := UINT#0, DstAdr := '192.168.250.220',
          DstTcpPort := UINT#5020, Socket => Sock);
     IF Conn.Done THEN
        Conn(Execute := FALSE, SrcTcpPort := UINT#0, DstAdr := '192.168.250.220',
             DstTcpPort := UINT#5020);
        Paso := 10;
     ELSIF Conn.Error THEN
        Conn(Execute := FALSE, SrcTcpPort := UINT#0, DstAdr := '192.168.250.220',
             DstTcpPort := UINT#5020);
        Paso := 90;
     END_IF;

  10: // leer 6 holding registers y deducir los coils
     Leer(Execute := TRUE, Socket := Sock, UnitIdentifier := USINT#1,
          ReadCmd := CmdRegs, ReadDat := RegsDat, TimeOut := UINT#10);
     IF Leer.Done THEN
        Leer(Execute := FALSE, Socket := Sock, UnitIdentifier := USINT#1,
             ReadCmd := CmdRegs, ReadDat := RegsDat);
        Latido_B := WORD_TO_UINT(RegsDat[0]);
        Latido_C := WORD_TO_UINT(RegsDat[1]);
        Est_B    := WORD_TO_UINT(RegsDat[2]);
        Est_C    := WORD_TO_UINT(RegsDat[3]);
	IF Est_C = UINT#3 THEN
    EIP_UR_OUT.OUT_ROBOT_REGISTER[33] := BYTE#16#01;
ELSIF Est_C = UINT#0 THEN
    EIP_UR_OUT.OUT_ROBOT_REGISTER[33] := BYTE#16#00;
END_IF;
        N_pers   := WORD_TO_UINT(RegsDat[4]);
        Latido_P := WORD_TO_UINT(RegsDat[5]);
        BARRERA_PARO  := (Est_B = UINT#2) OR (Est_B = UINT#3);
        BARRERA_AVISO := (Est_B = UINT#1);
        CARAS_PARO    := (Est_C = UINT#3) OR (Est_C = UINT#4);
        PARO_GLOBAL   := BARRERA_PARO OR CARAS_PARO;
        Datos_Validos := TRUE;
        Lecturas      := Lecturas + UINT#1;
        Fallo_com     := FALSE;
     ELSIF Leer.Error THEN
        Leer(Execute := FALSE, Socket := Sock, UnitIdentifier := USINT#1,
             ReadCmd := CmdRegs, ReadDat := RegsDat);
        Paso := 90;
     END_IF;

  90: // error: PARO y cerrar socket
     Fallo_com := TRUE;  Datos_Validos := FALSE;  PARO_GLOBAL := TRUE;
     Cls(Execute := TRUE, Socket := Sock);
     IF Cls.Done OR Cls.Error THEN
        Cls(Execute := FALSE, Socket := Sock);
        Paso := 95;
     END_IF;

  95: // espera 1 s y reintenta
     T_Reintento(IN := TRUE, PT := T#1S);
     IF T_Reintento.Q THEN
        T_Reintento(IN := FALSE);
        Paso := 0;
     END_IF;

ELSE
    Paso := 90;
END_CASE;

IF Paso <> 95 THEN
    T_Reintento(IN := FALSE);
END_IF;

Paso_ant     := Paso;
Lecturas_ant := Lecturas;



// ============================================================================
// 3. VIGILANCIA DE LATIDOS
// ============================================================================
Wd_P(IN := Datos_Validos AND (Latido_P = Latido_P_ant), PT := T#3S);
Wd_B(IN := Datos_Validos AND (Latido_B = Latido_B_ant), PT := T#3S);
Wd_C(IN := Datos_Validos AND (Latido_C = Latido_C_ant), PT := T#3S);
Latido_P_ant := Latido_P;
Latido_B_ant := Latido_B;
Latido_C_ant := Latido_C;

Fallo_Latido := Wd_P.Q OR Wd_B.Q OR Wd_C.Q;


// ============================================================================
// 4. PARO ENCLAVADO + REARME MANUAL
// ============================================================================
Paro_Activo := (NOT Datos_Validos) OR Fallo_com OR Fallo_Latido OR PARO_GLOBAL;

Rearme_Flanco(CLK := Pulsador_Rearme);

IF Paro_Activo THEN
    Paro_Enclavado := TRUE;
ELSIF Rearme_Flanco.Q THEN
    Paro_Enclavado := FALSE;
END_IF;

Marcha_Permitida := (NOT Paro_Enclavado) AND (NOT Paro_Activo);
Aviso_Naranja    := BARRERA_AVISO AND Datos_Validos AND (NOT Paro_Activo);
