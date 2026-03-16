; ============================================================
; Proyecto 1 - Reloj Digital  (Arquitectura FSM)
; Autor  : Angel21
; Fecha  : 14/03/2026
;
; ARQUITECTURA FSM:
;   Las ISRs SOLO detectan eventos y escriben flags en SRAM.
;   El Main Loop lee los flags, los limpia y ejecuta la
;   transicion de estado correspondiente.
;   Esto elimina problemas de rango de branches y hace el
;   codigo facil de mantener.
;
; PINOUT:
;   PB0 (D8)  = Boton MODO            (entrada, pull-up)
;   PB1 (D9)  = LED Config. Hora      (salida)
;   PB2 (D10) = LED Config. Fecha     (salida)
;   PB3 (D11) = BUZZER alarma         (salida)
;   PB4 (D12) = Boton Disp2 Down      (entrada, pull-up)
;   PB5 (D13) = LED Sirena/Config     (salida)
;
;   PC0 (A0)  = Boton Disp1 Down      (entrada, pull-up)
;   PC1 (A1)  = Boton Disp1 Up        (entrada, pull-up)
;   PC2 (A2)  = Transistor Display HH_tens / DD_tens
;   PC3 (A3)  = Transistor Display HH_units/ DD_units
;   PC4 (A4)  = Transistor Display MM_tens / MES_tens
;   PC5 (A5)  = Transistor Display MM_units/ MES_units
;
;   PD0-PD6   = Segmentos a-g
;   PD7 (D7)  = Boton Disp2 Up        (entrada, pull-up)
;
; ESTADOS FSM:
;   0 = HORA          -> muestra HH:MM corriendo
;   1 = FECHA         -> muestra DD/MM
;   2 = CFG_HORA      -> editar HH:MM  (D9 parpadea, D13 parpadea)
;   3 = CFG_FECHA     -> editar DD/MM  (D10 parpadea, D13 parpadea)
;   4 = CFG_ALARMA    -> editar alarma HH:MM (D9+D10 parpadean, D13 parpadea)
;   5 = APAGAR_ALARMA -> apaga alarma/buzzer (D13 fijo)
;
; EVENTOS (ev_flags, 1 byte en SRAM):
;   bit0 = EV_MODO    (boton D8 presionado)
;   bit1 = EV_UP2     (boton D7  presionado -> sube HH o DD)
;   bit2 = EV_DOWN2   (boton D12 presionado -> baja HH o DD)
;   bit3 = EV_UP1     (boton A1  presionado -> sube MM o MES)
;   bit4 = EV_DOWN1   (boton A0  presionado -> baja MM o MES)
;   bit5 = EV_SECOND  (paso 1 segundo, puesto por Timer0)
; ============================================================

.include "m328PBdef.inc"

; ============================================================
; CONSTANTES DE ESTADO Y EVENTOS
; ============================================================
.equ STATE_HORA          = 0
.equ STATE_FECHA         = 1
.equ STATE_CFG_HORA      = 2
.equ STATE_CFG_FECHA     = 3
.equ STATE_CFG_ALARMA    = 4
.equ STATE_APAGAR_ALARMA = 5
.equ STATE_MAX           = 5

.equ EV_MODO   = 0
.equ EV_UP2    = 1
.equ EV_DOWN2  = 2
.equ EV_UP1    = 3
.equ EV_DOWN1  = 4
.equ EV_SECOND = 5

; ============================================================
; REGISTROS
; ============================================================
.def temp         = r16   ; scratch general
.def ev           = r17   ; snapshot de eventos (main loop)
.def min_units    = r18   ; minutos unidades (0-9)
.def timer_count  = r19   ; overflows Timer0 (61 = 1 seg)
.def last_pinc    = r20   ; ultimo estado PINC
.def display_flag = r21   ; indice display MUX (0-3)
.def min_tens     = r22   ; minutos decenas (0-5)
.def hour_units   = r23   ; horas unidades  (0-9)
.def hour_tens    = r24   ; horas decenas   (0-2)
.def state        = r25   ; estado FSM actual
; r2 = sec_units   (bajo: solo clr/inc/cp)
; r3 = sec_tens    (bajo: solo clr/inc/cp)

; ============================================================
; SRAM
; ============================================================
.dseg
ev_flags:      .byte 1   ; flags de eventos (bits segun .equ arriba)
blink_count:   .byte 1   ; contador overflows para parpadeo (~5 x 16ms = 80ms)
blink_state:   .byte 1   ; 0=apagado 1=encendido
day_units:     .byte 1   ; dia unidades
day_tens:      .byte 1   ; dia decenas
month_units:   .byte 1   ; mes unidades
month_tens:    .byte 1   ; mes decenas
alarm_ht:      .byte 1   ; alarma hora decenas
alarm_hu:      .byte 1   ; alarma hora unidades
alarm_mt:      .byte 1   ; alarma minutos decenas
alarm_mu:      .byte 1   ; alarma minutos unidades
alarm_on:      .byte 1   ; 0=off 1=on
mode_lock:     .byte 1   ; debounce modo: Timer0 decrementa, ISR bloquea si >0
pb4_lock:      .byte 1   ; debounce PB4
last_pinb:     .byte 1   ; estado anterior PINB
pd7_lock:      .byte 1   ; debounce PD7
pc0_lock:      .byte 1   ; debounce PC0
pc1_lock:      .byte 1   ; debounce PC1
last_pinc2:    .byte 1   ; estado anterior PINC (backup)
last_pind:     .byte 1   ; estado anterior PIND

; ============================================================
; VECTORES
; ============================================================
.cseg

.org 0x0000
    rjmp RESET

.org 0x0006        ; PCINT0: PB0=Modo, PB4=Down2
    rjmp ISR_PCINT0

.org 0x0008        ; PCINT1: PC0=Down1, PC1=Up1
    rjmp ISR_PCINT1

.org 0x000A        ; PCINT2: PD7=Up2
    rjmp ISR_PCINT2

.org 0x001A        ; Timer1 Compare A: multiplexado
    rjmp ISR_TIMER1_COMPA

.org 0x0020        ; Timer0 Overflow: tiempo + blink
    rjmp ISR_TIMER0_OVF

; ============================================================
; TABLAS EN FLASH
; ============================================================
.org 0x0100
table7seg:
    .DB 0x3F, 0x0A, 0x5D, 0x5B, 0x6A, 0x73, 0x77, 0x1A, 0x7F, 0x7A

.org 0x0108
days_per_month:
    .DB 0, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31, 0

; ============================================================
; RESET
; ============================================================
.org 0x0120
RESET:
    ldi temp, 0x00
    sts UCSR0B, temp

    ldi temp, HIGH(RAMEND)
    out SPH, temp
    ldi temp, LOW(RAMEND)
    out SPL, temp

    ; Registros
    clr r2
    clr r3
    clr min_units
    clr min_tens
    clr hour_units
    clr hour_tens
    clr timer_count
    clr display_flag
    clr state
    ldi last_pinc, 0xFF

    ; SRAM
    ldi temp, 0x00
    sts ev_flags,    temp
    sts blink_count, temp
    sts blink_state, temp
    sts day_tens,    temp
    sts month_tens,  temp
    sts alarm_ht,    temp
    sts alarm_hu,    temp
    sts alarm_mt,    temp
    sts alarm_mu,    temp
    sts alarm_on,    temp
    sts mode_lock,   temp
    sts pb4_lock,    temp
    sts pd7_lock,    temp
    sts pc0_lock,    temp
    sts pc1_lock,    temp
    ldi temp, 0xFF
    sts last_pinb,   temp
    sts last_pind,   temp
    ldi temp, 0xFF
    ldi temp, 0x01
    sts day_units,   temp
    sts month_units, temp

    ; PORTB: PB0,PB4 entradas pull-up | PB1,PB2,PB3,PB5 salidas
    ldi temp, 0b00101110
    out DDRB, temp
    ldi temp, 0b00010001    ; pull-up PB0, PB4
    out PORTB, temp

    ; PORTC: PC0,PC1 entradas pull-up | PC2-PC5 salidas
    ldi temp, 0b00111100
    out DDRC, temp
    ldi temp, 0b00000011    ; pull-up PC0, PC1
    out PORTC, temp

    ; PORTD: PD0-PD6 salidas | PD7 entrada pull-up
    ldi temp, 0b01111111
    out DDRD, temp
    ldi temp, 0b10000000    ; pull-up PD7
    out PORTD, temp

    ; Timer0: Prescaler 1024 -> overflow ~16.384ms -> 61 = 1 seg
    ldi temp, (1<<CS02)|(1<<CS00)
    out TCCR0B, temp
    ldi temp, (1<<TOIE0)
    sts TIMSK0, temp

    ; Timer1: CTC Prescaler 8, OCR1A=9999 -> 200Hz -> 50Hz/display
    ldi temp, 0x00
    sts TCCR1A, temp
    ldi temp, (1<<WGM12)|(1<<CS11)
    sts TCCR1B, temp
    ldi temp, HIGH(9999)
    sts OCR1AH, temp
    ldi temp, LOW(9999)
    sts OCR1AL, temp
    ldi temp, (1<<OCIE1A)
    sts TIMSK1, temp

    ; PCINT
    ldi temp, (1<<PCIE0)|(1<<PCIE1)|(1<<PCIE2)
    sts PCICR, temp
    ldi temp, (1<<PCINT0)|(1<<PCINT4)   ; PB0, PB4
    sts PCMSK0, temp
    ldi temp, (1<<PCINT8)|(1<<PCINT9)   ; PC0, PC1
    sts PCMSK1, temp
    ldi temp, (1<<PCINT23)              ; PD7
    sts PCMSK2, temp

    sei

; ============================================================
; MAIN LOOP - MAQUINA DE ESTADOS FINITOS
; ============================================================
; Cada iteracion:
;   1. Leer y limpiar ev_flags atomicamente
;   2. Despachar al handler del estado actual
; ============================================================
MAIN_LOOP:
    ; Leer eventos atomicamente
    cli
    lds ev, ev_flags
    ldi temp, 0x00
    sts ev_flags, temp
    sei

    tst ev
    breq MAIN_LOOP      ; sin eventos -> esperar

    ; Despachar segun estado
    cpi state, STATE_HORA
    breq FSM_HORA
    cpi state, STATE_FECHA
    breq FSM_FECHA
    cpi state, STATE_CFG_HORA
    breq FSM_CFG_HORA
    cpi state, STATE_CFG_FECHA
    brne FSM_DISPATCH2
    rjmp FSM_CFG_FECHA
FSM_DISPATCH2:
    cpi state, STATE_CFG_ALARMA
    brne FSM_DISPATCH3
    rjmp FSM_CFG_ALARMA
FSM_DISPATCH3:
    rjmp FSM_APAGAR_ALARMA

; ------------------------------------------------------------
; ESTADO 0: HORA
; Muestra HH:MM. D13 ON fijo.
; EV_MODO -> FECHA
; EV_SECOND -> (tiempo ya actualizado por Timer0)
; ------------------------------------------------------------
FSM_HORA:
    sbrs ev, EV_MODO
    rjmp MAIN_LOOP
    ; Si buzzer sonando -> apagar alarma y quedar en HORA
    in temp, PORTB
    sbrc temp, 3            ; PB3=0 -> buzzer off -> ir a FECHA normalmente
    rjmp HORA_APAGAR_ALARMA
    ldi state, STATE_FECHA
    rcall UPDATE_LEDS
    rjmp MAIN_LOOP
HORA_APAGAR_ALARMA:
    ldi temp, 0
    sts alarm_on, temp
    in temp, PORTB
    andi temp, 0b11110111   ; PB3=0 apagar buzzer
    out PORTB, temp
    ; Quedarse en HORA
    rcall UPDATE_LEDS
    rjmp MAIN_LOOP

; ------------------------------------------------------------
; ESTADO 1: FECHA
; Muestra DD/MM. D13 ON fijo.
; EV_MODO -> CFG_HORA
; ------------------------------------------------------------
FSM_FECHA:
    sbrs ev, EV_MODO
    rjmp MAIN_LOOP
    ldi state, STATE_CFG_HORA
    rcall UPDATE_LEDS
    rjmp MAIN_LOOP

; ------------------------------------------------------------
; ESTADO 2: CFG_HORA
; Editar HH:MM. D9 parpadea. D13 parpadea.
; EV_MODO   -> CFG_FECHA
; EV_UP2    -> INC_HOURS
; EV_DOWN2  -> DEC_HOURS
; EV_UP1    -> INC_MINUTES
; EV_DOWN1  -> DEC_MINUTES
; ------------------------------------------------------------
FSM_CFG_HORA:
    sbrc ev, EV_MODO
    rjmp CFG_HORA_MODO
    sbrc ev, EV_UP2
    rjmp CFG_HORA_UP2
    sbrc ev, EV_DOWN2
    rjmp CFG_HORA_DOWN2
    sbrc ev, EV_UP1
    rjmp CFG_HORA_UP1
    sbrc ev, EV_DOWN1
    rjmp CFG_HORA_DOWN1
    rjmp MAIN_LOOP

CFG_HORA_MODO:
    ldi state, STATE_CFG_FECHA
    rcall UPDATE_LEDS
    rjmp MAIN_LOOP
CFG_HORA_UP2:
    rcall INC_HOURS
    rjmp MAIN_LOOP
CFG_HORA_DOWN2:
    rcall DEC_HOURS
    rjmp MAIN_LOOP
CFG_HORA_UP1:
    rcall INC_MINUTES
    rjmp MAIN_LOOP
CFG_HORA_DOWN1:
    rcall DEC_MINUTES
    rjmp MAIN_LOOP

; ------------------------------------------------------------
; ESTADO 3: CFG_FECHA
; Editar DD/MM. D10 parpadea. D13 parpadea.
; EV_MODO   -> CFG_ALARMA
; EV_UP2    -> INC_DAY
; EV_DOWN2  -> DEC_DAY
; EV_UP1    -> INC_MONTH
; EV_DOWN1  -> DEC_MONTH
; ------------------------------------------------------------
FSM_CFG_FECHA:
    sbrc ev, EV_MODO
    rjmp CFG_FECHA_MODO
    sbrc ev, EV_UP2
    rjmp CFG_FECHA_UP2
    sbrc ev, EV_DOWN2
    rjmp CFG_FECHA_DOWN2
    sbrc ev, EV_UP1
    rjmp CFG_FECHA_UP1
    sbrc ev, EV_DOWN1
    rjmp CFG_FECHA_DOWN1
    rjmp MAIN_LOOP

CFG_FECHA_MODO:
    ldi state, STATE_CFG_ALARMA
    rcall UPDATE_LEDS
    rjmp MAIN_LOOP
CFG_FECHA_UP2:
    rcall INC_DAY
    rjmp MAIN_LOOP
CFG_FECHA_DOWN2:
    rcall DEC_DAY
    rjmp MAIN_LOOP
CFG_FECHA_UP1:
    rcall INC_MONTH
    rjmp MAIN_LOOP
CFG_FECHA_DOWN1:
    rcall DEC_MONTH
    rjmp MAIN_LOOP

; ------------------------------------------------------------
; ESTADO 4: CFG_ALARMA
; Editar alarma HH:MM. D9+D10 parpadean. D13 parpadea.
; EV_MODO   -> APAGAR_ALARMA
; EV_UP2    -> INC_ALARM_HOURS
; EV_DOWN2  -> DEC_ALARM_HOURS
; EV_UP1    -> INC_ALARM_MINS
; EV_DOWN1  -> DEC_ALARM_MINS
; ------------------------------------------------------------
FSM_CFG_ALARMA:
    sbrc ev, EV_MODO
    rjmp CFG_ALARMA_MODO
    sbrc ev, EV_UP2
    rjmp CFG_ALARMA_UP2
    sbrc ev, EV_DOWN2
    rjmp CFG_ALARMA_DOWN2
    sbrc ev, EV_UP1
    rjmp CFG_ALARMA_UP1
    sbrc ev, EV_DOWN1
    rjmp CFG_ALARMA_DOWN1
    rjmp MAIN_LOOP

CFG_ALARMA_MODO:
    ; Confirmar configuracion: activar alarma y volver a HORA
    ldi temp, 1
    sts alarm_on, temp
    ldi state, STATE_HORA
    rcall UPDATE_LEDS
    rjmp MAIN_LOOP
CFG_ALARMA_UP2:
    rcall INC_ALARM_HOURS
    rjmp MAIN_LOOP
CFG_ALARMA_DOWN2:
    rcall DEC_ALARM_HOURS
    rjmp MAIN_LOOP
CFG_ALARMA_UP1:
    rcall INC_ALARM_MINS
    rjmp MAIN_LOOP
CFG_ALARMA_DOWN1:
    rcall DEC_ALARM_MINS
    rjmp MAIN_LOOP

; ------------------------------------------------------------
; ESTADO 5: APAGAR_ALARMA
; Acceso manual para apagar alarma desde el ciclo de modos.
; Apaga alarma y buzzer. D13 ON fijo.
; EV_MODO -> HORA
; ------------------------------------------------------------
FSM_APAGAR_ALARMA:
    sbrs ev, EV_MODO
    rjmp MAIN_LOOP
    ; Apagar alarma y buzzer
    ldi temp, 0
    sts alarm_on, temp
    in temp, PORTB
    andi temp, 0b11110111   ; PB3=0 buzzer off
    out PORTB, temp
    ldi state, STATE_HORA
    rcall UPDATE_LEDS
    rjmp MAIN_LOOP

; ============================================================
; UPDATE_LEDS - Actualizar LEDs al entrar a un estado
; Regla:
;   HORA, FECHA, APAGAR_ALARMA -> D13 ON fijo, D9/D10 OFF
;   CFG_HORA                   -> D9 ON fijo, D13 ON fijo, D10 OFF
;   CFG_FECHA                  -> D10 ON fijo, D13 ON fijo, D9 OFF
;   CFG_ALARMA                 -> D13 ON fijo, D9/D10 OFF
;   (En todos los CFG, Timer0 hace parpadear D13)
; ============================================================
UPDATE_LEDS:
    ; D13(PB5) siempre ON al entrar a cualquier estado
    ; D9 ON fijo en CFG_HORA, D10 ON fijo en CFG_FECHA
    in temp, PORTB
    andi temp, 0b11011001   ; limpiar D9, D10, D13
    ori temp, (1<<5)        ; D13 siempre ON al entrar
    cpi state, STATE_CFG_HORA
    brne UL_CHK_FECHA
    ori temp, (1<<1)        ; D9 ON
    rjmp UL_DONE
UL_CHK_FECHA:
    cpi state, STATE_CFG_FECHA
    brne UL_DONE
    ori temp, (1<<2)        ; D10 ON
UL_DONE:
    out PORTB, temp
    ret

; ============================================================
; ISR TIMER1 COMPARE A - Multiplexado 4 displays (5ms/display)
; ============================================================
; display_flag: 0=A2, 1=A3, 2=A4, 3=A5
; Segun estado:
;   HORA, CFG_HORA, APAGAR_ALARMA -> HH:MM
;   FECHA, CFG_FECHA               -> DD/MM
;   CFG_ALARMA                     -> alarma HH:MM
; ============================================================
ISR_TIMER1_COMPA:
    push temp
    in temp, SREG
    push temp
    push ZH
    push ZL
    push r24
    push r25
    push r26

    ; Apagar transistores PC2-PC5
    in temp, PORTC
    andi temp, 0b11000011
    out PORTC, temp

    ; En CFG_HORA y CFG_FECHA: parpadear displays con blink_state
    mov r26, state
    cpi r26, STATE_CFG_HORA
    breq MUX_CHK_BLINK
    cpi r26, STATE_CFG_FECHA
    brne MUX_NO_BLINK
MUX_CHK_BLINK:
    lds r26, blink_state
    tst r26
    brne MUX_NO_BLINK       ; blink=1 -> mostrar displays normalmente
    rjmp MUX_END            ; blink=0 -> displays apagados
MUX_NO_BLINK:
    mov r26, state

    cpi display_flag, 0
    breq MUX_D0
    cpi display_flag, 1
    breq MUX_D1
    cpi display_flag, 2
    breq MUX_D2
    rjmp MUX_D3

; ---- Display 0: A2 -> HH_tens / DD_tens / alarm_ht ----
MUX_D0:
    cpi r26, STATE_FECHA
    breq MD0_FECHA
    cpi r26, STATE_CFG_FECHA
    breq MD0_FECHA
    cpi r26, STATE_CFG_ALARMA
    breq MD0_ALARMA
    mov r24, hour_tens
    rjmp MD0_SHOW
MD0_FECHA:
    lds r24, day_tens
    rjmp MD0_SHOW
MD0_ALARMA:
    lds r24, alarm_ht
MD0_SHOW:
    rcall MUX_DIGIT
    in r24, PORTC
    ori r24, 0b00000100     ; PC2=1 (A2)
    out PORTC, r24
    rjmp MUX_NEXT

; ---- Display 1: A3 -> HH_units / DD_units / alarm_hu ----
MUX_D1:
    cpi r26, STATE_FECHA
    breq MD1_FECHA
    cpi r26, STATE_CFG_FECHA
    breq MD1_FECHA
    cpi r26, STATE_CFG_ALARMA
    breq MD1_ALARMA
    mov r24, hour_units
    rjmp MD1_SHOW
MD1_FECHA:
    lds r24, day_units
    rjmp MD1_SHOW
MD1_ALARMA:
    lds r24, alarm_hu
MD1_SHOW:
    rcall MUX_DIGIT
    in r24, PORTC
    ori r24, 0b00001000     ; PC3=1 (A3)
    out PORTC, r24
    rjmp MUX_NEXT

; ---- Display 2: A4 -> MM_tens / MES_tens / alarm_mt ----
MUX_D2:
    cpi r26, STATE_FECHA
    breq MD2_FECHA
    cpi r26, STATE_CFG_FECHA
    breq MD2_FECHA
    cpi r26, STATE_CFG_ALARMA
    breq MD2_ALARMA
    mov r24, min_tens
    rjmp MD2_SHOW
MD2_FECHA:
    lds r24, month_tens
    rjmp MD2_SHOW
MD2_ALARMA:
    lds r24, alarm_mt
MD2_SHOW:
    rcall MUX_DIGIT
    in r24, PORTC
    ori r24, 0b00010000     ; PC4=1 (A4)
    out PORTC, r24
    rjmp MUX_NEXT

; ---- Display 3: A5 -> MM_units / MES_units / alarm_mu ----
MUX_D3:
    cpi r26, STATE_FECHA
    breq MD3_FECHA
    cpi r26, STATE_CFG_FECHA
    breq MD3_FECHA
    cpi r26, STATE_CFG_ALARMA
    breq MD3_ALARMA
    mov r24, min_units
    rjmp MD3_SHOW
MD3_FECHA:
    lds r24, month_units
    rjmp MD3_SHOW
MD3_ALARMA:
    lds r24, alarm_mu
MD3_SHOW:
    rcall MUX_DIGIT
    in r24, PORTC
    ori r24, 0b00100000     ; PC5=1 (A5)
    out PORTC, r24

MUX_NEXT:
    inc display_flag
    cpi display_flag, 4
    brne MUX_END
    clr display_flag

MUX_END:
    pop r26
    pop r25
    pop r24
    pop ZL
    pop ZH
    pop temp
    out SREG, temp
    pop temp
    reti

; Subrutina: r24=digito -> PORTD (PD7 siempre 1 = pull-up boton D7)
MUX_DIGIT:
    ldi ZH, HIGH(table7seg<<1)
    ldi ZL, LOW(table7seg<<1)
    add ZL, r24
    ldi r25, 0
    adc ZH, r25
    lpm r25, Z
    andi r25, 0b01111111    ; solo PD0-PD6
    ori r25, 0b10000000     ; PD7=1 pull-up
    out PORTD, r25
    ret

; ============================================================
; ISR TIMER0 OVERFLOW - Conteo + Blink + Check Alarma
; ============================================================
; SOLO escribe flags y registros de tiempo.
; No hay logica de estado aqui.
; ============================================================
ISR_TIMER0_OVF:
    push temp
    in temp, SREG
    push temp

    ; ---- Parpadeo LEDs (blink cada 5 overflows = ~82ms) ----
    lds temp, blink_count
    inc temp
    cpi temp, 5
    brne BLINK_STORE
    ldi temp, 0
    sts blink_count, temp
    ; Toggle blink_state y aplicar a LEDs de config
    lds temp, blink_state
    tst temp
    breq BLINK_ON
    ; blink_state=1 -> apagar
    ldi temp, 0
    sts blink_state, temp
    rcall BLINK_APPLY
    rjmp BLINK_DONE
BLINK_ON:
    ldi temp, 1
    sts blink_state, temp
    rcall BLINK_APPLY
    rjmp BLINK_DONE
BLINK_STORE:
    sts blink_count, temp
BLINK_DONE:

    ; ---- Decrementar locks de debounce ----
    lds temp, mode_lock
    tst temp
    breq T0_L1
    dec temp
    sts mode_lock, temp
T0_L1:
    lds temp, pb4_lock
    tst temp
    breq T0_L2
    dec temp
    sts pb4_lock, temp
T0_L2:
    lds temp, pd7_lock
    tst temp
    breq T0_L3
    dec temp
    sts pd7_lock, temp
T0_L3:
    lds temp, pc0_lock
    tst temp
    breq T0_L4
    dec temp
    sts pc0_lock, temp
T0_L4:
    lds temp, pc1_lock
    tst temp
    breq T0_NO_LOCK
    dec temp
    sts pc1_lock, temp
T0_NO_LOCK:

    ; ---- Conteo de tiempo ----
    inc timer_count
    cpi timer_count, 61
    brsh T0_SECOND
    rjmp T0_END
T0_SECOND:

    clr timer_count

    inc r2                  ; sec_units++
    ldi temp, 10
    cp r2, temp
    brsh T0_SEC_OVF
    rjmp T0_END
T0_SEC_OVF:
    clr r2
    inc r3                  ; sec_tens++
    ldi temp, 6
    cp r3, temp
    brsh T0_MIN             ; >= 6 -> procesar minuto
    rjmp T0_END
T0_MIN:
    clr r3                  ; -> 1 minuto completo

    ; Incrementar minutos
    inc min_units
    cpi min_units, 10
    brlo T0_CHK_ALARM
    clr min_units
    inc min_tens
    cpi min_tens, 6
    brlo T0_CHK_ALARM
    clr min_tens

    ; Incrementar horas
    inc hour_units
    cpi hour_units, 10
    brlo T0_CHK_24
    clr hour_units
    inc hour_tens
T0_CHK_24:
    cpi hour_tens, 2
    brne T0_CHK_ALARM
    cpi hour_units, 4
    brne T0_CHK_ALARM
    clr hour_units
    clr hour_tens

T0_CHK_ALARM:
    ; Verificar alarma usando temp para las comparaciones
    lds temp, alarm_on
    tst temp
    breq T0_END
    lds temp, alarm_ht
    cp temp, hour_tens
    brne T0_END
    lds temp, alarm_hu
    cp temp, hour_units
    brne T0_END
    lds temp, alarm_mt
    cp temp, min_tens
    brne T0_END
    lds temp, alarm_mu
    cp temp, min_units
    brne T0_END
    ; Coincide -> encender buzzer (ya estamos en ISR con sei deshabilitado)
    in temp, PORTB
    ori temp, (1<<3)
    out PORTB, temp         ; dentro de ISR, PCINT0 se encola pero no se ejecuta hasta reti
    ; Poner evento para que FSM lo maneje si quiere
    lds temp, ev_flags
    ori temp, (1<<EV_SECOND)
    sts ev_flags, temp

T0_END:
    pop temp
    out SREG, temp
    pop temp
    reti

; ============================================================
; BLINK_APPLY - Aplica estado de parpadeo a PORTB
; Llamada desde ISR_TIMER0_OVF (temp ya pusheado).
; Usa r26 como scratch (push/pop).
;
; Logica:
;   Estados 0,1,5 (no-CFG): D13 siempre ON, sin parpadear nunca
;   CFG_HORA    blink=1: D9+D13 ON   | blink=0: D9+D13 OFF
;   CFG_FECHA   blink=1: D10+D13 ON  | blink=0: D10+D13 OFF
;   CFG_ALARMA  blink=1: D13 ON      | blink=0: D13 OFF
; ============================================================
BLINK_APPLY:
    ; D13(PB5): parpadea en HORA/FECHA/APAGAR_ALARMA, fijo ON en CFG
    ; D9(PB1) : fijo ON en CFG_HORA
    ; D10(PB2): fijo ON en CFG_FECHA
    in temp, PORTB
    andi temp, 0b11011001   ; limpiar D9(PB1), D10(PB2), D13(PB5)

    cpi state, STATE_CFG_HORA
    brne BA_CHK_CFG_FECHA
    ; CFG_HORA: D9 ON fijo + D13 ON fijo
    ori temp, (1<<1)|(1<<5)
    rjmp BA_APPLY

BA_CHK_CFG_FECHA:
    cpi state, STATE_CFG_FECHA
    brne BA_CHK_CFG_ALARMA
    ; CFG_FECHA: D10 ON fijo + D13 ON fijo
    ori temp, (1<<2)|(1<<5)
    rjmp BA_APPLY

BA_CHK_CFG_ALARMA:
    cpi state, STATE_CFG_ALARMA
    brne BA_BLINK_D13
    ; CFG_ALARMA: solo D13 ON fijo
    ori temp, (1<<5)
    rjmp BA_APPLY

BA_BLINK_D13:
    ; HORA / FECHA / APAGAR_ALARMA: D13 parpadea
    lds r26, blink_state
    tst r26
    breq BA_APPLY           ; blink=0 -> D13 OFF
    ori temp, (1<<5)        ; blink=1 -> D13 ON

BA_APPLY:
    out PORTB, temp
    ret

; ============================================================
; ISR PCINT0 - PB0 (Modo) y PB4 (Down2)
; SOLO detecta falling edge y pone flag en ev_flags
; ============================================================
ISR_PCINT0:
    push temp
    in temp, SREG
    push temp
    push r17
    push r26

    in r17, PINB            ; estado actual de PORTB
    lds r26, last_pinb      ; estado anterior de PORTB
    sts last_pinb, r17      ; actualizar inmediatamente

    ; Ignorar si el disparo fue solo por toggle de PB5 (LED D13)
    ; XOR prev y curr: si solo bit5 cambio -> salir
    mov temp, r26
    eor temp, r17           ; temp = bits que cambiaron
    andi temp, 0b11011111   ; enmascarar PB5
    breq PCINT0_EXIT        ; si nada mas cambio -> salir

    ; PB0 (D8, Modo): falling edge (prev=1, curr=0) Y lock libre
    sbrs r26, 0             ; si prev.0=0, no habia flanco -> saltar
    rjmp PCINT0_CHK_PB4
    sbrc r17, 0             ; si curr.0=1, no hay flanco -> saltar
    rjmp PCINT0_CHK_PB4
    lds temp, mode_lock
    tst temp
    brne PCINT0_CHK_PB4     ; lock activo -> ignorar
    ldi temp, 10            ; 10 x 16ms = ~160ms debounce
    sts mode_lock, temp
    lds temp, ev_flags
    ori temp, (1<<EV_MODO)
    sts ev_flags, temp

PCINT0_EXIT:
PCINT0_CHK_PB4:
    ; PB4 (D12, Down2): falling edge (prev=1, curr=0) Y lock libre
    sbrs r26, 4             ; si prev.4=0 -> saltar
    rjmp PCINT0_DONE
    sbrc r17, 4             ; si curr.4=1 -> saltar
    rjmp PCINT0_DONE
    lds temp, pb4_lock
    tst temp
    brne PCINT0_DONE
    ldi temp, 10
    sts pb4_lock, temp
    lds temp, ev_flags
    ori temp, (1<<EV_DOWN2)
    sts ev_flags, temp

PCINT0_DONE:
    pop r26
    pop r17
    pop temp
    out SREG, temp
    pop temp
    reti

; ============================================================
; ISR PCINT1 - PC0 (Down1) y PC1 (Up1)
; ============================================================
ISR_PCINT1:
    push temp
    in temp, SREG
    push temp
    push r17

    in r17, PINC            ; estado actual de PORTC
    ; Usar last_pinc (registro) como estado anterior
    ; last_pinc = r20, ya definido globalmente

    ; PC1 (A1, Up1): falling edge (prev=1, curr=0) Y lock libre
    sbrs last_pinc, 1       ; si prev.1=0 -> saltar
    rjmp PCINT1_CHK_PC0
    sbrc r17, 1             ; si curr.1=1 -> saltar
    rjmp PCINT1_CHK_PC0
    lds temp, pc1_lock
    tst temp
    brne PCINT1_CHK_PC0
    ldi temp, 10
    sts pc1_lock, temp
    lds temp, ev_flags
    ori temp, (1<<EV_UP1)
    sts ev_flags, temp

PCINT1_CHK_PC0:
    ; PC0 (A0, Down1): falling edge (prev=1, curr=0) Y lock libre
    sbrs last_pinc, 0       ; si prev.0=0 -> saltar
    rjmp PCINT1_DONE
    sbrc r17, 0             ; si curr.0=1 -> saltar
    rjmp PCINT1_DONE
    lds temp, pc0_lock
    tst temp
    brne PCINT1_DONE
    ldi temp, 10
    sts pc0_lock, temp
    lds temp, ev_flags
    ori temp, (1<<EV_DOWN1)
    sts ev_flags, temp

PCINT1_DONE:
    mov last_pinc, r17      ; actualizar estado anterior

    pop r17
    pop temp
    out SREG, temp
    pop temp
    reti

; ============================================================
; ISR PCINT2 - PD7 (Up2)
; ============================================================
ISR_PCINT2:
    push temp
    in temp, SREG
    push temp
    push r17
    push r26

    in r17, PIND            ; estado actual de PORTD
    lds r26, last_pind      ; estado anterior de PORTD
    sts last_pind, r17      ; actualizar inmediatamente

    ; PD7 (D7, Up2): falling edge (prev=1, curr=0) Y lock libre
    sbrs r26, 7             ; si prev.7=0 -> saltar
    rjmp PCINT2_DONE
    sbrc r17, 7             ; si curr.7=1 -> saltar
    rjmp PCINT2_DONE
    lds temp, pd7_lock
    tst temp
    brne PCINT2_DONE
    ldi temp, 10
    sts pd7_lock, temp
    lds temp, ev_flags
    ori temp, (1<<EV_UP2)
    sts ev_flags, temp

PCINT2_DONE:
    pop r26
    pop r17
    pop temp
    out SREG, temp
    pop temp
    reti

; ============================================================
; SUBRUTINAS INC/DEC
; Todas usan solo temp (r16). No tocan ev ni state.
; INC/DEC_HOURS modifican hour_units(r23) y hour_tens(r24).
; ============================================================

INC_MINUTES:
    inc min_units
    cpi min_units, 10
    brne IM_DONE
    clr min_units
    inc min_tens
    cpi min_tens, 6
    brne IM_DONE
    clr min_tens
IM_DONE:
    ret

DEC_MINUTES:
    tst min_units
    breq DM_BORROW
    dec min_units
    ret
DM_BORROW:
    tst min_tens
    breq DM_WRAP
    dec min_tens
    ldi min_units, 9
    ret
DM_WRAP:
    ldi min_tens, 5
    ldi min_units, 9
    ret

INC_HOURS:
    inc hour_units
    cpi hour_units, 10
    brne IH_CHK24
    clr hour_units
    inc hour_tens
IH_CHK24:
    cpi hour_tens, 2
    brne IH_DONE
    cpi hour_units, 4
    brne IH_DONE
    clr hour_units
    clr hour_tens
IH_DONE:
    ret

DEC_HOURS:
    tst hour_units
    breq DH_BORROW
    dec hour_units
    ret
DH_BORROW:
    tst hour_tens
    breq DH_WRAP
    dec hour_tens
    ldi hour_units, 9
    ret
DH_WRAP:
    ldi hour_tens, 2
    ldi hour_units, 3
    ret

INC_DAY:
    push r26
    push r27
    lds r26, day_units
    inc r26
    cpi r26, 10
    brne INC_DAY_CHK
    ldi r26, 0
    lds r27, day_tens
    inc r27
    sts day_tens, r27
INC_DAY_CHK:
    sts day_units, r26
    rcall CLAMP_DAY
    ; Asegurar dia >= 01
    lds r26, day_tens
    tst r26
    brne INC_DAY_DONE
    lds r26, day_units
    tst r26
    brne INC_DAY_DONE
    ldi r26, 1
    sts day_units, r26
INC_DAY_DONE:
    pop r27
    pop r26
    ret

DEC_DAY:
    push r26
    push r27
    lds r26, day_units
    tst r26
    breq DEC_DAY_BORROW
    dec r26
    tst r26
    brne DEC_DAY_SAVE_U
    lds r27, day_tens
    tst r27
    breq DEC_DAY_WRAP
    dec r27
    sts day_tens, r27
    ldi r26, 9
    rjmp DEC_DAY_SAVE_U
DEC_DAY_BORROW:
    lds r27, day_tens
    tst r27
    breq DEC_DAY_WRAP
    dec r27
    sts day_tens, r27
    ldi r26, 9
    rjmp DEC_DAY_SAVE_U
DEC_DAY_WRAP:
    rcall GET_MAX_DAYS      ; r26 = max dias del mes
    rcall SPLIT_BYTE        ; r27=decenas r26=unidades
    sts day_tens, r27
DEC_DAY_SAVE_U:
    sts day_units, r26
    pop r27
    pop r26
    ret

INC_MONTH:
    push r26
    lds r26, month_units
    inc r26
    cpi r26, 10
    brne INC_MONTH_CHK
    ldi r26, 0
    sts month_units, r26
    lds r26, month_tens
    inc r26
    sts month_tens, r26
    rjmp INC_MONTH_WRAP
INC_MONTH_CHK:
    sts month_units, r26
INC_MONTH_WRAP:
    ; Si mes > 12 -> 01
    lds r26, month_tens
    cpi r26, 1
    brne INC_MONTH_OK
    lds r26, month_units
    cpi r26, 3
    brne INC_MONTH_OK
    ldi r26, 0
    sts month_tens, r26
    ldi r26, 1
    sts month_units, r26
INC_MONTH_OK:
    rcall CLAMP_DAY
    pop r26
    ret

DEC_MONTH:
    push r26
    lds r26, month_units
    tst r26
    breq DEC_MONTH_BORROW
    dec r26
    tst r26
    brne DEC_MONTH_SAVE
    lds r26, month_tens
    tst r26
    breq DEC_MONTH_WRAP
    dec r26
    sts month_tens, r26
    ldi r26, 9
    rjmp DEC_MONTH_SAVE
DEC_MONTH_BORROW:
    lds r26, month_tens
    tst r26
    breq DEC_MONTH_WRAP
    dec r26
    sts month_tens, r26
    ldi r26, 9
    rjmp DEC_MONTH_SAVE
DEC_MONTH_WRAP:
    ldi r26, 1
    sts month_tens, r26
    ldi r26, 2
    sts month_units, r26
DEC_MONTH_SAVE:
    sts month_units, r26
    rcall CLAMP_DAY
    pop r26
    ret

INC_ALARM_MINS:
    push r26
    lds r26, alarm_mu
    inc r26
    cpi r26, 10
    brne IAM_SAVE_U
    ldi r26, 0
    sts alarm_mu, r26
    lds r26, alarm_mt
    inc r26
    cpi r26, 6
    brne IAM_SAVE_T
    ldi r26, 0
IAM_SAVE_T:
    sts alarm_mt, r26
    pop r26
    ret
IAM_SAVE_U:
    sts alarm_mu, r26
    pop r26
    ret

DEC_ALARM_MINS:
    push r26
    lds r26, alarm_mu
    tst r26
    breq DAM_BORROW
    dec r26
    sts alarm_mu, r26
    pop r26
    ret
DAM_BORROW:
    lds r26, alarm_mt
    tst r26
    breq DAM_WRAP
    dec r26
    sts alarm_mt, r26
    ldi r26, 9
    sts alarm_mu, r26
    pop r26
    ret
DAM_WRAP:
    ldi r26, 5
    sts alarm_mt, r26
    ldi r26, 9
    sts alarm_mu, r26
    pop r26
    ret

INC_ALARM_HOURS:
    push r26
    lds r26, alarm_hu
    inc r26
    cpi r26, 10
    brne IAH_CHK24
    ldi r26, 0
    sts alarm_hu, r26
    lds r26, alarm_ht
    inc r26
    sts alarm_ht, r26
    rjmp IAH_CHK24_T
IAH_CHK24:
    sts alarm_hu, r26
IAH_CHK24_T:
    lds r26, alarm_ht
    cpi r26, 2
    brne IAH_DONE
    lds r26, alarm_hu
    cpi r26, 4
    brne IAH_DONE
    ldi r26, 0
    sts alarm_ht, r26
    sts alarm_hu, r26
IAH_DONE:
    pop r26
    ret

DEC_ALARM_HOURS:
    push r26
    lds r26, alarm_hu
    tst r26
    breq DAH_BORROW
    dec r26
    sts alarm_hu, r26
    pop r26
    ret
DAH_BORROW:
    lds r26, alarm_ht
    tst r26
    breq DAH_WRAP
    dec r26
    sts alarm_ht, r26
    ldi r26, 9
    sts alarm_hu, r26
    pop r26
    ret
DAH_WRAP:
    ldi r26, 2
    sts alarm_ht, r26
    ldi r26, 3
    sts alarm_hu, r26
    pop r26
    ret

; ============================================================
; AUXILIARES DE FECHA
; ============================================================

; GET_MAX_DAYS: retorna en r26 el max dias del mes actual
GET_MAX_DAYS:
    push ZH
    push ZL
    push r27
    lds r26, month_tens
    lds r27, month_units
    tst r26
    breq GMD_SIMPLE
    ldi r26, 10
    add r26, r27
    rjmp GMD_LOOKUP
GMD_SIMPLE:
    mov r26, r27
GMD_LOOKUP:
    ldi ZH, HIGH(days_per_month<<1)
    ldi ZL, LOW(days_per_month<<1)
    add ZL, r26
    ldi r26, 0
    adc ZH, r26
    lpm r26, Z
    pop r27
    pop ZL
    pop ZH
    ret

; SPLIT_BYTE: divide r26 en decenas(r27) y unidades(r26)
SPLIT_BYTE:
    ldi r27, 0
SB_LOOP:
    cpi r26, 10
    brlo SB_DONE
    subi r26, 10
    inc r27
    rjmp SB_LOOP
SB_DONE:
    ret

; CLAMP_DAY: si dia > max dias del mes, ajustar al maximo
CLAMP_DAY:
    push r26
    push r27
    push r28
    rcall GET_MAX_DAYS      ; r26 = max (ej: 28, 30, 31)
    mov r28, r26            ; r28 = max
    ; Calcular dia actual como entero: day_tens*10 + day_units
    lds r27, day_tens
    ldi r26, 0
CD_MUL:
    tst r27
    breq CD_MUL_DONE
    subi r26, -10
    dec r27
    rjmp CD_MUL
CD_MUL_DONE:
    lds r27, day_units
    add r26, r27            ; r26 = dia actual
    cp r26, r28
    brlo CD_DONE
    breq CD_DONE
    ; dia > max -> ajustar
    mov r26, r28
    rcall SPLIT_BYTE        ; r27=decenas r26=unidades
    sts day_tens, r27
    sts day_units, r26
CD_DONE:
    pop r28
    pop r27
    pop r26
    ret