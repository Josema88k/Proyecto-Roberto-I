/*
 * =============================================================================
 * ESP32 (30-pin) + Roboteq AX2850 Motor Controller — FreeRTOS v1.0
 *
 * Protocolo RS232 basado en AX2850 User Manual v1.9b:
 *   Comunicación : 9600 bps | 7 bits datos | Paridad PAR | 1 stop bit (§13 p.134)
 *   Cmd motores  : !Ann/!ann canal 1 | !Bnn/!bnn canal 2          (§13 p.139)
 *   Valor nn     : hexadecimal 2 dígitos SIEMPRE, rango 00–7F
 *   Watchdog RS232: si está habilitado (modo 2), detiene motores sin comunicación en 1s
 *
 * Arquitectura de tareas FreeRTOS:
 *   T1  GamepadRead    (Core 0, pri 3) – Lee sticks/botones y los encola
 *   T2  MotorControl   (Core 1, pri 3) – Genera y envía comandos UART al AX2850
 *   T3  DebugLog       (Core 1, pri 1) – Logging por Serial (funcionalidad original)
 *   T4  GamepadConn    (Core 0, pri 4) – Gestiona Bluepad32 / pairing / reconexión
 *   T5  EmergencyStop  (Core 1, pri 5) – Parada de emergencia (botón START, toggle)
 *
 * Flujo de datos entre tareas:
 *   xStickQueue  (cap. 1)   StickValues  T1 → T2
 *   xButtonQueue (cap. 20)  ButtonEvent  T1 → T3
 *   Task Notify              START        T1 → T5
 *   xCtrlMutex               Protege acceso a myControllers[] y BP32.update()
 *   xEmgMutex                Protege flag gEmergency
 * =============================================================================
 */

#include <Arduino.h>
#include <Bluepad32.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// ─────────────────────────────────────────────────────────────────────────────
//  PINES HARDWARE
//  Conexión completa en la tabla al final del archivo.
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint8_t LED_PIN     = 2;
static constexpr uint8_t UART_TX_PIN = 17;  // ESP32 TX2 → MAX3232 T1IN → DB15 pin 3
static constexpr uint8_t UART_RX_PIN = 16;  // ESP32 RX2 ← MAX3232 R1OUT ← DB15 pin 2

// ─────────────────────────────────────────────────────────────────────────────
//  PARÁMETROS AX2850  (Manual §13 p.134)
//  9600 bps | 7 bits datos | Paridad PAR | 1 stop bit
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t AX2850_BAUD   = 9600;
static constexpr uint32_t AX2850_SERIAL = SERIAL_7E1; // 7 data, Even, 1 stop

// ─────────────────────────────────────────────────────────────────────────────
//  CONTROL DE MOTORES
// ─────────────────────────────────────────────────────────────────────────────
static constexpr int32_t DEAD_ZONE = 100;   // Radio de zona muerta
static constexpr int32_t STICK_MAX = 512;   // Valor absoluto máximo del eje
static constexpr int32_t MOTOR_MAX = 127;   // Máximo AX2850 = 0x7F (Manual p.139)

// ─────────────────────────────────────────────────────────────────────────────
//  TEMPORIZACIÓN
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t PAIRING_TIMEOUT_MS = 300000; // 5 min
static constexpr uint32_t MOTOR_PERIOD_MS    = 20;     // 50 Hz
static constexpr uint32_t CONN_PERIOD_MS     = 10;     // 100 Hz para BP32.update()
static constexpr uint32_t READ_PERIOD_MS     = 20;     // 50 Hz
static constexpr uint32_t STICK_LOG_MS       = 500;    // Cada 500 ms imprimir sticks

// ─────────────────────────────────────────────────────────────────────────────
//  PRIORIDADES FREERTOS  (0-24 en ESP32; mayor = más prioritario)
// ─────────────────────────────────────────────────────────────────────────────
static constexpr UBaseType_t PRI_EMG   = 5;
static constexpr UBaseType_t PRI_CONN  = 4;
static constexpr UBaseType_t PRI_READ  = 3;
static constexpr UBaseType_t PRI_MOTOR = 3;
static constexpr UBaseType_t PRI_DEBUG = 1;

// ─────────────────────────────────────────────────────────────────────────────
//  TIPOS DE DATOS — Colas inter-tarea
// ─────────────────────────────────────────────────────────────────────────────

/**
 * Valores de sticks ya procesados (zona muerta + escalado aplicados).
 * Rango: [-127 .. 127]. Positivo = avanzar, negativo = retroceder.
 */
struct StickValues {
    int32_t leftY;   // Motor izquierdo (Canal 1 AX2850)
    int32_t rightY;  // Motor derecho   (Canal 2 AX2850)
};

/**
 * Evento de botón para la tarea de debug.
 * val  = valor analógico (triggers L2/R2) o eje X (sticks).
 * val2 = eje Y (solo para STICK_L / STICK_R).
 */
struct ButtonEvent {
    enum BtnId : uint8_t {
        A, B, X, Y,
        L1, R1, L3, R3,
        SELECT,
        L2_AX, R2_AX,
        DPAD_U, DPAD_D, DPAD_L, DPAD_R,
        STICK_L, STICK_R   // Para imprimir sticks cada 500 ms
    } id;
    int32_t val;    // Trigger: valor analógico | Stick: eje X | Botón: 0
    int32_t val2;   // Stick: eje Y | resto: 0
};

// ─────────────────────────────────────────────────────────────────────────────
//  ESTADO GLOBAL
// ─────────────────────────────────────────────────────────────────────────────
ControllerPtr myControllers[BP32_MAX_GAMEPADS];

// Colas
QueueHandle_t xStickQueue;   // Capacidad 1:  siempre el dato más reciente
QueueHandle_t xButtonQueue;  // Capacidad 20: FIFO de eventos

// Mutexes
SemaphoreHandle_t xCtrlMutex; // Protege myControllers[] y BP32.update()
SemaphoreHandle_t xEmgMutex;  // Protege gEmergency

// Flags de estado (volatile: acceso desde múltiples tareas/núcleos)
volatile bool gEmergency = false;
volatile bool gPairing   = true;
volatile bool gConnected = false;

// Handle de T5 — necesario para xTaskNotifyGive desde T1
TaskHandle_t hEmgTask = nullptr;

// ─────────────────────────────────────────────────────────────────────────────
//  PROTOCOLO AX2850 — Helpers de comunicación RS232
// ─────────────────────────────────────────────────────────────────────────────

/**
 * Zona muerta + escalado: stick [-512..511] → comando [-127..127]
 *
 * Si |raw| ≤ DEAD_ZONE  → 0 (sin movimiento)
 * Si |raw| > DEAD_ZONE  → mapear (DEAD_ZONE..STICK_MAX) a (0..MOTOR_MAX)
 */
static int32_t deadZoneScale(int32_t raw) {
    if (abs(raw) <= DEAD_ZONE) return 0;
    const int32_t sign   = (raw > 0) ? 1 : -1;
    const int32_t absRaw = abs(raw);
    const int32_t scaled = (int32_t)(
        (float)(absRaw - DEAD_ZONE) / (float)(STICK_MAX - DEAD_ZONE) * MOTOR_MAX
    );
    return sign * constrain(scaled, 0, MOTOR_MAX);
}

/**
 * Envía un comando de velocidad al AX2850 por UART.
 *
 * Protocolo (Manual §13 p.139):
 *   Canal 1 avanzar : !Ann\r   (A mayúscula)
 *   Canal 1 retroceder: !ann\r (a minúscula)
 *   Canal 2 avanzar : !Bnn\r
 *   Canal 2 retroceder: !bnn\r
 *
 * CRÍTICO (Manual p.139): nn SIEMPRE debe ser 2 dígitos hexadecimales.
 * "!a5 will not be recognized" → usar %02X.
 *
 * @param motor  '1' = canal 1 (motor izq.) | '2' = canal 2 (motor der.)
 * @param cmd    Rango [-127..127]. Signo indica dirección.
 */
static void ax2850SendMotor(char motor, int32_t cmd) {
    char    buf[8];
    uint8_t val = (uint8_t)constrain(abs(cmd), 0, MOTOR_MAX);

    if (motor == '1') {
        snprintf(buf, sizeof(buf), "!%c%02X\r", (cmd >= 0) ? 'A' : 'a', val);
    } else {
        snprintf(buf, sizeof(buf), "!%c%02X\r", (cmd >= 0) ? 'B' : 'b', val);
    }
    Serial2.print(buf);
}

/**
 * Para ambos motores enviando valor 00.
 * Manual p.139: "!A00 channel 1 to 0"
 */
static void ax2850StopAll() {
    Serial2.print("!A00\r");
    Serial2.print("!B00\r");
    Serial2.flush();
}

/**
 * Vacía el buffer UART de recepción.
 *
 * El AX2850 hace eco de cada carácter recibido y responde '+' tras cada
 * comando válido. Si no vaciamos el buffer RX periódicamente, el buffer
 * de 256 bytes se llenaría eventualmente (a 50 Hz son ~10 chars/s de eco).
 */
static void ax2850FlushRx() {
    while (Serial2.available()) Serial2.read();
}

/**
 * Secuencia de inicio de comunicación RS232.
 *
 * El AX2850 sale de fábrica en modo R/C (Input Mode = 0).
 * Enviando 10 CR consecutivos cambia temporalmente a RS232 (Manual p.136).
 *
 * NOTA: Para que el modo RS232 sea permanente, configurar el parámetro
 * Input Control Mode (^00) = 1 ó 2 con la utilidad Roborun (Manual p.177)
 * o con los switches del controlador (Manual p.171).
 */
static void ax2850Init() {
    Serial.println("[AX2850] Enviando secuencia de inicio RS232...");
    // 10 × CR para forzar modo RS232 si el controlador está en modo R/C
    for (int i = 0; i < 10; i++) {
        Serial2.print("\r");
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    vTaskDelay(pdMS_TO_TICKS(300));
    ax2850FlushRx();  // Descartar "OK" y mensajes de arranque
    ax2850StopAll();  // Asegurar partida con motores parados
    Serial.println("[AX2850] Listo.");
}

// ─────────────────────────────────────────────────────────────────────────────
//  CALLBACKS BLUEPAD32
//  Se invocan desde dentro de BP32.update() → dentro de xCtrlMutex
// ─────────────────────────────────────────────────────────────────────────────
void onConnectedGamepad(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] == nullptr) {
            Serial.printf("[BT] ✔ Gamepad [%d] conectado: %s\n",
                          i, ctl->getModelName().c_str());
            myControllers[i] = ctl;
            gPairing         = false;
            gConnected       = true;
            digitalWrite(LED_PIN, HIGH);
            return;
        }
    }
    Serial.println("[BT] Sin espacio para más gamepads.");
}

void onDisconnectedGamepad(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] == ctl) {
            Serial.printf("[BT] Gamepad [%d] desconectado.\n", i);
            myControllers[i] = nullptr;
            break;
        }
    }
    bool any = false;
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++)
        if (myControllers[i]) { any = true; break; }
    gConnected = any;
    if (!any) {
        digitalWrite(LED_PIN, LOW);
        ax2850StopAll();  // Seguridad: parar motores al perder el mando
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 4 — CONEXIÓN CON MANDO  [Core 0, Prioridad 4]
//
//  Es la ÚNICA tarea que llama BP32.update() (con mutex) para evitar
//  condiciones de carrera en los objetos internos de Bluepad32.
//  Gestiona la fase de pairing: inicial, tras desconexión y tras emergencia.
// ─────────────────────────────────────────────────────────────────────────────
void taskGamepadConn(void* pv) {
    unsigned long pairingStart = 0;
    unsigned long lastMsg      = 0;
    int           dots         = 0;
    bool          firstRun     = true;

    for (;;) {
        // ── Fase de pairing ───────────────────────────────────────────────
        if (gPairing) {
            if (pairingStart == 0) {
                pairingStart = millis();
                dots         = 0;
                if (firstRun) {
                    firstRun = false;
                    Serial.println("╔══════════════════════════════════════╗");
                    Serial.println("║   Modo emparejamiento activado...    ║");
                    Serial.println("║  Pon el mando en modo pairing ahora  ║");
                    Serial.println("╚══════════════════════════════════════╝");
                } else {
                    Serial.println("[BT] Reiniciando búsqueda de mando...");
                }
            }

            if (millis() - lastMsg > 2000) {
                lastMsg = millis();
                dots    = (dots + 1) % 4;
                String d = "";
                for (int i = 0; i < dots; i++) d += ".";
                unsigned long rem = (PAIRING_TIMEOUT_MS / 1000) -
                                    ((millis() - pairingStart) / 1000);
                Serial.printf("🔍 Buscando mando%s  (%lus restantes)\n",
                              d.c_str(), rem);
                digitalWrite(LED_PIN, !digitalRead(LED_PIN));
            }

            if (millis() - pairingStart > PAIRING_TIMEOUT_MS) {
                Serial.println("⚠ Tiempo agotado. Continuando sin mando.");
                gPairing     = false;
                pairingStart = 0;
                digitalWrite(LED_PIN, LOW);
            }
        } else {
            pairingStart = 0;
            dots         = 0;
        }

        // ── Detectar desconexión → reiniciar pairing automáticamente ─────
        if (!gConnected && !gPairing) {
            Serial.println("[BT] Mando desconectado → reiniciando pairing.");
            gPairing = true;
        }

        // ── BP32.update() — protegido con mutex ───────────────────────────
        // Única llamada en todo el sistema. Los callbacks se disparan aquí.
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            BP32.update();
            xSemaphoreGive(xCtrlMutex);
        }

        vTaskDelay(pdMS_TO_TICKS(CONN_PERIOD_MS));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 1 — LECTURA DEL MANDO  [Core 0, Prioridad 3]
//
//  Lee sticks y botones de todos los gamepads conectados.
//  • Sticks  → deadZoneScale → xStickQueue (solo si NO hay emergencia)
//  • Botones → xButtonQueue  (siempre, incluido estado de emergencia;
//                              necesario para que START pueda desactivarla)
//  • START   → xTaskNotifyGive(hEmgTask) con debounce por flanco de subida
// ─────────────────────────────────────────────────────────────────────────────
void taskGamepadRead(void* pv) {
    StickValues  sv;
    ButtonEvent  be;
    bool         lastStart[BP32_MAX_GAMEPADS]      = {false};
    TickType_t   lastStickLog[BP32_MAX_GAMEPADS]   = {0};

    // Macro local: encolar evento de botón (sin bloquear si cola llena)
    #define EQ(cond, ID, v, v2) \
        if (cond) { be = {ButtonEvent::ID, (int32_t)(v), (int32_t)(v2)}; \
                    xQueueSend(xButtonQueue, &be, 0); }

    for (;;) {
        bool emg = false;
        if (xSemaphoreTake(xEmgMutex, 0) == pdTRUE) {
            emg = gEmergency;
            xSemaphoreGive(xEmgMutex);
        }

        // Procesar solo si hay mando conectado
        if (gConnected) {
            if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
                    ControllerPtr ctl = myControllers[i];
                    if (!ctl || !ctl->isConnected()) {
                        lastStart[i] = false;
                        continue;
                    }

                    // ── STICKS → queue de motor ─────────────────────────
                    // Solo durante operación normal (no emergencia).
                    // Nota: en la mayoría de mandos axisY() negativo = stick arriba.
                    // Invertimos para que "arriba" sea comando positivo (avanzar).
                    if (!emg) {
                        sv.leftY  = deadZoneScale(-(ctl->axisY()));
                        sv.rightY = deadZoneScale(-(ctl->axisRY()));
                        xQueueOverwrite(xStickQueue, &sv);
                    }

                    // ── LOG DE STICKS (cada STICK_LOG_MS) — funcionalidad original ──
                    TickType_t now = xTaskGetTickCount();
                    if (now - lastStickLog[i] >= pdMS_TO_TICKS(STICK_LOG_MS)) {
                        lastStickLog[i] = now;
                        EQ(true, STICK_L, ctl->axisX(),  ctl->axisY())
                        EQ(true, STICK_R, ctl->axisRX(), ctl->axisRY())
                    }

                    // ── BOTÓN START: debounce por flanco de subida ───────
                    // Se procesa SIEMPRE (incluido estado de emergencia) para
                    // que el usuario pueda desactivarla después de reconectar.
                    bool curStart = ctl->miscStart();
                    if (curStart && !lastStart[i] && hEmgTask) {
                        xTaskNotifyGive(hEmgTask);
                    }
                    lastStart[i] = curStart;

                    // ── BOTONES → cola de debug ───────────────────────────
                    EQ(ctl->a(),           A,      0,          0)
                    EQ(ctl->b(),           B,      0,          0)
                    EQ(ctl->x(),           X,      0,          0)
                    EQ(ctl->y(),           Y,      0,          0)
                    EQ(ctl->l1(),          L1,     0,          0)
                    EQ(ctl->r1(),          R1,     0,          0)
                    EQ(ctl->thumbL(),      L3,     0,          0)
                    EQ(ctl->thumbR(),      R3,     0,          0)
                    EQ(ctl->miscSelect(),  SELECT, 0,          0)
                    EQ(ctl->l2() > 0,     L2_AX,  ctl->l2(),  0)
                    EQ(ctl->r2() > 0,     R2_AX,  ctl->r2(),  0)

                    uint8_t dp = ctl->dpad();
                    EQ(dp & DPAD_UP,    DPAD_U, 0, 0)
                    EQ(dp & DPAD_DOWN,  DPAD_D, 0, 0)
                    EQ(dp & DPAD_LEFT,  DPAD_L, 0, 0)
                    EQ(dp & DPAD_RIGHT, DPAD_R, 0, 0)

                    // LED verde en el mando (funcionalidad original)
                    ctl->setColorLED(0, 255, 0);
                }
                xSemaphoreGive(xCtrlMutex);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(READ_PERIOD_MS));
    }
    #undef EQ
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 2 — CONTROL DE MOTORES  [Core 1, Prioridad 3]
//
//  Consume xStickQueue y genera comandos RS232 para el AX2850 a 50 Hz.
//  Mantiene el watchdog RS232 activo (envía comandos < cada 1 segundo).
//  En emergencia: confirma parada cada 500 ms.
// ─────────────────────────────────────────────────────────────────────────────
void taskMotorControl(void* pv) {
    StickValues sv          = {0, 0};
    uint8_t     rxFlushCnt  = 0;

    for (;;) {
        bool emg = false;
        if (xSemaphoreTake(xEmgMutex, 0) == pdTRUE) {
            emg = gEmergency;
            xSemaphoreGive(xEmgMutex);
        }

        if (emg) {
            // Confirmar parada periódica durante emergencia.
            // Manual p.138: el watchdog RS232 detiene motores tras 1 s sin datos.
            ax2850StopAll();
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        // Leer sticks más recientes sin bloquear
        xQueuePeek(xStickQueue, &sv, 0);

        // Generar y enviar comandos al AX2850 (Manual §13 p.139)
        // Motor izquierdo → Canal 1  (letras A/a)
        // Motor derecho   → Canal 2  (letras B/b)
        ax2850SendMotor('1', sv.leftY);
        ax2850SendMotor('2', sv.rightY);

        // Vaciar buffer RX cada ~1 s (50 ciclos × 20 ms)
        // Descarta ecos y '+'/'-' de acknowledge que el AX2850 genera
        if (++rxFlushCnt >= 50) {
            rxFlushCnt = 0;
            ax2850FlushRx();
        }

        vTaskDelay(pdMS_TO_TICKS(MOTOR_PERIOD_MS));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 3 — DEBUG / LOGGING  [Core 1, Prioridad 1]
//
//  Conserva TODA la funcionalidad de impresión del código original.
//  Consume eventos de xButtonQueue de forma bloqueante.
// ─────────────────────────────────────────────────────────────────────────────
void taskDebug(void* pv) {
    ButtonEvent be;
    for (;;) {
        if (xQueueReceive(xButtonQueue, &be, portMAX_DELAY) == pdTRUE) {
            switch (be.id) {
                // Botones originales
                case ButtonEvent::A:      Serial.println("Botón A presionado");                         break;
                case ButtonEvent::B:      Serial.println("Botón B presionado");                         break;
                case ButtonEvent::X:      Serial.println("Botón X presionado");                         break;
                case ButtonEvent::Y:      Serial.println("Botón Y presionado");                         break;
                case ButtonEvent::L1:     Serial.println("Botón L1 presionado");                        break;
                case ButtonEvent::R1:     Serial.println("Botón R1 presionado");                        break;
                case ButtonEvent::L3:     Serial.println("Botón L3 presionado");                        break;
                case ButtonEvent::R3:     Serial.println("Botón R3 presionado");                        break;
                case ButtonEvent::SELECT: Serial.println("Botón Select presionado");                    break;
                case ButtonEvent::L2_AX:  Serial.printf("Gatillo L2 presionado con valor: %d\n", be.val); break;
                case ButtonEvent::R2_AX:  Serial.printf("Gatillo R2 presionado con valor: %d\n", be.val); break;
                case ButtonEvent::DPAD_U: Serial.println("D-Pad arriba presionado");                    break;
                case ButtonEvent::DPAD_D: Serial.println("D-Pad abajo presionado");                     break;
                case ButtonEvent::DPAD_L: Serial.println("D-Pad izquierda presionado");                 break;
                case ButtonEvent::DPAD_R: Serial.println("D-Pad derecha presionado");                   break;
                // Sticks (impresión periódica — funcionalidad original)
                case ButtonEvent::STICK_L: Serial.printf("Stick izquierdo: X=%d, Y=%d\n", be.val, be.val2); break;
                case ButtonEvent::STICK_R: Serial.printf("Stick derecho:   X=%d, Y=%d\n", be.val, be.val2); break;
            }
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 5 — PARADA DE EMERGENCIA  [Core 1, Prioridad 5]
//
//  Toggle mediante botón START (T1 envía notificación con debounce).
//
//  Al ACTIVAR la emergencia:
//    1. Para motores inmediatamente (AX2850)
//    2. Desconecta todos los gamepads
//    3. Inicia pairing → el usuario puede reconectar y luego pulsar START
//       para desactivar la emergencia
//    4. Parpadeo LED como indicador visual
//
//  Al DESACTIVAR la emergencia:
//    1. Levanta el flag
//    2. Inicia pairing → vuelta a operación normal
// ─────────────────────────────────────────────────────────────────────────────
void taskEmergencyStop(void* pv) {
    for (;;) {
        // Bloqueante hasta recibir notificación de xTaskNotifyGive (desde T1)
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        // Toggle del flag de emergencia
        xSemaphoreTake(xEmgMutex, portMAX_DELAY);
        const bool wasActive = gEmergency;
        gEmergency           = !wasActive;
        xSemaphoreGive(xEmgMutex);

        if (!wasActive) {
            // ════════ ACTIVAR EMERGENCIA ════════
            Serial.println("╔════════════════════════════╗");
            Serial.println("║   🚨 EMERGENCIA ACTIVADA   ║");
            Serial.println("╚════════════════════════════╝");

            // 1. Parar motores inmediatamente
            ax2850StopAll();

            // 2. Desconectar todos los gamepads
            if (xSemaphoreTake(xCtrlMutex, portMAX_DELAY) == pdTRUE) {
                for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
                    if (myControllers[i]) {
                        myControllers[i]->disconnect();
                        myControllers[i] = nullptr;
                    }
                }
                gConnected = false;
                xSemaphoreGive(xCtrlMutex);
            }

            // 3. Iniciar pairing: el usuario reconecta el mando y pulsa
            //    START de nuevo para desactivar la emergencia
            gPairing = true;
            digitalWrite(LED_PIN, LOW);

            // 4. Parpadeo rápido: indicador visual de emergencia activa
            for (int i = 0; i < 8; i++) {
                digitalWrite(LED_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(100));
                digitalWrite(LED_PIN, LOW);  vTaskDelay(pdMS_TO_TICKS(100));
            }

        } else {
            // ════════ DESACTIVAR EMERGENCIA ════════
            Serial.println("╔════════════════════════════╗");
            Serial.println("║   ✔ EMERGENCIA LEVANTADA   ║");
            Serial.println("╚════════════════════════════╝");

            // Reiniciar ciclo normal: volver al pairing
            gConnected = false;
            gPairing   = true;
            Serial.println("[OK] Volviendo al modo pairing...");
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────────────────────
void setup() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) myControllers[i] = nullptr;

    Serial.begin(115200);
    delay(1000);
    Serial.println("══════════════════════════════════════════");
    Serial.println("   ESP32 + AX2850  |  FreeRTOS v1.0      ");
    Serial.println("══════════════════════════════════════════");

    // ── UART2 → AX2850  (Manual §13 p.134) ─────────────────────────────
    // 9600 bps | 7 bits | Paridad PAR | 1 stop bit
    Serial2.begin(AX2850_BAUD, AX2850_SERIAL, UART_RX_PIN, UART_TX_PIN);
    Serial.printf("[UART] Serial2: %u bps SERIAL_7E1 | TX=GPIO%u | RX=GPIO%u\n",
                  AX2850_BAUD, UART_TX_PIN, UART_RX_PIN);

    // Inicializar protocolo RS232 con el AX2850
    ax2850Init();

    // ── Bluepad32 ────────────────────────────────────────────────────────
    Serial.println("[BT] Iniciando Bluepad32...");
    BP32.setup(&onConnectedGamepad, &onDisconnectedGamepad);

    // ── Recursos FreeRTOS ────────────────────────────────────────────────
    xCtrlMutex   = xSemaphoreCreateMutex();
    xEmgMutex    = xSemaphoreCreateMutex();
    xStickQueue  = xQueueCreate(1,  sizeof(StickValues));
    xButtonQueue = xQueueCreate(20, sizeof(ButtonEvent));

    if (!xCtrlMutex || !xEmgMutex || !xStickQueue || !xButtonQueue) {
        Serial.println("[ERROR] Fallo al crear recursos FreeRTOS. Reiniciando...");
        esp_restart();
    }

    // ── Crear tareas FreeRTOS ────────────────────────────────────────────
    // Core 0: tareas relacionadas con Bluepad32 (BT corre en Core 0)
    // Core 1: tareas de tiempo real (motor + debug + emergencia)
    xTaskCreatePinnedToCore(taskGamepadConn,   "T4_Conn",  4096, NULL, PRI_CONN,  NULL,       0);
    xTaskCreatePinnedToCore(taskGamepadRead,   "T1_Read",  4096, NULL, PRI_READ,  NULL,       0);
    xTaskCreatePinnedToCore(taskMotorControl,  "T2_Motor", 4096, NULL, PRI_MOTOR, NULL,       1);
    xTaskCreatePinnedToCore(taskDebug,         "T3_Debug", 4096, NULL, PRI_DEBUG, NULL,       1);
    xTaskCreatePinnedToCore(taskEmergencyStop, "T5_Emg",   4096, NULL, PRI_EMG,   &hEmgTask, 1);

    Serial.println("[OK] 5 tareas FreeRTOS activas. Sistema listo.");
}

// ─────────────────────────────────────────────────────────────────────────────
//  LOOP — Cede el CPU al scheduler. Todo se gestiona desde las tareas.
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
    vTaskDelay(portMAX_DELAY);
}