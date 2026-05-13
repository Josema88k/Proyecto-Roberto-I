/*
 * =============================================================================
 * ESP32 (30-pin) + BTS7960 Dual Motor Driver — FreeRTOS v2.0
 *
 * Controlador de motores: BTS7960 (módulo IBT-2, 2 chips por motor)
 * Control:  PWM por LEDC del ESP32 (20 kHz, 8 bits, 0-255)
 * Mando:    Gamepad Bluetooth vía Bluepad32
 *
 * BTS7960 — Lógica de control por motor:
 *   Avanzar  : RPWM = duty (0-255), LPWM = 0
 *   Retroceder: RPWM = 0,           LPWM = duty (0-255)
 *   Parar    : RPWM = 0,            LPWM = 0
 *   Enable   : R_EN = HIGH, L_EN = HIGH  (pin EN activo a nivel alto)
 *
 * Arquitectura FreeRTOS:
 *   T1  GamepadRead    (Core 0, pri 3) – Lee sticks/botones y los encola
 *   T2  MotorControl   (Core 1, pri 3) – Genera PWM para los BTS7960
 *   T3  DebugLog       (Core 1, pri 1) – Logging por Serial
 *   T4  GamepadConn    (Core 0, pri 4) – Gestiona Bluepad32 / pairing
 *   T5  EmergencyStop  (Core 1, pri 5) – Parada de emergencia (botón START)
 *
 * Funciones eliminadas respecto a la versión AX2850:
 *   - ax2850SendMotor / ax2850StopAll / ax2850FlushRx / ax2850Init
 *   - Serial2 / UART RS-232 / protocolo serie
 *   - Lectura de consumo de motores (?a query) — el BTS7960 no lo soporta
 *     por UART; tiene pines R_IS / L_IS analógicos opcionales no usados aquí
 * =============================================================================
 */

#include <Arduino.h>
#include <Bluepad32.h>

// ─────────────────────────────────────────────────────────────────────────────
//  PINES HARDWARE — BTS7960
//  Cada módulo IBT-2 controla UN motor.
//  R_EN y L_EN de cada módulo se unen a un único pin EN del ESP32.
// ─────────────────────────────────────────────────────────────────────────────

// Motor Izquierdo (módulo BTS7960 #1)
static constexpr uint8_t MOT_L_RPWM = 25;  // Avanzar  (PWM)
static constexpr uint8_t MOT_L_LPWM = 26;  // Retroceder (PWM)
static constexpr uint8_t MOT_L_EN   = 27;  // Enable (R_EN + L_EN unidos)

// Motor Derecho (módulo BTS7960 #2)
static constexpr uint8_t MOT_R_RPWM = 32;  // Avanzar  (PWM)
static constexpr uint8_t MOT_R_LPWM = 33;  // Retroceder (PWM)
static constexpr uint8_t MOT_R_EN   = 14;  // Enable (R_EN + L_EN unidos)

// LED de estado en la placa
static constexpr uint8_t LED_PIN = 2;

// ─────────────────────────────────────────────────────────────────────────────
//  CONFIGURACIÓN PWM (LEDC del ESP32)
//  Canal 0-3 son los 4 salidas PWM de los dos motores.
//  20 kHz: por encima del rango audible, bueno para motores DC.
//  8 bits: resolución 0-255, suficiente para control de velocidad.
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t PWM_FREQ     = 20000; // 20 kHz
static constexpr uint8_t  PWM_RES_BITS = 8;     // 8 bits → 0-255
static constexpr uint32_t PWM_MAX      = 255;   // Duty máximo

// Canales LEDC asignados (ESP32 tiene 16 canales, 0-15)
static constexpr uint8_t CH_L_RPWM = 0;
static constexpr uint8_t CH_L_LPWM = 1;
static constexpr uint8_t CH_R_RPWM = 2;
static constexpr uint8_t CH_R_LPWM = 3;

// ─────────────────────────────────────────────────────────────────────────────
//  PARÁMETROS DE CONTROL
// ─────────────────────────────────────────────────────────────────────────────
static constexpr int32_t DEAD_ZONE = 100;  // Radio de zona muerta del stick
static constexpr int32_t STICK_MAX = 512;  // Valor absoluto máximo del eje
static constexpr int32_t CMD_MAX   = 127;  // Valor de comando interno máximo

// ─────────────────────────────────────────────────────────────────────────────
//  TEMPORIZACIÓN
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t PAIRING_TIMEOUT_MS = 300000; // 5 min
static constexpr uint32_t MOTOR_PERIOD_MS    = 20;     // 50 Hz
static constexpr uint32_t CONN_PERIOD_MS     = 10;     // 100 Hz
static constexpr uint32_t READ_PERIOD_MS     = 20;     // 50 Hz
static constexpr uint32_t STICK_LOG_MS       = 500;    // Log sticks cada 500 ms

// ─────────────────────────────────────────────────────────────────────────────
//  PRIORIDADES FREERTOS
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
 * Valores de sticks procesados (zona muerta + escalado).
 * Rango: [-127..127]. Positivo = avanzar, negativo = retroceder.
 */
struct StickValues {
    int32_t leftY;   // Motor izquierdo
    int32_t rightY;  // Motor derecho
};

/**
 * Evento de botón para la tarea de debug.
 */
struct ButtonEvent {
    enum BtnId : uint8_t {
        A, B, X, Y,
        L1, R1, L3, R3,
        SELECT,
        L2_AX, R2_AX,
        DPAD_U, DPAD_D, DPAD_L, DPAD_R,
        STICK_L, STICK_R
    } id;
    int32_t val;
    int32_t val2;
};

// ─────────────────────────────────────────────────────────────────────────────
//  ESTADO GLOBAL
// ─────────────────────────────────────────────────────────────────────────────
ControllerPtr myControllers[BP32_MAX_GAMEPADS];

QueueHandle_t     xStickQueue;
QueueHandle_t     xButtonQueue;
SemaphoreHandle_t xCtrlMutex;
SemaphoreHandle_t xEmgMutex;

volatile bool gEmergency = false;
volatile bool gPairing   = true;
volatile bool gConnected = false;

TaskHandle_t hEmgTask = nullptr;

// ─────────────────────────────────────────────────────────────────────────────
//  CONTROL BTS7960 — Helpers de PWM
// ─────────────────────────────────────────────────────────────────────────────

/**
 * Inicializa los canales LEDC y pines de enable del BTS7960.
 * Llamar una sola vez en setup().
 */
static void bts7960Init() {
    // Configurar canales PWM
    ledcSetup(CH_L_RPWM, PWM_FREQ, PWM_RES_BITS);
    ledcSetup(CH_L_LPWM, PWM_FREQ, PWM_RES_BITS);
    ledcSetup(CH_R_RPWM, PWM_FREQ, PWM_RES_BITS);
    ledcSetup(CH_R_LPWM, PWM_FREQ, PWM_RES_BITS);

    // Asociar pines a canales
    ledcAttachPin(MOT_L_RPWM, CH_L_RPWM);
    ledcAttachPin(MOT_L_LPWM, CH_L_LPWM);
    ledcAttachPin(MOT_R_RPWM, CH_R_RPWM);
    ledcAttachPin(MOT_R_LPWM, CH_R_LPWM);

    // Pines de enable como salidas digitales
    pinMode(MOT_L_EN, OUTPUT);
    pinMode(MOT_R_EN, OUTPUT);

    // Habilitar ambos módulos
    digitalWrite(MOT_L_EN, HIGH);
    digitalWrite(MOT_R_EN, HIGH);

    // Asegurar arranque con motores parados
    ledcWrite(CH_L_RPWM, 0);
    ledcWrite(CH_L_LPWM, 0);
    ledcWrite(CH_R_RPWM, 0);
    ledcWrite(CH_R_LPWM, 0);

    Serial.println("[BTS7960] Inicializado. Motores en reposo.");
}

/**
 * Zona muerta + escalado: stick [-512..511] → comando [-127..127]
 *
 * Si |raw| ≤ DEAD_ZONE  → 0 (sin movimiento)
 * Si |raw| > DEAD_ZONE  → mapea (DEAD_ZONE..STICK_MAX) a (0..CMD_MAX)
 */
static int32_t deadZoneScale(int32_t raw) {
    if (abs(raw) <= DEAD_ZONE) return 0;
    const int32_t sign   = (raw > 0) ? 1 : -1;
    const int32_t absRaw = abs(raw);
    const int32_t scaled = (int32_t)(
        (float)(absRaw - DEAD_ZONE) / (float)(STICK_MAX - DEAD_ZONE) * CMD_MAX
    );
    return sign * constrain(scaled, 0, CMD_MAX);
}

/**
 * Envía un comando de velocidad a un motor mediante PWM.
 *
 * @param rpwmCh  Canal LEDC del pin RPWM (avanzar)
 * @param lpwmCh  Canal LEDC del pin LPWM (retroceder)
 * @param cmd     Rango [-127..127]. Positivo = RPWM activo. Negativo = LPWM activo.
 *
 * Lógica BTS7960:
 *   cmd > 0  →  RPWM = map(cmd, 0,127 → 0,255)  |  LPWM = 0
 *   cmd < 0  →  RPWM = 0  |  LPWM = map(|cmd|, 0,127 → 0,255)
 *   cmd = 0  →  RPWM = 0  |  LPWM = 0   (freno dinámico)
 */
static void bts7960SetMotor(uint8_t rpwmCh, uint8_t lpwmCh, int32_t cmd) {
    const uint32_t duty = (uint32_t)map(abs(cmd), 0, CMD_MAX, 0, PWM_MAX);

    if (cmd > 0) {
        ledcWrite(rpwmCh, duty);
        ledcWrite(lpwmCh, 0);
    } else if (cmd < 0) {
        ledcWrite(rpwmCh, 0);
        ledcWrite(lpwmCh, duty);
    } else {
        // Freno dinámico: ambas salidas a 0
        ledcWrite(rpwmCh, 0);
        ledcWrite(lpwmCh, 0);
    }
}

/**
 * Frena ambos motores inmediatamente (freno dinámico).
 * Ambas señales PWM a 0 → el BTS7960 aplica freno por cortocircuito.
 * Los pines EN permanecen HIGH (los módulos quedan habilitados).
 */
static void bts7960StopAll() {
    ledcWrite(CH_L_RPWM, 0);
    ledcWrite(CH_L_LPWM, 0);
    ledcWrite(CH_R_RPWM, 0);
    ledcWrite(CH_R_LPWM, 0);
}

/**
 * Deshabilita físicamente los módulos BTS7960 (EN = LOW).
 * Usar solo en emergencia: los transistores de potencia se desactivan.
 * Después de llamar esto, llamar bts7960EnableAll() para volver a operar.
 */
static void bts7960DisableAll() {
    bts7960StopAll();
    digitalWrite(MOT_L_EN, LOW);
    digitalWrite(MOT_R_EN, LOW);
}

/**
 * Reactiva los módulos BTS7960 tras una emergencia.
 */
static void bts7960EnableAll() {
    digitalWrite(MOT_L_EN, HIGH);
    digitalWrite(MOT_R_EN, HIGH);
}

// ─────────────────────────────────────────────────────────────────────────────
//  CALLBACKS BLUEPAD32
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
        bts7960StopAll(); // Seguridad: parar motores al perder el mando
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 4 — CONEXIÓN CON MANDO  [Core 0, Prioridad 4]
// ─────────────────────────────────────────────────────────────────────────────
void taskGamepadConn(void* pv) {
    unsigned long pairingStart = 0;
    unsigned long lastMsg      = 0;
    int           dots         = 0;
    bool          firstRun     = true;

    for (;;) {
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

        // Detectar desconexión → reiniciar pairing automáticamente
        if (!gConnected && !gPairing) {
            Serial.println("[BT] Mando desconectado → reiniciando pairing.");
            gPairing = true;
        }

        // BP32.update() — única llamada, protegida con mutex
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            BP32.update();
            xSemaphoreGive(xCtrlMutex);
        }

        vTaskDelay(pdMS_TO_TICKS(CONN_PERIOD_MS));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 1 — LECTURA DEL MANDO  [Core 0, Prioridad 3]
// ─────────────────────────────────────────────────────────────────────────────
void taskGamepadRead(void* pv) {
    StickValues sv;
    ButtonEvent be;
    bool        lastStart[BP32_MAX_GAMEPADS]    = {false};
    TickType_t  lastStickLog[BP32_MAX_GAMEPADS] = {0};

    #define EQ(cond, ID, v, v2) \
        if (cond) { be = {ButtonEvent::ID, (int32_t)(v), (int32_t)(v2)}; \
                    xQueueSend(xButtonQueue, &be, 0); }

    for (;;) {
        bool emg = false;
        if (xSemaphoreTake(xEmgMutex, 0) == pdTRUE) {
            emg = gEmergency;
            xSemaphoreGive(xEmgMutex);
        }

        if (gConnected) {
            if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
                    ControllerPtr ctl = myControllers[i];
                    if (!ctl || !ctl->isConnected()) {
                        lastStart[i] = false;
                        continue;
                    }

                    // ── STICKS → queue de motor ─────────────────────────
                    // Solo durante operación normal.
                    // Invertimos Y: stick arriba = valor negativo en Bluepad32
                    if (!emg) {
                        sv.leftY  = deadZoneScale(-(ctl->axisY()));
                        sv.rightY = deadZoneScale(-(ctl->axisRY()));
                        xQueueOverwrite(xStickQueue, &sv);
                    }

                    // ── LOG DE STICKS (periódico) ───────────────────────
                    TickType_t now = xTaskGetTickCount();
                    if (now - lastStickLog[i] >= pdMS_TO_TICKS(STICK_LOG_MS)) {
                        lastStickLog[i] = now;
                        EQ(true, STICK_L, ctl->axisX(),  ctl->axisY())
                        EQ(true, STICK_R, ctl->axisRX(), ctl->axisRY())
                    }

                    // ── BOTÓN START: toggle emergencia (flanco de subida) ─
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

                    ctl->setColorLED(0, 255, 0); // LED verde en el mando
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
//  Consume xStickQueue y genera PWM para los módulos BTS7960 a 50 Hz.
//  El BTS7960 no tiene protocolo serie ni watchdog → la tarea es más simple
//  que con el AX2850. El PWM se escribe directamente por hardware.
// ─────────────────────────────────────────────────────────────────────────────
void taskMotorControl(void* pv) {
    StickValues sv = {0, 0};

    for (;;) {
        bool emg = false;
        if (xSemaphoreTake(xEmgMutex, 0) == pdTRUE) {
            emg = gEmergency;
            xSemaphoreGive(xEmgMutex);
        }

        if (emg) {
            // Durante emergencia: confirmar apagado cada ciclo
            bts7960StopAll();
            vTaskDelay(pdMS_TO_TICKS(MOTOR_PERIOD_MS));
            continue;
        }

        // Leer sticks más recientes sin bloquear
        xQueuePeek(xStickQueue, &sv, 0);

        // Aplicar PWM a ambos motores
        // Motor izquierdo → canales CH_L_RPWM / CH_L_LPWM
        // Motor derecho   → canales CH_R_RPWM / CH_R_LPWM
        bts7960SetMotor(CH_L_RPWM, CH_L_LPWM, sv.leftY);
        bts7960SetMotor(CH_R_RPWM, CH_R_LPWM, sv.rightY);

        vTaskDelay(pdMS_TO_TICKS(MOTOR_PERIOD_MS));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 3 — DEBUG / LOGGING  [Core 1, Prioridad 1]
// ─────────────────────────────────────────────────────────────────────────────
void taskDebug(void* pv) {
    ButtonEvent be;
    for (;;) {
        if (xQueueReceive(xButtonQueue, &be, portMAX_DELAY) == pdTRUE) {
            switch (be.id) {
                case ButtonEvent::A:      Serial.println("Botón A presionado");                            break;
                case ButtonEvent::B:      Serial.println("Botón B presionado");                            break;
                case ButtonEvent::X:      Serial.println("Botón X presionado");                            break;
                case ButtonEvent::Y:      Serial.println("Botón Y presionado");                            break;
                case ButtonEvent::L1:     Serial.println("Botón L1 presionado");                           break;
                case ButtonEvent::R1:     Serial.println("Botón R1 presionado");                           break;
                case ButtonEvent::L3:     Serial.println("Botón L3 presionado");                           break;
                case ButtonEvent::R3:     Serial.println("Botón R3 presionado");                           break;
                case ButtonEvent::SELECT: Serial.println("Botón Select presionado");                       break;
                case ButtonEvent::L2_AX:  Serial.printf("Gatillo L2 valor: %d\n",    be.val);             break;
                case ButtonEvent::R2_AX:  Serial.printf("Gatillo R2 valor: %d\n",    be.val);             break;
                case ButtonEvent::DPAD_U: Serial.println("D-Pad arriba presionado");                      break;
                case ButtonEvent::DPAD_D: Serial.println("D-Pad abajo presionado");                       break;
                case ButtonEvent::DPAD_L: Serial.println("D-Pad izquierda presionado");                   break;
                case ButtonEvent::DPAD_R: Serial.println("D-Pad derecha presionado");                     break;
                case ButtonEvent::STICK_L: Serial.printf("Stick izquierdo: X=%d, Y=%d\n", be.val, be.val2); break;
                case ButtonEvent::STICK_R: Serial.printf("Stick derecho:   X=%d, Y=%d\n", be.val, be.val2); break;
            }
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 5 — PARADA DE EMERGENCIA  [Core 1, Prioridad 5]
//
//  Toggle mediante botón START.
//
//  Al ACTIVAR:
//    1. bts7960DisableAll() — deshabilita los módulos físicamente (EN=LOW)
//    2. Desconecta los gamepads
//    3. Inicia pairing para reconectar el mando
//    4. Parpadeo rápido del LED
//
//  Al DESACTIVAR:
//    1. bts7960EnableAll() — reactiva los módulos (EN=HIGH)
//    2. Levanta el flag y reinicia pairing
// ─────────────────────────────────────────────────────────────────────────────
void taskEmergencyStop(void* pv) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        xSemaphoreTake(xEmgMutex, portMAX_DELAY);
        const bool wasActive = gEmergency;
        gEmergency           = !wasActive;
        xSemaphoreGive(xEmgMutex);

        if (!wasActive) {
            // ════════ ACTIVAR EMERGENCIA ════════
            Serial.println("╔════════════════════════════╗");
            Serial.println("║   🚨 EMERGENCIA ACTIVADA   ║");
            Serial.println("╚════════════════════════════╝");

            // 1. Deshabilitar módulos BTS7960 físicamente
            bts7960DisableAll();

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

            // 3. Reiniciar pairing
            gPairing = true;
            digitalWrite(LED_PIN, LOW);

            // 4. Parpadeo rápido: indicador visual
            for (int i = 0; i < 8; i++) {
                digitalWrite(LED_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(100));
                digitalWrite(LED_PIN, LOW);  vTaskDelay(pdMS_TO_TICKS(100));
            }

        } else {
            // ════════ DESACTIVAR EMERGENCIA ════════
            Serial.println("╔════════════════════════════╗");
            Serial.println("║   ✔ EMERGENCIA LEVANTADA   ║");
            Serial.println("╚════════════════════════════╝");

            // 1. Reactivar módulos BTS7960
            bts7960EnableAll();

            // 2. Reiniciar ciclo normal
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
    Serial.println("   ESP32 + BTS7960  |  FreeRTOS v2.0     ");
    Serial.println("══════════════════════════════════════════");

    // Inicializar BTS7960 (PWM LEDC + enable pins)
    bts7960Init();

    // Bluepad32
    Serial.println("[BT] Iniciando Bluepad32...");
    BP32.setup(&onConnectedGamepad, &onDisconnectedGamepad);

    // Recursos FreeRTOS
    xCtrlMutex   = xSemaphoreCreateMutex();
    xEmgMutex    = xSemaphoreCreateMutex();
    xStickQueue  = xQueueCreate(1,  sizeof(StickValues));
    xButtonQueue = xQueueCreate(20, sizeof(ButtonEvent));

    if (!xCtrlMutex || !xEmgMutex || !xStickQueue || !xButtonQueue) {
        Serial.println("[ERROR] Fallo al crear recursos FreeRTOS. Reiniciando...");
        esp_restart();
    }

    // Crear tareas
    // Core 0: T4 y T1 (Bluepad32 corre en Core 0)
    // Core 1: T2, T3, T5 (tiempo real + debug + emergencia)
    xTaskCreatePinnedToCore(taskGamepadConn,   "T4_Conn",  4096, NULL, PRI_CONN,  NULL,       0);
    xTaskCreatePinnedToCore(taskGamepadRead,   "T1_Read",  4096, NULL, PRI_READ,  NULL,       0);
    xTaskCreatePinnedToCore(taskMotorControl,  "T2_Motor", 4096, NULL, PRI_MOTOR, NULL,       1);
    xTaskCreatePinnedToCore(taskDebug,         "T3_Debug", 4096, NULL, PRI_DEBUG, NULL,       1);
    xTaskCreatePinnedToCore(taskEmergencyStop, "T5_Emg",   4096, NULL, PRI_EMG,   &hEmgTask, 1);

    Serial.println("[OK] 5 tareas FreeRTOS activas. Sistema listo.");
}

// ─────────────────────────────────────────────────────────────────────────────
//  LOOP — Cede el CPU al scheduler
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
    vTaskDelay(portMAX_DELAY);
}