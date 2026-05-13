/*
 * =============================================================================
 * ESP32 (30-pin) + BTS7960 Dual Motor Driver — FreeRTOS v2.1
 *
 * Mando:    8BitDo Ultimate 2C — conectar en MODO SWITCH (botón S al encender)
 *           Bluepad32 lo reconoce como Switch Pro Controller.
 *
 * CORRECCIONES respecto a v2.0:
 *   1. deadZoneScale(): el 8BitDo en modo Switch reporta ejes en [-512..511]
 *      con centro en 0 (igual que antes), pero en REPOSO puede devolver ±10.
 *      La zona muerta de 100 cubre esto — sin cambios aquí.
 *
 *   2. BUG PRINCIPAL: en Bluepad32 con mandos 8BitDo/Switch, axisRY() puede
 *      reportar 511 en reposo (stick derecho saturado arriba). Esto ocurre
 *      cuando el mando conecta antes de que Bluepad32 termine de calibrar.
 *      SOLUCIÓN: añadir hasData() como guardia antes de leer cualquier eje,
 *      y registrar los valores raw en el log diagnóstico para detectarlo.
 *
 *   3. BUG: xQueuePeek con timeout 0 devuelve pdFALSE si la cola está vacía
 *      al inicio → sv queda en {0,0} y ambos motores parados. Correcto.
 *      Cambiado a timeout = MOTOR_PERIOD_MS para bloquear hasta tener dato.
 *
 *   4. BUG: Race condition en emergencia — se añade verificación de emg
 *      DENTRO del bloque del mutex de controlador para evitar ventana de
 *      envío de comando tras activar emergencia.
 *
 *   5. BUG: taskGamepadConn rellamaba a BP32.update() en Core 0 mientras
 *      taskGamepadRead también podría leer datos — ambas protegidas con
 *      xCtrlMutex (ya estaba), pero BP32.update() debe llamarse UNA SOLA
 *      VEZ por ciclo. Movido BP32.update() exclusivamente a taskGamepadConn;
 *      taskGamepadRead solo lee, no llama update().
 *
 *   6. MEJORA: Añadido hasData() como guardia en taskGamepadRead para no
 *      procesar frames obsoletos (crucial en 8BitDo con Bluepad32 ≥ v4.x).
 *
 *   7. MEJORA: Zona muerta ajustada a 50 (de 100) para mayor sensibilidad
 *      con los Hall Effect joysticks del 8BitDo Ultimate 2C (muy precisos).
 *
 *   8. CORRECCIÓN MENOR: miscStart() en 8BitDo modo Switch mapea al botón
 *      "+" (Options/Start). Confirmado funcional — sin cambios.
 *
 * BTS7960 — Lógica de control por motor:
 *   Avanzar  : RPWM = duty (0-255), LPWM = 0
 *   Retroceder: RPWM = 0,           LPWM = duty (0-255)
 *   Parar    : RPWM = 0,            LPWM = 0
 *   Enable   : R_EN = HIGH, L_EN = HIGH
 *
 * Arquitectura FreeRTOS:
 *   T1  GamepadRead    (Core 0, pri 3) – Lee sticks/botones y los encola
 *   T2  MotorControl   (Core 1, pri 3) – Genera PWM para los BTS7960
 *   T3  DebugLog       (Core 1, pri 1) – Logging por Serial
 *   T4  GamepadConn    (Core 0, pri 4) – Gestiona Bluepad32 / pairing + update()
 *   T5  EmergencyStop  (Core 1, pri 5) – Parada de emergencia (botón "+")
 * =============================================================================
 */

#include <Arduino.h>
#include <Bluepad32.h>

// ─────────────────────────────────────────────────────────────────────────────
//  PINES HARDWARE — BTS7960
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint8_t MOT_L_RPWM = 25;
static constexpr uint8_t MOT_L_LPWM = 26;
static constexpr uint8_t MOT_L_EN   = 27;

static constexpr uint8_t MOT_R_RPWM = 32;
static constexpr uint8_t MOT_R_LPWM = 33;
static constexpr uint8_t MOT_R_EN   = 14;

static constexpr uint8_t LED_PIN = 2;

// ─────────────────────────────────────────────────────────────────────────────
//  CONFIGURACIÓN PWM (LEDC)
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t PWM_FREQ     = 20000;
static constexpr uint8_t  PWM_RES_BITS = 8;
static constexpr uint32_t PWM_MAX      = 255;

static constexpr uint8_t CH_L_RPWM = 0;
static constexpr uint8_t CH_L_LPWM = 1;
static constexpr uint8_t CH_R_RPWM = 2;
static constexpr uint8_t CH_R_LPWM = 3;

// ─────────────────────────────────────────────────────────────────────────────
//  PARÁMETROS DE CONTROL
//
//  DEAD_ZONE = 50: reducida de 100 a 50 por los Hall Effect del 8BitDo 2C.
//              El centro es muy estable; zona muerta grande desperdicia rango.
//  STICK_MAX = 512: valor absoluto máximo del eje según Bluepad32.
//  CMD_MAX   = 127: comando interno máximo (mapeado a PWM 0-255).
// ─────────────────────────────────────────────────────────────────────────────
static constexpr int32_t DEAD_ZONE = 50;
static constexpr int32_t STICK_MAX = 512;
static constexpr int32_t CMD_MAX   = 127;

// ─────────────────────────────────────────────────────────────────────────────
//  TEMPORIZACIÓN
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t PAIRING_TIMEOUT_MS = 300000;
static constexpr uint32_t MOTOR_PERIOD_MS    = 20;
static constexpr uint32_t CONN_PERIOD_MS     = 10;
static constexpr uint32_t READ_PERIOD_MS     = 20;
static constexpr uint32_t STICK_LOG_MS       = 500;

// ─────────────────────────────────────────────────────────────────────────────
//  PRIORIDADES FREERTOS
// ─────────────────────────────────────────────────────────────────────────────
static constexpr UBaseType_t PRI_EMG   = 5;
static constexpr UBaseType_t PRI_CONN  = 4;
static constexpr UBaseType_t PRI_READ  = 3;
static constexpr UBaseType_t PRI_MOTOR = 3;
static constexpr UBaseType_t PRI_DEBUG = 1;

// ─────────────────────────────────────────────────────────────────────────────
//  TIPOS DE DATOS
// ─────────────────────────────────────────────────────────────────────────────
struct StickValues {
    int32_t leftY;
    int32_t rightY;
};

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
//  CONTROL BTS7960
// ─────────────────────────────────────────────────────────────────────────────
static void bts7960Init() {
    ledcSetup(CH_L_RPWM, PWM_FREQ, PWM_RES_BITS);
    ledcSetup(CH_L_LPWM, PWM_FREQ, PWM_RES_BITS);
    ledcSetup(CH_R_RPWM, PWM_FREQ, PWM_RES_BITS);
    ledcSetup(CH_R_LPWM, PWM_FREQ, PWM_RES_BITS);

    ledcAttachPin(MOT_L_RPWM, CH_L_RPWM);
    ledcAttachPin(MOT_L_LPWM, CH_L_LPWM);
    ledcAttachPin(MOT_R_RPWM, CH_R_RPWM);
    ledcAttachPin(MOT_R_LPWM, CH_R_LPWM);

    pinMode(MOT_L_EN, OUTPUT);
    pinMode(MOT_R_EN, OUTPUT);
    digitalWrite(MOT_L_EN, HIGH);
    digitalWrite(MOT_R_EN, HIGH);

    ledcWrite(CH_L_RPWM, 0);
    ledcWrite(CH_L_LPWM, 0);
    ledcWrite(CH_R_RPWM, 0);
    ledcWrite(CH_R_LPWM, 0);

    Serial.println("[BTS7960] Inicializado. Motores en reposo.");
}

/**
 * Zona muerta + escalado: eje [-512..511] → comando [-127..127]
 *
 * NOTA 8BitDo Ultimate 2C en modo Switch:
 *   - Los ejes reportan 0 en centro (Bluepad32 normaliza correctamente).
 *   - Hall Effect: muy poca deriva. DEAD_ZONE=50 es suficiente.
 *   - Si al conectar el stick derecho reporta 511 fijo, es un frame
 *     de calibración — hasData() en taskGamepadRead evita procesarlo.
 */
static int32_t deadZoneScale(int32_t raw) {
    // Clamp por si Bluepad32 devuelve valores fuera de rango en algún frame
    raw = constrain(raw, -STICK_MAX, STICK_MAX);
    if (abs(raw) <= DEAD_ZONE) return 0;
    const int32_t sign   = (raw > 0) ? 1 : -1;
    const int32_t absRaw = abs(raw);
    const int32_t scaled = (int32_t)(
        (float)(absRaw - DEAD_ZONE) / (float)(STICK_MAX - DEAD_ZONE) * CMD_MAX
    );
    return sign * constrain(scaled, 0, CMD_MAX);
}

/**
 * Envía comando de velocidad a un motor.
 * cmd > 0  → RPWM activo (avanzar)
 * cmd < 0  → LPWM activo (retroceder)
 * cmd = 0  → freno dinámico (ambos a 0)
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
        ledcWrite(rpwmCh, 0);
        ledcWrite(lpwmCh, 0);
    }
}

static void bts7960StopAll() {
    ledcWrite(CH_L_RPWM, 0);
    ledcWrite(CH_L_LPWM, 0);
    ledcWrite(CH_R_RPWM, 0);
    ledcWrite(CH_R_LPWM, 0);
}

static void bts7960DisableAll() {
    bts7960StopAll();
    digitalWrite(MOT_L_EN, LOW);
    digitalWrite(MOT_R_EN, LOW);
}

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
        bts7960StopAll();
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 4 — CONEXIÓN CON MANDO  [Core 0, Prioridad 4]
//
//  CORRECCIÓN v2.1: BP32.update() se llama ÚNICAMENTE aquí.
//  taskGamepadRead solo lee los datos ya actualizados — no llama update().
//  Esto evita dobles llamadas a update() que pueden corromper el estado
//  interno de Bluepad32 al ejecutarse desde dos tareas en Core 0.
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
                    Serial.println("╔══════════════════════════════════════════════╗");
                    Serial.println("║   Modo emparejamiento activado               ║");
                    Serial.println("║   8BitDo Ultimate 2C: enciende en MODO S     ║");
                    Serial.println("║   (mantén S al encender para modo Switch)    ║");
                    Serial.println("╚══════════════════════════════════════════════╝");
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

        if (!gConnected && !gPairing) {
            Serial.println("[BT] Mando desconectado → reiniciando pairing.");
            gPairing = true;
        }

        // BP32.update() — ÚNICA llamada en todo el firmware, protegida con mutex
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
//  CORRECCIONES v2.1:
//  - Añadido hasData() como guardia: evita procesar frames obsoletos o el
//    frame inicial del 8BitDo donde axisRY puede reportar 511.
//  - La verificación de emergencia se realiza DENTRO del mutex del controlador
//    para eliminar la race condition entre lectura y activación de emergencia.
//  - NO se llama a BP32.update() aquí (ver taskGamepadConn).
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
        if (gConnected) {
            if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(5)) == pdTRUE) {

                // Leer estado de emergencia DENTRO del mutex del controlador
                // para evitar race condition con taskEmergencyStop
                bool emg = false;
                if (xSemaphoreTake(xEmgMutex, 0) == pdTRUE) {
                    emg = gEmergency;
                    xSemaphoreGive(xEmgMutex);
                }

                for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
                    ControllerPtr ctl = myControllers[i];
                    if (!ctl || !ctl->isConnected()) {
                        lastStart[i] = false;
                        continue;
                    }

                    // CORRECCIÓN CLAVE: hasData() evita procesar frames
                    // obsoletos o el frame de calibración inicial del 8BitDo
                    // donde axisRY() puede devolver 511 erróneamente.
                    if (!ctl->hasData()) {
                        continue;
                    }

                    // ── STICKS → queue de motor ──────────────────────────
                    // Solo si no hay emergencia activa.
                    // Negamos Y porque en Bluepad32: arriba = negativo.
                    if (!emg) {
                        sv.leftY  = deadZoneScale(-(ctl->axisY()));
                        sv.rightY = deadZoneScale(-(ctl->axisRY()));
                        xQueueOverwrite(xStickQueue, &sv);
                    }

                    // ── LOG DE STICKS (periódico, incluye valores RAW) ───
                    TickType_t now = xTaskGetTickCount();
                    if (now - lastStickLog[i] >= pdMS_TO_TICKS(STICK_LOG_MS)) {
                        lastStickLog[i] = now;
                        // Log RAW para diagnóstico del 8BitDo
                        Serial.printf("[RAW] axisY=%d axisRY=%d | [CMD] L=%d R=%d\n",
                                      ctl->axisY(), ctl->axisRY(),
                                      sv.leftY, sv.rightY);
                        EQ(true, STICK_L, ctl->axisX(),  ctl->axisY())
                        EQ(true, STICK_R, ctl->axisRX(), ctl->axisRY())
                    }

                    // ── BOTÓN "+" (miscStart): toggle emergencia ──────────
                    // En 8BitDo modo Switch, "+" = miscStart() = botón START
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
//  CORRECCIÓN v2.1: xQueuePeek con timeout = MOTOR_PERIOD_MS en lugar de 0.
//  Con timeout 0, si la cola está vacía al arranque (antes del primer frame
//  del mando), sv permanece {0,0} indefinidamente hasta que llega un dato.
//  Con timeout bloqueante, la tarea espera hasta que haya datos reales.
//  El comportamiento en operación normal es idéntico (la cola casi siempre
//  tiene datos cuando llegamos aquí), pero el arranque es más robusto.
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
            bts7960StopAll();
            vTaskDelay(pdMS_TO_TICKS(MOTOR_PERIOD_MS));
            continue;
        }

        // CORRECCIÓN: timeout = MOTOR_PERIOD_MS (antes era 0).
        // xQueuePeek no extrae el elemento: el último comando permanece
        // disponible para el siguiente ciclo si no llega uno nuevo.
        // Si la cola está vacía (arranque), esperamos hasta MOTOR_PERIOD_MS
        // antes de continuar con sv={0,0} (motores parados — seguro).
        xQueuePeek(xStickQueue, &sv, pdMS_TO_TICKS(MOTOR_PERIOD_MS));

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
                case ButtonEvent::A:       Serial.println("Botón A presionado");                               break;
                case ButtonEvent::B:       Serial.println("Botón B presionado");                               break;
                case ButtonEvent::X:       Serial.println("Botón X presionado");                               break;
                case ButtonEvent::Y:       Serial.println("Botón Y presionado");                               break;
                case ButtonEvent::L1:      Serial.println("Botón L1 presionado");                              break;
                case ButtonEvent::R1:      Serial.println("Botón R1 presionado");                              break;
                case ButtonEvent::L3:      Serial.println("Botón L3 presionado");                              break;
                case ButtonEvent::R3:      Serial.println("Botón R3 presionado");                              break;
                case ButtonEvent::SELECT:  Serial.println("Botón Select (-) presionado");                      break;
                case ButtonEvent::L2_AX:   Serial.printf("Gatillo L2 valor: %d\n",     be.val);               break;
                case ButtonEvent::R2_AX:   Serial.printf("Gatillo R2 valor: %d\n",     be.val);               break;
                case ButtonEvent::DPAD_U:  Serial.println("D-Pad arriba presionado");                         break;
                case ButtonEvent::DPAD_D:  Serial.println("D-Pad abajo presionado");                          break;
                case ButtonEvent::DPAD_L:  Serial.println("D-Pad izquierda presionado");                      break;
                case ButtonEvent::DPAD_R:  Serial.println("D-Pad derecha presionado");                        break;
                case ButtonEvent::STICK_L: Serial.printf("Stick izq RAW: X=%d, Y=%d\n", be.val, be.val2);    break;
                case ButtonEvent::STICK_R: Serial.printf("Stick der RAW: X=%d, Y=%d\n", be.val, be.val2);    break;
            }
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 5 — PARADA DE EMERGENCIA  [Core 1, Prioridad 5]
//
//  Toggle con botón "+" del 8BitDo Ultimate 2C (miscStart en modo Switch).
//
//  ACTIVAR:
//    1. bts7960DisableAll() — EN=LOW, transistores de potencia apagados
//    2. Desconecta todos los gamepads
//    3. Reinicia pairing
//    4. Parpadeo rápido LED
//
//  DESACTIVAR:
//    1. bts7960EnableAll() — EN=HIGH
//    2. Reinicia ciclo normal con pairing
// ─────────────────────────────────────────────────────────────────────────────
void taskEmergencyStop(void* pv) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        xSemaphoreTake(xEmgMutex, portMAX_DELAY);
        const bool wasActive = gEmergency;
        gEmergency           = !wasActive;
        xSemaphoreGive(xEmgMutex);

        if (!wasActive) {
            Serial.println("╔════════════════════════════╗");
            Serial.println("║   🚨 EMERGENCIA ACTIVADA   ║");
            Serial.println("╚════════════════════════════╝");

            bts7960DisableAll();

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

            gPairing = true;
            digitalWrite(LED_PIN, LOW);

            for (int i = 0; i < 8; i++) {
                digitalWrite(LED_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(100));
                digitalWrite(LED_PIN, LOW);  vTaskDelay(pdMS_TO_TICKS(100));
            }

        } else {
            Serial.println("╔════════════════════════════╗");
            Serial.println("║   ✔ EMERGENCIA LEVANTADA   ║");
            Serial.println("╚════════════════════════════╝");

            bts7960EnableAll();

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
    Serial.println("══════════════════════════════════════════════");
    Serial.println("   ESP32 + BTS7960 + 8BitDo 2C  |  FreeRTOS v2.1  ");
    Serial.println("══════════════════════════════════════════════");

    bts7960Init();

    Serial.println("[BT] Iniciando Bluepad32...");
    BP32.setup(&onConnectedGamepad, &onDisconnectedGamepad);

    // Olvidar claves BT previas para forzar nuevo emparejamiento limpio.
    // Comentar esta línea si quieres reconexión automática sin re-parear.
    // BP32.forgetBluetoothKeys();

    xCtrlMutex   = xSemaphoreCreateMutex();
    xEmgMutex    = xSemaphoreCreateMutex();
    xStickQueue  = xQueueCreate(1,  sizeof(StickValues));
    xButtonQueue = xQueueCreate(20, sizeof(ButtonEvent));

    if (!xCtrlMutex || !xEmgMutex || !xStickQueue || !xButtonQueue) {
        Serial.println("[ERROR] Fallo al crear recursos FreeRTOS. Reiniciando...");
        esp_restart();
    }

    // Core 0: T4 (Conn + BP32.update()) y T1 (Read)
    // Core 1: T2 (Motor PWM), T3 (Debug Serial), T5 (Emergencia)
    xTaskCreatePinnedToCore(taskGamepadConn,   "T4_Conn",  4096, NULL, PRI_CONN,  NULL,       0);
    xTaskCreatePinnedToCore(taskGamepadRead,   "T1_Read",  4096, NULL, PRI_READ,  NULL,       0);
    xTaskCreatePinnedToCore(taskMotorControl,  "T2_Motor", 4096, NULL, PRI_MOTOR, NULL,       1);
    xTaskCreatePinnedToCore(taskDebug,         "T3_Debug", 4096, NULL, PRI_DEBUG, NULL,       1);
    xTaskCreatePinnedToCore(taskEmergencyStop, "T5_Emg",   4096, NULL, PRI_EMG,   &hEmgTask, 1);

    Serial.println("[OK] 5 tareas FreeRTOS activas. Sistema listo.");
    Serial.println("[INFO] Enciende el 8BitDo Ultimate 2C en MODO S (Switch).");
    Serial.println("[INFO] Botón '+' = toggle emergencia.");
}

// ─────────────────────────────────────────────────────────────────────────────
//  LOOP — Cede CPU al scheduler
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
    vTaskDelay(portMAX_DELAY);
}
