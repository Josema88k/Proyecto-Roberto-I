/*
 * =============================================================================
 * ESP32 (30-pin) + Roboteq AX2850 + LCD 16×2 I2C — FreeRTOS v3.0
 *
 * HARDWARE NECESARIO:
 *   - ESP32 (30-pin)
 *   - Roboteq AX2850 (controlador de motores, RS232)
 *   - MAX3232 (conversor TTL 3.3V ↔ RS-232 ±12V)
 *   - LCD 16×2 con módulo I2C (PCF8574, dirección 0x27 ó 0x3F)
 *   - Gamepad Bluetooth (Bluepad32)
 *
 * LIBRERÍA REQUERIDA:
 *   Arduino IDE : "LiquidCrystal I2C" por Frank de Brabander (Library Manager)
 *   PlatformIO  : lib_deps = marcoschwartz/LiquidCrystal_I2C@^1.1.4
 *
 * CONEXIONES:
 *   UART TX2  GPIO 17  →  MAX3232  →  DB15 pin 3 (AX2850 RxData)
 *   UART RX2  GPIO 16  ←  MAX3232  ←  DB15 pin 2 (AX2850 TxData)
 *   GND       GND      ←  MAX3232  →  DB15 pin 5 (GND)
 *   I2C SDA   GPIO 21  →  LCD SDA
 *   I2C SCL   GPIO 22  →  LCD SCL
 *   3.3V                →  MAX3232 VCC
 *
 * PROTOCOLO AX2850 (Manual §13, p.134):
 *   9600 bps | 7 bits datos | Paridad PAR | 1 stop bit
 *   Comandos  : !Ann / !ann (canal 1) | !Bnn / !bnn (canal 2)
 *   Telemetría: ?a (amps batería)     | ?e (voltajes)
 *               ?v (potencia motores)
 *
 * PANTALLAS LCD (rotan cada 2 s):
 *   [0] Estado     : "AX2850 ROVER" + estado conexión
 *   [1] Motores    : % comando + potencia AX2850
 *   [2] Telemetría : Amps + voltajes batería
 *
 * TAREAS FREERTOS:
 *   T1 GamepadRead   (Core 0, pri 3) – Lectura sticks/botones
 *   T2 MotorControl  (Core 1, pri 3) – Comandos RS232 + telemetría
 *   T3 DebugLog      (Core 1, pri 1) – Log por Serial
 *   T4 GamepadConn   (Core 0, pri 4) – Gestión BT / pairing
 *   T5 Emergency     (Core 1, pri 5) – Parada de emergencia (START)
 *   T6 LCDDisplay    (Core 1, pri 2) – Actualización pantalla LCD
 * =============================================================================
 */

#include <Arduino.h>
#include <Bluepad32.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ─────────────────────────────────────────────────────────────────────────────
//  PINES HARDWARE
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint8_t UART_TX_PIN = 17;   // ESP32 TX2 → MAX3232 → DB15 pin 3
static constexpr uint8_t UART_RX_PIN = 16;   // ESP32 RX2 ← MAX3232 ← DB15 pin 2
static constexpr uint8_t I2C_SDA_PIN = 21;   // LCD SDA
static constexpr uint8_t I2C_SCL_PIN = 22;   // LCD SCL
static constexpr uint8_t LED_PIN     = 2;

// ─────────────────────────────────────────────────────────────────────────────
//  LCD
//  Dirección más común: 0x27 (PCF8574). Si no responde, prueba 0x3F (PCF8574A).
//  Para escanear la dirección real, usar el sketch "I2C Scanner".
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint8_t LCD_I2C_ADDR = 0x27;
LiquidCrystal_I2C lcd(LCD_I2C_ADDR, 16, 2);

// ─────────────────────────────────────────────────────────────────────────────
//  PROTOCOLO AX2850 (Manual §13, p.134)
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t AX2850_BAUD     = 9600;
static constexpr uint32_t AX2850_SERIAL   = SERIAL_7E1;  // 7 bits, Even, 1 stop
static constexpr int32_t  MOTOR_CMD_MAX   = 127;          // 0x7F
static constexpr uint32_t QUERY_TIMEOUT_MS = 80;

// ─────────────────────────────────────────────────────────────────────────────
//  GAMEPAD
// ─────────────────────────────────────────────────────────────────────────────
static constexpr int32_t DEAD_ZONE = 100;
static constexpr int32_t STICK_MAX = 512;

// ─────────────────────────────────────────────────────────────────────────────
//  TEMPORIZACIÓN
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t PAIRING_TIMEOUT_MS  = 300000;
static constexpr uint32_t MOTOR_PERIOD_MS     = 20;    // 50 Hz
static constexpr uint32_t CONN_PERIOD_MS      = 10;    // 100 Hz
static constexpr uint32_t READ_PERIOD_MS      = 20;
static constexpr uint32_t STICK_LOG_MS        = 500;
static constexpr uint32_t LCD_REFRESH_MS      = 400;   // Actualizar LCD cada 400 ms
static constexpr uint32_t LCD_SCREEN_SECS_MS  = 2000;  // Cambiar pantalla cada 2 s
static constexpr uint32_t TELEM_AMPS_CYCLES   = 40;    // Query ?a cada 40×20ms = 800ms
static constexpr uint32_t TELEM_VOLT_CYCLES   = 80;    // Query ?e cada 80×20ms = 1600ms
static constexpr uint32_t TELEM_PWR_CYCLES    = 60;    // Query ?v cada 60×20ms = 1200ms

// ─────────────────────────────────────────────────────────────────────────────
//  PRIORIDADES FREERTOS
// ─────────────────────────────────────────────────────────────────────────────
static constexpr UBaseType_t PRI_EMG   = 5;
static constexpr UBaseType_t PRI_CONN  = 4;
static constexpr UBaseType_t PRI_READ  = 3;
static constexpr UBaseType_t PRI_MOTOR = 3;
static constexpr UBaseType_t PRI_LCD   = 2;
static constexpr UBaseType_t PRI_DEBUG = 1;

// ─────────────────────────────────────────────────────────────────────────────
//  TIPOS DE DATOS INTER-TAREA
// ─────────────────────────────────────────────────────────────────────────────

struct StickValues {
    int32_t leftY;   // Motor izquierdo [-127..127]
    int32_t rightY;  // Motor derecho   [-127..127]
};

struct ButtonEvent {
    enum BtnId : uint8_t {
        A, B, X, Y, L1, R1, L3, R3, SELECT,
        L2_AX, R2_AX,
        DPAD_U, DPAD_D, DPAD_L, DPAD_R,
        STICK_L, STICK_R
    } id;
    int32_t val;
    int32_t val2;
};

/** Estado del sistema: qué muestra el LCD y controla T5 */
enum SystemState : uint8_t {
    SYS_PAIRING,
    SYS_CONNECTED,
    SYS_EMERGENCY
};

/**
 * Datos que T6 (LCD) lee y T2/T1/T5 escriben.
 * Protegidos por xDisplayMutex.
 */
struct DisplayData {
    SystemState state      = SYS_PAIRING;

    // Comandos actuales enviados a los motores
    int32_t     leftCmd    = 0;    // [-127..127]
    int32_t     rightCmd   = 0;

    // Telemetría ?a — Amps (Manual §13 p.140)
    // Nota: raw byte ≈ amperios directos (sin calibración factory)
    uint8_t     rawAmps1   = 0;   // Motor 1
    uint8_t     rawAmps2   = 0;   // Motor 2

    // Telemetría ?e — Voltajes (Manual §13 p.141, conversión p.68)
    //   battVolt = 55.0 × raw / 256
    //   intVolt  = 28.5 × raw / 256
    float       battVolt   = 0.f;
    float       intVolt    = 0.f;

    // Telemetría ?v — Potencia aplicada (Manual §13 p.140)
    // Rango 0-127 = 0-100% potencia real aplicada por el controlador
    uint8_t     rawPwr1    = 0;
    uint8_t     rawPwr2    = 0;

    // Flag: se han recibido datos de telemetría al menos una vez
    bool        telemOk    = false;
};

// ─────────────────────────────────────────────────────────────────────────────
//  ESTADO GLOBAL
// ─────────────────────────────────────────────────────────────────────────────
ControllerPtr myControllers[BP32_MAX_GAMEPADS];

QueueHandle_t     xStickQueue;    // StickValues (cap. 1)
QueueHandle_t     xButtonQueue;   // ButtonEvent (cap. 20)
SemaphoreHandle_t xCtrlMutex;     // Bluepad32 / myControllers[]
SemaphoreHandle_t xEmgMutex;      // gEmergency
SemaphoreHandle_t xDisplayMutex;  // gDisplay

volatile bool gEmergency = false;
volatile bool gPairing   = true;
volatile bool gConnected = false;

DisplayData  gDisplay;
TaskHandle_t hEmgTask = nullptr;

// ─────────────────────────────────────────────────────────────────────────────
//  HELPERS AX2850
// ─────────────────────────────────────────────────────────────────────────────

/**
 * Zona muerta + escalado: stick [-512..511] → comando [-127..127]
 */
static int32_t deadZoneScale(int32_t raw) {
    if (abs(raw) <= DEAD_ZONE) return 0;
    const int32_t sign   = (raw > 0) ? 1 : -1;
    const int32_t absRaw = abs(raw);
    const int32_t scaled = (int32_t)(
        (float)(absRaw - DEAD_ZONE) / (float)(STICK_MAX - DEAD_ZONE) * MOTOR_CMD_MAX
    );
    return sign * constrain(scaled, 0, MOTOR_CMD_MAX);
}

/**
 * Envía comando de velocidad al AX2850 (Manual §13 p.139).
 *
 * Formato:  !Mnn\r  —  M en mayúscula = avanzar, minúscula = retroceder
 * CRÍTICO:  nn SIEMPRE 2 dígitos hex ("!a5" → rechazado; usar "!a05")
 */
static void ax2850SendMotor(char motor, int32_t cmd) {
    char    buf[8];
    uint8_t val = (uint8_t)constrain(abs(cmd), 0, MOTOR_CMD_MAX);
    if (motor == '1') {
        snprintf(buf, sizeof(buf), "!%c%02X\r", (cmd >= 0) ? 'A' : 'a', val);
    } else {
        snprintf(buf, sizeof(buf), "!%c%02X\r", (cmd >= 0) ? 'B' : 'b', val);
    }
    Serial2.print(buf);
}

/** Para ambos motores con valor 0 (Manual p.139: "!A00 channel 1 to 0") */
static void ax2850StopAll() {
    Serial2.print("!A00\r");
    Serial2.print("!B00\r");
    Serial2.flush();
}

/**
 * Envía un query al AX2850 y parsea 2 valores hex de la respuesta.
 *
 * El AX2850 en RS232 hace eco de cada carácter recibido (Manual p.137).
 * Formato de respuesta:
 *   [eco del query] → ignorado (se salta)
 *   nn\r            → primer valor hex
 *   mm\r            → segundo valor hex
 *
 * Conversiones (Manual p.68 y §13 p.140-141):
 *   ?a → amps motor 1 y 2  (0-255 raw ≈ amperios)
 *   ?v → potencia motores  (0-127 = 0-100%)
 *   ?e → voltajes: bat = 55*v/256 | interna = 28.5*v/256
 *
 * @return true si se parsearon 2 valores con éxito
 */
static bool ax2850Query(const char* query, uint8_t* v1, uint8_t* v2) {
    // 1. Vaciar buffer RX pendiente (ecos anteriores, acks '+'/'-')
    while (Serial2.available()) Serial2.read();

    // 2. Enviar query
    Serial2.print(query);
    Serial2.print('\r');

    const unsigned long t0      = millis();
    const int           echoLen = (int)strlen(query) + 1;  // +1 por '\r'

    // 3. Saltar el eco del query (mismo nº de bytes que el query + '\r')
    int skipped = 0;
    while (skipped < echoLen && millis() - t0 < QUERY_TIMEOUT_MS) {
        if (Serial2.available()) { Serial2.read(); skipped++; }
        else vTaskDelay(pdMS_TO_TICKS(1));
    }

    // 4. Leer 2 líneas hex terminadas en '\r'
    uint8_t vals[2]  = {0, 0};
    int     linesOk  = 0;

    while (linesOk < 2 && (millis() - t0) < QUERY_TIMEOUT_MS) {
        char lineBuf[6] = {};
        int  pos        = 0;
        bool gotLine    = false;

        unsigned long lineT = millis();
        while (!gotLine && (millis() - lineT) < 40) {
            if (!Serial2.available()) { vTaskDelay(pdMS_TO_TICKS(1)); continue; }
            char c = (char)Serial2.read();
            if (c == '\r' || c == '\n') {
                if (pos > 0) gotLine = true;          // Fin de línea con datos
            } else if (isxdigit((unsigned char)c) && pos < 4) {
                lineBuf[pos++] = c;
            }
            // Ignorar '+', '-', '?' y otros caracteres no hex
        }

        if (gotLine) {
            char* endPtr = nullptr;
            long  val    = strtol(lineBuf, &endPtr, 16);
            if (endPtr != lineBuf) {                  // Parseo exitoso
                vals[linesOk++] = (uint8_t)constrain(val, 0, 255);
            }
        }
    }

    *v1 = vals[0];
    *v2 = vals[1];
    return (linesOk >= 2);
}

/**
 * Secuencia de inicio RS232 (Manual §13 p.136).
 *
 * Si el AX2850 está en modo R/C (factory default), enviar 10 CR
 * lo cambia a RS232 temporalmente.
 *
 * Para modo RS232 permanente: configurar parámetro ^00 = 1 ó 2
 * con la utilidad Roborun (Manual §15).
 */
static void ax2850Init() {
    Serial.println("[AX2850] Inicializando RS232...");
    for (int i = 0; i < 10; i++) {
        Serial2.print("\r");
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    vTaskDelay(pdMS_TO_TICKS(300));
    while (Serial2.available()) Serial2.read();   // Descartar "OK" inicial
    ax2850StopAll();
    Serial.println("[AX2850] OK. Motores en reposo.");
}

// ─────────────────────────────────────────────────────────────────────────────
//  HELPERS LCD
// ─────────────────────────────────────────────────────────────────────────────

/**
 * Imprime en una línea de la LCD garantizando exactamente 16 caracteres.
 * Rellena con espacios para borrar el contenido anterior.
 * Si el texto es más largo de 16 chars, lo trunca.
 */
static void lcdLine(uint8_t row, const char* text) {
    char buf[17];
    snprintf(buf, sizeof(buf), "%-16s", text);   // Justificado izquierda, 16 chars
    lcd.setCursor(0, row);
    lcd.print(buf);
}

// ─────────────────────────────────────────────────────────────────────────────
//  CALLBACKS BLUEPAD32
// ─────────────────────────────────────────────────────────────────────────────
void onConnectedGamepad(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] == nullptr) {
            Serial.printf("[BT] Gamepad [%d]: %s\n", i, ctl->getModelName().c_str());
            myControllers[i] = ctl;
            gPairing   = false;
            gConnected = true;
            digitalWrite(LED_PIN, HIGH);
            if (xSemaphoreTake(xDisplayMutex, 0) == pdTRUE) {
                gDisplay.state = SYS_CONNECTED;
                xSemaphoreGive(xDisplayMutex);
            }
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
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) if (myControllers[i]) { any = true; break; }
    gConnected = any;
    if (!any) {
        digitalWrite(LED_PIN, LOW);
        ax2850StopAll();
        if (xSemaphoreTake(xDisplayMutex, 0) == pdTRUE) {
            gDisplay.state    = SYS_PAIRING;
            gDisplay.leftCmd  = 0;
            gDisplay.rightCmd = 0;
            xSemaphoreGive(xDisplayMutex);
        }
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
                pairingStart = millis(); dots = 0;
                if (firstRun) {
                    firstRun = false;
                    Serial.println("╔══════════════════════════════════════╗");
                    Serial.println("║   Modo emparejamiento activado...    ║");
                    Serial.println("║  Pon el mando en modo pairing ahora  ║");
                    Serial.println("╚══════════════════════════════════════╝");
                } else {
                    Serial.println("[BT] Reiniciando búsqueda de mando...");
                }
                if (xSemaphoreTake(xDisplayMutex, 0) == pdTRUE) {
                    gDisplay.state = SYS_PAIRING;
                    xSemaphoreGive(xDisplayMutex);
                }
            }

            if (millis() - lastMsg > 2000) {
                lastMsg = millis();
                dots    = (dots + 1) % 4;
                String d; for (int i = 0; i < dots; i++) d += ".";
                unsigned long rem = (PAIRING_TIMEOUT_MS / 1000) -
                                    ((millis() - pairingStart) / 1000);
                Serial.printf("🔍 Buscando mando%s  (%lus restantes)\n",
                              d.c_str(), rem);
                digitalWrite(LED_PIN, !digitalRead(LED_PIN));
            }

            if (millis() - pairingStart > PAIRING_TIMEOUT_MS) {
                Serial.println("⚠ Tiempo agotado. Continuando sin mando.");
                gPairing = false; pairingStart = 0;
                digitalWrite(LED_PIN, LOW);
            }
        } else {
            pairingStart = 0; dots = 0;
        }

        if (!gConnected && !gPairing) {
            Serial.println("[BT] Mando desconectado → reiniciando pairing.");
            gPairing = true;
        }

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
        if (xSemaphoreTake(xEmgMutex, 0) == pdTRUE) { emg = gEmergency; xSemaphoreGive(xEmgMutex); }

        if (gConnected) {
            if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
                    ControllerPtr ctl = myControllers[i];
                    if (!ctl || !ctl->isConnected()) { lastStart[i] = false; continue; }

                    // ── STICKS → queue motor ─────────────────────────────
                    // Nota: axisY() negativo = stick arriba → invertimos
                    if (!emg) {
                        sv.leftY  = deadZoneScale(-(ctl->axisY()));
                        sv.rightY = deadZoneScale(-(ctl->axisRY()));
                        xQueueOverwrite(xStickQueue, &sv);
                        if (xSemaphoreTake(xDisplayMutex, 0) == pdTRUE) {
                            gDisplay.leftCmd  = sv.leftY;
                            gDisplay.rightCmd = sv.rightY;
                            xSemaphoreGive(xDisplayMutex);
                        }
                    }

                    // ── LOG STICKS periódico ─────────────────────────────
                    TickType_t now = xTaskGetTickCount();
                    if (now - lastStickLog[i] >= pdMS_TO_TICKS(STICK_LOG_MS)) {
                        lastStickLog[i] = now;
                        EQ(true, STICK_L, ctl->axisX(),  ctl->axisY())
                        EQ(true, STICK_R, ctl->axisRX(), ctl->axisRY())
                    }

                    // ── BOTÓN START → emergencia (flanco de subida) ──────
                    bool curStart = ctl->miscStart();
                    if (curStart && !lastStart[i] && hEmgTask) xTaskNotifyGive(hEmgTask);
                    lastStart[i] = curStart;

                    // ── BOTONES → queue debug ────────────────────────────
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
//  TAREA 2 — CONTROL DE MOTORES + TELEMETRÍA  [Core 1, Prioridad 3]
//
//  Envía comandos de motor a 50 Hz.
//  Intercala queries de telemetría a baja frecuencia sin bloquear más de 80ms.
//
//  Calendario de queries (ciclos de 20ms):
//    Cada 40 ciclos (~800ms)  : ?a → amps motores
//    Cada 60 ciclos (~1200ms) : ?v → potencia aplicada
//    Cada 80 ciclos (~1600ms) : ?e → voltajes batería
// ─────────────────────────────────────────────────────────────────────────────
void taskMotorControl(void* pv) {
    StickValues sv         = {0, 0};
    uint32_t    cycle      = 0;

    for (;;) {
        bool emg = false;
        if (xSemaphoreTake(xEmgMutex, 0) == pdTRUE) { emg = gEmergency; xSemaphoreGive(xEmgMutex); }

        if (emg) {
            // Emergencia: confirmar parada periódica
            ax2850StopAll();
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        // ── 1. Comandos de motor ──────────────────────────────────────────
        xQueuePeek(xStickQueue, &sv, 0);
        ax2850SendMotor('1', sv.leftY);
        ax2850SendMotor('2', sv.rightY);

        // ── 2. Telemetría (interleaved) ───────────────────────────────────
        //
        // Cada tipo de query se ejecuta en ciclos distintos (nunca dos en el
        // mismo ciclo) para que el bloqueo máximo sea QUERY_TIMEOUT_MS (80ms).
        // Durante ese tiempo no se envían comandos de motor, pero el AX2850
        // mantiene el último estado. El watchdog de 1s no se activa.
        //
        // Solo se consulta si el mando está conectado (datos útiles).
        if (gConnected) {

            // ?a — Amps de batería a cada motor (Manual §13 p.140)
            if (cycle % TELEM_AMPS_CYCLES == 1) {
                uint8_t a1 = 0, a2 = 0;
                if (ax2850Query("?a", &a1, &a2)) {
                    if (xSemaphoreTake(xDisplayMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                        gDisplay.rawAmps1 = a1;
                        gDisplay.rawAmps2 = a2;
                        gDisplay.telemOk  = true;
                        xSemaphoreGive(xDisplayMutex);
                    }
                }
            }

            // ?v — Potencia aplicada a motores (Manual §13 p.140)
            // Respuesta: 0-7F por canal (0 = 0%, 7F = 100%)
            else if (cycle % TELEM_PWR_CYCLES == 2) {
                uint8_t p1 = 0, p2 = 0;
                if (ax2850Query("?v", &p1, &p2)) {
                    if (xSemaphoreTake(xDisplayMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                        gDisplay.rawPwr1  = p1;
                        gDisplay.rawPwr2  = p2;
                        gDisplay.telemOk  = true;
                        xSemaphoreGive(xDisplayMutex);
                    }
                }
            }

            // ?e — Voltaje batería e interno (Manual §13 p.141)
            // Conversión (Manual p.68):
            //   Bat(V)  = 55.0  × raw / 256
            //   Int(V)  = 28.5  × raw / 256
            else if (cycle % TELEM_VOLT_CYCLES == 3) {
                uint8_t bv = 0, iv = 0;
                if (ax2850Query("?e", &bv, &iv)) {
                    if (xSemaphoreTake(xDisplayMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                        gDisplay.battVolt = 55.0f  * (float)bv / 256.0f;
                        gDisplay.intVolt  = 28.5f  * (float)iv / 256.0f;
                        xSemaphoreGive(xDisplayMutex);
                    }
                }
            }
        }

        cycle++;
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
                case ButtonEvent::A:       Serial.println("Botón A presionado");                         break;
                case ButtonEvent::B:       Serial.println("Botón B presionado");                         break;
                case ButtonEvent::X:       Serial.println("Botón X presionado");                         break;
                case ButtonEvent::Y:       Serial.println("Botón Y presionado");                         break;
                case ButtonEvent::L1:      Serial.println("Botón L1 presionado");                        break;
                case ButtonEvent::R1:      Serial.println("Botón R1 presionado");                        break;
                case ButtonEvent::L3:      Serial.println("Botón L3 presionado");                        break;
                case ButtonEvent::R3:      Serial.println("Botón R3 presionado");                        break;
                case ButtonEvent::SELECT:  Serial.println("Botón Select presionado");                    break;
                case ButtonEvent::L2_AX:   Serial.printf("Gatillo L2: %d\n",    be.val);                break;
                case ButtonEvent::R2_AX:   Serial.printf("Gatillo R2: %d\n",    be.val);                break;
                case ButtonEvent::DPAD_U:  Serial.println("D-Pad arriba");                               break;
                case ButtonEvent::DPAD_D:  Serial.println("D-Pad abajo");                                break;
                case ButtonEvent::DPAD_L:  Serial.println("D-Pad izquierda");                            break;
                case ButtonEvent::DPAD_R:  Serial.println("D-Pad derecha");                              break;
                case ButtonEvent::STICK_L: Serial.printf("Stick Izq: X=%d Y=%d\n", be.val, be.val2);   break;
                case ButtonEvent::STICK_R: Serial.printf("Stick Der: X=%d Y=%d\n", be.val, be.val2);   break;
            }
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 5 — PARADA DE EMERGENCIA  [Core 1, Prioridad 5]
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
            ax2850StopAll();

            if (xSemaphoreTake(xDisplayMutex, portMAX_DELAY) == pdTRUE) {
                gDisplay.state    = SYS_EMERGENCY;
                gDisplay.leftCmd  = 0;
                gDisplay.rightCmd = 0;
                xSemaphoreGive(xDisplayMutex);
            }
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
            // ════════ DESACTIVAR EMERGENCIA ════════
            Serial.println("╔════════════════════════════╗");
            Serial.println("║   ✔ EMERGENCIA LEVANTADA   ║");
            Serial.println("╚════════════════════════════╝");
            if (xSemaphoreTake(xDisplayMutex, 0) == pdTRUE) {
                gDisplay.state    = SYS_PAIRING;
                gDisplay.telemOk  = false;
                xSemaphoreGive(xDisplayMutex);
            }
            gConnected = false;
            gPairing   = true;
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TAREA 6 — LCD DISPLAY  [Core 1, Prioridad 2]
//
//  Rota entre 3 pantallas cada LCD_SCREEN_SECS_MS (2s).
//  La emergencia tiene pantalla propia que sobreescribe cualquier otra.
//
//  ┌────────────────┐  ┌────────────────┐  ┌────────────────┐
//  │ AX2850 ROVER   │  │M1:+100% Pt:100%│  │A1: 25A  A2:18A │
//  │ Emparejando... │  │M2: -50% Pt: 47%│  │B:24.3V  I:12.1V│
//  └────────────────┘  └────────────────┘  └────────────────┘
//    Pantalla 0            Pantalla 1          Pantalla 2
// ─────────────────────────────────────────────────────────────────────────────
void taskLCDDisplay(void* pv) {
    uint8_t    screen     = 0;
    TickType_t lastSwitch = xTaskGetTickCount();
    char       l1[17], l2[17];

    for (;;) {
        // Cambiar pantalla cada LCD_SCREEN_SECS_MS
        TickType_t now = xTaskGetTickCount();
        if (now - lastSwitch >= pdMS_TO_TICKS(LCD_SCREEN_SECS_MS)) {
            lastSwitch = now;
            screen = (screen + 1) % 3;
        }

        // Copia segura del estado de display
        DisplayData dd;
        if (xSemaphoreTake(xDisplayMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            dd = gDisplay;
            xSemaphoreGive(xDisplayMutex);
        }

        // ── Emergencia: pantalla fija, ignora rotación ────────────────────
        if (dd.state == SYS_EMERGENCY) {
            lcdLine(0, "** EMERGENCIA **");
            lcdLine(1, "Motores PARADOS ");
            vTaskDelay(pdMS_TO_TICKS(LCD_REFRESH_MS));
            continue;
        }

        switch (screen) {

            // ─────────────────────────────────────────────────────────────
            //  PANTALLA 0 — Estado del sistema
            //  L1: Título fijo
            //  L2: Estado de conexión / pairing
            // ─────────────────────────────────────────────────────────────
            case 0:
                lcdLine(0, " AX2850 ROVER   ");
                switch (dd.state) {
                    case SYS_PAIRING:
                        lcdLine(1, "Emparejando...  ");
                        break;
                    case SYS_CONNECTED:
                        lcdLine(1, "Conectado  [OK] ");
                        break;
                    default:
                        lcdLine(1, "                ");
                        break;
                }
                break;

            // ─────────────────────────────────────────────────────────────
            //  PANTALLA 1 — Datos de motores
            //  L1: M1 cmd% y potencia real (AX2850 ?v)
            //  L2: M2 cmd% y potencia real
            //
            //  cmdPct  = porcentaje del comando enviado al AX2850 (-127..127)
            //  ptrPct  = potencia real aplicada según AX2850 (?v, 0-127 = 0-100%)
            // ─────────────────────────────────────────────────────────────
            case 1:
                if (!dd.telemOk || dd.state != SYS_CONNECTED) {
                    lcdLine(0, "Motores         ");
                    lcdLine(1, "Sin datos aun...");
                } else {
                    int    cmdPctL = (int)((float)abs(dd.leftCmd)  / MOTOR_CMD_MAX * 100.f);
                    int    cmdPctR = (int)((float)abs(dd.rightCmd) / MOTOR_CMD_MAX * 100.f);
                    int    ptrPctL = (int)((float)dd.rawPwr1 / 127.f * 100.f);
                    int    ptrPctR = (int)((float)dd.rawPwr2 / 127.f * 100.f);
                    char   dL = (dd.leftCmd  >= 0) ? '+' : '-';
                    char   dR = (dd.rightCmd >= 0) ? '+' : '-';
                    // Formato: "M1:+100% Pt:100%"  → 16 chars exactos
                    snprintf(l1, sizeof(l1), "M1:%c%3d%% Pt:%3d%%", dL, cmdPctL, ptrPctL);
                    snprintf(l2, sizeof(l2), "M2:%c%3d%% Pt:%3d%%", dR, cmdPctR, ptrPctR);
                    lcdLine(0, l1);
                    lcdLine(1, l2);
                }
                break;

            // ─────────────────────────────────────────────────────────────
            //  PANTALLA 2 — Telemetría batería y consumo
            //  L1: Amps motor 1 y 2 (raw AX2850, aprox = amperios)
            //  L2: Voltaje batería y 12V interno
            //
            //  Conversión voltajes (Manual §6 p.68):
            //    Bat(V) = 55.0  × raw / 256
            //    Int(V) = 28.5  × raw / 256
            // ─────────────────────────────────────────────────────────────
            case 2:
                if (!dd.telemOk || dd.state != SYS_CONNECTED) {
                    lcdLine(0, "Telemetria      ");
                    lcdLine(1, "Sin datos aun...");
                } else {
                    // Amps: "A1: 25A  A2: 18A "
                    snprintf(l1, sizeof(l1), "A1:%3dA  A2:%3dA",
                             (int)dd.rawAmps1, (int)dd.rawAmps2);
                    // Voltajes: "B:24.3V  I:12.1V"
                    snprintf(l2, sizeof(l2), "B:%4.1fV  I:%4.1fV",
                             dd.battVolt, dd.intVolt);
                    lcdLine(0, l1);
                    lcdLine(1, l2);
                }
                break;
        }

        vTaskDelay(pdMS_TO_TICKS(LCD_REFRESH_MS));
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
    Serial.println("   ESP32 + AX2850 + LCD I2C | FreeRTOS v3.0  ");
    Serial.println("══════════════════════════════════════════════");

    // ── LCD ──────────────────────────────────────────────────────────────
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    lcd.init();
    lcd.backlight();
    lcdLine(0, " AX2850 ROVER   ");
    lcdLine(1, " Iniciando...   ");
    Serial.printf("[LCD] I2C 0x%02X | SDA=GPIO%d SCL=GPIO%d\n",
                  LCD_I2C_ADDR, I2C_SDA_PIN, I2C_SCL_PIN);

    // ── UART2 → AX2850 (Manual §13 p.134) ────────────────────────────────
    Serial2.begin(AX2850_BAUD, AX2850_SERIAL, UART_RX_PIN, UART_TX_PIN);
    Serial.printf("[UART] 9600 bps SERIAL_7E1 | TX=GPIO%d RX=GPIO%d\n",
                  UART_TX_PIN, UART_RX_PIN);

    lcdLine(1, " AX2850 init... ");
    ax2850Init();
    lcdLine(1, " AX2850 OK      ");
    delay(600);

    // ── Bluepad32 ─────────────────────────────────────────────────────────
    Serial.println("[BT] Iniciando Bluepad32...");
    BP32.setup(&onConnectedGamepad, &onDisconnectedGamepad);

    // ── Recursos FreeRTOS ─────────────────────────────────────────────────
    xCtrlMutex    = xSemaphoreCreateMutex();
    xEmgMutex     = xSemaphoreCreateMutex();
    xDisplayMutex = xSemaphoreCreateMutex();
    xStickQueue   = xQueueCreate(1,  sizeof(StickValues));
    xButtonQueue  = xQueueCreate(20, sizeof(ButtonEvent));

    if (!xCtrlMutex || !xEmgMutex || !xDisplayMutex || !xStickQueue || !xButtonQueue) {
        Serial.println("[ERROR] Fallo en recursos FreeRTOS. Reiniciando...");
        lcdLine(0, "ERROR FreeRTOS  ");
        lcdLine(1, "Reiniciando...  ");
        delay(2000);
        esp_restart();
    }

    // ── Crear tareas ──────────────────────────────────────────────────────
    // Core 0: Bluepad32 (T4 + T1) — el stack BT de ESP32 usa Core 0
    // Core 1: tiempo real (T2 motor, T5 emergencia, T6 LCD, T3 debug)
    xTaskCreatePinnedToCore(taskGamepadConn,   "T4_Conn",  4096, NULL, PRI_CONN,  NULL,       0);
    xTaskCreatePinnedToCore(taskGamepadRead,   "T1_Read",  4096, NULL, PRI_READ,  NULL,       0);
    xTaskCreatePinnedToCore(taskMotorControl,  "T2_Motor", 4096, NULL, PRI_MOTOR, NULL,       1);
    xTaskCreatePinnedToCore(taskDebug,         "T3_Debug", 4096, NULL, PRI_DEBUG, NULL,       1);
    xTaskCreatePinnedToCore(taskEmergencyStop, "T5_Emg",   4096, NULL, PRI_EMG,   &hEmgTask, 1);
    xTaskCreatePinnedToCore(taskLCDDisplay,    "T6_LCD",   4096, NULL, PRI_LCD,   NULL,       1);

    lcdLine(1, " Sistema listo  ");
    delay(800);
    Serial.println("[OK] 6 tareas FreeRTOS activas. Sistema listo.");
}

// ─────────────────────────────────────────────────────────────────────────────
//  LOOP — Cede el CPU al scheduler de FreeRTOS
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
    vTaskDelay(portMAX_DELAY);
}
