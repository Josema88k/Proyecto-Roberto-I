/*
 * =============================================================================
 * ESP32 (30-pin) + Roboteq AX2850 + LCD 16×2 I2C — FreeRTOS v3.1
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
 *   [0] Estado     : "AX2850 ROVER" + estado conexión / cuenta atrás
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
 *
 * NOVEDADES v3.1:
 *   - LCD muestra cuenta atrás de 500 s durante pairing
 *   - Al expirar el timeout → deep sleep indefinido (sin wakeup timer)
 *   - ax2850Ping()        : comprueba si el driver responde (?e)
 *   - ax2850TestMotorAck(): envía !A00\r y lee '+'/'-' del AX2850
 *   - El sistema verifica el driver ANTES de dar la conexión por válida
 *   - Estado SYS_DRIVER_ERROR si el driver no responde al conectar el mando
 * =============================================================================
 */

#include <Arduino.h>
#include <Bluepad32.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <esp_sleep.h>   // deep sleep

// ─────────────────────────────────────────────────────────────────────────────
//  PINES HARDWARE
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint8_t UART_TX_PIN = 17;
static constexpr uint8_t UART_RX_PIN = 16;
static constexpr uint8_t I2C_SDA_PIN = 21;
static constexpr uint8_t I2C_SCL_PIN = 22;
static constexpr uint8_t LED_PIN     = 2;

// ─────────────────────────────────────────────────────────────────────────────
//  LCD
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint8_t LCD_I2C_ADDR = 0x27;
LiquidCrystal_I2C lcd(LCD_I2C_ADDR, 16, 2);

// ─────────────────────────────────────────────────────────────────────────────
//  PROTOCOLO AX2850 (Manual §13, p.134)
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t AX2850_BAUD      = 9600;
static constexpr uint32_t AX2850_SERIAL    = SERIAL_7E1;
static constexpr int32_t  MOTOR_CMD_MAX    = 127;
static constexpr uint32_t QUERY_TIMEOUT_MS = 80;

// ─────────────────────────────────────────────────────────────────────────────
//  GAMEPAD
// ─────────────────────────────────────────────────────────────────────────────
static constexpr int32_t DEAD_ZONE = 100;
static constexpr int32_t STICK_MAX = 512;

// ─────────────────────────────────────────────────────────────────────────────
//  TEMPORIZACIÓN
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint32_t PAIRING_TIMEOUT_MS  = 500000;  // 500 s cuenta atrás
static constexpr uint32_t MOTOR_PERIOD_MS     = 20;
static constexpr uint32_t CONN_PERIOD_MS      = 10;
static constexpr uint32_t READ_PERIOD_MS      = 20;
static constexpr uint32_t STICK_LOG_MS        = 500;
static constexpr uint32_t LCD_REFRESH_MS      = 400;
static constexpr uint32_t LCD_SCREEN_SECS_MS  = 2000;
static constexpr uint32_t TELEM_AMPS_CYCLES   = 40;
static constexpr uint32_t TELEM_VOLT_CYCLES   = 80;
static constexpr uint32_t TELEM_PWR_CYCLES    = 60;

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
    int32_t leftY;
    int32_t rightY;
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

enum SystemState : uint8_t {
    SYS_PAIRING,
    SYS_CONNECTED,
    SYS_EMERGENCY,
    SYS_DRIVER_ERROR   // Driver no responde al conectar el mando
};

/**
 * Datos que T6 (LCD) lee y T2/T1/T5 escriben.
 * Protegidos por xDisplayMutex.
 */
struct DisplayData {
    SystemState state        = SYS_PAIRING;

    // Timestamp (millis) del inicio del pairing actual → cuenta atrás LCD
    uint32_t    pairingStartMs = 0;

    // Resultado del test de ACK al motor (ax2850TestMotorAck)
    // 0 = sin probar | 1 = OK (+) | 2 = FALLO (-)
    uint8_t     driverAckState = 0;

    int32_t     leftCmd    = 0;
    int32_t     rightCmd   = 0;

    uint8_t     rawAmps1   = 0;
    uint8_t     rawAmps2   = 0;

    float       battVolt   = 0.f;
    float       intVolt    = 0.f;

    uint8_t     rawPwr1    = 0;
    uint8_t     rawPwr2    = 0;

    bool        telemOk    = false;
};

// ─────────────────────────────────────────────────────────────────────────────
//  ESTADO GLOBAL
// ─────────────────────────────────────────────────────────────────────────────
ControllerPtr myControllers[BP32_MAX_GAMEPADS];

QueueHandle_t     xStickQueue;
QueueHandle_t     xButtonQueue;
SemaphoreHandle_t xCtrlMutex;
SemaphoreHandle_t xEmgMutex;
SemaphoreHandle_t xDisplayMutex;

volatile bool gEmergency  = false;
volatile bool gPairing    = true;
volatile bool gConnected  = false;
volatile bool gDriverOk   = false;  // true si ax2850Ping() tuvo éxito

DisplayData  gDisplay;
TaskHandle_t hEmgTask = nullptr;

// ─────────────────────────────────────────────────────────────────────────────
//  HELPERS AX2850
// ─────────────────────────────────────────────────────────────────────────────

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
 * Envía comando de velocidad sin leer ACK (uso normal a 50 Hz).
 * El AX2850 hace eco + '+'/'-'; el eco se descartará en el próximo ax2850Query.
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
 *   [eco del query] → ignorado
 *   nn\r            → primer valor hex
 *   mm\r            → segundo valor hex
 */
static bool ax2850Query(const char* query, uint8_t* v1, uint8_t* v2) {
    while (Serial2.available()) Serial2.read();

    Serial2.print(query);
    Serial2.print('\r');

    const unsigned long t0      = millis();
    const int           echoLen = (int)strlen(query) + 1;

    int skipped = 0;
    while (skipped < echoLen && millis() - t0 < QUERY_TIMEOUT_MS) {
        if (Serial2.available()) { Serial2.read(); skipped++; }
        else vTaskDelay(pdMS_TO_TICKS(1));
    }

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
                if (pos > 0) gotLine = true;
            } else if (isxdigit((unsigned char)c) && pos < 4) {
                lineBuf[pos++] = c;
            }
        }

        if (gotLine) {
            char* endPtr = nullptr;
            long  val    = strtol(lineBuf, &endPtr, 16);
            if (endPtr != lineBuf) {
                vals[linesOk++] = (uint8_t)constrain(val, 0, 255);
            }
        }
    }

    *v1 = vals[0];
    *v2 = vals[1];
    return (linesOk >= 2);
}

// ─────────────────────────────────────────────────────────────────────────────
//  ax2850Ping — Comprueba si el driver responde
// ─────────────────────────────────────────────────────────────────────────────
/**
 * Envía "?e" (voltajes) y comprueba que el AX2850 devuelve 2 valores hex.
 * Se usa para verificar la conexión RS232 antes de dar el sistema por listo.
 *
 * @return true  → driver online
 * @return false → sin respuesta (cable desconectado, MAX3232 apagado, etc.)
 */
static bool ax2850Ping() {
    uint8_t v1 = 0, v2 = 0;
    bool ok = ax2850Query("?e", &v1, &v2);
    Serial.printf("[AX2850] Ping %s  (voltajes raw: 0x%02X 0x%02X)\n",
                  ok ? "OK" : "SIN RESPUESTA", v1, v2);
    return ok;
}

// ─────────────────────────────────────────────────────────────────────────────
//  ax2850TestMotorAck — Envía un comando y lee '+' / '-'
// ─────────────────────────────────────────────────────────────────────────────
/**
 * Envía "!A00\r" (motor 1 a velocidad 0, completamente seguro) y espera
 * el carácter de confirmación que el AX2850 devuelve tras el eco:
 *
 *   TX  →  "!A00\r"    (5 bytes)
 *   RX  ←  "!A00\r"    (eco, 5 bytes, se descarta)
 *   RX  ←  "+\r"       (OK) o "-\r" (fallo / falta de alimentación)
 *
 * Útil para verificar el driver SIN tener motores conectados:
 *   · '+' → el AX2850 recibió el comando y lo acepta (driver OK)
 *   · '-' → el AX2850 detecta un fallo (overcurrent, watchdog, etc.)
 *   · sin respuesta → UART o RS232 no llegan al controlador
 *
 * @return true si se recibió '+'
 */
static bool ax2850TestMotorAck() {
    const char* cmd     = "!A00\r";
    const int   echoLen = 5;   // strlen("!A00\r")

    // 1. Limpiar RX
    while (Serial2.available()) Serial2.read();

    // 2. Enviar comando
    Serial2.print(cmd);

    const unsigned long t0 = millis();

    // 3. Saltar eco
    int skipped = 0;
    while (skipped < echoLen && millis() - t0 < QUERY_TIMEOUT_MS) {
        if (Serial2.available()) { Serial2.read(); skipped++; }
        else vTaskDelay(pdMS_TO_TICKS(1));
    }

    // 4. Leer '+' o '-'
    char ack = 0;
    unsigned long t1 = millis();
    while (millis() - t1 < 40) {
        if (Serial2.available()) {
            char c = Serial2.read();
            if (c == '+' || c == '-') { ack = c; break; }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    Serial.printf("[AX2850] TestMotorAck: recibido '%c' → %s\n",
                  ack ? ack : '?',
                  ack == '+' ? "OK" : (ack == '-' ? "FALLO (driver error)" : "SIN RESPUESTA"));
    return (ack == '+');
}

// ─────────────────────────────────────────────────────────────────────────────
//  ax2850Init — Secuencia de inicio RS232 (Manual §13 p.136)
// ─────────────────────────────────────────────────────────────────────────────
/**
 * Envía 10 CR para forzar modo RS232 si el AX2850 estaba en R/C.
 * Luego realiza un ax2850Ping() para confirmar la conexión.
 * El resultado queda en gDriverOk.
 */
static void ax2850Init() {
    Serial.println("[AX2850] Inicializando RS232...");
    for (int i = 0; i < 10; i++) {
        Serial2.print("\r");
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    vTaskDelay(pdMS_TO_TICKS(300));
    while (Serial2.available()) Serial2.read();
    ax2850StopAll();
    Serial.println("[AX2850] Secuencia init completada. Verificando driver...");

    // Ping al driver — resultado global accesible por todas las tareas
    gDriverOk = ax2850Ping();
    if (gDriverOk) {
        Serial.println("[AX2850] Driver OK. Motores en reposo.");
    } else {
        Serial.println("[AX2850] AVISO: driver no respondió al ping. "
                       "Comprueba cable RS232 / MAX3232.");
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  HELPERS LCD
// ─────────────────────────────────────────────────────────────────────────────
static void lcdLine(uint8_t row, const char* text) {
    char buf[17];
    snprintf(buf, sizeof(buf), "%-16s", text);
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
                // Si el driver no respondió al init-ping → error de driver.
                // taskMotorControl hará un segundo intento y actualizará el estado.
                gDisplay.state = gDriverOk ? SYS_CONNECTED : SYS_DRIVER_ERROR;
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
            gDisplay.state         = SYS_PAIRING;
            gDisplay.leftCmd       = 0;
            gDisplay.rightCmd      = 0;
            gDisplay.driverAckState = 0;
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

                // Guardar timestamp en DisplayData para la cuenta atrás del LCD
                if (xSemaphoreTake(xDisplayMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    gDisplay.pairingStartMs = (uint32_t)pairingStart;
                    xSemaphoreGive(xDisplayMutex);
                }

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

            // Log cada 2 s con segundos restantes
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

            // ── TIMEOUT → deep sleep ──────────────────────────────────────
            if (millis() - pairingStart > PAIRING_TIMEOUT_MS) {
                Serial.println("⏰ Tiempo agotado (500 s). Entrando en reposo profundo.");
                Serial.println("   Resetea la ESP32 para despertar.");
                lcdLine(0, "Tiempo agotado  ");
                lcdLine(1, "Entrando reposo ");
                vTaskDelay(pdMS_TO_TICKS(1500));
                lcd.noBacklight();          // Apagar retroiluminación
                digitalWrite(LED_PIN, LOW); // LED off
                // Deep sleep indefinido (sin wakeup timer).
                // Para despertar: pulsar EN/RST o conectar wakeup externo.
                esp_deep_sleep_start();
                // No se ejecuta nada después de esta línea.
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

                    TickType_t now = xTaskGetTickCount();
                    if (now - lastStickLog[i] >= pdMS_TO_TICKS(STICK_LOG_MS)) {
                        lastStickLog[i] = now;
                        EQ(true, STICK_L, ctl->axisX(),  ctl->axisY())
                        EQ(true, STICK_R, ctl->axisRX(), ctl->axisRY())
                    }

                    bool curStart = ctl->miscStart();
                    if (curStart && !lastStart[i] && hEmgTask) xTaskNotifyGive(hEmgTask);
                    lastStart[i] = curStart;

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
//  Añadido en v3.1:
//    · Al detectar que gConnected acaba de pasar a true, realiza
//      ax2850Ping() para re-verificar el driver y ax2850TestMotorAck()
//      para confirmar que el canal de comandos funciona.
//    · Si gDriverOk es false tras el ping y el mando ya está conectado,
//      actualiza el estado a SYS_DRIVER_ERROR.
// ─────────────────────────────────────────────────────────────────────────────
void taskMotorControl(void* pv) {
    StickValues sv          = {0, 0};
    uint32_t    cycle       = 0;
    bool        prevConnected = false;

    for (;;) {
        bool emg = false;
        if (xSemaphoreTake(xEmgMutex, 0) == pdTRUE) { emg = gEmergency; xSemaphoreGive(xEmgMutex); }

        if (emg) {
            ax2850StopAll();
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        // ── Detección de flanco: mando recién conectado ───────────────────
        bool nowConnected = gConnected;
        if (nowConnected && !prevConnected) {
            Serial.println("[T2] Mando recién conectado. Verificando driver...");

            // Re-ping para asegurar que el driver sigue respondiendo
            bool pingOk = ax2850Ping();
            gDriverOk = pingOk;

            // Test de ACK: envía !A00 y espera '+' o '-'
            bool ackOk = false;
            if (pingOk) {
                ackOk = ax2850TestMotorAck();
            }

            // Actualizar estado de display
            if (xSemaphoreTake(xDisplayMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                if (pingOk) {
                    gDisplay.state         = SYS_CONNECTED;
                    gDisplay.driverAckState = ackOk ? 1 : 2;
                } else {
                    gDisplay.state         = SYS_DRIVER_ERROR;
                    gDisplay.driverAckState = 2;
                }
                xSemaphoreGive(xDisplayMutex);
            }

            Serial.printf("[T2] Driver: %s | ACK motor 1: %s\n",
                          pingOk ? "OK" : "ERROR",
                          ackOk  ? "OK (+)" : (pingOk ? "FALLO (-)" : "N/A"));
        }
        prevConnected = nowConnected;

        // ── 1. Comandos de motor ──────────────────────────────────────────
        xQueuePeek(xStickQueue, &sv, 0);
        ax2850SendMotor('1', sv.leftY);
        ax2850SendMotor('2', sv.rightY);

        // ── 2. Telemetría (interleaved) ───────────────────────────────────
        if (gConnected && gDriverOk) {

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
                case ButtonEvent::A:       Serial.println("Botón A presionado");                        break;
                case ButtonEvent::B:       Serial.println("Botón B presionado");                        break;
                case ButtonEvent::X:       Serial.println("Botón X presionado");                        break;
                case ButtonEvent::Y:       Serial.println("Botón Y presionado");                        break;
                case ButtonEvent::L1:      Serial.println("Botón L1 presionado");                       break;
                case ButtonEvent::R1:      Serial.println("Botón R1 presionado");                       break;
                case ButtonEvent::L3:      Serial.println("Botón L3 presionado");                       break;
                case ButtonEvent::R3:      Serial.println("Botón R3 presionado");                       break;
                case ButtonEvent::SELECT:  Serial.println("Botón Select presionado");                   break;
                case ButtonEvent::L2_AX:   Serial.printf("Gatillo L2: %d\n",    be.val);               break;
                case ButtonEvent::R2_AX:   Serial.printf("Gatillo R2: %d\n",    be.val);               break;
                case ButtonEvent::DPAD_U:  Serial.println("D-Pad arriba");                              break;
                case ButtonEvent::DPAD_D:  Serial.println("D-Pad abajo");                               break;
                case ButtonEvent::DPAD_L:  Serial.println("D-Pad izquierda");                           break;
                case ButtonEvent::DPAD_R:  Serial.println("D-Pad derecha");                             break;
                case ButtonEvent::STICK_L: Serial.printf("Stick Izq: X=%d Y=%d\n", be.val, be.val2);  break;
                case ButtonEvent::STICK_R: Serial.printf("Stick Der: X=%d Y=%d\n", be.val, be.val2);  break;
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
            Serial.println("╔════════════════════════════╗");
            Serial.println("║   ✔ EMERGENCIA LEVANTADA   ║");
            Serial.println("╚════════════════════════════╝");
            if (xSemaphoreTake(xDisplayMutex, 0) == pdTRUE) {
                gDisplay.state         = SYS_PAIRING;
                gDisplay.telemOk       = false;
                gDisplay.driverAckState = 0;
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
//  Pantallas (rotan cada 2 s):
//
//  ┌────────────────┐  Pairing (con cuenta atrás de 500 s):
//  │ AX2850 ROVER   │    L2 → "Conectando XXXs"
//  │ Conectando 498s│
//  └────────────────┘
//
//  ┌────────────────┐  Conectado (OK):
//  │ AX2850 ROVER   │    L2 → "Conectado [ACK]" / "[ERR]" / "[ OK]"
//  │ Conectado [ACK]│
//  └────────────────┘
//
//  ┌────────────────┐  Error de driver:
//  │**DRIVER ERROR**│
//  │AX2850 no resp. │
//  └────────────────┘
//
//  ┌────────────────┐  Emergencia:
//  │** EMERGENCIA **│
//  │Motores PARADOS │
//  └────────────────┘
//
//  ┌────────────────┐  ┌────────────────┐
//  │M1:+100% Pt:100%│  │A1: 25A  A2:18A │
//  │M2: -50% Pt: 47%│  │B:24.3V  I:12.1V│
//  └────────────────┘  └────────────────┘
//    Pantalla 1             Pantalla 2
// ─────────────────────────────────────────────────────────────────────────────
void taskLCDDisplay(void* pv) {
    uint8_t    screen     = 0;
    TickType_t lastSwitch = xTaskGetTickCount();
    char       l1[17], l2[17];

    for (;;) {
        TickType_t now = xTaskGetTickCount();
        if (now - lastSwitch >= pdMS_TO_TICKS(LCD_SCREEN_SECS_MS)) {
            lastSwitch = now;
            screen = (screen + 1) % 3;
        }

        DisplayData dd;
        if (xSemaphoreTake(xDisplayMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            dd = gDisplay;
            xSemaphoreGive(xDisplayMutex);
        }

        // ── Emergencia ────────────────────────────────────────────────────
        if (dd.state == SYS_EMERGENCY) {
            lcdLine(0, "** EMERGENCIA **");
            lcdLine(1, "Motores PARADOS ");
            vTaskDelay(pdMS_TO_TICKS(LCD_REFRESH_MS));
            continue;
        }

        // ── Error de driver ───────────────────────────────────────────────
        if (dd.state == SYS_DRIVER_ERROR) {
            lcdLine(0, "**DRIVER ERROR**");
            lcdLine(1, "AX2850 no resp. ");
            vTaskDelay(pdMS_TO_TICKS(LCD_REFRESH_MS));
            continue;
        }

        switch (screen) {

            // ─────────────────────────────────────────────────────────────
            //  PANTALLA 0 — Estado del sistema
            // ─────────────────────────────────────────────────────────────
            case 0:
                lcdLine(0, " AX2850 ROVER   ");
                switch (dd.state) {

                    case SYS_PAIRING: {
                        // Cuenta atrás: segundos restantes hasta deep sleep
                        uint32_t rem = 0;
                        if (dd.pairingStartMs > 0) {
                            uint32_t elapsed = millis() - dd.pairingStartMs;
                            rem = (elapsed < PAIRING_TIMEOUT_MS)
                                  ? (PAIRING_TIMEOUT_MS - elapsed) / 1000
                                  : 0;
                        }
                        snprintf(l2, sizeof(l2), "Conectando %3lus ", (unsigned long)rem);
                        lcdLine(1, l2);
                        break;
                    }

                    case SYS_CONNECTED:
                        // driverAckState: 0=sin probar 1=OK 2=FALLO
                        switch (dd.driverAckState) {
                            case 1:  lcdLine(1, "Conectado [ACK] "); break;
                            case 2:  lcdLine(1, "Conectado [ERR] "); break;
                            default: lcdLine(1, "Conectado  [OK] "); break;
                        }
                        break;

                    default:
                        lcdLine(1, "                ");
                        break;
                }
                break;

            // ─────────────────────────────────────────────────────────────
            //  PANTALLA 1 — Datos de motores
            // ─────────────────────────────────────────────────────────────
            case 1:
                if (!dd.telemOk || dd.state != SYS_CONNECTED) {
                    lcdLine(0, "Motores         ");
                    lcdLine(1, "Sin datos aun...");
                } else {
                    int  cmdPctL = (int)((float)abs(dd.leftCmd)  / MOTOR_CMD_MAX * 100.f);
                    int  cmdPctR = (int)((float)abs(dd.rightCmd) / MOTOR_CMD_MAX * 100.f);
                    int  ptrPctL = (int)((float)dd.rawPwr1 / 127.f * 100.f);
                    int  ptrPctR = (int)((float)dd.rawPwr2 / 127.f * 100.f);
                    char dL = (dd.leftCmd  >= 0) ? '+' : '-';
                    char dR = (dd.rightCmd >= 0) ? '+' : '-';
                    snprintf(l1, sizeof(l1), "M1:%c%3d%% Pt:%3d%%", dL, cmdPctL, ptrPctL);
                    snprintf(l2, sizeof(l2), "M2:%c%3d%% Pt:%3d%%", dR, cmdPctR, ptrPctR);
                    lcdLine(0, l1);
                    lcdLine(1, l2);
                }
                break;

            // ─────────────────────────────────────────────────────────────
            //  PANTALLA 2 — Telemetría batería
            // ─────────────────────────────────────────────────────────────
            case 2:
                if (!dd.telemOk || dd.state != SYS_CONNECTED) {
                    lcdLine(0, "Telemetria      ");
                    lcdLine(1, "Sin datos aun...");
                } else {
                    snprintf(l1, sizeof(l1), "A1:%3dA  A2:%3dA",
                             (int)dd.rawAmps1, (int)dd.rawAmps2);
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
    Serial.println("   ESP32 + AX2850 + LCD I2C | FreeRTOS v3.1  ");
    Serial.println("══════════════════════════════════════════════");

    // ── LCD ──────────────────────────────────────────────────────────────
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    lcd.init();
    lcd.backlight();
    lcdLine(0, " AX2850 ROVER   ");
    lcdLine(1, " Iniciando...   ");
    Serial.printf("[LCD] I2C 0x%02X | SDA=GPIO%d SCL=GPIO%d\n",
                  LCD_I2C_ADDR, I2C_SDA_PIN, I2C_SCL_PIN);

    // ── UART2 → AX2850 ────────────────────────────────────────────────────
    Serial2.begin(AX2850_BAUD, AX2850_SERIAL, UART_RX_PIN, UART_TX_PIN);
    Serial.printf("[UART] 9600 bps SERIAL_7E1 | TX=GPIO%d RX=GPIO%d\n",
                  UART_TX_PIN, UART_RX_PIN);

    lcdLine(1, " AX2850 init... ");
    ax2850Init();   // ← incluye Ping, resultado en gDriverOk

    if (gDriverOk) {
        lcdLine(1, " AX2850 OK      ");
    } else {
        lcdLine(1, " AX2850 ??      ");  // Aviso suave; las tareas seguirán intentando
    }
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
//  LOOP
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
    vTaskDelay(portMAX_DELAY);
}
