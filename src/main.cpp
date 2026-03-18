#include <Arduino.h>
#include <Bluepad32.h>

const uint8_t LED_PIN = 2;
const unsigned long PAIRING_TIMEOUT_MS = 300000;

ControllerPtr myControllers[BP32_MAX_GAMEPADS];
bool pairingPhase = true;

// ================================================================
//   FUNCIONES DE ACCIÓN — Rellénalas según tu proyecto
// ================================================================

void onButtonA()    {Serial.println("Botón A presionado"); /* TODO */ }
void onButtonB()    {Serial.println("Botón B presionado"); /* TODO */ }
void onButtonX()    {Serial.println("Botón X presionado"); /* TODO */ }
void onButtonY()    {Serial.println("Botón Y presionado"); /* TODO */ }

void onButtonL1()   {Serial.println("Botón L1 presionado"); /* TODO */ }
void onButtonR1()   {Serial.println("Botón R1 presionado"); /* TODO */ }
void onTriggerL2(uint8_t value) {Serial.printf("Gatillo L2 presionado con valor: %u\n", value); /* TODO — value: 0-255 */ }
void onTriggerR2(uint8_t value) {Serial.printf("Gatillo R2 presionado con valor: %u\n", value); /* TODO — value: 0-255 */ }

void onButtonL3()   {Serial.println("Botón L3 presionado"); /* TODO */ }  // Click stick izquierdo
void onButtonR3()   {Serial.println("Botón R3 presionado"); /* TODO */ }  // Click stick derecho

void onButtonStart()  {Serial.println("Botón Start presionado"); /* TODO */ }
void onButtonSelect() {Serial.println("Botón Select presionado"); /* TODO */ }

void onDpadUp()     {Serial.println("D-Pad arriba presionado"); /* TODO */ }
void onDpadDown()   {Serial.println("D-Pad abajo presionado"); /* TODO */ }
void onDpadLeft()   {Serial.println("D-Pad izquierda presionado"); /* TODO */ }
void onDpadRight()  {Serial.println("D-Pad derecha presionado"); /* TODO */ }

// Sticks: X e Y en rango -512 a 511
void onLeftStick(int32_t x, int32_t y)  {printf("Stick izquierdo: X=%d, Y=%d\n", x, y); delay(500); /* TODO */ }
void onRightStick(int32_t x, int32_t y) {printf("Stick derecho:   X=%d, Y=%d\n", x, y); delay(500); /* TODO */ }

// ================================================================
//   PROCESADO DE INPUTS — No tocar salvo que añadas botones nuevos
// ================================================================

void processController(ControllerPtr ctl) {
  // — Botones principales —
  if (ctl->a())  onButtonA();
  if (ctl->b())  onButtonB();
  if (ctl->x())  onButtonX();
  if (ctl->y())  onButtonY();

  // — Bumpers y gatillos —
  if (ctl->l1())       onButtonL1();
  if (ctl->r1())       onButtonR1();
  if (ctl->l2() > 0)  onTriggerL2(ctl->l2());
  if (ctl->r2() > 0)  onTriggerR2(ctl->r2());

  // — Clicks de stick —
  if (ctl->thumbL()) onButtonL3();
  if (ctl->thumbR()) onButtonR3();

  // — Start / Select —
  if (ctl->miscStart())  onButtonStart();
  if (ctl->miscSelect()) onButtonSelect();

  // — D-Pad —
  uint8_t dpad = ctl->dpad();
  if (dpad & DPAD_UP)    onDpadUp();
  if (dpad & DPAD_DOWN)  onDpadDown();
  if (dpad & DPAD_LEFT)  onDpadLeft();
  if (dpad & DPAD_RIGHT) onDpadRight();

  // — Sticks analógicos —
  onLeftStick(ctl->axisX(),  ctl->axisY());
  onRightStick(ctl->axisRX(), ctl->axisRY());

  // LED verde en el mando
  ctl->setColorLED(0, 255, 0);
}

// ================================================================
//   BLUEPAD32 — Callbacks de conexión
// ================================================================

void onConnectedGamepad(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] == nullptr) {
      Serial.printf("✔ Gamepad conectado en índice %d: %s\n", i, ctl->getModelName().c_str());
      myControllers[i] = ctl;
      pairingPhase = false;
      digitalWrite(LED_PIN, HIGH);
      return;
    }
  }
  Serial.println("No hay espacio para más gamepads.");
}

void onDisconnectedGamepad(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] == ctl) {
      Serial.printf("Gamepad desconectado del índice %d\n", i);
      myControllers[i] = nullptr;
      break;
    }
  }

  bool anyConnected = false;
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] != nullptr) { anyConnected = true; break; }
  }
  if (!anyConnected) digitalWrite(LED_PIN, LOW);
}

// ================================================================
//   EMPAREJAMIENTO INICIAL
// ================================================================

void waitForPairing() {
  Serial.println("╔══════════════════════════════════════╗");
  Serial.println("║   Modo emparejamiento activado...    ║");
  Serial.println("║  Pon el mando en modo pairing ahora  ║");
  Serial.println("╚══════════════════════════════════════╝");

  unsigned long startTime = millis();
  unsigned long lastMessage = 0;
  int dots = 0;

  while (pairingPhase) {
    BP32.update();

    if (millis() - lastMessage > 2000) {
      lastMessage = millis();
      unsigned long remaining = (PAIRING_TIMEOUT_MS / 1000) - ((millis() - startTime) / 1000);
      dots = (dots + 1) % 4;
      String dotStr = "";
      for (int i = 0; i < dots; i++) dotStr += ".";
      Serial.printf("🔍 Buscando mando%s  (%lus restantes)\n", dotStr.c_str(), remaining);
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }

    if (millis() - startTime > PAIRING_TIMEOUT_MS) {
      Serial.println("⚠ Tiempo de espera agotado. Continuando sin mando...");
      Serial.println("   (El mando podrá conectarse después si se enciende)");
      pairingPhase = false;
      digitalWrite(LED_PIN, LOW);
    }
  }

  if (myControllers[0] != nullptr) {
    Serial.println("✔ Mando encontrado. Iniciando lectura...");
  }
}

// ================================================================
//   SETUP & LOOP
// ================================================================

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) myControllers[i] = nullptr;

  Serial.begin(115200);
  delay(1000);

  Serial.println("Iniciando Bluepad32...");
  BP32.setup(&onConnectedGamepad, &onDisconnectedGamepad);

  waitForPairing();
}

void loop() {
  if (BP32.update()) {
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
      ControllerPtr ctl = myControllers[i];
      if (ctl == nullptr || !ctl->isConnected()) continue;
      processController(ctl);
    }
  }

  delay(5);
}