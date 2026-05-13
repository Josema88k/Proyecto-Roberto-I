#include <Bluepad32.h>

ControllerPtr myController;

// Pines BTS7960
#define RPWM 25
#define LPWM 26
#define REN  27
#define LEN  27

void onConnectedController(ControllerPtr ctl) {
  myController = ctl;
  Serial.println("Controller connected");
}

void onDisconnectedController(ControllerPtr ctl) {
  myController = nullptr;
  Serial.println("Controller disconnected");
}

void setupMotor() {
  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);
  pinMode(REN, OUTPUT);
  pinMode(LEN, OUTPUT);

  digitalWrite(REN, HIGH);
  digitalWrite(LEN, HIGH);

  ledcSetup(0, 20000, 8); // canal 0, 20kHz, 8 bits
  ledcSetup(1, 20000, 8); // canal 1

  ledcAttachPin(RPWM, 0);
  ledcAttachPin(LPWM, 1);
}

void motorForward(int speed) {
  ledcWrite(0, speed);
  ledcWrite(1, 0);
}

void motorStop() {
  ledcWrite(0, 0);
  ledcWrite(1, 0);
}

void setup() {
  Serial.begin(115200);

  setupMotor();

  BP32.setup(&onConnectedController, nullptr);
  BP32.enableVirtualDevice(false);

  Serial.println("Ready");
}

void loop() {
  BP32.update();

  if (!myController || !myController->isConnected()) {
    motorStop();
    return;
  }

  // throttle R2 (0–1023 normalmente en Bluepad32)
  int throttle = myController->throttle();

  // map a PWM 0–255
  int speed = map(throttle, 0, 1023, 0, 255);

  // deadzone
  if (speed < 10) {
    motorStop();
  } else {
    motorForward(speed);
  }

  delay(20);
}