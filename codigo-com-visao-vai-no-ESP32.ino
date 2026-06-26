#include <Arduino.h>
#include <ESP32Servo.h>

// ==========================================================
// SERVOS
// ==========================================================

Servo servo1;
Servo servo2;

// ==========================================================
// PINOS
// ==========================================================

const int pinoServo1 = 13;
const int pinoServo2 = 14;

const int ledEsp32 = 2;

// LED RGB CÁTODO COMUM
const int ledRgbR = 25;
const int ledRgbG = 26;
const int ledRgbB = 33;

// ==========================================================
// CONFIGURAÇÕES
// ==========================================================

const bool servo2Invertido = true;

// Para teste, deixe false.
// Se deixar true, ele desliga PWM após timeout.
const bool desligarPWMTimeout = false;

const unsigned long timeoutComandoMs = 1500;

// Controle suave
const unsigned long intervaloControleMs = 10;

// Segurança mecânica
const int anguloMin = 0;
const int anguloMax = 180;

// Estado dos servos
int anguloAtualServo1 = 90;
int anguloAtualServo2 = 90;

int alvoServo1 = 90;
int alvoServo2 = 90;

int passoAtual = 5;
int confiancaAtual = 100;

bool servo1Anexado = false;
bool servo2Anexado = false;

unsigned long ultimoComandoMs = 0;
unsigned long ultimoControleMs = 0;
unsigned long ultimoDebugMs = 0;

bool modoVisao = false;

// ==========================================================
// LED
// ==========================================================

void rgbOff() {
  digitalWrite(ledRgbR, LOW);
  digitalWrite(ledRgbG, LOW);
  digitalWrite(ledRgbB, LOW);
}

void rgbVermelho() {
  digitalWrite(ledRgbR, HIGH);
  digitalWrite(ledRgbG, LOW);
  digitalWrite(ledRgbB, LOW);
}

void rgbVerde() {
  digitalWrite(ledRgbR, LOW);
  digitalWrite(ledRgbG, HIGH);
  digitalWrite(ledRgbB, LOW);
}

void rgbAzul() {
  digitalWrite(ledRgbR, LOW);
  digitalWrite(ledRgbG, LOW);
  digitalWrite(ledRgbB, HIGH);
}

void rgbRoxo() {
  digitalWrite(ledRgbR, HIGH);
  digitalWrite(ledRgbG, LOW);
  digitalWrite(ledRgbB, HIGH);
}

void atualizarLedPorAngulo(int angulo) {
  if (confiancaAtual < 35) {
    rgbVermelho();
    return;
  }

  if (angulo < 60) {
    rgbVerde();      // aberto
  } else if (angulo > 120) {
    rgbAzul();       // fechado
  } else {
    rgbRoxo();       // intermediário
  }
}

// ==========================================================
// SERVOS
// ==========================================================

int converterServo2(int anguloLogico) {
  anguloLogico = constrain(anguloLogico, anguloMin, anguloMax);

  if (servo2Invertido) {
    return 180 - anguloLogico;
  }

  return anguloLogico;
}

void garantirServo1() {
  if (!servo1Anexado) {
    servo1.setPeriodHertz(50);
    servo1.attach(pinoServo1, 500, 2500);
    servo1Anexado = true;
    Serial.println("ACK SERVO1_ANEXADO");
  }
}

void garantirServo2() {
  if (!servo2Anexado) {
    servo2.setPeriodHertz(50);
    servo2.attach(pinoServo2, 500, 2500);
    servo2Anexado = true;
    Serial.println("ACK SERVO2_ANEXADO");
  }
}

void desligarServo1() {
  if (servo1Anexado) {
    servo1.detach();
    servo1Anexado = false;
  }

  pinMode(pinoServo1, INPUT_PULLDOWN);
}

void desligarServo2() {
  if (servo2Anexado) {
    servo2.detach();
    servo2Anexado = false;
  }

  pinMode(pinoServo2, INPUT_PULLDOWN);
}

void desligarServos() {
  desligarServo1();
  desligarServo2();
}

void escreverServo1(int angulo) {
  angulo = constrain(angulo, anguloMin, anguloMax);
  garantirServo1();
  servo1.write(angulo);
  anguloAtualServo1 = angulo;
}

void escreverServo2(int angulo) {
  angulo = constrain(angulo, anguloMin, anguloMax);
  garantirServo2();
  servo2.write(converterServo2(angulo));
  anguloAtualServo2 = angulo;
}

int aproximar(int atual, int alvo, int passo) {
  alvo = constrain(alvo, anguloMin, anguloMax);
  passo = constrain(passo, 1, 30);

  if (atual < alvo) {
    atual += passo;
    if (atual > alvo) atual = alvo;
  } else if (atual > alvo) {
    atual -= passo;
    if (atual < alvo) atual = alvo;
  }

  return atual;
}

void controleSuaveServos() {
  if (!modoVisao) {
    return;
  }

  unsigned long agora = millis();

  if (agora - ultimoControleMs < intervaloControleMs) {
    return;
  }

  ultimoControleMs = agora;

  int novo1 = aproximar(anguloAtualServo1, alvoServo1, passoAtual);
  int novo2 = aproximar(anguloAtualServo2, alvoServo2, passoAtual);

  escreverServo1(novo1);
  escreverServo2(novo2);

  atualizarLedPorAngulo((novo1 + novo2) / 2);
}

// ==========================================================
// SERIAL
// ==========================================================

int parseCampoInt(String cmd, int indiceCampo, int valorPadrao) {
  int campoAtual = 0;
  int inicio = 0;

  for (int i = 0; i <= cmd.length(); i++) {
    if (i == cmd.length() || cmd.charAt(i) == ',') {
      if (campoAtual == indiceCampo) {
        String campo = cmd.substring(inicio, i);
        campo.trim();
        if (campo.length() == 0) return valorPadrao;
        return campo.toInt();
      }

      campoAtual++;
      inicio = i + 1;
    }
  }

  return valorPadrao;
}

void processarHAND(String cmd) {
  // Formato:
  // HAND,angulo,passo,confianca
  //
  // Exemplo:
  // HAND,135,12,94

  int angulo = parseCampoInt(cmd, 1, 90);
  int passo = parseCampoInt(cmd, 2, 5);
  int conf = parseCampoInt(cmd, 3, 100);

  angulo = constrain(angulo, anguloMin, anguloMax);
  passo = constrain(passo, 1, 30);
  conf = constrain(conf, 0, 100);

  modoVisao = true;
  ultimoComandoMs = millis();

  alvoServo1 = angulo;
  alvoServo2 = angulo;

  passoAtual = passo;
  confiancaAtual = conf;

  digitalWrite(ledEsp32, HIGH);

  if (millis() - ultimoDebugMs > 120) {
    ultimoDebugMs = millis();

    Serial.print("ACK HAND alvo=");
    Serial.print(angulo);
    Serial.print(" passo=");
    Serial.print(passo);
    Serial.print(" conf=");
    Serial.print(conf);
    Serial.print(" atual1=");
    Serial.print(anguloAtualServo1);
    Serial.print(" atual2=");
    Serial.println(anguloAtualServo2);
  }
}

void escreverDiretoAmbos(int angulo) {
  modoVisao = true;
  alvoServo1 = angulo;
  alvoServo2 = angulo;
  anguloAtualServo1 = angulo;
  anguloAtualServo2 = angulo;

  escreverServo1(angulo);
  escreverServo2(angulo);

  atualizarLedPorAngulo(angulo);
}

void processarComando(String cmd) {
  cmd.trim();

  if (cmd.length() == 0) return;

  if (cmd.startsWith("HAND,")) {
    processarHAND(cmd);
  }

  else if (cmd == "PING") {
    Serial.println("ACK PING");
  }

  else if (cmd == "TEST_OPEN") {
    escreverDiretoAmbos(0);
    Serial.println("ACK TEST_OPEN");
  }

  else if (cmd == "TEST_MID") {
    escreverDiretoAmbos(90);
    Serial.println("ACK TEST_MID");
  }

  else if (cmd == "TEST_CLOSE") {
    escreverDiretoAmbos(180);
    Serial.println("ACK TEST_CLOSE");
  }

  else if (cmd == "VIS_OFF") {
    modoVisao = false;
    digitalWrite(ledEsp32, LOW);
    rgbOff();

    if (desligarPWMTimeout) {
      desligarServos();
    }

    Serial.println("ACK VIS_OFF");
  }

  else {
    Serial.print("ERRO COMANDO_DESCONHECIDO: ");
    Serial.println(cmd);
  }
}

// ==========================================================
// SETUP / LOOP
// ==========================================================

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(8);

  pinMode(ledEsp32, OUTPUT);

  pinMode(ledRgbR, OUTPUT);
  pinMode(ledRgbG, OUTPUT);
  pinMode(ledRgbB, OUTPUT);

  digitalWrite(ledEsp32, LOW);
  rgbOff();

  desligarServos();

  Serial.println("ESP32 PRONTO - CONTROLE RTX");
  Serial.println("Comandos: HAND,angulo,passo,confianca | TEST_OPEN | TEST_MID | TEST_CLOSE | PING | VIS_OFF");
}

void loop() {
  while (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    processarComando(cmd);
  }

  controleSuaveServos();

  if (modoVisao && desligarPWMTimeout && millis() - ultimoComandoMs > timeoutComandoMs) {
    modoVisao = false;
    desligarServos();
    rgbOff();
    digitalWrite(ledEsp32, LOW);
    Serial.println("ACK TIMEOUT");
  }
}