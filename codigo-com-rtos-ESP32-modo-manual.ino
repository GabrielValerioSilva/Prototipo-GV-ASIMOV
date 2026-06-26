#include <Arduino.h>
#include <ESP32Servo.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

Servo servo1;
Servo servo2;

// =======================================================
// PINOS
// =======================================================
const int pinoServo1 = 13;
const int pinoServo2 = 14;

const int pinoTouch = 27;

const int joystickXPin = 34;
const int joystickYPin = 35;
const int joystickButtonPin = 32;

const int ledEsp32 = 2;

// LED RGB CÁTODO COMUM
const int ledRgbR = 25;
const int ledRgbG = 26;
const int ledRgbB = 33;

// =======================================================
// AJUSTES DOS SERVOS
// =======================================================
const int anguloAberto = 0;
const int anguloFechado = 180;
const int anguloInicialLogico = 90;

int anguloAtualServo1 = anguloInicialLogico;
int anguloAtualServo2 = anguloInicialLogico;

const bool servo1Invertido = true;
const bool servo2Invertido = false;
const bool joystickYCimaDiminui = true;

// true = quando parar o joystick, remove PWM dos servos.
// false = quando parar o joystick, servo continua segurando posição.
const bool desligarPWMQuandoParado = true;

// Movimento manual pelo joystick
const int intervaloManualMs = 20;
const int passoManualMin = 1;
const int passoManualMax = 6;

// Movimento automático do servo 2
const int intervaloAutoMs = 20;
const int passoAuto = 3;
const unsigned long pausaAutoMs = 500;

// =======================================================
// TOUCH
// =======================================================
const int TOUCH_ATIVO = HIGH;
bool ultimoTouchPressionado = false;
unsigned long ultimoDebounceTouch = 0;
const unsigned long debounceTouchMs = 250;

// =======================================================
// JOYSTICK
// =======================================================
int centroX = 2048;
int centroY = 2048;

const int deadZone = 600;

bool ultimoBotaoPressionado = false;
unsigned long ultimoDebounceBotao = 0;
const unsigned long debounceBotaoMs = 250;

// =======================================================
// MODOS / ESTADO COMPARTILHADO ENTRE TAREFAS
// =======================================================
bool modoJoystick = false;
bool modoAutomaticoTouch = false;
bool retornandoFechado = false;
bool autoIndoParaAberto = true;

unsigned long ultimoPassoManual = 0;
unsigned long ultimoPassoAuto = 0;
unsigned long inicioPausaAuto = 0;

bool servo1Anexado = false;
bool servo2Anexado = false;

// Mutex leve para proteger flags compartilhadas entre as tarefas.
// No ESP32, tarefas podem rodar em núcleos diferentes.
portMUX_TYPE muxEstado = portMUX_INITIALIZER_UNLOCKED;

struct EstadoSistema {
  bool modoJoystick;
  bool modoAutomaticoTouch;
  bool retornandoFechado;
  bool autoIndoParaAberto;
};

EstadoSistema lerEstado() {
  EstadoSistema e;
  portENTER_CRITICAL(&muxEstado);
  e.modoJoystick = modoJoystick;
  e.modoAutomaticoTouch = modoAutomaticoTouch;
  e.retornandoFechado = retornandoFechado;
  e.autoIndoParaAberto = autoIndoParaAberto;
  portEXIT_CRITICAL(&muxEstado);
  return e;
}

void setRetornandoFechado(bool valor) {
  portENTER_CRITICAL(&muxEstado);
  retornandoFechado = valor;
  portEXIT_CRITICAL(&muxEstado);
}

void alternarDirecaoAuto() {
  portENTER_CRITICAL(&muxEstado);
  autoIndoParaAberto = !autoIndoParaAberto;
  portEXIT_CRITICAL(&muxEstado);
}

// =======================================================
// DEBUG
// =======================================================
const unsigned long intervaloDebugMs = 500;

// =======================================================
// FUNÇÕES DOS SERVOS
// Importante: somente a tarefa de controle mexe nos servos.
// =======================================================

int converterAnguloServo1(int anguloLogico) {
  if (servo1Invertido) {
    return 180 - anguloLogico;
  }
  return anguloLogico;
}

int converterAnguloServo2(int anguloLogico) {
  if (servo2Invertido) {
    return 180 - anguloLogico;
  }
  return anguloLogico;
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

void garantirServo1Anexado() {
  if (!servo1Anexado) {
    servo1.setPeriodHertz(50);
    servo1.attach(pinoServo1, 500, 2500);
    servo1Anexado = true;
  }
}

void garantirServo2Anexado() {
  if (!servo2Anexado) {
    servo2.setPeriodHertz(50);
    servo2.attach(pinoServo2, 500, 2500);
    servo2Anexado = true;
  }
}

void escreverServo1(int anguloLogico) {
  garantirServo1Anexado();
  anguloLogico = constrain(anguloLogico, 0, 180);
  servo1.write(converterAnguloServo1(anguloLogico));
}

void escreverServo2(int anguloLogico) {
  garantirServo2Anexado();
  anguloLogico = constrain(anguloLogico, 0, 180);
  servo2.write(converterAnguloServo2(anguloLogico));
}

void moverServo1Para(int destino, int passo) {
  destino = constrain(destino, 0, 180);

  if (anguloAtualServo1 < destino) {
    anguloAtualServo1 += passo;
    if (anguloAtualServo1 > destino) anguloAtualServo1 = destino;
  } else if (anguloAtualServo1 > destino) {
    anguloAtualServo1 -= passo;
    if (anguloAtualServo1 < destino) anguloAtualServo1 = destino;
  }

  escreverServo1(anguloAtualServo1);
}

void moverServo2Para(int destino, int passo) {
  destino = constrain(destino, 0, 180);

  if (anguloAtualServo2 < destino) {
    anguloAtualServo2 += passo;
    if (anguloAtualServo2 > destino) anguloAtualServo2 = destino;
  } else if (anguloAtualServo2 > destino) {
    anguloAtualServo2 -= passo;
    if (anguloAtualServo2 < destino) anguloAtualServo2 = destino;
  }

  escreverServo2(anguloAtualServo2);
}

// =======================================================
// LED RGB CÁTODO COMUM
// =======================================================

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

// =======================================================
// JOYSTICK
// =======================================================

void calibrarJoystick() {
  long somaX = 0;
  long somaY = 0;
  const int amostras = 50;

  for (int i = 0; i < amostras; i++) {
    somaX += analogRead(joystickXPin);
    somaY += analogRead(joystickYPin);
    delay(10);
  }

  centroX = somaX / amostras;
  centroY = somaY / amostras;

  Serial.print("Centro joystick X: ");
  Serial.println(centroX);
  Serial.print("Centro joystick Y: ");
  Serial.println(centroY);
}

// Esta função agora só altera flags de modo.
// Ela NÃO mexe nos servos diretamente; isso fica na tarefa de controle.
void atualizarBotaoJoystickRTOS() {
  unsigned long agora = millis();
  bool botaoPressionado = digitalRead(joystickButtonPin) == LOW;

  if (botaoPressionado && !ultimoBotaoPressionado) {
    if (agora - ultimoDebounceBotao > debounceBotaoMs) {
      ultimoDebounceBotao = agora;

      bool novoModoJoystick;
      portENTER_CRITICAL(&muxEstado);
      modoJoystick = !modoJoystick;
      novoModoJoystick = modoJoystick;

      if (modoJoystick) {
        modoAutomaticoTouch = false;
        retornandoFechado = false;
      }
      portEXIT_CRITICAL(&muxEstado);

      if (novoModoJoystick) {
        Serial.println("Modo joystick ATIVADO");
      } else {
        Serial.println("Modo joystick DESATIVADO");
      }
    }
  }

  ultimoBotaoPressionado = botaoPressionado;
}

void controleJoystickManual() {
  unsigned long agora = millis();
  int leituraY = analogRead(joystickYPin);

  int comandoY;
  if (joystickYCimaDiminui) {
    comandoY = centroY - leituraY;
  } else {
    comandoY = leituraY - centroY;
  }

  // Joystick parado: LED vermelho, servos sem movimento.
  if (abs(comandoY) <= deadZone) {
    rgbVermelho();

    if (desligarPWMQuandoParado) {
      desligarServos();
    }
    return;
  }

  int magnitude = abs(comandoY);

  int passoManual = map(
    constrain(magnitude, deadZone, 2048),
    deadZone,
    2048,
    passoManualMin,
    passoManualMax
  );

  if (agora - ultimoPassoManual < intervaloManualMs) {
    return;
  }

  ultimoPassoManual = agora;

  if (comandoY > deadZone) {
    // Abrindo mão: dois servos indo logicamente até 0 graus.
    rgbVerde();
    moverServo1Para(anguloAberto, passoManual);
    moverServo2Para(anguloAberto, passoManual);
  } else if (comandoY < -deadZone) {
    // Fechando mão: dois servos indo logicamente até 180 graus.
    rgbAzul();
    moverServo1Para(anguloFechado, passoManual);
    moverServo2Para(anguloFechado, passoManual);
  }
}

// =======================================================
// TOUCH / MODO AUTOMÁTICO
// =======================================================

// Esta função também só altera flags de modo.
void atualizarTouchRTOS() {
  unsigned long agora = millis();
  bool touchPressionado = digitalRead(pinoTouch) == TOUCH_ATIVO;

  if (touchPressionado && !ultimoTouchPressionado) {
    if (agora - ultimoDebounceTouch > debounceTouchMs) {
      ultimoDebounceTouch = agora;

      bool ativouAuto = false;
      bool desativouAuto = false;

      portENTER_CRITICAL(&muxEstado);
      if (!modoAutomaticoTouch && !retornandoFechado) {
        // Primeiro toque: automático do servo 2.
        modoJoystick = false;
        modoAutomaticoTouch = true;
        retornandoFechado = false;
        autoIndoParaAberto = true;
        inicioPausaAuto = 0;
        ativouAuto = true;
      } else {
        // Segundo toque: para automático e volta servo 2 para fechado/180.
        modoAutomaticoTouch = false;
        retornandoFechado = true;
        inicioPausaAuto = 0;
        desativouAuto = true;
      }
      portEXIT_CRITICAL(&muxEstado);

      if (ativouAuto) {
        Serial.println("Modo automatico TOUCH ATIVADO: servo 2 em loop 0 a 180");
      }
      if (desativouAuto) {
        Serial.println("Modo automatico TOUCH DESATIVADO: servo 2 voltando para 180");
      }
    }
  }

  ultimoTouchPressionado = touchPressionado;
}

void controleAutomaticoTouch() {
  EstadoSistema e = lerEstado();
  if (!e.modoAutomaticoTouch) {
    return;
  }

  unsigned long agora = millis();
  int destino = e.autoIndoParaAberto ? anguloAberto : anguloFechado;

  if (agora - ultimoPassoAuto >= intervaloAutoMs) {
    ultimoPassoAuto = agora;
    moverServo2Para(destino, passoAuto);
  }

  bool chegou = anguloAtualServo2 == destino;

  if (chegou) {
    if (inicioPausaAuto == 0) {
      inicioPausaAuto = agora;
    }

    if (agora - inicioPausaAuto >= pausaAutoMs) {
      alternarDirecaoAuto();
      inicioPausaAuto = 0;
    }
  } else {
    inicioPausaAuto = 0;
  }
}

void retornarServo2Fechado() {
  unsigned long agora = millis();
  EstadoSistema e = lerEstado();

  if (!e.retornandoFechado) {
    return;
  }

  if (agora - ultimoPassoAuto >= intervaloAutoMs) {
    ultimoPassoAuto = agora;
    moverServo2Para(anguloFechado, passoAuto);
  }

  if (anguloAtualServo2 == anguloFechado) {
    setRetornandoFechado(false);
    digitalWrite(ledEsp32, LOW);

    if (desligarPWMQuandoParado) {
      desligarServo2();
    }

    Serial.println("Servo 2 voltou para 180. Sistema normal.");
  }
}

// =======================================================
// TAREFAS FreeRTOS
// =======================================================

// Tarefa 1: entradas digitais.
// Lê botão do joystick e sensor touch com debounce.
void tarefaEntradas(void *parametro) {
  TickType_t ultimaExecucao = xTaskGetTickCount();

  while (true) {
    atualizarBotaoJoystickRTOS();
    atualizarTouchRTOS();

    vTaskDelayUntil(&ultimaExecucao, pdMS_TO_TICKS(10));
  }
}

// Tarefa 2: controle de atuadores e LEDs.
// É a única tarefa que escreve nos servos.
void tarefaControle(void *parametro) {
  TickType_t ultimaExecucao = xTaskGetTickCount();

  while (true) {
    EstadoSistema e = lerEstado();

    if (e.retornandoFechado) {
      rgbOff();
      desligarServo1();
      digitalWrite(ledEsp32, HIGH);
      retornarServo2Fechado();
    }
    else if (e.modoAutomaticoTouch) {
      rgbOff();
      desligarServo1();
      digitalWrite(ledEsp32, HIGH);
      controleAutomaticoTouch();
    }
    else if (e.modoJoystick) {
      digitalWrite(ledEsp32, LOW);
      controleJoystickManual();
    }
    else {
      rgbOff();
      digitalWrite(ledEsp32, LOW);

      if (desligarPWMQuandoParado) {
        desligarServos();
      }
    }

    vTaskDelayUntil(&ultimaExecucao, pdMS_TO_TICKS(5));
  }
}

// Tarefa 3: debug serial separado.
void tarefaDebug(void *parametro) {
  TickType_t ultimaExecucao = xTaskGetTickCount();

  while (true) {
    EstadoSistema e = lerEstado();

    Serial.print("ModoJoystick=");
    Serial.print(e.modoJoystick ? "ON" : "OFF");

    Serial.print(" | AutoTouch=");
    Serial.print(e.modoAutomaticoTouch ? "ON" : "OFF");

    Serial.print(" | Retornando=");
    Serial.print(e.retornandoFechado ? "SIM" : "NAO");

    Serial.print(" | Servo1PWM=");
    Serial.print(servo1Anexado ? "ON" : "OFF");

    Serial.print(" | Servo2PWM=");
    Serial.print(servo2Anexado ? "ON" : "OFF");

    Serial.print(" | Ang1Logico=");
    Serial.print(anguloAtualServo1);

    Serial.print(" | Ang2Logico=");
    Serial.print(anguloAtualServo2);

    Serial.print(" | Y=");
    Serial.println(analogRead(joystickYPin));

    vTaskDelayUntil(&ultimaExecucao, pdMS_TO_TICKS(intervaloDebugMs));
  }
}

// =======================================================
// SETUP
// =======================================================

void setup() {
  Serial.begin(115200);
  delay(500);

  analogReadResolution(12);

  pinMode(pinoTouch, INPUT);
  pinMode(joystickButtonPin, INPUT_PULLUP);

  pinMode(ledEsp32, OUTPUT);

  pinMode(ledRgbR, OUTPUT);
  pinMode(ledRgbG, OUTPUT);
  pinMode(ledRgbB, OUTPUT);

  digitalWrite(ledEsp32, LOW);
  rgbOff();

  // Ao ligar, os servos não são anexados e não recebem write().
  // Isso evita comando automático no boot.
  desligarServos();

  Serial.println("Calibrando joystick. Deixe parado no centro...");
  calibrarJoystick();

  Serial.println("Sistema iniciado com FreeRTOS.");
  Serial.println("Tarefa entradas: botao joystick e touch.");
  Serial.println("Tarefa controle: LEDs e servos.");
  Serial.println("Tarefa debug: monitor serial.");
  Serial.println("Ao ligar, nenhum servo recebe PWM.");
  Serial.println("Botao joystick: ativa/desativa modo manual.");
  Serial.println("Joystick parado: vermelho.");
  Serial.println("Joystick abrindo: verde.");
  Serial.println("Joystick fechando: azul.");
  Serial.println("Touch: ativa/desativa automatico do servo 2.");

  // ESP32 com Arduino já roda sobre FreeRTOS.
  // Aqui separamos o programa em tarefas reais.
  xTaskCreatePinnedToCore(
    tarefaEntradas,
    "Entradas",
    4096,
    NULL,
    3,
    NULL,
    1
  );

  xTaskCreatePinnedToCore(
    tarefaControle,
    "Controle",
    4096,
    NULL,
    2,
    NULL,
    1
  );

  xTaskCreatePinnedToCore(
    tarefaDebug,
    "Debug",
    4096,
    NULL,
    1,
    NULL,
    0
  );
}

// =======================================================
// LOOP
// =======================================================

void loop() {
  // O loop fica vazio porque o trabalho agora é feito pelas tarefas FreeRTOS.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
