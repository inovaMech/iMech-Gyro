#include <Arduino.h>
#include "Display.h"
#include <math.h>

DisplayRobot::DisplayRobot(uint8_t sda, uint8_t scl) {
  pinSda = sda;
  pinScl = scl;
}

void DisplayRobot::setup() {
  randomSeed(micros());

  display.setI2CPins(pinSda, pinScl);
  display.setBitBang(true);

  // Inicializa a comunicação I2C no endereço 0x3C com o painel OLED de 128x64.
  // A função retorna 1 para sucesso e 0 para falha.
  if(!display.I2Cbegin(OLED_128x64, 0x3C)) {
    Serial.println(F("Falha no OLED (OneBitDisplay)"));
    for(;;);
  }
  display.allocBuffer();

  robotStatus = 0;
  batteryVoltage = 8.0f;

  // Timers iniciais das animações
  unsigned long now = millis();
  next_blink_at = now + random(1000, 3000);
  next_look_change_at = now;
  zzz_start_time = now;
  calibrating_started_at = now;
}

// Chamado sempre que houver uma leitura nova de tensão de bateria / status do robô
void DisplayRobot::setStatus(float battery_voltage, int status) {
  batteryVoltage = battery_voltage;
  robotStatus = status;
}

// ---------------------------------------------------------------------
// Desenha um olho "vivo": retângulo arredondado que pode achatar (piscar)
// e uma pupila que pode se deslocar dentro do olho.
// ---------------------------------------------------------------------
void DisplayRobot::drawEyeOpen(int cx, int cy, int w, int h, float blinkAmt, int pupilDX, int pupilDY) {
  int rx = w / 2;
  int ry = (int)((h / 2) * (1.0f - blinkAmt));
  if (ry < 2) ry = 2; // nunca fecha 100%: sobra uma linha fina, fica mais natural que sumir de vez

  display.fillEllipse(cx, cy, rx, ry, WHITE);

  // Só desenha a pupila se o olho estiver mais aberto do que fechado
  if (blinkAmt < 0.4f) {
    int pr = 5;
    int maxOffX = rx - pr - 2;
    int maxOffY = ry - pr - 1;
    if (maxOffY < 1) maxOffY = 1;
    int px = cx + constrain(pupilDX, -maxOffX, maxOffX);
    int py = cy + constrain(pupilDY, -maxOffY, maxOffY);
    display.fillCircle(px, py, pr, BLACK);
  }
}

// Icone de bateria com preenchimento proporcional e piscar quando crítico
void DisplayRobot::drawBatteryIcon(int x, int y, float voltage) {
  display.drawRect(x, y, 20, 8, WHITE);
  display.fillRect(x + 20, y + 2, 2, 4, WHITE); // terminal positivo

  const float minV = 6.4f, maxV = 8.4f; // faixa aproximada de uma bateria 2S
  float pct = (voltage - minV) / (maxV - minV);
  pct = constrain(pct, 0.0f, 1.0f);
  int fillW = (int)(pct * 16);

  bool critical = (voltage > 0.5f) && (voltage < LOW_BATTERY_VOLTS);
  bool blinkOn = ((millis() / 400) % 2 == 0);

  if (fillW > 0 && (!critical || blinkOn)) {
    display.fillRect(x + 2, y + 2, fillW, 4, WHITE);
  }
}

// Calcula a quantidade de "fechamento" do olho (0 = aberto, 1 = fechado)
// e decide quando o próximo piscar deve acontecer.
float DisplayRobot::updateBlink() {
  unsigned long now = millis();

  if (!isBlinking) {
    if (now >= next_blink_at) {
      isBlinking = true;
      blink_phase_start = now;
      // ~12% de chance de ser uma piscadela de um olho só, pra dar personalidade
      winkEye = (random(100) < 12) ? random(0, 2) : -1;
    }
    return 0.0f;
  }

  unsigned long elapsed = now - blink_phase_start;
  if (elapsed >= BLINK_DURATION_MS) {
    isBlinking = false;
    winkEye = -1;
    next_blink_at = now + random(2000, 5500); // próximo piscar entre 2 e 5.5s
    return 0.0f;
  }

  // Perfil triangular: fecha na 1ª metade, abre na 2ª metade
  float t = (float)elapsed / (float)BLINK_DURATION_MS;
  return (t < 0.5f) ? (t / 0.5f) : (1.0f - (t - 0.5f) / 0.5f);
}

// Faz os olhos "olharem ao redor" de forma suave, escolhendo alvos aleatórios
void DisplayRobot::updateIdleLook() {
  unsigned long now = millis();
  if (now >= next_look_change_at) {
    target_off_x = random(-4, 5);
    target_off_y = random(-2, 3);
    next_look_change_at = now + random(1500, 4000);
  }
  eye_off_x += (target_off_x - eye_off_x) * 0.25f;
  eye_off_y += (target_off_y - eye_off_y) * 0.25f;
}

// ---- Estado: NORMAL (olhos vivos, piscando e olhando ao redor) ----
void DisplayRobot::drawNormalFace() {
  updateIdleLook();
  float blinkAmt = updateBlink();

  // Se for uma piscadela de um olho só (winkEye), o outro fica sempre aberto
  float leftBlink  = (winkEye == 1) ? 0.0f : blinkAmt;
  float rightBlink = (winkEye == 0) ? 0.0f : blinkAmt;

  drawEyeOpen(leftEyeX,  eyeY, eyeW, eyeH, leftBlink,  (int)eye_off_x, (int)eye_off_y);
  drawEyeOpen(rightEyeX, eyeY, eyeW, eyeH, rightBlink, (int)eye_off_x, (int)eye_off_y);
}

// ---- Estado: BATERIA FRACA (olhos semicerrados + "Zzz" flutuando) ----
void DisplayRobot::drawSleepyFace() {
  unsigned long now = millis();

  // Pálpebras "respirando" bem devagar, como se estivesse cochilando
  float breathe = 0.5f + 0.5f * sinf(now / 900.0f);
  int lidRy = 2 + (int)(breathe * 2.0f); // varia entre ~2 e ~4 px de meia-altura

  display.fillEllipse(leftEyeX,  eyeY, eyeW / 2, lidRy, WHITE);
  display.fillEllipse(rightEyeX, eyeY, eyeW / 2, lidRy, WHITE);

  // Dois "Z" subindo em cascata (tamanhos diferentes), em vez de um só trocando de tamanho
  const int ZZZ_COUNT = 2;
  for (int i = 0; i < ZZZ_COUNT; i++) {
    unsigned long phaseOffset = i * 1000UL;
    unsigned long elapsed = (now + phaseOffset - zzz_start_time) % 2000;
    float progress = elapsed / 2000.0f;

    int zx = rightEyeX + 10 + i * 7;
    int zy = eyeY - 10 - (int)(progress * 14);

    display.setFont(progress > 0.5f ? FONT_8x8 : FONT_6x8);
    display.setCursor(zx, zy);
    display.print("Z");
  }

  display.setFont(FONT_6x8);
  display.setCursor(28, 60);
  display.print("Bateria fraca");
}

// ---- Estado: ERRO (olhos em X, com pequeno tremor) ----
void DisplayRobot::drawErrorFace() {
  unsigned long now = millis();
  int jx = random(-3, 4);
  int jy = random(-3, 4);
  int lx = leftEyeX  + jx;
  int rx = rightEyeX + jx;
  int ey = eyeY + jy;

  display.drawLine(lx - 15, ey - 15, lx + 15, ey + 15, WHITE);
  display.drawLine(lx + 15, ey - 15, lx - 15, ey + 15, WHITE);
  display.drawLine(rx - 15, ey - 15, rx + 15, ey + 15, WHITE);
  display.drawLine(rx + 15, ey - 15, rx - 15, ey + 15, WHITE);

  // A cada ~150ms, reforça o X (efeito de pulso/urgência) e mostra um
  // "glitch" de linhas aleatórias, como uma falha de sinal
  bool flash = ((now / 150) % 2 == 0);
  if (flash) {
    display.drawLine(lx - 14, ey - 15, lx + 15, ey + 14, WHITE);
    display.drawLine(rx - 14, ey - 15, rx + 15, ey + 14, WHITE);

    for (int i = 0; i < 3; i++) {
      int gy = random(10, 52);
      int gx = random(0, 80);
      int gw = random(10, 40);
      display.drawLine(gx, gy, gx + gw, gy, WHITE);
    }
  }

  display.setCursor(40, 60);
  display.print("Ops...");
}

// ---- Estado: CALIBRANDO (olhos viram um "radar" giratório) ----
void DisplayRobot::drawCalibratingFace() {
  unsigned long now = millis();
  
  // Mantém a velocidade de 1 rotação exata por segundo (1000.0f)
  float angle = fmodf((now - calibrating_started_at) / 1000.0f, 1.0f) * 2.0f * PI;
  int r = eyeW / 2;

  // Contorno circular dos olhos
  display.drawCircle(leftEyeX,  eyeY, r, WHITE);
  display.drawCircle(rightEyeX, eyeY, r, WHITE);

  // Ponteiro girando dentro de cada olho, tipo um radar/spinner de carregamento
  int lx2 = leftEyeX  + (int)(cosf(angle) * (r - 4));
  int ly2 = eyeY      + (int)(sinf(angle) * (r - 4));
  int rx2 = rightEyeX + (int)(cosf(angle) * (r - 4));
  int ry2 = eyeY      + (int)(sinf(angle) * (r - 4));

  // Desenha a linha do radar
  display.drawLine(leftEyeX,  eyeY, lx2, ly2, WHITE);
  display.drawLine(rightEyeX, eyeY, rx2, ry2, WHITE);
  
  // Desenha a "antena"/ponta do radar
  display.fillCircle(lx2, ly2, 2, WHITE);
  display.fillCircle(rx2, ry2, 2, WHITE);
  
  // Eixo central
  display.fillCircle(leftEyeX,  eyeY, 1, WHITE);
  display.fillCircle(rightEyeX, eyeY, 1, WHITE);

  char label[16] = "Calibrando";
  int nDots = (now / 400) % 4;
  for (int i = 0; i < nDots; i++) strcat(label, ".");

  // Posição de texto ajustada conforme seu código (Y=54)
  display.setCursor(20, 60);
  display.print(label);
}

// Decide, por prioridade, em qual estado o rosto deve estar agora
void DisplayRobot::updateFaceState() {
  FaceState newState;

  if (robotStatus == 3) {
    newState = FACE_CALIBRATING;
  } else if (robotStatus != 0 && robotStatus != 1) {
    newState = FACE_ERROR;
  } else if (batteryVoltage > 0.5f && batteryVoltage < LOW_BATTERY_VOLTS) {
    newState = FACE_LOW_BATTERY;
  } else {
    newState = FACE_NORMAL;
  }

  // Reinicia os timers de cada animação sempre que entra em um novo estado
  if (newState != faceState) {
    unsigned long now = millis();
    if (newState == FACE_LOW_BATTERY)  zzz_start_time         = now;
    if (newState == FACE_ERROR)        shake_started_at       = now;
    if (newState == FACE_CALIBRATING)  calibrating_started_at = now;
    faceState = newState;
  }
}

// Desenha o rosto completo: cabeçalho (bateria) + estado atual
void DisplayRobot::drawFace() {
  display.fillScreen(BLACK); // Usado para substituir o clearDisplay()

  display.setFont(FONT_6x8); // Usado para substituir o setTextSize(1)

  display.setCursor(0, 0);
  display.print("Bat: ");
  display.print(batteryVoltage, 1);
  display.print("V");
  drawBatteryIcon(90, 0, batteryVoltage);

  updateFaceState();

  switch (faceState) {
    case FACE_CALIBRATING:  drawCalibratingFace();  break;
    case FACE_ERROR:        drawErrorFace();        break;
    case FACE_LOW_BATTERY:  drawSleepyFace();       break;
    case FACE_NORMAL:
    default:                drawNormalFace();       break;
  }

  display.display();
}