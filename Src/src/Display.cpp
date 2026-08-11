#include <Arduino.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

TwoWire I2Ctwo = TwoWire(1);

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &I2Ctwo, -1);

//#define TRIG_PIN 18
//#define ECHO_PIN 19

// MAC DO ESP32 CÉREBRO
//uint8_t brainAddress[] = {0x00, 0x70, 0x07, 0xDF, 0x8F, 0x24};
uint8_t brainAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

typedef struct struct_message_from_brain {
    float battery_voltage;
    float robot_angle;
    int status;
} struct_message_from_brain;

typedef struct struct_message_to_brain {
    int distance_cm;
} struct_message_to_brain;

struct_message_from_brain incoming_data;
struct_message_to_brain outgoing_data;

// Variáveis de interrupção
volatile unsigned long echo_start = 0;
volatile unsigned long echo_end = 0;
volatile bool new_distance_ready = false;

// Spinlock para garantir leitura segura das variáveis da interrupção
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

unsigned long last_trigger_time = 0;

// =====================================================================
// SISTEMA DE ANIMAÇÃO DO ROSTO
// =====================================================================

enum FaceState {
  FACE_CONNECTING,   // Ainda não recebeu dados do cérebro (ou perdeu o sinal)
  FACE_NORMAL,       // Tudo certo: olhos vivos, piscando e olhando ao redor
  FACE_ALERT,        // Obstáculo muito próximo (sensor local de ultrassom)
  FACE_LOW_BATTERY,  // Bateria fraca (dado vindo do cérebro)
  FACE_ERROR,        // Robô caiu / descontrolado (dado vindo do cérebro)
  FACE_CALIBRATING   // Robô calibrando o IMU (status == 5, vindo do cérebro)
};

FaceState faceState = FACE_CONNECTING;

bool got_first_packet = false;
unsigned long last_data_received_time = 0;
const unsigned long CONNECTION_TIMEOUT_MS = 3000;   // sem pacote por 3s -> "conectando"
const int   OBSTACLE_ALERT_CM   = 15;                // abaixo disso -> olhos de susto
const float LOW_BATTERY_VOLTS   = 7.2;               // abaixo disso -> olhos de sono

// Geometria base dos olhos
const int leftEyeX  = 40;
const int rightEyeX = 88;
const int eyeY      = 35;
const int eyeW      = 30;
const int eyeH      = 30;

// --- Piscar (blink) ---
bool isBlinking = false;
unsigned long blink_phase_start = 0;
unsigned long next_blink_at = 2000;
const unsigned long BLINK_DURATION_MS = 140;

// --- Olhar ao redor (idle look, suavizado) ---
float eye_off_x = 0, eye_off_y = 0;
float target_off_x = 0, target_off_y = 0;
unsigned long next_look_change_at = 0;

// --- Zzz (bateria fraca / sono) ---
unsigned long zzz_start_time = 0;

// --- Susto / alerta (pulso de escala) ---
unsigned long alert_started_at = 0;

// --- Erro / queda (tremor) ---
unsigned long shake_started_at = 0;

// --- Conectando (scanner + reticências) ---
unsigned long connecting_started_at = 0;

// --- Calibrando (ponteiro giratório) ---
unsigned long calibrating_started_at = 0;

void IRAM_ATTR echoInterrupt() {
  // if (digitalRead(ECHO_PIN) == HIGH) {
  //   portENTER_CRITICAL_ISR(&mux);
  //   echo_start = micros();
  //   portEXIT_CRITICAL_ISR(&mux);
  // } else {
  //   portENTER_CRITICAL_ISR(&mux);
  //   echo_end = micros();
  //   new_distance_ready = true;
  //   portEXIT_CRITICAL_ISR(&mux);
  // }
}

void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
  memcpy(&incoming_data, incomingData, sizeof(incoming_data));
  last_data_received_time = millis();
  got_first_packet = true;
}

// ---------------------------------------------------------------------
// Desenha um olho "vivo": retângulo arredondado que pode achatar (piscar)
// e uma pupila que pode se deslocar dentro do olho.
// ---------------------------------------------------------------------
void drawEyeOpen(int cx, int cy, int w, int h, float blinkAmt, int pupilDX, int pupilDY) {
  int curH = (int)(h * (1.0f - blinkAmt));
  if (curH < 3) curH = 3;
  int x = cx - w / 2;
  int y = cy - curH / 2;
  int r = min(5, curH / 2);

  display.fillRoundRect(x, y, w, curH, r, WHITE);

  // Só desenha a pupila se o olho estiver mais aberto do que fechado
  if (blinkAmt < 0.4f) {
    int pr = 5;
    int px = constrain(cx + pupilDX, x + pr + 2, x + w - pr - 2);
    int py = constrain(cy + pupilDY, cy - curH / 2 + pr, cy + curH / 2 - pr);
    display.fillCircle(px, py, pr, BLACK);
  }
}

// Ícone de bateria com preenchimento proporcional e piscar quando crítico
void drawBatteryIcon(int x, int y, float voltage) {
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
float updateBlink() {
  unsigned long now = millis();

  if (!isBlinking) {
    if (now >= next_blink_at) {
      isBlinking = true;
      blink_phase_start = now;
    }
    return 0.0f;
  }

  unsigned long elapsed = now - blink_phase_start;
  if (elapsed >= BLINK_DURATION_MS) {
    isBlinking = false;
    next_blink_at = now + random(2000, 5500); // próximo piscar entre 2 e 5.5s
    return 0.0f;
  }

  // Perfil triangular: fecha na 1ª metade, abre na 2ª metade
  float t = (float)elapsed / (float)BLINK_DURATION_MS;
  return (t < 0.5f) ? (t / 0.5f) : (1.0f - (t - 0.5f) / 0.5f);
}

// Faz os olhos "olharem ao redor" de forma suave, escolhendo alvos aleatórios
void updateIdleLook() {
  unsigned long now = millis();
  if (now >= next_look_change_at) {
    target_off_x = random(-4, 5);
    target_off_y = random(-2, 3);
    next_look_change_at = now + random(1500, 4000);
  }
  eye_off_x += (target_off_x - eye_off_x) * 0.15f;
  eye_off_y += (target_off_y - eye_off_y) * 0.15f;
}

// ---- Estado: NORMAL (olhos vivos, piscando e olhando ao redor) ----
void drawNormalFace() {
  updateIdleLook();
  float blinkAmt = updateBlink();
  drawEyeOpen(leftEyeX,  eyeY, eyeW, eyeH, blinkAmt, (int)eye_off_x, (int)eye_off_y);
  drawEyeOpen(rightEyeX, eyeY, eyeW, eyeH, blinkAmt, (int)eye_off_x, (int)eye_off_y);
}

// ---- Estado: ALERTA (obstáculo próximo detectado pelo sensor local) ----
void drawAlertFace() {
  unsigned long now = millis();
  float t = (now - alert_started_at) / 300.0f;
  float pulse = 1.0f + 0.10f * sinf(t * 2.0f * PI); // pulsa de tamanho

  int w = (int)(eyeW * pulse);
  int h = (int)(eyeH * pulse);

  display.fillRoundRect(leftEyeX  - w / 2, eyeY - h / 2, w, h, 6, WHITE);
  display.fillRoundRect(rightEyeX - w / 2, eyeY - h / 2, w, h, 6, WHITE);
  display.fillCircle(leftEyeX,  eyeY, 6, BLACK);
  display.fillCircle(rightEyeX, eyeY, 6, BLACK);

  // "Sobrancelhas" erguidas, reforçando a expressão de susto
  display.fillRect(leftEyeX  - 16, eyeY - h / 2 - 8, 20, 3, WHITE);
  display.fillRect(rightEyeX -  4, eyeY - h / 2 - 8, 20, 3, WHITE);

  display.setCursor(38, 54);
  display.print("Obstaculo!");
}

// ---- Estado: BATERIA FRACA (olhos semicerrados + "Zzz" flutuando) ----
void drawSleepyFace() {
  display.fillRoundRect(leftEyeX  - eyeW / 2, eyeY - 3, eyeW, 6, 3, WHITE);
  display.fillRoundRect(rightEyeX - eyeW / 2, eyeY - 3, eyeW, 6, 3, WHITE);

  unsigned long now = millis();
  unsigned long elapsed = (now - zzz_start_time) % 2000;
  float progress = elapsed / 2000.0f;

  int zx = rightEyeX + 12;
  int zy = eyeY - 16 - (int)(progress * 16);
  int textSize = (progress > 0.5f) ? 2 : 1;

  display.setTextSize(textSize);
  display.setCursor(zx, zy);
  display.print("Z");
  display.setTextSize(1);

  display.setCursor(28, 54);
  display.print("Bateria fraca");
}

// ---- Estado: ERRO / QUEDA (olhos em X, com pequeno tremor) ----
void drawErrorFace() {
  int jx = random(-2, 3);
  int jy = random(-2, 3);
  int lx = leftEyeX  + jx;
  int rx = rightEyeX + jx;
  int ey = eyeY + jy;

  display.drawLine(lx - 15, ey - 15, lx + 15, ey + 15, WHITE);
  display.drawLine(lx + 15, ey - 15, lx - 15, ey + 15, WHITE);
  display.drawLine(rx - 15, ey - 15, rx + 15, ey + 15, WHITE);
  display.drawLine(rx + 15, ey - 15, rx - 15, ey + 15, WHITE);

  display.setCursor(40, 54);
  display.print("Ops...");
}

// ---- Estado: CONECTANDO (olhos "escaneando" + reticências animadas) ----
void drawConnectingFace() {
  unsigned long now = millis();
  float t = (now - connecting_started_at) / 900.0f;
  float phase = fmodf(t, 1.0f);
  float wave = sinf(phase * 2.0f * PI); // -1..1
  int scanOffset = (int)(wave * 8);

  display.drawRoundRect(leftEyeX  - eyeW / 2, eyeY - eyeH / 2, eyeW, eyeH, 5, WHITE);
  display.drawRoundRect(rightEyeX - eyeW / 2, eyeY - eyeH / 2, eyeW, eyeH, 5, WHITE);
  display.fillRect(leftEyeX  - 2 + scanOffset, eyeY - eyeH / 2 + 2, 4, eyeH - 4, WHITE);
  display.fillRect(rightEyeX - 2 + scanOffset, eyeY - eyeH / 2 + 2, 4, eyeH - 4, WHITE);

  char label[16] = "Conectando";
  int nDots = (now / 400) % 4;
  for (int i = 0; i < nDots; i++) strcat(label, ".");

  display.setCursor(14, 54);
  display.print(label);
}

// ---- Estado: CALIBRANDO (olhos viram um "radar" giratório) ----
void drawCalibratingFace() {
  unsigned long now = millis();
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

  display.drawLine(leftEyeX,  eyeY, lx2, ly2, WHITE);
  display.drawLine(rightEyeX, eyeY, rx2, ry2, WHITE);
  display.fillCircle(lx2, ly2, 2, WHITE);
  display.fillCircle(rx2, ry2, 2, WHITE);
  display.fillCircle(leftEyeX,  eyeY, 1, WHITE);
  display.fillCircle(rightEyeX, eyeY, 1, WHITE);

  char label[16] = "Calibrando";
  int nDots = (now / 400) % 4;
  for (int i = 0; i < nDots; i++) strcat(label, ".");

  display.setCursor(20, 54);
  display.print(label);
}

// Decide, por prioridade, em qual estado o rosto deve estar agora
void updateFaceState() {
  unsigned long now = millis();
  FaceState newState;

  if (!got_first_packet || (now - last_data_received_time > CONNECTION_TIMEOUT_MS)) {
    newState = FACE_CONNECTING;
  } else if (incoming_data.status == 5) {
    newState = FACE_CALIBRATING;
  } else if (incoming_data.status != 0) {
    newState = FACE_ERROR;
  } else if (incoming_data.battery_voltage > 0.5f && incoming_data.battery_voltage < LOW_BATTERY_VOLTS) {
    newState = FACE_LOW_BATTERY;
  } else if (outgoing_data.distance_cm > 0 && outgoing_data.distance_cm < OBSTACLE_ALERT_CM) {
    newState = FACE_ALERT;
  } else {
    newState = FACE_NORMAL;
  }

  // Reinicia os timers de cada animação sempre que entra em um novo estado
  if (newState != faceState) {
    if (newState == FACE_ALERT)      alert_started_at      = now;
    if (newState == FACE_LOW_BATTERY) zzz_start_time        = now;
    if (newState == FACE_ERROR)      shake_started_at      = now;
    if (newState == FACE_CONNECTING) connecting_started_at = now;
    if (newState == FACE_CALIBRATING) calibrating_started_at = now;
    faceState = newState;
  }
}

// Desenha o rosto completo: cabeçalho (bateria) + estado atual
void drawFace() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);

  display.setCursor(0, 0);
  display.print("Bat: ");
  display.print(incoming_data.battery_voltage, 1);
  display.print("V");
  drawBatteryIcon(90, 0, incoming_data.battery_voltage);

  updateFaceState();

  switch (faceState) {
    case FACE_CONNECTING:   drawConnectingFace();   break;
    case FACE_CALIBRATING:  drawCalibratingFace();  break;
    case FACE_ERROR:        drawErrorFace();      break;
    case FACE_LOW_BATTERY:  drawSleepyFace();     break;
    case FACE_ALERT:        drawAlertFace();      break;
    case FACE_NORMAL:
    default:                drawNormalFace();     break;
  }

  display.display();
}

void setup() {
  Serial.begin(115200);
  randomSeed(micros());

  //pinMode(TRIG_PIN, OUTPUT);
  //pinMode(ECHO_PIN, INPUT);
  //attachInterrupt(digitalPinToInterrupt(ECHO_PIN), echoInterrupt, CHANGE);


  I2Ctwo.begin(23, 5, 400000UL);
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("Falha no SSD1306"));
    for(;;);
  }

  // PREPARAÇÃO DO WIFI PARA ESP-NOW
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(); // Desconecta de qualquer rede salva por precaução
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Erro ao iniciar ESP-NOW");
    return;
  }

  esp_now_register_recv_cb(OnDataRecv);

  // Inicialização segura do peerInfo
  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo)); // Zera a memória (evita lixo em campos como ifidx)
  memcpy(peerInfo.peer_addr, brainAddress, 6);
  peerInfo.channel = 1;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Falha ao adicionar o peer");
    return;
  }

  incoming_data.status = 0;
  incoming_data.battery_voltage = 8.0;
  outgoing_data.distance_cm = 999;

  // Timers iniciais das animações
  unsigned long now = millis();
  next_blink_at = now + random(1000, 3000);
  next_look_change_at = now;
  zzz_start_time = now;
  connecting_started_at = now;
  calibrating_started_at = now;
}

void loop() {
  unsigned long current_time = millis();

  // 1. DISPARO DO ULTRASSOM (A cada 50ms)
  // Adicionei digitalRead(ECHO_PIN) == LOW para não disparar se um pulso já estiver acontecendo
  if (current_time - last_trigger_time > 50 /*&& digitalRead(ECHO_PIN) == LOW*/) {
    // digitalWrite(TRIG_PIN, LOW);
    // delayMicroseconds(2);
    // digitalWrite(TRIG_PIN, HIGH);
    // delayMicroseconds(10);
    // digitalWrite(TRIG_PIN, LOW);
    last_trigger_time = current_time;
  }

  // 2. ENVIO DA DISTÂNCIA
  bool isReady = false;
  unsigned long duration = 0;

  // Bloco Crítico: Pausa as interrupções rapidamente para ler as variáveis com segurança
  portENTER_CRITICAL(&mux);
  if (new_distance_ready) {
    isReady = true;
    duration = echo_end - echo_start;
    new_distance_ready = false;
  }
  portEXIT_CRITICAL(&mux);

  if (isReady) {
    int distance = duration * 0.0343 / 2;
    // Opcional: Limitar leituras inválidas do HC-SR04
    if (distance > 0 && distance < 400) {
      outgoing_data.distance_cm = distance;
      esp_now_send(brainAddress, (uint8_t *) &outgoing_data, sizeof(outgoing_data));
    }
  }

  // 3. DESENHO DO ROSTO (a cada 40ms ~ 25fps, para animações suaves)
  static unsigned long last_display_time = 0;
  if (current_time - last_display_time > 40) {
    drawFace();
    last_display_time = current_time;
  }
}
