#ifndef DISPLAY_H
#define DISPLAY_H

#include <OneBitDisplay.h>

#ifndef WHITE
#define WHITE 1
#endif

#ifndef BLACK
#define BLACK 0
#endif

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

enum FaceState {
  FACE_NORMAL,       // Tudo certo: olhos vivos, piscando e olhando ao redor
  FACE_LOW_BATTERY,  // Bateria fraca
  FACE_ERROR,        // Robô com erro / descontrolado (status != 0)
  FACE_CALIBRATING   // Robô calibrando o IMU (status == 5)
};

class DisplayRobot {
    private:
        ONE_BIT_DISPLAY display;

        uint8_t pinSda, pinScl;

        // --- Estado do robô, atualizado de fora via setStatus() ---
        float batteryVoltage = 8.0f;   // Tensão atual da bateria
        int   robotStatus    = 0;      // Status atual do robô (0 = ok, 5 = calibrando, outros = erro)

        FaceState faceState = FACE_NORMAL;

        const float LOW_BATTERY_VOLTS = 7.2; // abaixo disso -> olhos de sono

        const int leftEyeX  = 40;
        const int rightEyeX = 88;
        const int eyeY      = 35;
        const int eyeW      = 30;
        const int eyeH      = 30;

        bool isBlinking = false;
        unsigned long blink_phase_start = 0;
        unsigned long next_blink_at = 2000;
        const unsigned long BLINK_DURATION_MS = 140;
        int winkEye = -1; // -1 = pisca os dois, 0 = só o esquerdo, 1 = só o direito

        float eye_off_x = 0, eye_off_y = 0;
        float target_off_x = 0, target_off_y = 0;
        unsigned long next_look_change_at = 0;

        unsigned long zzz_start_time = 0;         // Zzz (bateria fraca / sono)
        unsigned long shake_started_at = 0;       // Erro (tremor)
        unsigned long calibrating_started_at = 0; // Calibrando (ponteiro giratório)

        void drawEyeOpen(int cx, int cy, int w, int h, float blinkAmt, int pupilDX, int pupilDY);
        void drawBatteryIcon(int x, int y, float voltage);
        float updateBlink();
        void updateIdleLook();
        void drawNormalFace();
        void drawSleepyFace();
        void drawErrorFace();
        void drawCalibratingFace();
        void updateFaceState();
        
    public:
        DisplayRobot(uint8_t sda, uint8_t scl);
        
        void setup();
        void drawFace();

        void setStatus(float battery_voltage, int status);
};

#endif
