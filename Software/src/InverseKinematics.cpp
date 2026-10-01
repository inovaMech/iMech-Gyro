#include <Arduino.h>
#include <InverseKinematics.h>

// Constantes proprias (antes dependiamos de DEG2RAD/RAD2DEG vindos de IMU.h)
static const float IK_PI      = 3.14159265358979f;
static const float IK_DEG2RAD = IK_PI / 180.0f;
static const float IK_RAD2DEG = 180.0f / IK_PI;

static inline float ik_acosf(float v) {
  // Protege contra erro de arredondamento / alvo no limite do alcance (evita NaN)
  if (v > 1.0f) v = 1.0f;
  else if (v < -1.0f) v = -1.0f;
  return acosf(v);
}

// Limita (x1, y1) -- ja rotacionado pelo pitch -- ao espaco realmente
// alcancavel pelas duas juntas. O constrain de x/y na entrada NAO basta:
// a rotacao de pitch acontece depois dele e pode levar o alvo para fora do
// alcance (com y = 0,14 m, |pitch| >= ~7 graus ja gerava NaN).
static void ik_clampWorkspace(float &x1, float &y1) {
  const float AB = BODY_THIGH_LENGTH_M;
  const float BC = BODY_SHANK_LENGTH_M;
  const float OA = BODY_HIP_OFFSET_M;

  const float RMAX  = 0.97f * (AB + BC);   // margem para nao ficar no limite
  const float RMIN  = 1.05f * (BC - AB);
  const float DXMAX = 0.9f * RMAX;

  // Distancia horizontal ao servo mais afastado (A ou E)
  float dx = fabsf(x1) + OA;
  if (dx > DXMAX) {
    x1 = copysignf(DXMAX - OA, x1);
    dx = DXMAX;
  }
  float y_max = sqrtf(RMAX * RMAX - dx * dx);

  // Distancia horizontal ao servo mais proximo (limite inferior de alcance)
  float dn = fabsf(fabsf(x1) - OA);
  float y_min = sqrtf(fmaxf(RMIN * RMIN - dn * dn, 0.0f));

  if (y1 < y_min) y1 = y_min;
  if (y1 > y_max) y1 = y_max;
}

// Solver unico. As funcoes Right/Left abaixo chamam este mesmo codigo:
// as duas pernas ficam no mesmo plano sagital (mesmo sentido de frente) e o
// espelhamento mecanico e tratado na conversao para servo (main.cpp). A versao
// antiga da perna esquerda (x=-x, p=-p, OF=-x1) cancelava-se e dava resultado
// identico ao da direita.
static int ik_solve(float x, float y, float pitch_deg, float *ax) {
  const float AB = BODY_THIGH_LENGTH_M;
  const float BC = BODY_SHANK_LENGTH_M;
  const float OA = BODY_HIP_OFFSET_M;
  const float OE = OA;

  if (isnan(x) || isnan(y) || isnan(pitch_deg)) return 3;

  x = constrain(x, -IK_X_LIMIT_M, IK_X_LIMIT_M);
  y = constrain(y, IK_Y_MIN_M, IK_Y_MAX_M);

  // Rotacao do alvo pelo pitch
  const float pitch = IK_DEG2RAD * pitch_deg;
  const float cp = cosf(pitch), sp = sinf(pitch);
  float x1 = x * cp - y * sp;
  float y1 = x * sp + y * cp;

  // Garante que o ponto e alcancavel DEPOIS da rotacao
  ik_clampWorkspace(x1, y1);

  const float OF = x1;
  const float FC = y1;

  // ---- Junta 1 (servo em A) ----
  const float OC   = sqrtf(OF * OF + FC * FC);
  const float aOCF = asinf(constrain(OF / OC, -1.0f, 1.0f));
  const float aAOC = IK_DEG2RAD * 90.0f + aOCF;

  const float AC   = sqrtf(OA * OA + OC * OC - 2.0f * OA * OC * cosf(aAOC));
  const float aOCA = ik_acosf((OC * OC + AC * AC - OA * OA) / (2.0f * OC * AC));
  const float aOAC = IK_PI - aOCA - aAOC;
  const float aBAC = ik_acosf((AB * AB + AC * AC - BC * BC) / (2.0f * AB * AC));
  const float aBAG = IK_PI - aBAC - aOAC;

  // ---- Junta 2 (servo em E, espelhada) ----
  const float aOCF2 = -aOCF;
  const float aEOC  = IK_DEG2RAD * 90.0f + aOCF2;

  const float EC   = sqrtf(OE * OE + OC * OC - 2.0f * OE * OC * cosf(aEOC));
  const float aOCE = ik_acosf((OC * OC + EC * EC - OE * OE) / (2.0f * OC * EC));
  const float aOEC = IK_PI - aOCE - aEOC;
  const float aDEC = ik_acosf((AB * AB + EC * EC - BC * BC) / (2.0f * AB * EC));
  const float aDEH = IK_PI - aDEC - aOEC;

  // Checagens de alcance ANTES de escrever a saida
  if (AC >= (AB + BC)) return 1;
  if (EC >= (AB + BC)) return 2;

  const float a0 = aBAG * IK_RAD2DEG;
  const float a1 = aDEH * IK_RAD2DEG;
  if (isnan(a0) || isnan(a1)) return 3;

  ax[0] = a0;
  ax[1] = a1;
  return 0;
}

// Cinematica Inversa para a Perna Direita
int RightInverseKinematics(float x, float y, float p, float *ax) {
  return ik_solve(x, y, p, ax);
}

// Cinematica Inversa para a Perna Esquerda (mesma geometria; ver comentario em ik_solve)
int LeftInverseKinematics(float x, float y, float p, float *ax) {
  return ik_solve(x, y, p, ax);
}
