#include <IMU.h>

// Normaliza um ângulo (rad) para [-PI, PI]
static inline float wrapPi(float a) {
    while (a >  PI) a -= 2.0f * PI;
    while (a < -PI) a += 2.0f * PI;
    return a;
}

IMU::IMU(TwoWire *i2c) {
    angleX = 0;
    angleY = 0;
    angleZ = 0;
    
    gyroX = 0; 
    gyroY = 0;
    gyroZ = 0;
    
    gyroX_f = 0; 
    gyroY_f = 0; 
    gyroZ_f = 0;
    
    gyroXoffset = 0; 
    gyroYoffset = 0; 
    gyroZoffset = 0;
    
    lastMpuUpdateTime = 0;
    imuInitialized = false;

    mpu9250.setWire(i2c);
}

void IMU::calibrate() {
  mpu9250.beginAccel();
  mpu9250.beginGyro();
  
  Serial.println("Calibrando Giroscópio (não mova o robô)...");
  float sumX = 0, sumY = 0, sumZ = 0;

  int amo = 2000;

  for(int i = 0; i < amo; i++) {
    mpu9250.gyroUpdate();
    sumX += mpu9250.gyroX();
    sumY += mpu9250.gyroY();
    sumZ += mpu9250.gyroZ();
    delay(1);
  }

  gyroXoffset = sumX / (float) amo;
  gyroYoffset = sumY / (float) amo;
  gyroZoffset = sumZ / (float) amo;

  lastMpuUpdateTime = micros();

  Serial.println("Calibração concluída!");
}

void IMU::updateMPU() {
    mpu9250.accelUpdate();
    mpu9250.gyroUpdate();

    float aX = mpu9250.accelX();
    float aY = mpu9250.accelY();
    float aZ = mpu9250.accelZ();

    gyroX = IMU_GYRO_X_SIGN * (mpu9250.gyroX() - gyroXoffset) * DEG2RAD;
    gyroY = (mpu9250.gyroY() - gyroYoffset) * DEG2RAD;
    gyroZ = (mpu9250.gyroZ() - gyroZoffset) * DEG2RAD;

    // Elimina vibração de alta frequência dos motores
    // Tf=0.05s → corte em ~3.2Hz, muito abaixo da freq. de vibração dos motores
    static float aX_f = 0, aY_f = 0, aZ_f = 0;
    if (!imuInitialized) { aX_f = aX; aY_f = aY; aZ_f = aZ; }  // semente: evita partir de 0
    
    unsigned long now = micros();
    float dt = (now - lastMpuUpdateTime) / 1000000.0f;
    lastMpuUpdateTime = now;
    if (dt > 0.5f || dt <= 0.0f) dt = 0.005f;

    
    //float angleAccX = atan2(aY, sqrt(aX * aX + aZ * aZ));
    //float angleAccY = atan2(-aX, sqrt(aY * aY + aZ * aZ));

    // 5. O Filtro Complementar Clássico (Exatamente a matemática do tockn)
    /*angleX = gyroCoef * (angleX + gyroX * dt) + accCoef * angleAccX;
    angleY = gyroCoef * (angleY + gyroY * dt) + accCoef * angleAccY;
    angleZ += gyroZ * dt; // O eixo Z usa apenas o giroscópio (Yaw)*/

    /*angleX *= DEG2RAD;
    angleY *= DEG2RAD;
    angleZ *= DEG2RAD;*/

    // Constante do filtro: alpha = dt / (Tf + dt)  com Tf = 0.05s
    float Tf_acc = 0.02f;//0.05
    float alpha_acc = dt / (Tf_acc + dt);
    aX_f += alpha_acc * (aX - aX_f);
    aY_f += alpha_acc * (aY - aY_f);
    aZ_f += alpha_acc * (aZ - aZ_f);

    float Tf_gyro = 0.01f;
    float alpha_gyro = dt / (Tf_gyro + dt);
    gyroX_f += alpha_gyro * (gyroX - gyroX_f);
    gyroY_f += alpha_gyro * (gyroY - gyroY_f);
    gyroZ_f += alpha_gyro * (gyroZ - gyroZ_f);

    // Usa acelerômetro filtrado para calcular ângulo
    float accAngleX = atan2(aY_f, aZ_f);
    float accAngleY = atan2(-aX_f, sqrt(aY_f * aY_f + aZ_f * aZ_f));

    float alpha = tau/(tau+dt);

    // angleX = gyroCoef * (angleX + gyroX_f * dt) + accCoef * accAngleX;
    // angleY = gyroCoef * (angleY + gyroY_f * dt) + accCoef * accAngleY;
    // Roll (X): atan2(aY, aZ) vai de -PI a PI e SALTA em ±180°. O filtro antigo
    // (alpha*pred + (1-alpha)*acc) tratava esse salto como uma mudança real de ~360°
    // e arrastava o ângulo lentamente passando por 0. Aqui o erro de correção é
    // normalizado para [-PI, PI], então o filtro sempre corrige pelo caminho curto.
    if (!imuInitialized) {
        angleX = accAngleX;              // parte do ângulo real, não de 0
        imuInitialized = true;
    } else {
        float predX = wrapPi(angleX + gyroX_f * dt);
        angleX = wrapPi(predX + (1.0f - alpha) * wrapPi(accAngleX - predX));
    }
    angleY = alpha * (angleY + gyroY_f * dt) + (1.0f-alpha) * accAngleY;

    angleZ += gyroZ_f * dt;
}

float IMU::getAngleX() {
  return angleX;
}

float IMU::getAngleY() {
  return angleY;
}

float IMU::getAngleZ() {
  return angleZ;
}

float IMU::getGyroX() {
  return gyroX;
}

float IMU::getGyroY() {
  return gyroY;
}

float IMU::getGyroZ() {
  return gyroZ;
}

float IMU::getGyroXFiltered() { 
  return gyroX_f;
}

float IMU::getGyroYFiltered() { 
  return gyroY_f; 
}

float IMU::getGyroZFiltered() { 
  return gyroZ_f; 
}