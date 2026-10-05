#ifndef IMU_H
#define IMU_H

#include <MPU9250_asukiaaa.h>
#include <Arduino.h>

#define DEG2RAD (PI/180)
#define RAD2DEG (180/PI)

// Sinal do giroscópio X em relação ao ângulo do acelerômetro (atan2(aY, aZ)).
// Deve ser +1.0f se, ao inclinar o robô no sentido em que angleX AUMENTA, gyroX também
// for positivo. Se o teste mostrar o contrário, use -1.0f. Afeta só o eixo X (roll).
#define IMU_GYRO_X_SIGN (-1.0f)

class IMU{
    private:
        MPU9250_asukiaaa mpu9250;

        float angleX, angleY, angleZ;
        float gyroX, gyroY, gyroZ;
        float gyroX_f, gyroY_f, gyroZ_f;
        float gyroXoffset, gyroYoffset, gyroZoffset;

        //float accCoef  = 0.002f; //0.002f;
        //float gyroCoef = 0.998f;// 0.998f;

        float tau = 0.998f;

        unsigned long lastMpuUpdateTime;

        bool imuInitialized;  // semeia filtros/ângulo X com a leitura do acelerômetro na 1a amostra

    public:
        IMU(TwoWire *i2c);

        void updateMPU();

        float getAngleX();
        float getAngleY();
        float getAngleZ();

        float getGyroX();
        float getGyroY();
        float getGyroZ();

        float getGyroXFiltered();
        float getGyroYFiltered();
        float getGyroZFiltered();

        void calibrate();
};

#endif // IMU