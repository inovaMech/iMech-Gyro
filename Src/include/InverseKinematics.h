#ifndef INVERSEKINEMATICS_H
#define INVERSEKINEMATICS_H

#define BODY_THIGH_LENGTH_M 0.035657f  // Comprimento da coxa (m)
#define BODY_SHANK_LENGTH_M 0.10737f   // Comprimento da canela (m)
#define BODY_HIP_OFFSET_M   0.017f     // Distancia O-A (= O-E) (m)

#define IK_X_LIMIT_M 0.05f
#define IK_Y_MIN_M   0.095f
#define IK_Y_MAX_M   0.14f

int RightInverseKinematics(float x, float y, float p, float *ax);
int LeftInverseKinematics(float x, float y, float p, float *ax);

#endif