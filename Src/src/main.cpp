//Robot controlled header file
#include <SimpleFOC.h>
#include <Arduino.h>
#include <atomic>
#include <IMU.h>
#include <RobotServo.h>
#include <RobotHead.h>
#include <Display.h>

//WiFi transmission header file
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <WebServer.h>
#include <WiFi.h>
#include <FS.h>
#include "basic_web.h"
#include "robot.h"
#include "wifi_robot.h"
#include "esp_adc_cal.h"
#include "ble.h"
#include "EEPROM.h"
#include "eeprom_util.h"
#include "feedback_util.h"
#include "web_socket_client_util.h"
 
//#include "cpu0_task.h"

/************Instance definition*************/

void lqr_balance_loop();
void robot_sitdown();
void head_loop();
void leg_loop();
void jump_loop();
void yaw_loop();
void web_loop();
void yaw_angle_addup();
void basicWebCallback(void);
void webSocketEventCallback(uint8_t num, WStype_t type, uint8_t* payload, size_t length);
void adc_calibration_init();
void bat_check();
void bat_led_blink();
bool one_second_tick(void);
bool ten_millisec_tick(void);
bool ten_microsec_tick(void);
uint16_t angleToPulse(int ang);
void displayControlTask(void * pvParameters);
void roll_update();

//Electromotor instance
BLDCMotor motor1 = BLDCMotor(7);
BLDCMotor motor2 = BLDCMotor(7);
BLDCDriver3PWM driver1 = BLDCDriver3PWM(32, 33, 25, 22);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(26, 27, 14, 12);

//Encoder instance
TwoWire I2Cone = TwoWire(0);
TwoWire I2Ctwo = TwoWire(1);
MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor2 = MagneticSensorI2C(AS5600_I2C);

//PID instance
// PIDController pid_angle{ .P = 1, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
// PIDController pid_gyro{ .P = 0.06, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
// PIDController pid_distance{ .P = 0.5, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
// PIDController pid_speed{ .P = 0.7, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
// PIDController pid_yaw_angle{ .P = 1.0, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
// PIDController pid_yaw_gyro{ .P = 0.04, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
// PIDController pid_lqr_u{ .P = 1, .I = 15, .D = 0, .ramp = 100000, .limit = 8 };
// PIDController pid_zeropoint{ .P = 0.002, .I = 0, .D = 0, .ramp = 100000, .limit = 4 };
// PIDController pid_roll_angle{ .P = 3, .I = 0, .D = 0, .ramp = 100000, .limit = 450 };

// ATUAL
PIDController pid_angle{ .P = 30, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
PIDController pid_gyro{ .P = 4, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
PIDController pid_distance{ .P = 0.6, .I = 0, .D = 0, .ramp = 100000, .limit = 4 };
PIDController pid_speed{ .P = 0.08, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
PIDController pid_yaw_angle{ .P = 1, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
PIDController pid_yaw_gyro{ .P = 0.04, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };
PIDController pid_lqr_u{ .P = 1, .I = 15, .D = 0, .ramp = 100000, .limit = 8 };
PIDController pid_zeropoint{ .P = 0.00003508771, .I = 0, .D = 0, .ramp = 100000, .limit = 4 };//0.00003508771f
PIDController pid_roll_angle{ .P = 0.1, .I = 0, .D = 0, .ramp = 100000, .limit = 45 };
PIDController pid_roll_gyro{ .P = 0.01, .I = 0, .D = 0, .ramp = 100000, .limit = 8 };

//Low pass filter instance
LowPassFilter lpf_joyy{ .Tf = 0.2 };
LowPassFilter lpf_zeropoint{ .Tf = 0.1 };
LowPassFilter lpf_roll{ .Tf = 0.01 };
LowPassFilter lpf_roll_rate{ .Tf = 0.01 };

// Commander instance
Commander command = Commander(Serial);

void StabRollGyro(char* cmd) {
  command.pid(&pid_roll_gyro, cmd);
}

void StabAngle(char* cmd) {
  command.pid(&pid_angle, cmd);
}
void StabGyro(char* cmd) {
  command.pid(&pid_gyro, cmd);
}
void StabDistance(char* cmd) {
  command.pid(&pid_distance, cmd);
}
void StabSpeed(char* cmd) {
  command.pid(&pid_speed, cmd);
}
void StabYawAngle(char* cmd) {
  command.pid(&pid_yaw_angle, cmd);
}
void StabYawGyro(char* cmd) {
  command.pid(&pid_yaw_gyro, cmd);
}
void lpfJoyy(char* cmd) {
  command.lpf(&lpf_joyy, cmd);
}
void StabLqrU(char* cmd) {
  command.pid(&pid_lqr_u, cmd);
}
void StabZeropoint(char* cmd) {
  command.pid(&pid_zeropoint, cmd);
}
void lpfZeropoint(char* cmd) {
  command.lpf(&lpf_zeropoint, cmd);
}
void StabRollAngle(char* cmd) {
  command.pid(&pid_roll_angle, cmd);
}
void lpfRoll(char* cmd) {
  command.lpf(&lpf_roll, cmd);
}
void lpfRollRate(char* cmd) {
  command.lpf(&lpf_roll_rate, cmd);
}


bool sitdown_falg = false;

// Sinaliza para a displayControlTask que o robô está calibrando o IMU agora
// mesmo, para que ela pare de sobrescrever FACE_CALIBRATING com o status
// normal/erro/bateria enquanto isso durar (ver setup() e displayControlTask()).
// std::atomic<bool> em vez de volatile bool: essa flag é escrita no core 1
// (dentro de setup()) e lida no core 0 (displayControlTask); volatile evita
// que o compilador otimize a leitura, mas não garante visibilidade entre
// núcleos pelo padrão C++. std::atomic garante isso corretamente.
std::atomic<bool> imuCalibrating(false);

//void Stabtest_zeropoint(char* cmd) { command.pid(&test_zeropoint, cmd); }

//WebServer instance
WebServer webserver;                                // server
WebSocketsServer websocket = WebSocketsServer(81);  // Define a webSocket server to process messages sent by clients
int joystick_value[2];

// MPU6500 instance
IMU imu(&I2Ctwo);

// PCA9685 instance
RobotServo controlServos;
RobotHead head;

DisplayRobot display(21, 4);
TaskHandle_t DisplayTaskHandle = NULL;

/************parameter definition*************/
#define pi 3.1415927

//LQR Self-balancing controller parameters
float LQR_angle = 0;
float LQR_gyro = 0;
float LQR_speed = 0;
float LQR_distance = 0;
float angle_control = 0;
float gyro_control = 0;
float speed_control = 0;
float distance_control = 0;
float LQR_u = 0;
float angle_zeropoint = 1.9522 * DEG2RAD;//1.6522 * DEG2RAD;// 0.9522 * DEG2RAD;//-1.48; 1.62
float distance_zeropoint = -256.0;  //Wheel position shift zero offset \
 (-256 is an impossible displacement value, use it as a sign that it is not refreshed)

//YAW axis control data
float YAW_gyro = 0;
float YAW_angle = 0;
float YAW_angle_last = 0;
float YAW_angle_total = 0;
float YAW_angle_zero_point = -10;
float YAW_output = 0;

//Logical processing flag bit
float robot_speed = 0;          //Record the current wheel speed
float robot_speed_last = 0;     //Record the wheel speed at the previous time
int wrobot_move_stop_flag = 0;  //Record the sign that the rocker stops
int jump_flag = 0;              //Jump period identification
float leg_position_add = 0;     //roll axis balance control quantity

float roll_angle_deg, roll_rate_deg; 

//--- Speed governor / freio ativo (ver lqr_balance_loop) -------------------
// joyy_ramped: versão "suavizada" de wrobot.joyy usada como alvo de velocidade.
// Em vez de saltar de 0 para 100 no instante em que o botão é pressionado,
// ela sobe/desce no máximo JOYY_RAMP_STEP unidades por ciclo do loop principal.
float joyy_ramped = 0;
const float JOYY_RAMP_STEP = 2.5f;      // quanto o alvo pode variar por ciclo (~10ms). Menor = arrancada mais suave.
const float SPEED_BRAKE_LIMIT = 12.0f;  // limite seguro de |LQR_speed| antes de começar a "soltar o acelerador"
const float SPEED_BRAKE_DECAY = 0.90f;  // fator de redução do alvo por ciclo quando acima do limite

//--- Yaw governor / freio ativo do giro (ver yaw_loop) ---------------------
// Mesma lógica do avanço, só que para o giro (wrobot.joyx). YAW_gyro está
// em rad/s (vem de imu.getGyroZFiltered()) — meça o valor típico de
// YAW_gyro girando em velocidade normal e segura para calibrar YAW_BRAKE_LIMIT;
// o valor abaixo é só um ponto de partida.
float joyx_ramped = 0;
const float JOYX_RAMP_STEP = 2.5f;      // quanto o alvo de giro pode variar por ciclo
const float YAW_BRAKE_LIMIT = 3.0f;     // limite seguro de |YAW_gyro| (rad/s) -- CALIBRAR
const float YAW_BRAKE_DECAY = 0.90f;    // fator de redução do alvo por ciclo quando acima do limite

//Voltage detection

static const adc1_channel_t channel = ADC1_CHANNEL_7;
// static const adc_bits_width_t width = ADC_WIDTH_BIT_12;
static const adc_atten_t atten = ADC_ATTEN_DB_11;
static const adc_unit_t unit = ADC_UNIT_1;

//Power display LED Pin
//#define LED_BAT 13

#define ECHO_PIN 34
#define TRIGGER_PIN 13

// Período alvo entre quadros da animação do display (ms). 33ms ~= 30 FPS,
// uma meta conservadora para um barramento I2C bit-bang. Depois de rodar,
// dá pra chamar display.getLastPushDurationMs() para ver quanto do
// orçamento o envio I2C está realmente consumindo e, se sobrar folga,
// baixar esse valor (ex: 20ms ~= 50 FPS) para uma animação ainda mais fluida.
// IMPORTANTE: se o envio real demorar mais que este valor, o loop abaixo
// simplesmente roda no ritmo que der (mais lento que o alvo) em vez de
// travar o watchdog — mas a animação vai ficar tão fluida quanto o
// barramento permitir. Meça antes de baixar este número.
#define DISPLAY_FRAME_INTERVAL_MS 33

// Mude para 1 para logar, uma vez por segundo, quanto tempo o envio ao OLED
// está levando (display.getLastPushDurationMs()) — útil para calibrar o
// DISPLAY_FRAME_INTERVAL_MS acima com base no hardware real, em vez de chute.
#define DISPLAY_DEBUG_TIMING 0

void user_function(char* cmd) {
  if (*cmd == '{') {
    rp.json_test(cmd);
  }
}

float distance_cm;
long duration;

void setup() {
  Serial.begin(2000000);
  //Serial2.begin(1000000);
  rp.get_pcb_version();
  rp.config_json_init();
  ble_init();
  wifi_init();
  if (get_wifi_state() != WIFI_STATE.CLOSE) {
    webserver.begin();
    webserver.on("/", HTTP_GET, basicWebCallback);
    websocket.begin();
    websocket.onEvent(webSocketEventCallback);
  }

  web_sockets_client_init();

  distance_cm = 999.0f;

  //Voltage detection
  adc_calibration_init();
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(channel, atten);
  esp_adc_cal_characterize(unit, atten, ADC_WIDTH_BIT_12, 0, &adc_chars);

  //Voltage detection LED
  //pinMode(LED_BAT, OUTPUT);

  // Encoder setup
  I2Cone.begin(19, 18, 400000UL);
  I2Ctwo.begin(23, 5, 400000UL);
  sensor1.init(&I2Cone);
  sensor2.init(&I2Ctwo);

  // sensor ultrassonico
  pinMode(TRIGGER_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Setup pca9685
  controlServos.begin(I2Cone);

  

  bat_check();

  // setup display
  display.setup();
  imuCalibrating = true; // a task já começa a rodar antes do imu.calibrate() abaixo terminar
  display.setStatus(rp.battery_voltage, FACE_CALIBRATING);

  xTaskCreatePinnedToCore(
                          displayControlTask,   /* Função da tarefa */
                          "DisplayTask",        /* Nome da tarefa (para debug) */
                          4096,             /* Tamanho da stack em bytes (4KB é seguro) */
                          NULL,             /* Parâmetros passados para a tarefa */
                          1,                /* Prioridade (1 é prioridade normal) */
                          &DisplayTaskHandle,   /* Handle da tarefa */
                          0);               /* Core onde vai rodar (0) */

  // ==========================================
  // MPU9250 setup & Calibração Manual
  // ==========================================
  //mpu9250.setWire(&I2Ctwo);
  //mpu9250.calibrate();
  imu.calibrate();
  
  // ==========================================

  leg_loop();
  head_loop();

  //Connect the motor object to the encoder object
  motor1.linkSensor(&sensor1);
  motor2.linkSensor(&sensor2);

  //Speed loop PID parameter
  motor1.PID_velocity.P = 0.05;
  motor1.PID_velocity.I = 1;
  motor1.PID_velocity.D = 0;

  motor2.PID_velocity.P = 0.05;
  motor2.PID_velocity.I = 1;
  motor2.PID_velocity.D = 0;

  // Motor driver setup
  motor1.voltage_sensor_align = 7.5;
  motor2.voltage_sensor_align = 7.5;
  driver1.voltage_power_supply = 8;
  driver2.voltage_power_supply = 8;
  driver1.init();
  driver2.init();

  //Connect the motor object to the drive object
  motor1.linkDriver(&driver1);
  motor2.linkDriver(&driver2);

  motor1.torque_controller = TorqueControlType::voltage;
  motor2.torque_controller = TorqueControlType::voltage;
  motor1.controller = MotionControlType::torque;
  motor2.controller = MotionControlType::torque;

  // Motor-related Settings
  motor1.useMonitoring(Serial);
  motor2.useMonitoring(Serial);
  //init
  motor1.init();
  motor1.initFOC();
  motor2.init();
  motor2.initFOC();

  rp.m1_direction = motor1.sensor_direction == CW?  -1.0 : 1.0;//-0.5 : 0.5;
  rp.m2_direction = motor2.sensor_direction == CCW? -1.0 : 1.0;//-0.5 : 0.5;

  Serial.println("Motor1 direction:" + String(rp.m1_direction));
  Serial.println("Motor2 direction:" + String(rp.m2_direction));  
  
  // Map motor to commander
  command.add('A', StabAngle, (char*) "pid angle");
  command.add('B', StabGyro, (char*) "pid gyro");
  command.add('C', StabDistance, (char*) "pid distance");
  command.add('D', StabSpeed, (char*) "pid speed");
  command.add('E', StabYawAngle, (char*) "pid yaw angle");
  command.add('F', StabYawGyro, (char*) "pid yaw gyro");
  command.add('G', lpfJoyy, (char*) "lpf joyy");
  command.add('H', StabLqrU, (char*) "pid lqr u");
  command.add('I', StabZeropoint, (char*) "pid zeropoint");
  command.add('J', lpfZeropoint, (char*) "lpf zeropoint");
  command.add('K', StabRollAngle, (char*) "pid roll angle");
  command.add('L', lpfRoll, (char*) "lpf roll");
  command.add('U', user_function, (char*) "user function");
  command.add('M', StabRollGyro, (char*) "roll gyro gain");
  command.add('N', lpfRollRate, (char*) "lpf roll rate");
  
  imuCalibrating = false; // libera a displayControlTask para voltar ao status normal/erro/bateria
  //leg_loop(); 
  //xTaskCreatePinnedToCore(
    //legControlTask,   /* Função da tarefa */
    //"LegTask",        /* Nome da tarefa (para debug) */
    //4096,             /* Tamanho da stack em bytes (4KB é seguro) */
    //NULL,             /* Parâmetros passados para a tarefa */
    //1,                /* Prioridade (1 é prioridade normal) */
    //&LegTaskHandle,   /* Handle da tarefa */
    //0);               /* Core onde vai rodar (0) */

  //command.add('M', Stabtest_zeropoint, "test_zeropoint");
  delay(500);
}

void loop() {

  
  
  web_loop();  //Web data update

  imu.updateMPU();    //IMU data update

  roll_update();

  if (one_second_tick()) {
    bat_check();  // Voltage detection

    wifi_loop();
    static int ttss;
    //Serial.println(ttss++);
    //Serial.println(distance_cm);
    //sendToHead(rp.uncontrollable);
    //Serial.print("Angle y: ");
    //Serial.println(imu.getAngleY() * RAD2DEG);
  }
  if (ten_millisec_tick()) {
    ble_loop();
    bat_led_blink();  //Voltage indication LED light
    rp.test_log_output();
    //Serial.print("Angle y: ");
    //Serial.println(imu.getAngleY() * RAD2DEG);

    leg_loop();

    static int leg_prescaler = 0;
    leg_prescaler++;
    if(leg_prescaler >= 4) {
      
      head_loop();
      leg_prescaler = 0;
    }
  }

  if(wrobot.go == 0){
    robot_sitdown();
  }else{
    sitdown_falg = false;

    lqr_balance_loop();  //lqr self-balancing control
    yaw_loop();          //yaw axis steering control

    //The self-balancing calculated output torque is assigned to the motor
    motor1.target = -(LQR_u + YAW_output) * rp.m1_direction;
    motor2.target = -(LQR_u - YAW_output) * rp.m2_direction;
    //motor1.target = (LQR_u + YAW_output) * rp.m1_direction;
    //motor2.target = (LQR_u - YAW_output) * rp.m2_direction;
  
    

    //Shut down output after falling out of control
    
    if (abs(LQR_angle) > rp.uncontrollable_angle * DEG2RAD) {
      rp.uncontrollable = 1;
    }
    if (rp.uncontrollable != 0)  //Delay recovery after lifting
    {
      if (abs(LQR_angle) < rp.recovery_angle * DEG2RAD) {
        rp.uncontrollable++;
      }
      if (rp.uncontrollable > 200)  //The delay time of 200 program cycles
      {
      rp.uncontrollable = 0;
      }
    }

    
    // if(wrobot.go == 0){
    //   //robot_sitdown();
    // }else{
    //   sitdown_falg = false;
    // }

    //Turn off output (remote control stop or Angle is too large out of control)
    if (rp.uncontrollable != 0) {
      sitdown_falg = true;
      motor1.target = 0;
      motor2.target = 0;
      leg_position_add = 0;
      wrobot.joyx = 0;
      wrobot.joyy = 0;
      wrobot.roll = 0;
      wrobot.height = 0;
    }

    //Record the last remote control data
    wrobot.dir_last = wrobot.dir;
    wrobot.joyx_last = wrobot.joyx;
    wrobot.joyy_last = wrobot.joyy;

    //The FOC phase voltage is computed iteratively
    motor1.loopFOC();
    motor2.loopFOC();

    //Set the wheel motor output
    motor1.move();
    motor2.move();
  }
  command.run();
}

//lqr self-balancing control
void lqr_balance_loop() {
  /*
  * LQR balance formula, in order to facilitate the adjustment of parameters in actual use, 
  * the formula is decomposed into 4 P controls, 
  * using the PIDController method in commander real-time debugging
  */
  //QR_u = LQR_k1*(LQR_angle - angle_zeropoint) + LQR_k2*LQR_gyro + LQR_k3*(LQR_distance - distance_zeropoint) + LQR_k4*LQR_speed;

  //The negative value is given because, according to the current motor wiring, the positive torque will turn backwards
  LQR_distance = -(motor1.shaft_angle * rp.m1_direction + motor2.shaft_angle * rp.m2_direction);
  LQR_speed    = -(motor1.shaft_velocity * rp.m1_direction + motor2.shaft_velocity * rp.m2_direction);

  // PATCH A: inicializa distance_zeropoint no primeiro ciclo real
  /*static bool distance_initialized = false;
  if (!distance_initialized) {
      distance_zeropoint = LQR_distance;
      distance_initialized = true;
      return; // pula só o primeiríssimo ciclo da vida do robô
  }*/

  LQR_angle = imu.getAngleY();
  LQR_gyro = imu.getGyroYFiltered();
  angle_control = pid_angle(LQR_angle - angle_zeropoint);
  gyro_control = pid_gyro(LQR_gyro);

  //Motion detail optimization processing
  if (wrobot.joyy != 0)  //Handling when there are forward and backward direction motion instructions
  {
    distance_zeropoint = LQR_distance;  //Displacement zero reset
    pid_lqr_u.error_prev = 0;           //The output integral is cleared to zero
  }

  if ((wrobot.joyx_last != 0 && wrobot.joyx == 0) || (wrobot.joyy_last != 0 && wrobot.joyy == 0))  //Stop in place processing when motion instruction returns to zero
  {
    wrobot_move_stop_flag = 1;
  }
  if ((wrobot_move_stop_flag == 1) && (abs(LQR_speed) < 0.5)) {
    distance_zeropoint = LQR_distance;  //Displacement zero reset
    wrobot_move_stop_flag = 0;
  }

  if (abs(LQR_speed) > 10)  //Stop in place treatment when being pushed rapidly
  {
    distance_zeropoint = LQR_distance;  //Displacement zero reset
  }

  //Calculate displacement control output
  distance_control = pid_distance(LQR_distance - distance_zeropoint);

  if (distance_cm > 0 && distance_cm <= 20) {
      // Se o joystick estiver a mandar o robô ir para a FRENTE (> 0)
      if (wrobot.joyy > 0) {
          wrobot.joyy = 0; // Trava instantaneamente
          distance_zeropoint = LQR_distance; // Corta o "elástico" para não dar tranco
      }
  }

  //--- Rampa de aceleração + freio ativo -----------------------------------
  // Hoje wrobot.joyy salta direto para 100 assim que o botão é pressionado
  // (e fica lá enquanto ele estiver segurado). Esse "degrau" de comando é o
  // que provoca a aceleração descontrolada: o único mecanismo de segurança
  // existente é o corte por ângulo (rp.uncontrollable_angle), que só age
  // DEPOIS que o robô já perdeu o equilíbrio.
  //
  // joyy_ramped segue wrobot.joyy suavemente (no máx. JOYY_RAMP_STEP por
  // ciclo) e é isso que vira o alvo de velocidade abaixo — não wrobot.joyy
  // diretamente. Além disso, se a velocidade real das rodas (LQR_speed)
  // ultrapassar SPEED_BRAKE_LIMIT, vamos reduzindo joyy_ramped a cada ciclo
  // (SPEED_BRAKE_DECAY), como se estivéssemos soltando o acelerador
  // sozinhos — um freio de verdade, antes de chegar perto do limite de
  // ângulo que derruba o robô.
  if (joyy_ramped < wrobot.joyy) {
    joyy_ramped = min((float)wrobot.joyy, joyy_ramped + JOYY_RAMP_STEP);
  } else if (joyy_ramped > wrobot.joyy) {
    joyy_ramped = max((float)wrobot.joyy, joyy_ramped - JOYY_RAMP_STEP);
  }
  if (abs(LQR_speed) > SPEED_BRAKE_LIMIT) {
    joyy_ramped *= SPEED_BRAKE_DECAY;
  }

  speed_control = pid_speed(LQR_speed - 0.2 * lpf_joyy(joyy_ramped));

  //Wheel lift detection
  robot_speed_last = robot_speed;  //Record two consecutive wheel speeds
  robot_speed = LQR_speed;
  if (abs(robot_speed - robot_speed_last) > 10 || abs(robot_speed) > 50 || (jump_flag != 0)) /*If the angular speed and angular acceleration of the 
                                                    wheel are too large or in the recovery period after jumping, 
                                                    it is considered that the wheel is off the 
                                                    ground and needs special treatment.
                                                  */
  {
    distance_zeropoint = LQR_distance;     //Displacement zero point reset
    LQR_u = angle_control + gyro_control;  //When the wheel part is off the ground, \
                                          the quantity of the opposite wheel part is not output.\
                                          Conversely, under normal conditions, the balanced torque is fully output
    pid_lqr_u.error_prev = 0;              //The output integral is reset to zero
  } else {
    LQR_u = angle_control + gyro_control + distance_control + speed_control;
  }

  //Trigger conditions: No signal input from the remote control, \
    normal intervention of the wheel position movement control, \
    and not in the recovery period after jumping
  if (abs(LQR_u) < 7 && wrobot.joyy == 0 && abs(distance_control) < 4 && (jump_flag == 0)) {

    LQR_u = pid_lqr_u(LQR_u);  //Compensate for the nonlinearity of small torque
    angle_zeropoint -= pid_zeropoint(lpf_zeropoint(distance_control));  //Center of gravity adaptive
  } else {
    pid_lqr_u.error_prev = 0;  //The output integral is reset to zero
  }

  //The balance control parameters are adaptive
  /*if(pid_speed.P > 0) {
    if (wrobot.height < 50) {
      pid_speed.P = 0.7;
    } else if (wrobot.height < 64) {
      pid_speed.P = 0.6;
    } else {
      pid_speed.P = 0.5;
    }
  }*/
  
}
void robot_sitdown()
{
  // if(rp.uncontrollable != 0)
  // { 
  //   return;
  // }
  
  // float _angle = LQR_angle - angle_zeropoint;
  // //当前没有坐下，调整角度
  // if(  _angle > (-1) && sitdown_falg == false )
  // {
  //   wrobot.joyy = -100;
  // }
  // //此时身体已经为后仰，可以关闭动力，然后自然坐下
  // else{
  //   sitdown_falg = true;
  //   motor1.target = 0;
  //   motor2.target = 0;
  //   leg_position_add = 0;
  //   wrobot.joyx = 0;
  //   wrobot.joyy = 0;
  //   wrobot.roll = 0;
  //   wrobot.height = 5;
  // }
}

void head_loop() {
  controlServos.setHeadPosition(90 + wrobot.head);
}

void roll_update() {
  roll_angle_deg = imu.getAngleX() * RAD2DEG + rp.offset_roll;
  roll_rate_deg = imu.getGyroXFiltered() * RAD2DEG; // taxa de variação do roll
}

//Leg movement control
void leg_loop() {
  // Serial.print(roll_angle_deg);
  // Serial.print(",");
  // Serial.println(roll_rate_deg);

  leg_position_add = pid_roll_angle(lpf_roll(roll_angle_deg)) + pid_roll_gyro(lpf_roll_rate(roll_rate_deg));

  // 2. Altura
  float max_height = 15.0f;
  float max_angle = 90.0f;
  float flex_per_height = max_angle / max_height; 

  float flex_angle = (max_height - wrobot.height) * flex_per_height;
  flex_angle = constrain(flex_angle, 0.0f, max_angle);

  float max_add = max(0.0f, min(flex_angle, max_angle - flex_angle));
  leg_position_add = constrain(leg_position_add, -max_add, max_add);

  float left_leg_flex  = flex_angle - leg_position_add;
  float right_leg_flex = flex_angle + leg_position_add;

  
  // 3. Alvo final (Flexão + Equilíbrio Lateral)
  // float left_leg_flex  = flex_angle - leg_position_add;
  // float right_leg_flex = flex_angle + leg_position_add;

  // // Limite de curso (evita partir a peça)
  // left_leg_flex  = constrain(left_leg_flex, 0, 90);
  // right_leg_flex = constrain(right_leg_flex, 0, 90);

  int dir_s0 = 1;  // Para dobrar, vai em direção aos 90
  int dir_s1 = -1; // Para dobrar, desce do 180 em direção aos 90
  int dir_s2 = 1; // Espelho do S0
  int dir_s3 = -1;  // Espelho do S1

  controlServos.setLegPosition(0, (0   + (left_leg_flex  * dir_s0)));
  controlServos.setLegPosition(1, (180 + (left_leg_flex  * dir_s1)));  
  
  controlServos.setLegPosition(2, (0 + (right_leg_flex * dir_s2)));
  controlServos.setLegPosition(3, (180   + (right_leg_flex * dir_s3)));
}

//Jump control
void jump_loop() {
  /*if ((wrobot.dir_last == STOP) && (wrobot.dir == JUMP) && (jump_flag == 0)) {
    ACC[0] = 0;
    ACC[1] = 0;
    Speed[0] = 0;
    Speed[1] = 0;
    Position[0] = 2048 + 12 + 8.4 * (80 - 32);
    Position[1] = 2048 - 12 - 8.4 * (80 - 32);
    sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);

    jump_flag = 1;
  }
  if (jump_flag > 0) {
    jump_flag++;
    if ((jump_flag > 30) && (jump_flag < 35)) {
      ACC[0] = 0;
      ACC[1] = 0;
      Speed[0] = 0;
      Speed[1] = 0;
      Position[0] = 2048 + 12 + 8.4 * (40 - 32);
      Position[1] = 2048 - 12 - 8.4 * (40 - 32);
      sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);

      jump_flag = 40;
    }
    if (jump_flag > 200) {
      jump_flag = 0;  //Ready to jump again
    }
  }*/
}

//yaw axis steering control
void yaw_loop() {
  //YAW_output = 0.03*(YAW_Kp*YAW_angle_total + YAW_Kd*YAW_gyro);
  yaw_angle_addup();

  //--- Rampa de giro + freio ativo ------------------------------------------
  // Mesmo problema do avanço: wrobot.joyx pula direto pro valor máximo assim
  // que o botão/joystick é acionado, e esse valor bruto é acumulado todo
  // ciclo em YAW_angle_total (sem nenhum limite de taxa). Isso pede uma
  // guinada agressiva instantaneamente, o que desestabiliza o equilíbrio
  // (a guinada empurra torque diferente em cada roda) exatamente como
  // acontecia ao segurar o forward.
  //
  // joyx_ramped segue wrobot.joyx suavemente e é isso que alimenta o
  // acumulador de yaw abaixo. Se a velocidade de giro real (YAW_gyro)
  // ultrapassar YAW_BRAKE_LIMIT, reduzimos joyx_ramped a cada ciclo — um
  // freio ativo antes do robô perder o equilíbrio, igual ao do avanço.
  if (joyx_ramped < wrobot.joyx) {
    joyx_ramped = min((float)wrobot.joyx, joyx_ramped + JOYX_RAMP_STEP);
  } else if (joyx_ramped > wrobot.joyx) {
    joyx_ramped = max((float)wrobot.joyx, joyx_ramped - JOYX_RAMP_STEP);
  }
  if (abs(YAW_gyro) > YAW_BRAKE_LIMIT) {
    joyx_ramped *= YAW_BRAKE_DECAY;
  }

  YAW_angle_total += -(joyx_ramped * 0.0025) * DEG2RAD;
  float yaw_angle_control = pid_yaw_angle(YAW_angle_total);
  float yaw_gyro_control = pid_yaw_gyro(YAW_gyro);
  YAW_output = (yaw_angle_control + yaw_gyro_control);

}

//Web Data Update
void web_loop() {
  webserver.handleClient();
  websocket.loop();
  web_sockets_client_loop();  // The websocket client continuously makes requests.
  rp.spinOnce();              //Update the control information returned by the web end
}

// void sendToHead(int status) {
//   outgoing_to_face.battery_voltage = rp.battery_voltage;
//   outgoing_to_face.robot_angle = LQR_angle * RAD2DEG;
//   outgoing_to_face.status = status;

//   esp_now_send(faceAddress, (uint8_t *) &outgoing_to_face, sizeof(outgoing_to_face));
// }

//The yaw axis Angle accumulation function
void yaw_angle_addup() {
  YAW_angle = imu.getAngleZ();
  YAW_gyro = imu.getGyroZFiltered();

  if (YAW_angle_zero_point == (-10)) {
    YAW_angle_zero_point = YAW_angle;
  }

  float yaw_angle_1, yaw_angle_2, yaw_addup_angle;
  if (YAW_angle > YAW_angle_last) {
    yaw_angle_1 = YAW_angle - YAW_angle_last;
    yaw_angle_2 = YAW_angle - YAW_angle_last - 2 * PI;
  } else {
    yaw_angle_1 = YAW_angle - YAW_angle_last;
    yaw_angle_2 = YAW_angle - YAW_angle_last + 2 * PI;
  }

  if (abs(yaw_angle_1) > abs(yaw_angle_2)) {
    yaw_addup_angle = yaw_angle_2;
  } else {
    yaw_addup_angle = yaw_angle_1;
  }

  YAW_angle_total = YAW_angle_total + yaw_addup_angle;
  YAW_angle_last = YAW_angle;
}

void basicWebCallback(void) {
  webserver.send(300, "text/html", basic_web);
}

void webSocketEventCallback(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  if (type == WStype_TEXT) {
    String payload_str = String((char*)payload);
    StaticJsonDocument<300> doc;
    DeserializationError error = deserializeJson(doc, payload_str);

    String mode_str = doc["mode"];
    if (mode_str == "basic") {
      rp.parseBasic(doc);
    }
  }
}
//Voltage detection initialization
void adc_calibration_init() {
  if (esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_TP) == ESP_OK) {
    printf("eFuse Two Point: Supported\n");
  } else {
    printf("eFuse Two Point: NOT supported\n");
  }
  //Check Vref is burned into eFuse
  if (esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_VREF) == ESP_OK) {
    printf("eFuse Vref: Supported\n");
  } else {
    printf("eFuse Vref: NOT supported\n");
  }
}

//Voltage detection
void bat_check() {
  static uint16_t bat_check_num = 2;
  if (bat_check_num > 2) {
    //Voltage reading
    uint32_t sum = 0;
    sum = analogRead(BAT_PIN);
    uint32_t voltage = esp_adc_cal_raw_to_voltage(sum, &adc_chars);
    rp.battery_voltage = (voltage * 4) / 1000.0;

    //Serial.println(rp.battery_voltage);
    //Battery display
    bat_check_num = 0;
  } else
  {
    bat_check_num++;
  }
}
 void bat_led_blink() {
//   // Blink pattern:
//   // - voltage <= 7.2V : LED off (insufficient)
//   // - voltage > 8.0V  : 5 blinks (full)
//   // - 7.2V < voltage <= 8.0V : linear map to 1..4 blinks
//   // Sequence: short on/off blinks (200ms on, 200ms off) repeated N times, then pause between sequences.
//   static uint8_t target_blinks = 0;       // how many blinks to emit in the next sequence
//   static uint8_t blink_index = 0;         // current blink number in the running sequence
//   static bool in_sequence = false;        // are we currently emitting a sequence
//   static bool led_on = false;             // current LED state within sequence
//   static unsigned long last_ts = 0;       // last timestamp for toggle
//   static unsigned long seq_pause_ts = 0;  // timestamp when sequence finished (for pause timing)

//   const unsigned long blink_on_ms = 200;
//   const unsigned long blink_off_ms = 200;
//   const unsigned long pause_between_sequences_ms = 1500;

//   // determine target_blinks from voltage
//   float v = rp.battery_voltage;
//   if (v <= 7.2f) {
//     target_blinks = 0; // off
//   } else if (v > 8.0f) {
//     target_blinks = 5; // full
//   } else {
//     float ratio = (v - 7.2f) / (8.0f - 7.2f); // 0..1
//     // map ratio to 1..4
//     uint8_t mapped = 1 + (uint8_t)(ratio * 4.0f);
//     if (mapped > 4) mapped = 4;
//     target_blinks = mapped;
//   }

//   unsigned long now = millis();

//   // if no blinks required, ensure LED off and reset state
//   if (target_blinks == 0) {
//     digitalWrite(LED_BAT, LOW);
//     in_sequence = false;
//     blink_index = 0;
//     led_on = false;
//     seq_pause_ts = now;
//     return;
//   }

//   // If not in sequence, wait for pause then start
//   if (!in_sequence) {
//     if (now - seq_pause_ts >= pause_between_sequences_ms) {
//       in_sequence = true;
//       blink_index = 0;
//       led_on = false;
//       last_ts = now;
//     } else {
//       digitalWrite(LED_BAT, LOW);
//       return;
//     }
//   }

//   // In sequence: toggle LED according to durations
//   if (!led_on) {
//     // currently off; time to turn on for next blink?
//     if (now - last_ts >= blink_off_ms) {
//       // start ON period
//       digitalWrite(LED_BAT, HIGH);
//       led_on = true;
//       last_ts = now;
//     }
//   } else {
//     // currently on; check if ON period elapsed
//     if (now - last_ts >= blink_on_ms) {
//       digitalWrite(LED_BAT, LOW);
//       led_on = false;
//       last_ts = now;
//       blink_index++;
//       if (blink_index >= target_blinks) {
//         // finished sequence
//         in_sequence = false;
//         seq_pause_ts = now;
//         blink_index = 0;
//       }
//     }
//   }
}

//Generate a one-second tick
bool one_second_tick(void) {
  static unsigned long lastMillis = 0;
  unsigned long currentMillis = millis();
 
  if (currentMillis - lastMillis >= 1000) {
    lastMillis = currentMillis;
    return 1;
  }
  //Overflow handling
  if (lastMillis > currentMillis) {
    lastMillis = currentMillis;
  }

  return 0;
}
//milliseconds
bool ten_millisec_tick(void) {
  static unsigned long lastMillis = 0;
  unsigned long currentMillis = millis();

  if (currentMillis - lastMillis >= 10) {
    lastMillis = currentMillis;
    return 1;
  }
  //Overflow handling
  if (lastMillis > currentMillis) {
    lastMillis = currentMillis;
  }

  return 0;
}

//microseconds
bool ten_microsec_tick(void) {
  static unsigned long lastMicros = 0;
  unsigned long currentMicros = micros();

  if (currentMicros - lastMicros >= 10) {
    lastMicros = currentMicros;
    return 1;
  }
  //Overflow handling
  if (lastMicros > currentMicros) {
    lastMicros = currentMicros;
  }

  return 0;
}

void displayControlTask(void * pvParameters) {
  while(true){
    if(ten_microsec_tick()) {
      static bool echo_flag = false;

      if(!echo_flag) {
        digitalWrite(TRIGGER_PIN, HIGH);
        echo_flag = true;
      } else {
        digitalWrite(TRIGGER_PIN, LOW);
        duration = pulseIn(ECHO_PIN, HIGH);
        distance_cm = duration * 0.034 / 2;
        echo_flag = false;
      }
    }


    unsigned long frameStart = millis();

    // Enquanto o IMU estiver calibrando, isso tem prioridade sobre tudo o
    // mais — sem essa checagem, este loop sobrescreve FACE_CALIBRATING com
    // o status normal/erro quase que instantaneamente, e o estado nunca
    // chega a aparecer na tela.
    if (imuCalibrating) {
      display.setStatus(rp.battery_voltage, FACE_CALIBRATING);
    } else if(rp.uncontrollable != 0) {
      display.setStatus(rp.battery_voltage, FACE_ERROR);
    } else {
      display.setStatus(rp.battery_voltage, FACE_NORMAL);
    }

    if(!imuCalibrating && rp.battery_voltage < 7.2) {
      display.setStatus(rp.battery_voltage, FACE_LOW_BATTERY);
    }
    display.drawFace();

#if DISPLAY_DEBUG_TIMING
    static unsigned long lastDebugPrint = 0;
    if (millis() - lastDebugPrint >= 1000) {
      lastDebugPrint = millis();
      Serial.print("[display] push=");
      Serial.print(display.getLastPushDurationMs());
      Serial.println("ms");
    }
#endif

    // Pacing manual: calcula quanto falta para completar o período-alvo e
    // dorme só esse tanto. Diferente de vTaskDelayUntil(), isto NUNCA deixa
    // de ceder CPU — se o quadro atual estourou o orçamento (I2C mais lento
    // que o previsto), simplesmente dormimos o mínimo de 1 tick em vez de
    // tentar "recuperar o atraso" ficando em loop sem dormir. Rodar sem
    // nunca dormir mata a task IDLE do FreeRTOS no core 0 (que alimenta o
    // Task Watchdog do ESP32) e derruba o chip sozinho depois de alguns
    // segundos — foi exatamente isso que causava os reinícios.
    long elapsed = (long)(millis() - frameStart);
    long remaining = (long)DISPLAY_FRAME_INTERVAL_MS - elapsed;
    if (remaining < (long)portTICK_PERIOD_MS) {
      remaining = portTICK_PERIOD_MS; // garante pelo menos 1 tick de folga sempre
    }
    vTaskDelay(pdMS_TO_TICKS(remaining));
  }
  vTaskDelete(NULL);
}