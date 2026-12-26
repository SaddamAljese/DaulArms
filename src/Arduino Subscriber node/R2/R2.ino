#ifndef nullptr
#define nullptr NULL
#endif

#include <ros.h>
#include <std_msgs/Float32MultiArray.h>
#include <AccelStepper.h>
#include <Servo.h>

// --- تعيين منافذ السيرفو لروبوت R2 ---
#define R2WristPin 9
#define R2EndEffPin 8
const int R2_GRIPPER_OPEN  = 38;
const int R2_GRIPPER_CLOSE = 160;

// --- تعيين منافذ محركات الستيبر وحساسات النهاية ---
const int Step_pins[] = {28, 30, 32};
const int Dir_pins[]  = {29, 31, 33};
const int LimitPin[]  = {0, 1, 2};

// --- ثوابت الميكانيكا والتصفير لـ R2 ---
#define R2theta1 191.0
#define R2theta2 60.0
#define R2theta3 -7.0
const float Tr_m[] = {1.0, 4.5, 4.5};
const int stepsPerRevolution = 6400;

const long R2ZeroSteps[] = {
  (long)(R2theta1 * stepsPerRevolution / 360.0 * Tr_m[0]),
  (long)(R2theta2 * stepsPerRevolution / 360.0 * Tr_m[1]),
  (long)(R2theta3 * stepsPerRevolution / 360.0 * Tr_m[2])
};

// --- إعدادات السرعة والتسارع والتصفير التدريجي ---
const float MAX_SPEED[]  = {800.0, 800.0, 800.0};
const float ACCEL[]      = {500.0, 600.0, 600.0};
const float HOME_SPEED[] = {600.0, -600.0, -600.0};
const int HOME_THRESH[]  = {1000, 1000, 1000};
const unsigned long HOMING_RAMP_MS = 300;
const unsigned long HOMING_COOLDOWN_MS = 1000;

// --- متغيرات الحالة ---
bool homingInProgress = false;
bool homingRequested = false;
unsigned long homingFinishedAt = 0;

bool gripperPending = false;
int targetGripperState = 0;

Servo R2Wrist;
Servo R2EndEff;

AccelStepper steppers[] = {
  AccelStepper(AccelStepper::DRIVER, Step_pins[0], Dir_pins[0]),
  AccelStepper(AccelStepper::DRIVER, Step_pins[1], Dir_pins[1]),
  AccelStepper(AccelStepper::DRIVER, Step_pins[2], Dir_pins[2])
};

ros::NodeHandle nh;

// دالة استقبال الأوامر من ROS: [base_steps, shoulder_steps, elbow_steps, wrist_deg, gripper_or_homing]
void messageCb(const std_msgs::Float32MultiArray& msg) {
  if (msg.data_length < 5) return;

  if (homingInProgress || (millis() - homingFinishedAt < HOMING_COOLDOWN_MS)) {
    return;
  }

  // أمر التصفير اليدوي: data[4] = 2
  if (msg.data[4] >= 1.5f) {
    homingRequested = true;
    return;
  }

  for (int i = 0; i < 3; i++) {
    steppers[i].moveTo(static_cast<long>(msg.data[i]));
  }

  R2Wrist.write(constrain(static_cast<int>(msg.data[3]), 0, 180));

  targetGripperState = (msg.data[4] >= 0.5f) ? 1 : 0;
  gripperPending = true;
}

ros::Subscriber<std_msgs::Float32MultiArray> sub("r2_commands", &messageCb);

void limitswitchsensor() {
  for (int count = 0; count < 3; count++) {
    AccelStepper &m = steppers[count];
    unsigned long t0 = millis();

    while (analogRead(LimitPin[count]) < HOME_THRESH[count]) {
      // تسارع تدريجي: من 20% إلى 100% من سرعة التصفير
      float ramp = (millis() - t0) / (float)HOMING_RAMP_MS;
      if (ramp > 1.0f) ramp = 1.0f;

      m.setSpeed(HOME_SPEED[count] * (0.2f + 0.8f * ramp));
      m.runSpeed();
      nh.spinOnce();
    }

    m.setSpeed(0);
    m.runSpeed();
    m.setCurrentPosition(R2ZeroSteps[count]);
  }
}

// تصفير يدوي أثناء التشغيل (بدون إعادة تشغيل الأردوينو)
void runManualHoming() {
  homingInProgress = true;
  gripperPending = false;

  for (int i = 0; i < 3; i++) {
    steppers[i].setCurrentPosition(steppers[i].currentPosition());
  }

  limitswitchsensor();

  homingRequested = false;
  homingFinishedAt = millis();
  homingInProgress = false;
}

void setup() {
  for (int i = 0; i < 3; i++) {
    pinMode(Step_pins[i], OUTPUT);
    pinMode(Dir_pins[i], OUTPUT);
    digitalWrite(Step_pins[i], LOW);
    digitalWrite(Dir_pins[i], LOW);
  }

  delay(1000);

  nh.getHardware()->setBaud(57600);
  nh.initNode();
  nh.subscribe(sub);

  for (int i = 0; i < 3; i++) {
    steppers[i].setMaxSpeed(MAX_SPEED[i]);
    steppers[i].setAcceleration(ACCEL[i]);
  }

  R2EndEff.attach(R2EndEffPin);
  R2EndEff.write(R2_GRIPPER_OPEN); // الوضع الافتراضي: مفتوح

  R2Wrist.attach(R2WristPin);
  R2Wrist.write(90);

  while (!nh.connected()) {
    nh.spinOnce();
  }

  homingInProgress = true;
  limitswitchsensor();
  homingFinishedAt = millis();
  homingInProgress = false;
}

void loop() {
  nh.spinOnce();

  if (homingRequested) {
    homingRequested = false;
    runManualHoming();
    return;
  }

  for (int i = 0; i < 3; i++) {
    steppers[i].run();
  }

  if (gripperPending) {
    bool allFinished = true;

    for (int i = 0; i < 3; i++) {
      if (steppers[i].distanceToGo() != 0) {
        allFinished = false;
        break;
      }
    }

    if (allFinished) {
      if (targetGripperState == 1) {
        R2EndEff.write(R2_GRIPPER_CLOSE); // إغلاق
      } else {
        R2EndEff.write(R2_GRIPPER_OPEN);  // فتح
      }
      gripperPending = false;
    }
  }
}
