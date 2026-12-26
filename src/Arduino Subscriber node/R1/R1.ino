#ifndef nullptr
#define nullptr NULL
#endif

#include <ros.h>
#include <std_msgs/Float32MultiArray.h>
#include <AccelStepper.h>
#include <Servo.h>

// --- منفذ السيرفو للمؤثر النهائي ---
#define R1EndEffPin 10

// --- منافذ الستيبر: القاعدة، الكتف، المرفق، المعصم ---
const int Step_pins[] = {34, 36, 38, 40};
const int Dir_pins[]  = {35, 37, 39, 41};

// --- حساسات النهاية التناظرية: الكتف (A3)، المرفق (A4)، المعصم (A5) ---
const int LimitPin[]    = {3, 4, 5};
const int HOME_THRESH[] = {1000, 1000, 1000};

// سرعة التصفير بالخطوة/ثانية (الإشارة = الاتجاه).
// الكتف يصفّر بالاتجاه الموجب وهو اتجاه النزول، لذلك جعلته أبطأ.
const float HOME_SPEED[] = {400.0, -1000.0, -1000.0};
const unsigned long HOMING_RAMP_MS    = 1500;   // زمن التسارع التدريجي أثناء التصفير

// --- زوايا التصفير ---
#define R1theta1    90.0
#define R1theta2   125.0
#define R1theta3   -90.0
#define R1theta4   -68.0

// نسب النقل (يجب أن تطابق كود الناشر)
float Tr_m[] = {3.3, 5.0, 4.0, 2.3};
const int stepsPerRevolution = 6400;

const long R1ZeroSteps[] = {
  (long)(R1theta1 * stepsPerRevolution / 360.0 * Tr_m[0]),
  (long)(R1theta2 * stepsPerRevolution / 360.0 * Tr_m[1]),
  (long)(R1theta3 * stepsPerRevolution / 360.0 * Tr_m[2]),
  (long)(R1theta4 * stepsPerRevolution / 360.0 * Tr_m[3])
};

// --- السرعة والتسارع العاديان لكل مفصل ---
const float MAX_SPEED[4] = {800.0, 800.0, 800.0, 800.0};
const float ACCEL[4]     = {200.0, 200.0, 200.0, 200.0};

// --- الكتف أثناء النزول (اتجاه الخطوات الموجب): أبطأ لتخفيف الحمل على المسننات ---
const float SHOULDER_DOWN_SPEED = 300.0;
const float SHOULDER_DOWN_ACCEL = 80.0;

Servo R1EndEff;

AccelStepper steppers[] = {
  AccelStepper(AccelStepper::DRIVER, Step_pins[0], Dir_pins[0]), // Base
  AccelStepper(AccelStepper::DRIVER, Step_pins[1], Dir_pins[1]), // Shoulder
  AccelStepper(AccelStepper::DRIVER, Step_pins[2], Dir_pins[2]), // Elbow
  AccelStepper(AccelStepper::DRIVER, Step_pins[3], Dir_pins[3])  // Wrist
};

// --- أمر القابض المؤجل حتى وصول المحركات ---
int targetGripperState = 0;   // 1 إغلاق، 0 فتح
bool gripperPending = false;

// --- التصفير اليدوي أثناء التشغيل ---
volatile bool homingRequested = false;   // يرفعها الـ callback، وينفذها loop()
volatile bool homingInProgress = false;  // أثناء التصفير تُتجاهل كل الأوامر
unsigned long homingFinishedAt = 0;      // لتجاهل أوامر التصفير المكررة بعد الانتهاء

void limitswitchsensor(bool initial);

// استقبال الأوامر من ROS
void messageCb(const std_msgs::Float32MultiArray& msg) {
  if (msg.data_length < 5) return;

  // أثناء التصفير تُتجاهل كل الأوامر
  if (homingInProgress) return;

  // أمر التصفير: data[4] == 2 (الناشر يرسله عند التشغيل برقم 0)
  if (static_cast<int>(msg.data[4]) == 2) {
    // الناشر يكرر الرسالة 5 مرات، لذلك نتجاهل التكرار خلال ثانيتين من انتهاء التصفير
    if (millis() - homingFinishedAt > 2000UL) homingRequested = true;
    return;
  }

  for (int i = 0; i < 4; i++) {
    long target = static_cast<long>(msg.data[i]);

    if (i == 1) {
      // الكتف: زيادة الخطوات = نزول الذراع (باتجاه نهاية الشوط)
      if (target > steppers[1].currentPosition()) {
        steppers[1].setMaxSpeed(SHOULDER_DOWN_SPEED);
        steppers[1].setAcceleration(SHOULDER_DOWN_ACCEL);
      } else {
        steppers[1].setMaxSpeed(MAX_SPEED[1]);
        steppers[1].setAcceleration(ACCEL[1]);
      }
    }

    steppers[i].moveTo(target);
  }

  targetGripperState = static_cast<int>(msg.data[4]);
  gripperPending = true;
}

ros::NodeHandle nh;
ros::Subscriber<std_msgs::Float32MultiArray> sub("robot_commands", &messageCb);

// معايرة الذراع
// initial = true  : عند الإقلاع (القاعدة موضوعة يدوياً على +Y_R1 أي 90 درجة)
// initial = false : تصفير يدوي أثناء التشغيل (تعود القاعدة أولاً إلى 90 درجة)
void limitswitchsensor(bool initial) {
  if (initial) {
    steppers[0].setCurrentPosition(R1ZeroSteps[0]);
  } else {
    steppers[0].moveTo(R1ZeroSteps[0]);
    while (steppers[0].distanceToGo() != 0) {
      steppers[0].run();
      nh.spinOnce();
    }
  }

  for (int count = 0; count < 3; count++) {
    AccelStepper &m = steppers[count + 1];
    unsigned long t0 = millis();

    while (analogRead(LimitPin[count]) < HOME_THRESH[count]) {
      // تسارع تدريجي: من 20% إلى 100% من سرعة التصفير
      float ramp = (millis() - t0) / (float)HOMING_RAMP_MS;
      if (ramp > 1.0) ramp = 1.0;

      m.setSpeed(HOME_SPEED[count] * (0.2 + 0.8 * ramp));
      m.runSpeed();
      nh.spinOnce();
    }

    m.setSpeed(0);
    m.setCurrentPosition(R1ZeroSteps[count + 1]);
  }
}

// تصفير يدوي أثناء التشغيل (بدون إعادة تشغيل الأردوينو)
void runManualHoming() {
  homingInProgress = true;
  gripperPending = false;

  // إيقاف فوري لأي حركة جارية
  for (int i = 0; i < 4; i++) {
    steppers[i].setCurrentPosition(steppers[i].currentPosition());
  }

  limitswitchsensor(false);

  homingRequested = false;
  homingFinishedAt = millis();
  homingInProgress = false;
}

void setup() {
  // تثبيت منافذ الخطوة والاتجاه على LOW
  for (int i = 0; i < 4; i++) {
    pinMode(Step_pins[i], OUTPUT);
    pinMode(Dir_pins[i], OUTPUT);
    digitalWrite(Step_pins[i], LOW);
    digitalWrite(Dir_pins[i], LOW);
  }

  delay(1000);

  nh.getHardware()->setBaud(57600);
  nh.initNode();
  nh.subscribe(sub);

  for (int i = 0; i < 4; i++) {
    steppers[i].setMaxSpeed(MAX_SPEED[i]);
    steppers[i].setAcceleration(ACCEL[i]);
  }

  R1EndEff.attach(R1EndEffPin);
  R1EndEff.write(180); // الوضع الافتراضي: مفتوح

  // الانتظار حتى يتصل rosserial من الكمبيوتر
  while (!nh.connected()) {
    nh.spinOnce();
  }

  homingInProgress = true;
  limitswitchsensor(true);
  homingFinishedAt = millis();
  homingInProgress = false;
}

void loop() {
  nh.spinOnce();

  // طلب تصفير يدوي من الناشر
  if (homingRequested) {
    homingRequested = false;
    runManualHoming();
    return;
  }

  for (int i = 0; i < 4; i++) {
    steppers[i].run();
  }

  if (gripperPending) {
    bool allFinished = true;

    for (int i = 0; i < 4; i++) {
      if (steppers[i].distanceToGo() != 0) {
        allFinished = false;
        break;
      }
    }

    if (allFinished) {
      if (targetGripperState == 1) {
        R1EndEff.write(0);   // إغلاق
      } else {
        R1EndEff.write(180); // فتح
      }
      gripperPending = false;
    }
  }
}
