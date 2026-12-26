#include <ros/ros.h>
#include <std_msgs/Float32MultiArray.h>
#include <iostream>
#include <cmath>
#include <cstdlib>
#include <algorithm>

// --- ثوابت الذراع R1 (يجب أن تطابق كود الأردوينو) ---
const float Tr_m[] = {3.3, 5.0, 4.0, 2.3};
const int stepsPerRevolution = 6400;

// أبعاد الذراع بالمتر
const float R1_L1 = 0.120;  // ارتفاع محور الكتف عن القاعدة
const float R1_L2 = 0.150;  // العضد
const float R1_L3 = 0.110;  // الساعد
const float R1_L4 = 0.125;  // طول القابض: إن كان الهدف رأس القابض اجعلها 0.125
const float R1_ori = 0.0;   // توجه القابض (0 = أفقي)

// إزاحة إطار الذراع عن إطار العالم
const float LR1 = 0.000, WR1 = 0.330, HR1 = 0.000;

// --- حدود المفاصل بالدرجات (اصطلاح المحرك، نفس زوايا الفورورد) ---
// المعروف من التصفير: الكتف الأعلى 125، المرفق الأدنى -90، المعصم الأدنى -68.
// بقية الحدود تقديرية: قِسها يدوياً بحذر وعدّلها.
//                              Base    Shoulder  Elbow   Wrist
const float LIM_MIN[4] = {-180.0f,    0.0f,  -90.0f, -68.0f};
const float LIM_MAX[4] = { 180.0f,  125.0f,   90.0f,  90.0f};


void fix_point(float px, float py, float pz, float &px_R1, float &py_R1, float &pz_R1) {
    px_R1 = -py + LR1;
    py_R1 = px + WR1;
    pz_R1 = pz + HR1;
}

void printUsage() {
    ROS_INFO("\n========================================================");
    ROS_INFO("Usage Guide for Robot R1:");
    ROS_INFO(" 0- Manual Homing:");
    ROS_INFO("    rosrun <package_name> <node_name> 0");
    ROS_INFO("\n 1- Forward Kinematics:");
    ROS_INFO("    rosrun <package_name> <node_name> 1 <th1> <th2> <th3> <th4> <gripper_state>");
    ROS_INFO("\n 2- Inverse Kinematics:");
    ROS_INFO("    rosrun <package_name> <node_name> 2 <Px> <Py> <Pz> <gripper_state>");
    ROS_INFO("========================================================\n");
}

// فحص الحدود ثم تحويل الزوايا (درجات) إلى خطوات
bool fillMessage(const float angles_deg[4], float gripper, std_msgs::Float32MultiArray &msg) {
    for (int i = 0; i < 4; i++) {
        if (std::isnan(angles_deg[i]) ||
            angles_deg[i] < LIM_MIN[i] || angles_deg[i] > LIM_MAX[i]) {
            ROS_ERROR("Joint %d out of limits: %.2f deg (allowed %.1f to %.1f). Command NOT sent.",
                      i + 1, angles_deg[i], LIM_MIN[i], LIM_MAX[i]);
            return false;
        }
    }

    for (int i = 0; i < 4; i++) {
        msg.data[i] = (angles_deg[i] / 360.0f) * stepsPerRevolution * Tr_m[i];
    }
    msg.data[4] = (gripper == 1.0f) ? 1.0f : 0.0f;
    return true;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "r1_robot_controller");
    ros::NodeHandle nh;

    if (argc < 2) {
        printUsage();
        return 1;
    }

    int choice = std::atoi(argv[1]);
    std_msgs::Float32MultiArray msg;
    msg.data.resize(5, 0.0f);

    if (choice == 0) {
        // أمر التصفير اليدوي: data[4] = 2 يعني "صفّر الذراع"
        msg.data[4] = 2.0f;
        ROS_INFO("Sending HOMING command to R1...");

    } else if (choice == 1) {
        if (argc != 7) {
            ROS_ERROR("Error: Forward Mode requires 5 parameters.");
            printUsage();
            return 1;
        }

        float angles[4];
        for (int i = 0; i < 4; i++) {
            angles[i] = std::atof(argv[i + 2]);
        }
        float gripper = std::atof(argv[6]);

        if (!fillMessage(angles, gripper, msg)) return 1;

        ROS_INFO("Executing Forward Kinematics for R1...");

    } else if (choice == 2) {
        if (argc != 6) {
            ROS_ERROR("Error: Inverse Mode requires 4 parameters.");
            printUsage();
            return 1;
        }

        float px = std::atof(argv[2]);
        float py = std::atof(argv[3]);
        float pz = std::atof(argv[4]);
        float gripper = std::atof(argv[5]);
        float px_R1, py_R1, pz_R1;
        fix_point(px, py, pz, px_R1, py_R1, pz_R1);

        float q1 = std::atan2(py_R1, px_R1);
        if (py_R1 == 0 && px_R1 == 0) q1 = 0;

        float A = px_R1 - R1_L4 * std::cos(q1) * std::cos(R1_ori);
        float B = py_R1 - R1_L4 * std::sin(q1) * std::cos(R1_ori);
        float C = pz_R1 - R1_L1 - R1_L4 * std::sin(R1_ori);

        // مركز المعصم يجب أن يبقى أمام محور القاعدة: إن كان الهدف أقرب من R1_L4 يصير الحل خاطئاً
        if (A * std::cos(q1) + B * std::sin(q1) < 0.0f) {
            ROS_ERROR("Error: Target too close to the base axis (closer than R1_L4)!");
            return 1;
        }

        float cos_q3 = (A * A + B * B + C * C - R1_L2 * R1_L2 - R1_L3 * R1_L3) / (2.0f * R1_L2 * R1_L3);

        if (cos_q3 > 1.0f || cos_q3 < -1.0f) {
            ROS_ERROR("Error: Target Coordinates Out of Reach for R1!");
            return 1;
        }

        float q3 = -std::acos(cos_q3);
        float a = R1_L3 * std::sin(q3);
        float b = R1_L2 + R1_L3 * std::cos(q3);
        float r = std::sqrt(a * a + b * b);

        float q2 = std::atan2(C, std::sqrt(std::max(0.0f, r * r - C * C))) - std::atan2(a, b);
        float q4 = R1_ori - q2 - q3;

        // --- التحويل من الزوايا القياسية إلى زوايا المحركات (كلها نسبية) ---
        float q3_motor = q3;
        //float q2_motor = (float)M_PI - q2;
        float q2_motor = q2;
        float angles_deg[4];
        angles_deg[0] = q1 * 180.0f / (float)M_PI;
        angles_deg[1] = q2_motor * 180.0f / (float)M_PI;
        angles_deg[2] = q3_motor * 180.0f / (float)M_PI;
        angles_deg[3] = q4 * 180.0f / (float)M_PI +6.0f;

        ROS_INFO("IK motor angles (deg): base %.2f | shoulder %.2f | elbow %.2f | wrist %.2f",
                 angles_deg[0], angles_deg[1], angles_deg[2], angles_deg[3]);
        ROS_INFO("Expected absolute angles from horizontal (deg): upper arm %.1f | forearm %.1f | tool %.1f",
                 q2 * 180.0f / (float)M_PI, (q2 + q3) * 180.0f / (float)M_PI,
                 (q2 + q3 + q4) * 180.0f / (float)M_PI);

        if (!fillMessage(angles_deg, gripper, msg)) return 1;

        ROS_INFO("Executing Inverse Kinematics for R1...");

    } else {
        ROS_ERROR("Invalid choice for R1!");
        printUsage();
        return 1;
    }

    ros::Publisher pub = nh.advertise<std_msgs::Float32MultiArray>("robot_commands", 10);

    ROS_INFO("Connecting to Arduino for R1...");
    while (pub.getNumSubscribers() < 1 && ros::ok()) {
        ros::WallDuration(0.2).sleep();
    }

    ros::Rate loop_rate(10);
    int publish_count = 0;

    while (ros::ok() && publish_count < 5) {
        pub.publish(msg);
        ros::spinOnce();
        loop_rate.sleep();
        publish_count++;
    }

    ROS_INFO("Commands Sent Successfully for R1. Exiting Node.");
    return 0;
}
