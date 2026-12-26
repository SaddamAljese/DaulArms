#include <ros/ros.h>
#include <std_msgs/Float32MultiArray.h>
#include <cmath>
#include <cstdlib>
#include <algorithm>

// --- ثوابت الذراع R2 (القاعدة، الكتف، المرفق) ---
const float Tr_m[] = {1.0f, 4.5f, 4.5f};
const int stepsPerRevolution = 6400;

// أبعاد الذراع بالمتر وإزاحة إطارها عن إطار العالم
const float R2_L1 = 0.224f, R2_L2 = 0.250f, R2_L3 = 0.230f, R2_L4 = 0.171f;
const float LR2 = -0.01f, WR2 = 0.460f, HR2 = 0.285f;
const float R2_ori = 0.0f;

void fix_point(float px, float py, float pz, float &px_R2, float &py_R2, float &pz_R2) {
    px_R2 = px + LR2;
    py_R2 = py + WR2;
    pz_R2 = pz + HR2;
}

void printUsage() {
    ROS_INFO("\n========================================================");
    ROS_INFO("Usage Guide for Robot R2:");
    ROS_INFO(" 0- Manual Homing:");
    ROS_INFO("    rosrun <package_name> <node_name> 0");
    ROS_INFO("\n 1- Forward Kinematics:");
    ROS_INFO("    rosrun <package_name> <node_name> 1 <th1> <th2> <th3> <wrist_servo> <gripper_state>");
    ROS_INFO("\n 2- Inverse Kinematics:");
    ROS_INFO("    rosrun <package_name> <node_name> 2 <Px> <Py> <Pz> <gripper_state>");
    ROS_INFO("========================================================\n");
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "robot_controller");
    ros::NodeHandle nh;

    if (argc < 2) {
        printUsage();
        return 1;
    }

    int choice = std::atoi(argv[1]);
    std_msgs::Float32MultiArray msg;
    msg.data.resize(5, 0.0f);

    if (choice == 0) {
        msg.data[4] = 2.0f;
        ROS_INFO("Sending HOMING command to R2...");

    } else if (choice == 1) {
        if (argc != 7) {
            ROS_ERROR("Error: Forward Mode requires 5 parameters.");
            printUsage();
            return 1;
        }

        for (int i = 0; i < 3; i++) {
            float angle_deg = std::atof(argv[i + 2]);
            msg.data[i] = (angle_deg / 360.0f) * stepsPerRevolution * Tr_m[i];
        }
        msg.data[3] = std::max(0.0f, std::min(180.0f, (float)std::atof(argv[5])));
        msg.data[4] = (std::atof(argv[6]) == 1.0f) ? 1.0f : 0.0f;

        ROS_INFO("Executing Forward Kinematics for R2...");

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

        float px_R2, py_R2, pz_R2;
        fix_point(px, py, pz, px_R2, py_R2, pz_R2);

        float R2_q1 = (py_R2 == 0.0f && px_R2 == 0.0f) ? 0.0f : std::atan2(py_R2, px_R2);

        float A = px_R2 - R2_L4 * std::cos(R2_q1) * std::cos(R2_ori);
        float B = py_R2 - R2_L4 * std::sin(R2_q1) * std::cos(R2_ori);
        float C = pz_R2 - R2_L1 - R2_L4 * std::sin(R2_ori);

        if (A * std::cos(R2_q1) + B * std::sin(R2_q1) < 0.0f) {
            ROS_ERROR("Error: Target too close to the base axis (closer than R2_L4)!");
            return 1;
        }

        float cos_q3 = (A * A + B * B + C * C - R2_L2 * R2_L2 - R2_L3 * R2_L3) / (2.0f * R2_L2 * R2_L3);
        if (cos_q3 > 1.0f || cos_q3 < -1.0f) {
            ROS_ERROR("Error: Target Coordinates Out of Reach!");
            return 1;
        }

        float R2_q3 = -std::acos(cos_q3);
        float a = R2_L3 * std::sin(R2_q3);
        float b = R2_L2 + R2_L3 * std::cos(R2_q3);
        float r = std::sqrt(a * a + b * b);

        float R2_q2 = std::atan2(C, std::sqrt(std::max(0.0f, r * r - C * C))) - std::atan2(a, b);
        float R2_q4 = R2_ori - R2_q2 - R2_q3;

        float wrist_deg = 90.0f - (R2_q4 * 180.0f / (float)M_PI);

        // التحويل من الزوايا القياسية إلى زوايا المحركات
        R2_q2 = (float)M_PI - R2_q2;
        R2_q3 = -(float)M_PI / 2.0f - (-R2_q3 - 2.0f * 135.0f * (float)M_PI / 180.0f) - R2_q2;

        float angles_deg[3] = {
            R2_q1 * 180.0f / (float)M_PI,
            R2_q2 * 180.0f / (float)M_PI,
            R2_q3 * 180.0f / (float)M_PI
        };
for (int i = 0; i < 3; i++) {
            msg.data[i] = (angles_deg[i] / 360.0f) * stepsPerRevolution * Tr_m[i];
        }
        msg.data[3] = wrist_deg;
        msg.data[4] = (gripper == 1.0f) ? 1.0f : 0.0f;

        ROS_INFO("IK angles (deg): base %.2f | shoulder %.2f | elbow %.2f | wrist %.2f",
                 angles_deg[0], angles_deg[1], angles_deg[2], wrist_deg);
        ROS_INFO("Executing Inverse Kinematics for R2...");

    } else {
        ROS_ERROR("Invalid choice for R2!");
        printUsage();
        return 1;
    }

    ros::Publisher pub = nh.advertise<std_msgs::Float32MultiArray>("r2_commands", 10);

    ROS_INFO("Connecting to Arduino for R2...");
    while (pub.getNumSubscribers() < 1 && ros::ok()) {
        ros::WallDuration(0.2).sleep();
    }

    ros::Rate loop_rate(10);
    for (int i = 0; i < 5 && ros::ok(); i++) {
        pub.publish(msg);
        ros::spinOnce();
        loop_rate.sleep();
    }

    ROS_INFO("Commands Sent Successfully for R2. Exiting Node.");
    return 0;
}

