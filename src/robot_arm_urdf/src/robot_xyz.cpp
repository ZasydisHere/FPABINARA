#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float32.h>
#include <vector>
#include <cmath>
#include <iostream>

// HELPER SAFETY
double clampJointPositive(double x, double max_limit) {
    if (x < 0.00) return 0.00; 
    if (x > max_limit) return max_limit;
    return x;
}

class RobotScanner
{
private:
    ros::NodeHandle nh_;
    ros::Publisher pub_;
    ros::Subscriber sub_sensor_;
    sensor_msgs::JointState js_;

    enum Mode {
        INIT_POSE,
        SCAN_J1_EXTEND,     
        SCAN_J2_ROTATE,     
        SCAN_J1_RETRACT,    
        CALCULATE_TARGET_XYZ, 
        MOVE_TO_PICK,
        APPROACH_OBJECT, 
        GRIP_CLOSE,
        LIFT_J3,
        RETRACT_BASE,
        RESET_ARM,
        LOWER_J3,
        GRIP_OPEN,
        WAIT_LOOP
    };

    Mode mode_ = INIT_POSE;
    double rate_hz = 50.0;

    // KECEPATAN
    double speed_scan_j1 = 0.002;
    double speed_scan_j2 = 0.005;
    double speed_fast    = 0.015;
    double speed_grip    = 0.02;
    double speed_return  = 0.005;
    double speed_approach= 0.002; 

    // SENSOR SIMULASI
    float current_dist_cm = 20.0; 
    
    //  Depan (X=0.2, Y=0.0) Harusnya kedeteksi pas J1 Maju
    // Samping (X=0.0, Y=0.2)  Harusnya kedeteksi pas J2 Muter
    // Belakang (X=-0.2, Y=0.0) Harusnya kedeteksi pas J2 Muter Selesai
    double target_obj_x = -0.20;  
    double target_obj_y = 0.10;  
    double target_obj_z = 0.00;  

    // Dimensi Robot
    double L3 = 0.130; 
    double L4 = 0.115; 
    double L5 = 0.090; 

    std::vector<double> target_pose_; 
    double current_reach_ = 0.0; 

    // Cache perhitungan target sudut
    double calc_target_angle_j2 = 0.0;

public:

    RobotScanner()
    {
        pub_ = nh_.advertise<sensor_msgs::JointState>("/joint_states", 10);
        sub_sensor_ = nh_.subscribe("/ultrasonic_data", 10, &RobotScanner::sensorCallback, this);

        js_.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint61"};
        js_.position = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        target_pose_.resize(6, 0.0);

        // atan2(y, x)
        calc_target_angle_j2 = std::abs(std::atan2(target_obj_y, target_obj_x));

        ROS_INFO("ROBOT START");
        ROS_INFO("Target X:%.2f Y:%.2f (Angle J2: %.3f rad)", target_obj_x, target_obj_y, calc_target_angle_j2);
        ros::Duration(2.0).sleep();
    }

    void sensorCallback(const std_msgs::Float32::ConstPtr& msg) {
        // current_dist_cm = msg->data; // Aktif pas sensor asli
    }


    // FUNGSI CEK DETEKSI
    bool checkObjectDetection() {
        double angle_tolerance = 0.05; 
        double j1_threshold = 0.05;

        // 1. Cek apakah Sudut J2 robot saat ini SUDAH MELEWATI atau SAMA dengan target?
        double diff = std::abs(js_.position[1] - calc_target_angle_j2);
        bool angle_match = (diff < angle_tolerance);

        // 2. Cek apakah J1 sudah keluar (biar gak deteksi pas masih nekuk di dalam)
        bool j1_extended = (js_.position[0] > j1_threshold);

        if (angle_match && j1_extended) {
            return true;
        }
        return false;
    }

    void handleSensorTrigger() {
        target_pose_[0] = js_.position[0]; 
        ROS_INFO("[EVENT] DETECTED at Angle %.2f! Stopping & Approaching...", js_.position[1]);
        mode_ = CALCULATE_TARGET_XYZ;
    }

    // IK
    bool calculateIK(double reach_dist) {
        double R_needed = reach_dist - L3; 
        double a = 2.0 * L5;
        double b = L4;
        double c = -(R_needed + L5);
        double discriminant = b*b - 4.0*a*c;
        if (discriminant < 0) return false;
        double cos_theta = (-b + std::sqrt(discriminant)) / (2.0 * a);
        if (cos_theta > 1.0) cos_theta = 1.0;
        if (cos_theta < -1.0) cos_theta = -1.0;
        double theta = std::acos(cos_theta);
        target_pose_[2] = 0.0;
        target_pose_[3] = clampJointPositive(theta, 2.5);
        target_pose_[4] = clampJointPositive(theta, 2.5);
        return true;
    }

    bool moveJoint(int idx, double target, double speed) {
        double err = target - js_.position[idx];
        if (std::abs(err) < speed) {
            js_.position[idx] = target;
            return true; 
        }
        js_.position[idx] += (err > 0) ? speed : -speed;
        return false; 
    }

    void update()
    {
        switch (mode_) {
            case INIT_POSE:
                if (moveJoint(0, 0.0, speed_fast) && moveJoint(1, 0.0, speed_fast) &&
                    moveJoint(2, 0.0, speed_fast) && moveJoint(3, 0.0, speed_fast) &&
                    moveJoint(4, 0.0, speed_fast) && moveJoint(5, 0.0, speed_fast)) {
                    ROS_INFO("1. Ready. Scanning...");
                    mode_ = SCAN_J1_EXTEND;
                }
                break;

            //loop

            case SCAN_J1_EXTEND:
                if (checkObjectDetection()) {
                    handleSensorTrigger();
                    break; 
                }
                
                if (moveJoint(0, 0.267, speed_scan_j1)) { 
                    ROS_INFO("Switch Clicked. Rotating...");
                    mode_ = SCAN_J2_ROTATE;
                }
                break;

            case SCAN_J2_ROTATE:
                // Cek terus saat berputar
                if (checkObjectDetection()) {
                    handleSensorTrigger();
                    break;
                }

                if (moveJoint(1, 3.142, speed_scan_j2)) {
                    ROS_INFO("Rotation Done. Retracting...");
                    mode_ = SCAN_J1_RETRACT;
                }
                break;

            case SCAN_J1_RETRACT:
                if (checkObjectDetection()) {
                    handleSensorTrigger();
                    break;
                }

                moveJoint(0, 0.0, speed_scan_j1);
                // Jika mundur sampai habis ga nemu juga
                if (js_.position[0] <= 0.005) {
                    ROS_INFO("Scan Complete. No Object. Resetting.");
                    mode_ = INIT_POSE;
                }
                break;

            // FASE AMBIL
            case CALCULATE_TARGET_XYZ:
                {
                    target_pose_[1] = calc_target_angle_j2; 
                    
                    // Hitung Reach Awal (Start dari agak melengkung)
                    double r_planar = std::sqrt(target_obj_x*target_obj_x + target_obj_y*target_obj_y);
                    current_reach_ = std::sqrt(r_planar*r_planar + target_obj_z*target_obj_z);
                    
                    current_dist_cm = 20.0; // Reset simulasi sensor

                    if (calculateIK(current_reach_)) {
                        ROS_INFO("Target Locked. Positioning Arm...");
                        mode_ = MOVE_TO_PICK;
                    }
                }
                break;

            case MOVE_TO_PICK:
                {
                    // Gerak ke posisi awal sebelum servoing
                    // J1 diam di tempat ditemukannya benda
                    bool j1 = moveJoint(0, target_pose_[0], speed_fast);
                    bool j2 = moveJoint(1, target_pose_[1], speed_fast);
                    bool j3 = moveJoint(2, target_pose_[2], speed_fast);
                    bool j4 = moveJoint(3, target_pose_[3], speed_fast);
                    bool j5 = moveJoint(4, target_pose_[4], speed_fast);
                    
                    if (j1 && j2 && j3 && j4 && j5) {
                        ROS_INFO("Positioned. Starting Approach...");
                        mode_ = APPROACH_OBJECT;
                    }
                }
                break;

            case APPROACH_OBJECT:
                {
                    if (current_dist_cm <= 5.0) {
                        ROS_INFO(">>> TARGET REACHED (%.1f cm). GRIPPING! <<<", current_dist_cm);
                        mode_ = GRIP_CLOSE;
                        break;
                    }

                    float step_cm = 0.2; 
                    current_dist_cm -= step_cm; 
                    current_reach_ += 0.002; 

                    if (calculateIK(current_reach_)) {
                        moveJoint(3, target_pose_[3], speed_approach);
                        moveJoint(4, target_pose_[4], speed_approach);
                    } else {
                        mode_ = GRIP_CLOSE;
                    }
                }
                break;

            case GRIP_CLOSE:
                if (moveJoint(5, 1.571, speed_grip)) {
                    ROS_INFO("Gripped. Lifting...");
                    mode_ = LIFT_J3;
                }
                break;

            case LIFT_J3:
                if (moveJoint(2, 0.5, speed_fast)) {
                    ROS_INFO("Lifted. Return Home...");
                    mode_ = RETRACT_BASE;
                }
                break;

            case RETRACT_BASE:
                {
                    bool j1 = moveJoint(0, 0.0, speed_return);
                    bool j2 = moveJoint(1, 0.0, speed_fast);
                    if (j1 && j2) mode_ = RESET_ARM;
                }
                break;

            case RESET_ARM:
                {
                    bool j4 = moveJoint(3, 0.0, speed_fast);
                    bool j5 = moveJoint(4, 0.0, speed_fast);
                    if (j4 && j5) mode_ = LOWER_J3;
                }
                break;

            case LOWER_J3:
                if (moveJoint(2, 0.0, speed_fast)) mode_ = GRIP_OPEN;
                break;

            case GRIP_OPEN:
                if (moveJoint(5, 0.0, speed_grip)) {
                    ROS_INFO("Finished. Restarting.");
                    mode_ = WAIT_LOOP;
                }
                break;

            case WAIT_LOOP:
                ros::Duration(1.0).sleep();
                mode_ = INIT_POSE; 
                break;
        }

        for(int i=2; i<=4; i++) if(js_.position[i] < 0.0) js_.position[i] = 0.0;

        js_.header.stamp = ros::Time::now();
        pub_.publish(js_);
    }

    void run()
    {
        ros::Rate rate(rate_hz);
        while (ros::ok())
        {
            ros::spinOnce();
            update();
            rate.sleep();
        }
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "joint_state_publisher");
    RobotScanner node;
    node.run();
    return 0;
}