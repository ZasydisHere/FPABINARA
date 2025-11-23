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
        SCAN_ROTATE_ONLY,     // Pengganti Scan J1 & J2 (Cuma putar)
        CALCULATE_TARGET_XYZ, 
        MOVE_TO_PICK,
        APPROACH_OBJECT, 
        GRIP_CLOSE,
        LIFT_J3,
        RETRACT_BASE,         // Balik ke J2 = 0.00
        RESET_ARM,
        LOWER_J3,
        GRIP_OPEN,
        WAIT_LOOP
    };

    Mode mode_ = INIT_POSE;
    double rate_hz = 50.0;

    // KECEPATAN
    double speed_scan_j2   = 0.005; // Scan pelan
    double speed_fast      = 0.015;
    double speed_grip      = 0.02;
    double speed_approach  = 0.002; 

    // SENSOR SIMULASI
    float current_dist_cm = 20.0; 
    
    // ==========================================
    // TARGET OBJEK (X, Y, Z)
    // ==========================================
    // Karena J1 Rusak (Diam di 0), pastikan X dan Y masih terjangkau
    // oleh panjang lengan (L3+L4+L5 = 0.33m)
    
    double target_obj_x = -0.20;  
    double target_obj_y = 0.10;  
    double target_obj_z = 0.00;  

    // Dimensi Robot
    double L3 = 0.130; 
    double L4 = 0.115; 
    double L5 = 0.090; 

    std::vector<double> target_pose_; 
    double current_reach_ = 0.0; 
    double calc_target_angle_j2 = 0.0;

public:

    RobotScanner()
    {
        pub_ = nh_.advertise<sensor_msgs::JointState>("/joint_states", 10);
        sub_sensor_ = nh_.subscribe("/ultrasonic_data", 10, &RobotScanner::sensorCallback, this);

        js_.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint61"};
        // Joint 1 diinisialisasi 0 dan tidak akan diubah
        js_.position = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        target_pose_.resize(6, 0.0);

        // HITUNG TARGET SUDUT
        calc_target_angle_j2 = std::abs(std::atan2(target_obj_y, target_obj_x));

        ROS_INFO(">>> ROBOT MODE: J1 BROKEN (ROTATION ONLY) <<<");
        ROS_INFO("Target Angle J2: %.3f rad", calc_target_angle_j2);
        ros::Duration(2.0).sleep();
    }

    void sensorCallback(const std_msgs::Float32::ConstPtr& msg) {
        // current_dist_cm = msg->data; 
    }

    // LOGIKA DETEKSI (HANYA CEK SUDUT J2)
    bool checkObjectDetection() {
        double angle_tolerance = 0.05; 

        // Cek apakah Sudut J2 robot mendekati target
        double diff = std::abs(js_.position[1] - calc_target_angle_j2);
        
        if (diff < angle_tolerance) {
            return true;
        }
        return false;
    }

    void handleSensorTrigger() {
        // Simpan J1 = 0.0 karena rusak
        target_pose_[0] = 0.0; 
        ROS_INFO("[EVENT] Angle MATCHED! Stopping & Picking...");
        mode_ = CALCULATE_TARGET_XYZ;
    }

    // IK Calculation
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
        // Paksa J1 selalu 0.0 (Simulasi Rusak/Macet)
        js_.position[0] = 0.0;

        switch (mode_) {
            case INIT_POSE:
                if (moveJoint(1, 0.0, speed_fast) &&
                    moveJoint(2, 0.0, speed_fast) && moveJoint(3, 0.0, speed_fast) &&
                    moveJoint(4, 0.0, speed_fast) && moveJoint(5, 0.0, speed_fast)) {
                    ROS_INFO("1. Ready. Scanning Rotate Only...");
                    mode_ = SCAN_ROTATE_ONLY;
                }
                break;

            // --- SCAN HANYA J2 ---
            case SCAN_ROTATE_ONLY:
                // Cek Deteksi Terus menerus
                if (checkObjectDetection()) {
                    handleSensorTrigger();
                    break;
                }

                // Putar dari 0 ke 3.14
                if (moveJoint(1, 3.142, speed_scan_j2)) {
                    ROS_INFO("Scan Finish (180 deg). No Object Found. Resetting.");
                    mode_ = INIT_POSE;
                }
                break;

            // --- FASE AMBIL ---
            case CALCULATE_TARGET_XYZ:
                {
                    target_pose_[1] = calc_target_angle_j2; 
                    
                    double r_planar = std::sqrt(target_obj_x*target_obj_x + target_obj_y*target_obj_y);
                    current_reach_ = std::sqrt(r_planar*r_planar + target_obj_z*target_obj_z);
                    current_dist_cm = 20.0; 

                    if (calculateIK(current_reach_)) {
                        ROS_INFO("IK OK. Moving Arm...");
                        mode_ = MOVE_TO_PICK;
                    }
                }
                break;

            case MOVE_TO_PICK:
                {
                    bool j2 = moveJoint(1, target_pose_[1], speed_fast);
                    bool j3 = moveJoint(2, target_pose_[2], speed_fast);
                    bool j4 = moveJoint(3, target_pose_[3], speed_fast);
                    bool j5 = moveJoint(4, target_pose_[4], speed_fast);
                    
                    if (j2 && j3 && j4 && j5) {
                        ROS_INFO("Positioned. Approaching...");
                        mode_ = APPROACH_OBJECT;
                    }
                }
                break;

            case APPROACH_OBJECT:
                {
                    if (current_dist_cm <= 5.0) {
                        ROS_INFO(">>> CONTACT. GRIPPING! <<<");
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
                    ROS_INFO("Lifted. Return Base to 0.0...");
                    mode_ = RETRACT_BASE;
                }
                break;

            // --- FASE TARUH (J2 KE 0.00) ---
            case RETRACT_BASE:
                {
                    // Target Place: J2 = 0.00
                    bool j2 = moveJoint(1, 0.0, speed_fast); 
                    if (j2) {
                        ROS_INFO("At Home (0.0). Resetting Arm...");
                        mode_ = RESET_ARM;
                    }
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
                if (moveJoint(2, 0.0, speed_fast)) {
                    ROS_INFO("At Place Point. Opening...");
                    mode_ = GRIP_OPEN;
                }
                break;

            case GRIP_OPEN:
                if (moveJoint(5, 0.0, speed_grip)) {
                    ROS_INFO("Done. Restart.");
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