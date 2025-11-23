#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <vector>
#include <cmath>
#include <iostream>

// SAFETY & HELPER 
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
    sensor_msgs::JointState js_;

    enum Mode {
        INIT_POSE,
        SCAN_J1_EXTEND,     // J1 Maju
        SCAN_J2_ROTATE,     // J2 Muter
        SCAN_J1_RETRACT,    // J1 Mundur
        CALCULATE_SYMMETRIC,
        MOVE_TO_PICK,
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

    // TARGET PICK (IK Lengan)
    //  Depan (X=0.2, Y=0.0) Harusnya kedeteksi pas J1 Maju
    // Samping (X=0.0, Y=0.2)  Harusnya kedeteksi pas J2 Muter
    // Belakang (X=-0.2, Y=0.0) Harusnya kedeteksi pas J2 Muter Selesai
    double target_pick_x = -0.22;  
    double target_pick_y =  0.00;  
    double target_j1_pick = 0.1;   

    // Dimensi Robot
    double L3 = 0.130; 
    double L4 = 0.115; 
    double L5 = 0.090; 

    std::vector<double> target_pose_; 

public:

    RobotScanner()
    {
        pub_ = nh_.advertise<sensor_msgs::JointState>("/joint_states", 10);
        
        js_.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint61"};
        js_.position = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        target_pose_.resize(6, 0.0);

        ROS_INFO(">>> ROBOT MODE: RETRACT SCAN TRIGGER <<<");
        ROS_INFO("Scan J1 Maju -> J2 Muter -> Scan J1 Mundur -> DETEKSI di 0.1");
        ros::Duration(2.0).sleep();
    }

    // SWITCH (J1 mentok depan)
    void handleSwitchTrigger() {
        ROS_INFO("[EVENT] Switch Clicked! Starting Rotation...");
        mode_ = SCAN_J2_ROTATE;
    }

    // SELESAI ROTASI (J2 mentok 3.14)
    void handleRotationDone() {
        ROS_INFO("[EVENT] Rotation Done. Starting Retract Scan (Mundur)...");
        mode_ = SCAN_J1_RETRACT; // Pindah ke mode mundur
    }

    // SENSOR DETEKSI (Saat J1 mundur sampai 0.1)
    void handleSensorTrigger() {
        ROS_INFO("[EVENT] Sensor Detected Object at J1=%.2f! Stopping...", js_.position[0]);
        mode_ = CALCULATE_SYMMETRIC;
    }

    // RUMUS SYMMETRIC BENDING
    bool calculateSymmetricBend(double x, double y) {
        
        // Target J1 diset sesuai lokasi temu sensor
        target_pose_[0] = target_j1_pick; 
        
        double R_target = std::sqrt(x*x + y*y);
        target_pose_[1] = std::abs(std::atan2(y, x));

        double R_needed = R_target - L3; 
        double a = 2.0 * L5;
        double b = L4;
        double c = -(R_needed + L5);

        double discriminant = b*b - 4.0*a*c;

        if (discriminant < 0) return false;

        double cos_theta = (-b + std::sqrt(discriminant)) / (2.0 * a);
        if (cos_theta > 1.0) cos_theta = 1.0;
        if (cos_theta < -1.0) cos_theta = -1.0;

        double theta = std::acos(cos_theta);

        ROS_INFO("Plan: J1=%.2f, J4&J5=%.2f", target_pose_[0], theta);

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
                    ROS_INFO("1. Ready. Scanning J1 Forward...");
                    mode_ = SCAN_J1_EXTEND;
                }
                break;

            case SCAN_J1_EXTEND:
                // Scan Maju sampai 0.267
                if (moveJoint(0, 0.267, speed_scan_j1)) { 
                    handleSwitchTrigger(); 
                }
                break;

            case SCAN_J2_ROTATE:
                // Putar sampai 3.142
                if (moveJoint(1, 3.142, speed_scan_j2)) {
                    //lanjut Scan Mundur dulu.
                    handleRotationDone();
                }
                break;

            case SCAN_J1_RETRACT:
                // Gerakkan J1 Mundur ke 0.00
                moveJoint(0, 0.0, speed_scan_j1);

                if (js_.position[0] <= (target_j1_pick + 0.005)) {
                    handleSensorTrigger();
                }
                break;

            case CALCULATE_SYMMETRIC:
                {
                    bool ok = calculateSymmetricBend(target_pick_x, target_pick_y);
                    if (ok) {
                        mode_ = MOVE_TO_PICK;
                    } else {
                        mode_ = INIT_POSE;
                    }
                }
                break;

            case MOVE_TO_PICK:
                {
                    // Gerakkan Arm mengambil (Curling)
                    // J1 akan berhenti tepat di 0.1 (karena target_pose_[0] = 0.1)
                    bool j1_done = moveJoint(0, target_pose_[0], speed_fast);
                    bool j2_done = moveJoint(1, target_pose_[1], speed_fast);
                    bool j3_done = moveJoint(2, target_pose_[2], speed_fast);
                    bool j4_done = moveJoint(3, target_pose_[3], speed_fast);
                    bool j5_done = moveJoint(4, target_pose_[4], speed_fast);
                    
                    if (j1_done && j2_done && j3_done && j4_done && j5_done) {
                        ROS_INFO("4. Pick Pose Reached. Gripping...");
                        mode_ = GRIP_CLOSE;
                    }
                }
                break;

            case GRIP_CLOSE:
                if (moveJoint(5, 1.571, speed_grip)) {
                    ROS_INFO("5. Gripped. Lifting J3...");
                    mode_ = LIFT_J3;
                }
                break;

            case LIFT_J3:
                if (moveJoint(2, 0.5, speed_fast)) {
                    ROS_INFO("6. Lifted. Retracting Base...");
                    mode_ = RETRACT_BASE;
                }
                break;

            case RETRACT_BASE:
                {
                    bool j1_done = moveJoint(0, 0.0, speed_return);
                    bool j2_done = moveJoint(1, 0.0, speed_fast);
                    if (j1_done && j2_done) {
                        ROS_INFO("7. Base Home. Resetting Arm...");
                        mode_ = RESET_ARM;
                    }
                }
                break;

            case RESET_ARM:
                {
                    bool j4_done = moveJoint(3, 0.0, speed_fast);
                    bool j5_done = moveJoint(4, 0.0, speed_fast);
                    if (j4_done && j5_done) {
                        ROS_INFO("8. Arm Straight. Lowering J3...");
                        mode_ = LOWER_J3;
                    }
                }
                break;

            case LOWER_J3:
                if (moveJoint(2, 0.0, speed_fast)) {
                    ROS_INFO("9. Place Point. Opening...");
                    mode_ = GRIP_OPEN;
                }
                break;

            case GRIP_OPEN:
                if (moveJoint(5, 0.0, speed_grip)) {
                    ROS_INFO("10. Done. Loop.");
                    mode_ = WAIT_LOOP;
                }
                break;

            case WAIT_LOOP:
                ros::Duration(1.0).sleep();
                mode_ = INIT_POSE; 
                break;
        }

        for(int i=2; i<=4; i++) {
            if(js_.position[i] < 0.0) js_.position[i] = 0.0;
        }

        js_.header.stamp = ros::Time::now();
        pub_.publish(js_);
    }

    void run()
    {
        ros::Rate rate(rate_hz);
        while (ros::ok())
        {
            update();
            ros::spinOnce();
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