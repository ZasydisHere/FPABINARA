#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <iostream>
#include <vector>
#include <string>

// Tampilkan Menu
void showStatus(const std::vector<double>& pos) {
    std::cout << "\n================ ROBOT JOINT TESTER ================\n";
    std::cout << "Current Position (Radians):\n";
    std::cout << "[0] Joint 1 (Slide): " << pos[0] << "\n";
    std::cout << "[1] Joint 2 (Base) : " << pos[1] << "\n";
    std::cout << "[2] Joint 3 (Shldr): " << pos[2] << "\n";
    std::cout << "[3] Joint 4 (Elbow): " << pos[3] << "\n";
    std::cout << "[4] Joint 5 (Wrist): " << pos[4] << "\n";
    std::cout << "[5] Gripper        : " << pos[5] << "\n";
    std::cout << "----------------------------------------------------\n";
    std::cout << "Ketik 'nomor_joint' <spasi> 'sudut_radian' lalu ENTER\n";
    std::cout << "Contoh: 2 1.57  (Untuk gerakkan Joint 3 ke 90 derajat)\n";
    std::cout << "Ketik '9 0' untuk RESET semua ke 0.0\n";
    std::cout << "Input Command: ";
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "joint_tester_node");
    ros::NodeHandle nh;
    
    // Publisher ke topik joint_states
    ros::Publisher pub = nh.advertise<sensor_msgs::JointState>("/joint_states", 10);
    
    sensor_msgs::JointState js;
    js.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint61"};
    js.position = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    ros::Rate rate(10); // 10 Hz

    // Async spinner agar ROS tetap hidup saat menunggu input cin
    ros::AsyncSpinner spinner(1);
    spinner.start();

    int joint_idx;
    double angle_val;

    while (ros::ok()) {
        // 1. Tampilkan Status & Minta Input
        showStatus(js.position);

        // 2. Ambil Input dari Keyboard
        if (std::cin >> joint_idx >> angle_val) {
            
            // Cek Input Reset
            if (joint_idx == 9) {
                js.position = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
                std::cout << ">>> RESET ALL JOINTS TO 0.0 <<<\n";
            }
            // Cek Input Valid
            else if (joint_idx >= 0 && joint_idx <= 5) {
                js.position[joint_idx] = angle_val;
                std::cout << ">>> SET Joint " << joint_idx << " to " << angle_val << " rad <<<\n";
            } 
            else {
                std::cout << "!!! INDEX SALAH! Masukkan 0-5 !!!\n";
            }

            // 3. Publish Data Terbaru
            js.header.stamp = ros::Time::now();
            pub.publish(js);
            
            // Beri jeda sedikit
            ros::Duration(0.1).sleep();
        } 
        else {
            // Clear error jika input bukan angka
            std::cin.clear();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
    }

    return 0;
}