//
// Created by alex on 18-12-8.
//
#include <opencv2/opencv.hpp>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <string>
#include <iostream>
#include <zconf.h>
#include <csignal>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <atomic>
#include "MvGmslCamera.h"
#include <fstream>
#include <chrono>
#include <sys/stat.h>
#include <unistd.h>
#include <iomanip>

// 添加激光雷达支持
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/PointCloud2.h>
#include <ros/ros.h>
#include <rosbag/bag.h>

// 添加IMU支持
#include <sensor_msgs/Imu.h>

using namespace std::chrono;
using std::string;

std::atomic<bool> exitRequested{false};
uint camera_num = 6; // 6个同步相机

struct sync_out_a_cfg_client_t stCameraCfgSend = {};

char dev_node[32] = "/dev/video0";
std::string camera_fmt_str = "UYVY";
std::string output_fmt_str = "BGRA32";
uint cam_w = 1920; // 相机分辨率1920x1536
uint cam_h = 1536;
uint out_w = 1920;
uint out_h = 1536;
uint64_t timestampbefore[8] = {0};
uint64_t LinuxGetFrameTimeBefore[8] = {0};
std::string g_camera_dev = "NONE";

// 数据结构
struct CameraData {
    cv::Mat image;
    uint64_t timestamp;
    int camera_id;
};

struct PointCloudData {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
    uint64_t timestamp;
};

struct IMUData {
    sensor_msgs::Imu::ConstPtr imu_msg;
    uint64_t timestamp;
};

// 全局队列和互斥锁
std::queue<CameraData> camera_queue;
std::queue<PointCloudData> pointcloud_queue;
std::queue<IMUData> imu_queue;

std::mutex camera_mutex;
std::mutex pointcloud_mutex;
std::mutex imu_mutex;

std::condition_variable camera_cv;
std::condition_variable pointcloud_cv;
std::condition_variable imu_cv;

const int MAX_QUEUE_SIZE = 100;

// 激光雷达全局变量
sensor_msgs::PointCloud2::ConstPtr latest_cloud_msg;
std::mutex cloud_mutex;
uint64_t last_lidar_time = 0;
bool lidar_data_ready = false;

// IMU全局变量
sensor_msgs::Imu::ConstPtr latest_imu_msg;
std::mutex imu_mutex_global;
uint64_t last_imu_time = 0;
bool imu_data_ready = false;

void handler(int) {
    std::cout << "Will exit..." << std::endl;
    exitRequested = true;
}

void CheckTimeStampLog(uint64_t timestamp, uint8_t camera_no) {
    char buffer[256] = {0};
    struct timeval cur_time;

    uint64_t LinuxGotFrameTime{};
    uint64_t LinuxGotFrameInterval{};

    uint64_t time_interval{};

    uint64_t FrameInterval = 0;
    uint64_t FrameTransferDelay{};

    FILE * FileNode = NULL;
    char LogFileName[100] = {0};

    if(0 == timestamp)
    {
        if( atoi(getenv("CHECK_TIME_VERBOSE")) ) {
            printf("Warning ! Invalid timestamp value : 0 \n");
        }
        return;
    }

    //get UTC time (ms)
    gettimeofday(&cur_time, NULL);
    LinuxGotFrameTime = cur_time.tv_sec * 1000000000 + cur_time.tv_usec * 1000;

    FrameInterval = timestamp - timestampbefore[camera_no];

    LinuxGotFrameInterval = LinuxGotFrameTime - LinuxGetFrameTimeBefore[camera_no];
    LinuxGetFrameTimeBefore[camera_no] = LinuxGotFrameTime;

    FrameTransferDelay = LinuxGotFrameTime - timestamp;

    if(stCameraCfgSend.sync_freq != 0) {
        time_interval = 1000000000 / stCameraCfgSend.sync_freq;
    } else {
        time_interval = 1000000000 / stCameraCfgSend.async_freq;
    }

    if(timestampbefore[camera_no] == 0) { //first frame
        FrameInterval =  time_interval;
        LinuxGotFrameInterval = time_interval;
    }

    timestampbefore[camera_no] = timestamp;

    if(((FrameInterval > (time_interval + 12000000) || FrameInterval < (time_interval - 12000000))) || (FrameInterval == 0))
    {
        sprintf(LogFileName, "/tmp/cameras_sdk_demo_video%d.log",camera_no);
        FileNode = fopen(LogFileName, "a+");

        sprintf(buffer, "Timestamp : %ld FrameInterval : %ld FrameTransferDelay : %ld LinuxGotFrameTime : %ld LinuxGotFrameInterval : %ld\n",
            timestamp, FrameInterval, FrameTransferDelay, LinuxGotFrameTime, LinuxGotFrameInterval);

        fwrite(buffer, sizeof(char), strlen(buffer), FileNode);
        fflush(FileNode);
        fclose(FileNode);
    }

    if(atoi(getenv("CHECK_TIME")))
    {
        printf("Timestamp(trigger): %ld ns, FrameInterval(trigger): %ld ms, FrameTransferDelay(ImageAcquisiton): %ld ms, LinuxGotFrameTimestamp: %ld ms, LinuxGotFrameInterval: %ld ms\n",
        timestamp,                   FrameInterval/1000000,           FrameTransferDelay/1000000,         LinuxGotFrameTime/1000000,         LinuxGotFrameInterval/1000000);
    }
}

static void print_usage(void) {
    printf("\n\tUsage: example [OPTIONS]\n\n"
           "\tExample: \n"
           "\t./cameras_sdk_demo -d /dev/video0 -s 1280x720\n\n"
           "\tSupported options:\n"
           "\t-d\t\tSet V4l2 video device node\n"
           "\t-m\t\tSet V4l2 video num\n"
           "\t-s\t\tSet output resolution of video device\n"
           "\t-n\t\tSet sync and async camera no. for example: [-n 2-4] the forward one is sync cameras no 2,the after one is async cameras no 4 (8 sync cameras is setted by default.like [-n 8-0])\n"
           "\t-r\t\tSet sync and async camera freq for example: [-r 30-20] the forward one is sync cameras freq 30,the after one is async cameras freq 20(sync freq 30 is setted by default.like [-r 30-0]) \n"
           "\t-b\t\tSet which cameras you want to trigger.example: [-b 0x0f-0xf0] the forward one is sync cameras which you want trigger,the after one is async cameras which you want trigger(all 8 cameras is setted sync model by default.like[-b 0xff-0])\n"
           "\t-p\t\tSet async cameras is triggered at which angle in a circle,not set by default.\n"
           "\t-c\t\tEnter the name of the camera that requires frame counting .example:isx031\n"
           "\t-h\t\tPrint this usage\n\n"
           "\tNOTE: It runs infinitely until you terminate it with <ctrl+c>\n");
}

static bool parse_cmdline(int argc, char **argv) {
    int c;
    unsigned int tmp_w;
    unsigned int tmp_h;

    int sync_camera_bit_draw = 0,async_camera_bit_draw = 0;

    if (argc < 2) {
        print_usage();
        exit(EXIT_SUCCESS);
    }

    while ((c = getopt(argc, argv, "d:s:r:n:b:f:p:m:c:h")) != -1) {
        switch (c) {
            case 'd':
                strcpy(dev_node, optarg);
                break;
            case 's':
                if (sscanf(optarg, "%dx%d",
                           &tmp_w, &tmp_h) != 2) {
                    return false;
                }
                cam_w = tmp_w;
                cam_h = tmp_h;
                break;
                case 'f':
                camera_fmt_str = optarg;
                break;
            case 'm':
                camera_num = strtol(optarg, NULL, 10);
                break;
            case 'r':
                if (sscanf(optarg, "%hhu-%hhu",&stCameraCfgSend.sync_freq, &stCameraCfgSend.async_freq) != 2) {
                   print_usage();
                    return false;
                }
                printf("sync_freq : %d async_freq:%d\n",stCameraCfgSend.sync_freq,stCameraCfgSend.async_freq);
                break;
            case 'n':
                if (sscanf(optarg, "%hhu-%hhu",&stCameraCfgSend.sync_camera_num, &stCameraCfgSend.async_camera_num) != 2) {
                   print_usage();
                    return false;
                }
                           printf("sync_camera_num : %d async_camera_num:%d\n",(stCameraCfgSend.sync_camera_num),(stCameraCfgSend.async_camera_num));
                break;
            case 'b':
                if (sscanf(optarg, "%x-%x",&sync_camera_bit_draw, &async_camera_bit_draw) != 2) {
                   print_usage();
                   return false;
                }
                   stCameraCfgSend.sync_camera_bit_draw = (unsigned char)sync_camera_bit_draw;
                   stCameraCfgSend.async_camera_bit_draw = (unsigned char)async_camera_bit_draw;
                   printf("sync_camera_bit_draw : %d async_camera_bit_draw:%d\n",stCameraCfgSend.sync_camera_bit_draw,stCameraCfgSend.async_camera_bit_draw);
                break;
           case 'p':
               if (sscanf(optarg, "%hhu-%hhu-%hhu-%hhu-%hhu-%hhu-%hhu-%hhu",
                          &stCameraCfgSend.async_camera_pos[0], &stCameraCfgSend.async_camera_pos[1],&stCameraCfgSend.async_camera_pos[2],
                          &stCameraCfgSend.async_camera_pos[3],&stCameraCfgSend.async_camera_pos[4],&stCameraCfgSend.async_camera_pos[5]
                          ,&stCameraCfgSend.async_camera_pos[6],&stCameraCfgSend.async_camera_pos[7]) != 8) {
                   print_usage();
                   return false;
               }
                  printf("pos:[0]:%hhu [1]:%hhu [2]:%hhu [3]:%hhu [4]:%hhu [5]:%hhu [6]:%hhu [7]:%hhu \n",stCameraCfgSend.async_camera_pos[0],stCameraCfgSend.async_camera_pos[1],stCameraCfgSend.async_camera_pos[2],
                  stCameraCfgSend.async_camera_pos[3],stCameraCfgSend.async_camera_pos[4],stCameraCfgSend.async_camera_pos[5],stCameraCfgSend.async_camera_pos[6],stCameraCfgSend.async_camera_pos[7]);
               break;
            case 'c':
                g_camera_dev = optarg;
                break;
            case 'h':
                print_usage();
                exit(EXIT_SUCCESS);
                break;
            default:
                print_usage();
                return false;
        }
    }
    return true;
}

// 激光雷达回调函数
void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(cloud_mutex);
    latest_cloud_msg = msg;
    lidar_data_ready = true;
}

// IMU回调函数
void imuCallback(const sensor_msgs::Imu::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(imu_mutex_global);
    latest_imu_msg = msg;
    imu_data_ready = true;
}

// 获取当前时间字符串（用于IMU文件名）
std::string getCurrentTimeString() {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto tm = *std::localtime(&time_t);
    
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y%m%d_%H%M%S");
    return oss.str();
}

// 相机采集线程
void cameraCaptureThread(miivii::MvGmslCamera& mvcam, camera_context_t ctx[]) {
    uint8_t *outbuf[camera_num];
    cv::Mat imgbuf[camera_num];
    uint64_t image_timestamps[camera_num];
    
    std::cout << "Camera capture thread started" << std::endl;
    
    while (!exitRequested) {
        for (uint32_t i = 0; i < camera_num; i++) {
            if (mvcam.GetImagePtr(outbuf, image_timestamps[i], static_cast<uint8_t>(i), g_camera_dev)) {
                CheckTimeStampLog(image_timestamps[i], i);
                
                // 根据输出格式创建OpenCV Mat
                if (ctx[i].output_fmt_str == "UYVY") {
                    imgbuf[i] = cv::Mat(ctx[i].out_h, ctx[i].out_w, CV_8UC2, outbuf[i]);
                    cv::cvtColor(imgbuf[i], imgbuf[i], cv::COLOR_YUV2BGR_UYVY);
                } else if (ctx[i].output_fmt_str == "ABGR32") {
                    imgbuf[i] = cv::Mat(ctx[i].out_h, ctx[i].out_w, CV_8UC4, outbuf[i]);
                    cv::cvtColor(imgbuf[i], imgbuf[i], cv::COLOR_RGBA2BGR);
                } else if (ctx[i].output_fmt_str == "BGRA32") {
                    imgbuf[i] = cv::Mat(ctx[i].out_h, ctx[i].out_w, CV_8UC4, outbuf[i]);
                    cv::cvtColor(imgbuf[i], imgbuf[i], cv::COLOR_BGRA2BGR);
                } else {
                    imgbuf[i] = cv::Mat(ctx[i].out_h, ctx[i].out_w, CV_8UC3, outbuf[i]);
                }
                
                // 创建相机数据
                CameraData data;
                data.image = imgbuf[i].clone(); // 深拷贝图像
                data.timestamp = image_timestamps[i];
                data.camera_id = i;
                
                // 添加到队列
                {
                    std::lock_guard<std::mutex> lock(camera_mutex);
                    if (camera_queue.size() < MAX_QUEUE_SIZE) {
                        camera_queue.push(data);
                    }
                }
                camera_cv.notify_one();
            }
        }
        
        // 控制采集频率
        std::this_thread::sleep_for(std::chrono::milliseconds(33)); // ~30Hz
    }
    
    std::cout << "Camera capture thread stopped" << std::endl;
}

// 相机存储线程
void cameraStorageThread() {
    std::cout << "Camera storage thread started" << std::endl;
    
    while (!exitRequested) {
        CameraData data;
        bool has_data = false;
        
        {
            std::unique_lock<std::mutex> lock(camera_mutex);
            if (camera_cv.wait_for(lock, std::chrono::milliseconds(100), 
                []{ return !camera_queue.empty() || exitRequested; })) {
                if (!camera_queue.empty()) {
                    data = camera_queue.front();
                    camera_queue.pop();
                    has_data = true;
                }
            }
        }
        
        if (has_data) {
            // 保存图像
            std::string img_filename = "./image/camera_" + std::to_string(data.camera_id) + 
                                     "/camera_" + std::to_string(data.camera_id) + "_" + 
                                     std::to_string(data.timestamp) + ".jpg";
            cv::imwrite(img_filename, data.image);
            
            std::cout << "Saved camera " << data.camera_id << " image: " << img_filename << std::endl;
        }
    }
    
    std::cout << "Camera storage thread stopped" << std::endl;
}

// 点云采集线程
void pointcloudCaptureThread() {
    std::cout << "Pointcloud capture thread started" << std::endl;
    
    auto last_capture_time = std::chrono::steady_clock::now();
    const std::chrono::milliseconds capture_interval(300); // 300ms = 0.3秒
    
    while (!exitRequested) {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_capture_time);
        
        if (elapsed >= capture_interval) {
            last_capture_time = now;
            
            sensor_msgs::PointCloud2::ConstPtr cloud_msg;
            uint64_t lidar_timestamp = 0;
            
            {
                std::lock_guard<std::mutex> lock(cloud_mutex);
                if (lidar_data_ready && latest_cloud_msg) {
                    cloud_msg = latest_cloud_msg;
                    lidar_timestamp = cloud_msg->header.stamp.toNSec();
                    lidar_data_ready = false;
                }
            }
            
            if (cloud_msg && lidar_timestamp != 0) {
                // 转换点云数据
                pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
                pcl::fromROSMsg(*cloud_msg, *cloud);
                
                PointCloudData data;
                data.cloud = cloud;
                data.timestamp = lidar_timestamp;
                
                // 添加到队列
                {
                    std::lock_guard<std::mutex> lock(pointcloud_mutex);
                    if (pointcloud_queue.size() < MAX_QUEUE_SIZE) {
                        pointcloud_queue.push(data);
                    }
                }
                pointcloud_cv.notify_one();
            }
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    std::cout << "Pointcloud capture thread stopped" << std::endl;
}

// 点云存储线程
void pointcloudStorageThread() {
    std::cout << "Pointcloud storage thread started" << std::endl;
    while (!exitRequested) {
        PointCloudData data;
        bool has_data = false;
        
        {
            std::unique_lock<std::mutex> lock(pointcloud_mutex);
            if (pointcloud_cv.wait_for(lock, std::chrono::milliseconds(100), 
                []{ return !pointcloud_queue.empty() || exitRequested; })) {
                if (!pointcloud_queue.empty()) {
                    data = pointcloud_queue.front();
                    pointcloud_queue.pop();
                    has_data = true;
                }
            }
        }
        
        if (has_data) {
            // 保存点云数据
            std::string pc_filename = "./pointcloud/lidar_" + std::to_string(data.timestamp) + ".pcd";
            pcl::io::savePCDFileBinary(pc_filename, *data.cloud);
            std::cout << "Saved point cloud: " << pc_filename << std::endl;
        }
    }
    
    std::cout << "Pointcloud storage thread stopped" << std::endl;
}

// IMU采集线程
void imuCaptureThread() {
    std::cout << "IMU capture thread started" << std::endl;
    
    while (!exitRequested) {
        sensor_msgs::Imu::ConstPtr imu_msg;
        uint64_t imu_timestamp = 0;
        
        {
            std::lock_guard<std::mutex> lock(imu_mutex_global);
            if (imu_data_ready && latest_imu_msg) {
                imu_msg = latest_imu_msg;
                imu_timestamp = imu_msg->header.stamp.toNSec();
                imu_data_ready = false;
            }
        }
        
        if (imu_msg && imu_timestamp != 0) {
            IMUData data;
            data.imu_msg = imu_msg;
            data.timestamp = imu_timestamp;
            
            // 添加到队列
            {
                std::lock_guard<std::mutex> lock(imu_mutex);
                if (imu_queue.size() < MAX_QUEUE_SIZE) {
                    imu_queue.push(data);
                }
            }
            imu_cv.notify_one();
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    std::cout << "IMU capture thread stopped" << std::endl;
}

// IMU存储线程
void imuStorageThread() {
    std::cout << "IMU storage thread started" << std::endl;
    
    // 创建IMU CSV文件
    std::string imu_filename = "./imu/" + getCurrentTimeString() + "_imu.csv";
    std::ofstream imu_file(imu_filename);
    
    if (!imu_file.is_open()) {
        std::cerr << "Failed to open IMU file: " << imu_filename << std::endl;
        return;
    }
    
    // 写入CSV头部
    imu_file << "timestamp,orientation_x,orientation_y,orientation_z,orientation_w,";
    imu_file << "angular_velocity_x,angular_velocity_y,angular_velocity_z,";
    imu_file << "linear_acceleration_x,linear_acceleration_y,linear_acceleration_z\n";
    imu_file.flush();
    
    while (!exitRequested) {
        IMUData data;
        bool has_data = false;
        
        {
            std::unique_lock<std::mutex> lock(imu_mutex);
            if (imu_cv.wait_for(lock, std::chrono::milliseconds(100), 
                []{ return !imu_queue.empty() || exitRequested; })) {
                if (!imu_queue.empty()) {
                    data = imu_queue.front();
                    imu_queue.pop();
                    has_data = true;
                }
            }
        }
        
        if (has_data && imu_file.is_open()) {
            // 写入IMU数据到CSV
            const auto& imu_msg = data.imu_msg;
            imu_file << data.timestamp << ",";
            imu_file << imu_msg->orientation.x << "," << imu_msg->orientation.y << "," 
                     << imu_msg->orientation.z << "," << imu_msg->orientation.w << ",";
            imu_file << imu_msg->angular_velocity.x << "," << imu_msg->angular_velocity.y << "," 
                     << imu_msg->angular_velocity.z << ",";
            imu_file << imu_msg->linear_acceleration.x << "," << imu_msg->linear_acceleration.y << "," 
                     << imu_msg->linear_acceleration.z << "\n";
            imu_file.flush();
            
            std::cout << "Saved IMU data to: " << imu_filename << std::endl;
        }
    }
    
    if (imu_file.is_open()) {
        imu_file.close();
    }
    
    std::cout << "IMU storage thread stopped" << std::endl;
}

int main(int argc, char *argv[]) {
    // 设置相机参数为6个同步相机
    camera_num = 6;
    cam_w = 1920;
    cam_h = 1536;
    out_w = 1920;
    out_h = 1536;
    
    stCameraCfgSend.async_camera_num = 0;
    stCameraCfgSend.async_freq = 0;
    stCameraCfgSend.async_camera_bit_draw = 0;
    stCameraCfgSend.sync_camera_num = 6;
    stCameraCfgSend.sync_freq = 30;
    stCameraCfgSend.sync_camera_bit_draw = 0xff;

    if (!parse_cmdline(argc, argv)) {
        return -1;
    }
    
    char dev_node_tmp = dev_node[10];
    camera_context_t ctx[8] = {};
    for(int i = 0; i < camera_num; i++){
        dev_node[10] = dev_node_tmp + i;
        ctx[i].dev_node = dev_node;
        ctx[i].camera_fmt_str = camera_fmt_str;
        ctx[i].output_fmt_str = output_fmt_str;
        ctx[i].cam_w = cam_w;
        ctx[i].cam_h = cam_h;
        ctx[i].out_w = out_w;
        ctx[i].out_h = out_h;
    }
    
    miivii::MvGmslCamera mvcam(ctx, camera_num, stCameraCfgSend);

    // 创建存储目录
    for (uint32_t i = 0; i < camera_num; i++) {
        std::string dir = "./image/camera_" + std::to_string(i);
        if(access(dir.c_str(), F_OK) ){
            mkdir(dir.c_str(), 0777);
        }
    }
    
    std::string pc_dir = "./pointcloud";
    if(access(pc_dir.c_str(), F_OK) ){
        mkdir(pc_dir.c_str(), 0777);
    }
    
    std::string imu_dir = "./imu";
    if(access(imu_dir.c_str(), F_OK) ){
        mkdir(imu_dir.c_str(), 0777);
    }

    // 初始化ROS节点
    ros::init(argc, argv, "multisensor_capture");
    ros::NodeHandle nh;
    
    // 订阅激光雷达话题
    ros::Subscriber lidar_sub = nh.subscribe<sensor_msgs::PointCloud2>("/rslidar_points", 1, cloudCallback);
    
    // 订阅IMU话题
    ros::Subscriber imu_sub = nh.subscribe<sensor_msgs::Imu>("/imu/data", 10, imuCallback);
    
    ros::AsyncSpinner spinner(2);
    spinner.start();

    signal(SIGINT, &handler);

    // 启动所有线程
    std::thread camera_capture_thread(cameraCaptureThread, std::ref(mvcam), std::ref(ctx));
    std::thread camera_storage_thread(cameraStorageThread);
    std::thread pointcloud_capture_thread(pointcloudCaptureThread);
    std::thread pointcloud_storage_thread(pointcloudStorageThread);
    std::thread imu_capture_thread(imuCaptureThread);
    std::thread imu_storage_thread(imuStorageThread);

    std::cout << "All capture threads started. Press Ctrl+C to stop." << std::endl;

    // 主循环等待退出信号
    while (!exitRequested && ros::ok()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // 等待所有线程结束
    camera_capture_thread.join();
    camera_storage_thread.join();
    pointcloud_capture_thread.join();
    pointcloud_storage_thread.join();
    imu_capture_thread.join();
    imu_storage_thread.join();

    spinner.stop();
    std::cout << "Capture module shutdown successfully." << std::endl;
    return 0;
}