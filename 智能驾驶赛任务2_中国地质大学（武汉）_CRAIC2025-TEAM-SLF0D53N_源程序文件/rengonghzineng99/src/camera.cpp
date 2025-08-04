/*
 * @Author: ilikara 3435193369@qq.com
 * @Date: 2025-03-22 08:10:58
 * @LastEditors: ilikara 3435193369@qq.com
 * @LastEditTime: 2025-04-12 11:35:16
 * @FilePath: /smartcar/src/camera.cpp
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "camera.h"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include "PIDController.h"
#include "PwmController.h"
#include "frame_buffer.h"
#include "global.h"
#include "vl53l0x.h"
#include "wonderEcho.h"
#include "control.h"
#include <image_cv.h>

cv::VideoCapture cap;

int screenWidth, screenHeight;
int newWidth, newHeight;
int fb;
double error1 = 0;
// 创建帧缓冲区
uint16_t *fb_buffer;
PwmController servo(1, 0);

bool cross_mark = 0;
bool range_mark = 0;

#define calc_scale 1

int CameraInit(uint8_t camera_id, double dest_fps, int width, int height)
{
    // servo.setPeriod(3000000);
    // servo.setDutyCycle(servo_mid);
    // servo.enable();

    // 打开帧缓冲区设备
    fb = open("/dev/fb0", O_RDWR);
    if (fb == -1)
    {
        std::cerr << "无法打开帧缓冲区设备" << std::endl;
        return -1;
    }

    // 获取帧缓冲区设备信息
    struct fb_var_screeninfo vinfo;
    if (ioctl(fb, FBIOGET_VSCREENINFO, &vinfo) == -1)
    {
        std::cerr << "无法获取帧缓冲区信息" << std::endl;
        close(fb);
        return -1;
    }

    // 动态设置屏幕分辨率
    screenWidth = vinfo.xres;
    screenHeight = vinfo.yres;

    // 计算帧缓冲区大小
    size_t fb_size = vinfo.yres_virtual * vinfo.xres_virtual * vinfo.bits_per_pixel / 8;

    // 使用 mmap 映射帧缓冲区到内存
    fb_buffer = (uint16_t *)mmap(NULL, fb_size, PROT_READ | PROT_WRITE, MAP_SHARED, fb, 0);
    if (fb_buffer == MAP_FAILED)
    {
        std::cerr << "无法映射帧缓冲区到内存" << std::endl;
        close(fb);
        return -1;
    }

    // 打开默认摄像头（设备编号 0）
    cap.open(camera_id, cv::CAP_V4L2);

    // 检查摄像头是否成功打开
    if (!cap.isOpened())
    {
        printf("无法打开摄像头\n");
        munmap(fb_buffer, fb_size);
        close(fb);
        return -1;
    }

    cap.set(cv::CAP_PROP_FRAME_WIDTH, width);                                  // 宽度
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);                                // 高度
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G')); // 视频流格式
    // cap.set(cv::CAP_PROP_AUTO_EXPOSURE, -1);                                   // 设置自动曝光

    // 获取摄像头实际分辨率
    int cameraWidth = cap.get(cv::CAP_PROP_FRAME_WIDTH);
    int cameraHeight = cap.get(cv::CAP_PROP_FRAME_HEIGHT);
    printf("摄像头分辨率: %d x %d\n", cameraWidth, cameraHeight);

    // 计算 newWidth 和 newHeight，确保图像适应屏幕
    double widthRatio = static_cast<double>(screenWidth) / cameraWidth;
    double heightRatio = static_cast<double>(screenHeight) / cameraHeight;
    double scale = std::min(widthRatio, heightRatio); // 选择较小的比例，确保图像不超出屏幕

    newWidth = static_cast<int>(cameraWidth * scale);
    newHeight = static_cast<int>(cameraHeight * scale);
    printf("自适应分辨率: %d x %d\n", newWidth, newHeight);

    // 计算帧率
    double fps = cap.get(cv::CAP_PROP_FPS);
    printf("Camera fps:%lf\n", fps);

    line_tracking_width = newWidth / calc_scale;
    line_tracking_height = newHeight / calc_scale;

    // 计算每帧的延迟时间（ms）
    return static_cast<int>(1000.0 / std::min(fps, dest_fps));
}

void cameraDeInit(void)
{
    cap.release();

    // 获取帧缓冲区设备信息
    struct fb_var_screeninfo vinfo;
    if (ioctl(fb, FBIOGET_VSCREENINFO, &vinfo) == -1)
    {
        std::cerr << "无法获取帧缓冲区信息" << std::endl;
    }
    else
    {
        // 计算帧缓冲区大小
        size_t fb_size = vinfo.yres_virtual * vinfo.xres_virtual * vinfo.bits_per_pixel / 8;

        // 取消映射
        munmap(fb_buffer, fb_size);
    }

    close(fb);
}

int saved_frame_count = 0;
bool saveCameraImage(cv::Mat frame, const std::string &directory)
{
    if (frame.empty())
    {
        std::cerr << "Save Error: Frame is empty." << std::endl;
        return 0;
    }

    // 构建文件名
    std::ostringstream filename;
    filename << directory << "/image_" << std::setw(5) << std::setfill('0') << saved_frame_count << ".jpg";

    saved_frame_count++;
    // 保存图像
    return cv::imwrite(filename.str(), frame);
}

std::mutex frameMutex;
cv::Mat pubframe;
// cv::Mat outputframe;
bool streamCaptureRunning;
void streamCapture(void)
{
    cv::Mat frame;
    while (streamCaptureRunning)
    {
        cap.read(frame);
        frameMutex.lock();
        pubframe = frame;
        // cv::resize(frame, outputframe, cv::Size(line_tracking_width, line_tracking_height));
        frameMutex.unlock();
    }
    return;
}
int zebra = 0; // 斑马线检测标志
int zebra1 = 0;
int zebra_count = 0; // 斑马线检测计数
int zebra_go = 1;    // 斑马线检测通过标志
bool detectCrosswalk(const cv::Mat &frame)
{
    if (frame.empty())
        return false;

    // 转换为HSV
    cv::Mat hsv;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

    // 白色掩膜提取（斑马线）
    cv::Mat mask_white;
    cv::inRange(hsv, cv::Scalar(0, 0, 200), cv::Scalar(180, 50, 255), mask_white);

    // 闭运算去除噪声
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
    cv::morphologyEx(mask_white, mask_white, cv::MORPH_CLOSE, kernel);

    // 轮廓提取
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask_white, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    int stripe_count = 0;

    for (const auto &contour : contours)
    {
        cv::Rect rect = cv::boundingRect(contour);
        double aspect_ratio = static_cast<double>(rect.width) / rect.height;
        double area = cv::contourArea(contour);

        if (area > 1000 && area < 100000 && aspect_ratio > 0.2 && aspect_ratio < 5.0)
        {
            stripe_count++;
        }
    }

    if (stripe_count >= 5)
    {
        zebra = 1;
        zebra_go = 0;
        std::cout << "检测到斑马线，停车3s" << std::endl;
        wonderEchoSend(0xff, 0x01);
    }

    return stripe_count >= 5;
}
int err_sum(int foresee)
{
    int sum_error = 0;
    int count = 10;
    int true_count = 0;
    for (int i = 0; i < count; i++)
    {
        if (mid_line[foresee + i] != -1)
        {
            sum_error += mid_line[foresee + i];
            true_count++;
        }
    }
    if (true_count == 0)
    {
        std::cerr << "Error: No valid mid_line data found." << std::endl;
        return 0; // 避免除以零
    }
    return sum_error / true_count;
}
PIDController ServoControl(1.0, 0.0, 2.0, 0.0, POSITION, 1250000);
int CameraHandler(void)
{
    float Kp = 4000.0;
    float Kd = 100.0;
    float Kp2 = 10;
    float last_error = 0;
    cv::Mat resizedFrame;
    int jumpThreshold = 5;
    int platformLength = 5;
    frameMutex.lock();
    raw_frame = pubframe;
    frameMutex.unlock();

    if (raw_frame.empty()) // 检查是否成功捕获图像
    {
        printf("无法捕获图像\n");
        return -1;
    }

    { // 图像计算

        image_main();

        for (int i = 30; i < line_tracking_height - platformLength * 2; ++i)
        {
            int diff1 = mid_line[i + 1] - mid_line[i];

            // Step 1: 检查x突然增加
            if (diff1 < -jumpThreshold)
            {
                int jumpUpX = mid_line[i + 1];

                // Step 2: 检查后面 platformLength 行是否维持高值
                bool isPlatform = true;
                for (int j = 1; j <= platformLength + 1; ++j)
                {
                    if (std::abs(mid_line[i + j] - jumpUpX) > 5)
                    { // 容许少量抖动
                        isPlatform = false;
                        break;
                    }
                }

                if (isPlatform)
                {
                    // Step 3: 检查后续是否x突然减小
                    int dropIdx = i + platformLength + 10;
                    if (dropIdx >= line_tracking_height)
                    {
                        dropIdx = line_tracking_height - 1; // 确保不越界
                    }
                    int diff2 = mid_line[dropIdx] - jumpUpX;
                    if (diff2 > jumpThreshold)
                    {
                        std::cout << "Obstacle detected between rows " << i << " and " << dropIdx + 1 << std::endl;
                        zebra = 1;
                        zebra_go = 0;
                        wonderEchoSend(0xff, 0x01);
                    }
                }
            }
        }
    }
    std::cerr << "flag:" << readFlag(start_file) << std::endl;

    if (readFlag(saveImg_file))
    {
        if (saveCameraImage(binarizedFrame, "./image"))
        {
            printf("图像%d已保存\n", saved_frame_count);
        }
        else
        {
            printf("图像保存失败\n");
            return -1;
        }
    }
    int foresee = 72; // 8.2 67  8.5 69 8.8 72  70

    cout << "startline:" << startline << endl;
    // int error = err_sum(foresee);
    for (int i = foresee; i < foresee + 20; i++)
    {
        if (mid_line[i] != -1)
        {
            foresee = i;
            break;
        }
    }
    if (1)
    {

        if (mid_line[foresee] != 255)
        {
            // std::cerr<<"mid_line:"<<mid_line[foresee]<<std::endl;//foresee = 70
            // ServoControl.setPID(kp, ki, kd);
            // double servoduty = -ServoControl.update(mid_line[foresee / calc_scale] * calc_scale - newWidth / 2.0);
            // std::cout << PID_rotate.load() << std::endl;
            // servoduty = std::clamp(servoduty, -5.0, 5.0);
            // double servoduty_ns = (servoduty) / 100 * servo.readPeriod() + servo_mid;
            // std::cerr<<"flag:"<<readFlag(start_file)<<endl;
            // double error = 80 - mid_line[foresee];
            double error = 80 - err_sum(foresee);
            error1 = 80 - err_sum(foresee);
            if (error > 55)
            {
                Kp = 2400; // 2500
                // 1200
                // Kp2 = ;
            }
            else if (error > 45)
            {
                Kp = 2300; // 2500
                // 1200
                // Kp2 = ;
            }

            else if (error < -55)
            {
                Kp = 2400; // 2300
                Kp2 = 6.5;
                // 1200
                // Kp2 = ;
            }
            else if (error < -40)
            {
                Kp = 2700; // 2600
                Kp2 = 7.5;
                // 1200
                // Kp2 = ;
            }
            else if (error < -30) // you
            {
                Kp = 2600; // 3200
                // 2600
            }
            else if (error > 30)
            {
                Kp = 2800; // 3000
                // 2600
            }
            else if (error < -20)
            {
                Kp = 2800; // 3100
                // 2600
            }
            else if (error > 20)
            {
                Kp = 2000; // 2200
                // 2200
            }
            else if (error < -10)
            {
                Kp = 1600; // 2200
                // 2600
            }
            else if (error > 10)
            {
                Kp = 1600; // 1800
                // 2600
            }
            else
            {
                Kp = 2200;
                // 2600
            }
            std::cout << "error" << error << endl;
            // double delta_servoduty = Kp * (error) + Kd * (error-last_error);
            double delta_servoduty = error * (Kp + abs(error) * Kp2) + (error - last_error) * Kd;
            double servoduty = 1550000.0 + delta_servoduty;
            double duty = std::clamp(servoduty, 1320000.0, 1740000.0);
            ServoPWM.SetDutyCycle(duty);
            last_error = error;
        }
    }
    else
    {
        ServoPWM.SetDutyCycle(1530000);
    }

    // 显示图片
    // if (readFlag(showImg_file))
    if (0)
    {
        cv::Mat fbImage(screenHeight, screenWidth, CV_8UC3, cv::Scalar(0, 0, 0));

        // 缩放视频到新尺寸
        cv::resize(binarizedFrame, resizedFrame, cv::Size(newWidth, newHeight));
        // 将单通道的二值化图像转换为三通道的彩色图像
        cv::Mat coloredResizedFrame;
        cv::cvtColor(resizedFrame, coloredResizedFrame, cv::COLOR_GRAY2BGR); // 转换为彩色图像

        // 将缩放后的图像居中放置在帧缓冲区图像中，填充黑色边框
        fbImage.setTo(cv::Scalar(0, 0, 0)); // 清空缓冲区（填充黑色）
        cv::Rect roi((screenWidth - newWidth) / 2, (screenHeight - newHeight) / 2, newWidth, newHeight);
        coloredResizedFrame.copyTo(fbImage(roi));

        // 绘制左右边界线和中线
        int scaledLeftX, scaledRightX, scaledMidX, scaledY;

        for (int y = 1; y < line_tracking_height; y++)
        {
            // 根据缩放比例调整X坐标
            scaledLeftX = static_cast<int>(left_line[y] * calc_scale);
            scaledRightX = static_cast<int>(right_line[y] * calc_scale);
            scaledMidX = static_cast<int>(mid_line[y] * calc_scale);
            scaledY = static_cast<int>(y * calc_scale);

            // 绘制左边界（红）
            cv::line(fbImage(roi), cv::Point(scaledLeftX, scaledY), cv::Point(scaledLeftX, scaledY), cv::Scalar(0, 0, 255), calc_scale);
            // 绘制右边界（绿）
            cv::line(fbImage(roi), cv::Point(scaledRightX, scaledY), cv::Point(scaledRightX, scaledY), cv::Scalar(0, 255, 0), calc_scale);
            // 绘制中线  （蓝）
            cv::line(fbImage(roi), cv::Point(scaledMidX, scaledY), cv::Point(scaledMidX, scaledY), cv::Scalar(255, 0, 0), calc_scale);
        }

        // 将帧缓冲区图像转换为RGB565格式
        convertMatToRGB565(fbImage, fb_buffer, screenWidth, screenHeight);
    }
    return 0;
}
