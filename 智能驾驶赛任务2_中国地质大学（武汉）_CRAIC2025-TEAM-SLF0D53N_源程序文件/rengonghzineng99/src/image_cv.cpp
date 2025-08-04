/*
 * @Author: ilikara 3435193369@qq.com
 * @Date: 2025-01-04 06:50:56
 * @LastEditors: ilikara 3435193369@qq.com
 * @LastEditTime: 2025-04-12 09:49:22
 * @FilePath: /2k300_smartcar/src/image_cv.cpp
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "image_cv.h"
#include <iostream>
using namespace cv;
using namespace std;

cv::Mat raw_frame;
cv::Mat grayFrame;
cv::Mat binarizedFrame;
cv::Mat morphologyExFrame;
cv::Mat track;
std::vector<int> left_line; // 左边缘列号数组
std::vector<int> right_line; // 右边缘列号数组
std::vector<int> mid_line; // 中线列号数组
std::vector<int> whitePixels; // 白色像素计数数组
int line_tracking_width;
int line_tracking_height;
int yellowAreaCount;
int detectWhitePixels(const Mat &img, int roiHeight, std::vector<int> &whitePixels)
{
    int max = 0;
    whitePixels.assign(img.cols, 0); // 初始化 whitePixels 为 0
    for (int x = 0; x < img.cols; x++)
    {
        for (int y = roiHeight - 1; y >= 0; y--)
        {
            if (img.at<uchar>(y, x) != 0)
                whitePixels[x]++;
            else
                break;
        }
    }
    for (size_t i = 1; i < whitePixels.size() - 1; i++)
    {
        if (whitePixels[i] > max)
        {
            max = whitePixels[i];
        }
    }
    cout<<"Max white pixels in column: " << max << endl;
    return max;
}
int detectYellowBlocks(const cv::Mat& inputImage)
{
    // 检查输入图像是否有效
    if (inputImage.empty()) {
        std::cerr << "Error: Input image is empty!" << std::endl;
        return -1;
    }

    // 将图像从BGR转换为HSV颜色空间（HSV更适合颜色检测）
    cv::Mat hsvImage;
    cvtColor(inputImage, hsvImage, cv::COLOR_BGR2HSV);

    // 定义黄色的HSV范围（可能需要根据实际情况调整）
    // 黄色在HSV中的范围大约为：H:20-30, S:100-255, V:100-255
    cv::Scalar lowerYellow(10, 100, 100);
    cv::Scalar upperYellow(40, 255, 255);

    // 创建黄色区域的掩膜
    cv::Mat yellowMask;
    inRange(hsvImage, lowerYellow, upperYellow, yellowMask);

    // 可选：进行形态学操作以去除噪声和小点
    cv::Mat kernel = getStructuringElement(cv::MORPH_RECT, cv::Size(2, 2));
    morphologyEx(yellowMask, yellowMask, cv::MORPH_OPEN, kernel);
    morphologyEx(yellowMask, yellowMask, cv::MORPH_CLOSE, kernel);

    // 查找轮廓
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    findContours(yellowMask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    // 过滤掉太小的轮廓（根据实际需求调整面积阈值）
    int minContourArea = 4; // 最小轮廓面积阈值
    int yellowBlockCount = 0;

    for (size_t i = 0; i < contours.size(); i++) {
        double area = contourArea(contours[i]);
        if (area > minContourArea) {
            yellowBlockCount++;
        }
    }

    return yellowBlockCount;
}

static inline cv::Mat image_binerize(cv::Mat& frame)
{
    cv::Mat hsvImage;
    cv::cvtColor(frame, hsvImage, cv::COLOR_BGR2HSV);

    // 灰色赛道：Hue 任意，Saturation 低，Value 中等
    // 灰色通常满足 S 较小（< 60），V 处于中间值（> 80 且 < 200）
    cv::Mat grayMask;
    cv::inRange(hsvImage,
                cv::Scalar(0, 0, 80),     // HSV 下限：灰色
                cv::Scalar(180, 60, 200), // HSV 上限：灰色
                grayMask);

    // 可选：去除噪点
    cv::morphologyEx(grayMask, grayMask, cv::MORPH_OPEN,
                     cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3)));

    return grayMask;
}
static inline cv::Mat image_binerize1(cv::Mat& frame)
{
    cv::Mat output;
    cv::Mat binarizedFrame;
    cv::Mat hsvImage;
    cv::cvtColor(frame, hsvImage, cv::COLOR_BGR2HSV);

    std::vector<cv::Mat> hsvChannels;
    cv::split(hsvImage, hsvChannels);

    cv::threshold(hsvChannels[0], binarizedFrame, 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
    cv::threshold(hsvChannels[1], output, 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
    cv::bitwise_or(output, binarizedFrame, output);

    return output;
}
// static inline cv::Mat image_binerize(cv::Mat& frame)
// {
//     cv::Mat img,binary,blurred;
//     cvtColor(frame, img, COLOR_BGR2GRAY);
//     GaussianBlur(img, blurred, Size(3, 3), 0);
//     threshold(img, binary, 0, 255, THRESH_BINARY | THRESH_OTSU);
//     return binary;
// }
static inline cv::Mat find_road(cv::Mat& frame)
{
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_CROSS, cv::Size(2, 2));
    cv::morphologyEx(binarizedFrame, morphologyExFrame, cv::MORPH_OPEN, kernel);

    cv::Mat mask = cv::Mat::zeros(line_tracking_height + 2, line_tracking_width + 2, CV_8UC1);

    cv::Point seedPoint(line_tracking_width / 2, line_tracking_height - 10);

    cv::circle(morphologyExFrame, seedPoint, 10, 255, -1);

    cv::Scalar newVal(128);

    cv::Scalar loDiff = cv::Scalar(20);
    cv::Scalar upDiff = cv::Scalar(20);

    cv::floodFill(morphologyExFrame, mask, seedPoint, newVal, 0, loDiff, upDiff, 8);

    cv::Mat outputImage = cv::Mat::zeros(line_tracking_width, line_tracking_height, CV_8UC1);

    mask(cv::Rect(1, 1, line_tracking_width, line_tracking_height)).copyTo(outputImage);

    return outputImage;
}
std::vector<cv::Mat> landmarrk_templates;

// void drawPic(Mat pic, Mat &output, int x = 0, int y = 140, int width = 100,
//              int height = 100) {
//   cv::resize(pic, pic, cv::Size(width, height));
//   if (pic.channels() == 1) {
//     cv::cvtColor(pic, pic, cv::COLOR_GRAY2BGR);
//   }
//   cv::Rect roi(cv::Point(x, y), pic.size());
//   if (roi.x >= 0 && roi.y >= 0 && roi.x + roi.width <= output.cols &&
//       roi.y + roi.height <= output.rows) {
//     pic.copyTo(output(roi));
//   } else {
//     if (roi.x + roi.width > output.cols) {
//       roi.width = output.cols - roi.x;
//     }
//     if (roi.y + roi.height > output.rows) {
//       roi.height = output.rows - roi.y;
//     }
//     cv::Rect srcRoi(0, 0, roi.width, roi.height);
//     cv::Mat srcCropped = pic(srcRoi);
//     srcCropped.copyTo(output(roi));
//   }
// }
int startline;
void image_main()
{
    cv::Mat resizedFrame;

    cv::resize(raw_frame, resizedFrame, cv::Size(line_tracking_width, line_tracking_height));
    yellowAreaCount = 0;
    // std::cout << " Yellow Area:" << yellowAreaCount << std::endl;
    binarizedFrame = image_binerize1(resizedFrame);
    track = find_road(binarizedFrame);
    left_line.clear();
    right_line.clear();
    mid_line.clear();

    left_line.resize(line_tracking_height, -1);
    right_line.resize(line_tracking_height, -1);
    mid_line.resize(line_tracking_height, -1);

    uchar(*IMG)[line_tracking_width] = reinterpret_cast<uchar(*)[line_tracking_width]>(track.data);
    cout <<"line_tracking_width"<<line_tracking_width<<"line_tracking_height"<<line_tracking_height<<endl;
    for (int i = line_tracking_height - 1; i >= 10; --i) {
        int max_start = -1;
        int max_end = -1;
        int current_start = -1;
        int current_length = 0;
        int max_length = 0;

        for (int j = 0; j < line_tracking_width; ++j) {
            if (IMG[i][j]) {
                if (current_length == 0) {
                    current_start = j;
                    current_length = 1;
                } else {
                    current_length++;
                }
                if (j == line_tracking_width - 1 || IMG[i][j + 1] == 0) {
                    if (i == line_tracking_height - 1 || !(left_line[i + 1] > j || right_line[i + 1] < current_start)) {
                        if (current_length >= max_length) {
                            max_length = current_length;
                            max_start = current_start;
                            max_end = j;
                        }
                    }
                }
            } else {
                current_length = 0;
                current_start = -1;
            }
        }
        if (max_length > 0) {
            left_line[i] = max_start;
            right_line[i] = max_end;
        } else {
            left_line[i] = -1;
            right_line[i] = -1;
        }
    }

 

    for (int row = line_tracking_height - 1; row >= 0; --row) {
        if (left_line[row] != -1) {
            mid_line[row] = (left_line[row] + right_line[row]) / 2;
            //cout<<"mind_line"<<row<<":"<<mid_line[row]<<endl;
        }
        else {
            mid_line[row] = -1;
        }
    }
    
    
    if (yellowAreaCount >= 7) {
        int left_mark = 0, right_mark = 0;
        for (int row = line_tracking_height - 10; row >= 0; --row) {
            if (left_line[row] == -1 || right_line[row] == -1) {
                break;
            }
            if (!left_mark && left_line[row] - left_line[row + 1] > 5) {
                left_mark = row;
            }
            if (!right_mark && right_line[row + 1] - right_line[row] > 5) {
                right_mark = row;
            }
            if (left_mark && right_mark) {
                double out_x = (left_line[left_mark] + right_line[right_mark]) / 2.0, out_y = (left_mark + right_mark) / 2.0;
                double k = (out_x - line_tracking_width / 2.0) / (out_y - (line_tracking_height - 1));
                for (int i = line_tracking_height - 1; i >= MIN(left_mark, right_mark) - 5; --i) {
                    mid_line[i] = (i - (line_tracking_height - 1)) * k + (line_tracking_width / 2.0);
                }
                break;
            }
        }
    }
}