#ifndef _RED_HPP_
#define _RED_HPP_

#include "zf_common_headfile.hpp"

bool is_red_region(uint16_t* img,
                   int width,
                   int height,
                   int x_start,
                   int x_end,
                   int y_start,
                   int y_end);



// 红色判定阈值（RGB565分量范围：R 0~31, G 0~63, B 0~31）
#define RED_THRESHOLD_R    18    // R 大于此值（22约70%） 
#define RED_THRESHOLD_GB   10     // G 和 B 小于此值（9约30%）

/**
 * @brief 在图像指定范围内寻找红色色块，并绘制矩形框标记
 * 
 * @param image         RGB565格式图像指针，大小为 UVC_WIDTH × UVC_HEIGHT
 * @param x_start       搜索区域起始x坐标（包含）
 * @param y_start       搜索区域起始y坐标（包含）
 * @param x_end         搜索区域结束x坐标（不包含）
 * @param y_end         搜索区域结束y坐标（不包含）
 * @param box_color     绘制矩形框的颜色（RGB565格式）
 * @return uint8_t      成功找到红色块并绘制返回1，否则返回0
 */
uint8_t find_and_highlight_red_block(uint16_t* image,
                                     uint16_t x_start, uint16_t y_start,
                                     uint16_t x_end, uint16_t y_end,
                                     uint16_t box_color);

//                                      // C++ 专用函数：检测红块，画框，并返回绿框上方 40x40 的 ROI（RGB888 格式）
// cv::Mat get_roi_from_red_detection(uint16_t* image,
//                                    uint16_t search_x1, uint16_t search_y1,
//                                    uint16_t search_x2, uint16_t search_y2,
//                                    uint16_t box_color,
//                                    uint16_t roi_size = 40);

cv::Mat get_roi_from_red_detection(uint16_t* image,
                                   uint16_t search_x1, uint16_t search_y1,
                                   uint16_t search_x2, uint16_t search_y2,
                                   uint16_t box_color,
                                   uint16_t roi_size,
                                   const cv::Range& red_height_range);

#endif