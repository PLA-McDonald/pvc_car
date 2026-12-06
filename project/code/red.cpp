#include "red.hpp"

#define RED_THRESHOLD_RATIO 0.1   // 0.6  红色占比阈值（60%）
#define RED_DIFF_RG 40           // R-G差值阈值
#define RED_DIFF_RB 40           // R-B差值阈值
#define RED_MIN_R   100          // 最小红色强度

extern bool car_star;

static inline int is_red_pixel(uint16_t pixel)
{
    // 提取RGB565
    uint8_t r = (pixel >> 11) & 0x1F;
    uint8_t g = (pixel >> 5)  & 0x3F;
    uint8_t b = pixel & 0x1F;

    // 放大到 0~255
    r <<= 3;
    g <<= 2;
    b <<= 3;

    // 判定红色（核心条件）
    if (r > RED_MIN_R &&(r - g) > RED_DIFF_RG &&(r - b) > RED_DIFF_RB)
    {
        return 1;
    }
    return 0;
}

bool is_red_region(uint16_t* img ,int width,int height,int x_start,int x_end,int y_start,int y_end)
{
    if (!img) return false;

    // 边界保护（非常重要）
    if (x_start < 0) x_start = 0;
    if (y_start < 0) y_start = 0;
    if (x_end >= width) x_end = width - 1;
    if (y_end >= height) y_end = height - 1;

    int total = 0;
    int red_count = 0;

    for (int y = y_start; y <= y_end; y++)
    {
        for (int x = x_start; x <= x_end; x++)
        {
            uint16_t pixel = img[y * width + x];

            total++;

            if (is_red_pixel(pixel))
            {
                red_count++;
            }
        }
    }

    if (total == 0) return false;

    float ratio = (float)red_count / total;

    return (ratio > RED_THRESHOLD_RATIO);
}



// ///////////////////////////////////////////////////////////////////////////////////////////////////////

// 将RGB565像素分离为R、G、B分量（各分量保留原始位宽）
static inline void rgb565_to_rgb(uint16_t pixel, uint8_t *r, uint8_t *g, uint8_t *b) {
    *r = (pixel >> 11) & 0x1F;
    *g = (pixel >> 5)  & 0x3F;
    *b = pixel & 0x1F;
}

// 判断单个像素是否为红色
static inline bool is_red(uint16_t pixel) {
    uint8_t r, g, b;
    rgb565_to_rgb(pixel, &r, &g, &b);
    return (r > RED_THRESHOLD_R) && (g < RED_THRESHOLD_GB) && (b < RED_THRESHOLD_GB);
}

// 外部全局 IPS200 设备对象（由系统提供）
extern zf_device_ips200 ips200;
uint8_t find_and_highlight_red_block(uint16_t* image,
                                     uint16_t x_start, uint16_t y_start,
                                     uint16_t x_end, uint16_t y_end,
                                     uint16_t box_color)
{
    if (image == NULL) return 0;

    // 边界裁剪，确保搜索范围在图像有效区域内
    if (x_start >= UVC_WIDTH)  x_start = UVC_WIDTH - 1;
    if (y_start >= UVC_HEIGHT) y_start = UVC_HEIGHT - 1;
    if (x_end > UVC_WIDTH)     x_end = UVC_WIDTH;
    if (y_end > UVC_HEIGHT)    y_end = UVC_HEIGHT;
    if (x_start >= x_end || y_start >= y_end) return 0;

    uint16_t min_x = UVC_WIDTH, max_x = 0;
    uint16_t min_y = UVC_HEIGHT, max_y = 0;
    bool found = false;

    // 遍历搜索区域内的所有像素
    for (uint16_t y = y_start; y < y_end; ++y) {
        uint16_t row_offset = y * UVC_WIDTH;
        for (uint16_t x = x_start; x < x_end; ++x) {
            uint16_t pixel = image[row_offset + x];
            if (is_red(pixel)) {
                if (!found) {
                    // 第一个红色像素，初始化边界
                    min_x = max_x = x;
                    min_y = max_y = y;
                    found = true;
                } else {
                    // 更新边界
                    if (x < min_x) min_x = x;
                    if (x > max_x) max_x = x;
                    if (y < min_y) min_y = y;
                    if (y > max_y) max_y = y;
                }
            }
        }
    }

    // 若找到红色块，
    if (found) 
    {
         if(car_star==0)   //绘制矩形框（四条边）
        {
            ips200.draw_line(min_x, min_y, max_x, min_y, box_color); // 上边
            ips200.draw_line(max_x, min_y, max_x, max_y, box_color); // 右边
            ips200.draw_line(max_x, max_y, min_x, max_y, box_color); // 下边
            ips200.draw_line(min_x, max_y, min_x, min_y, box_color); // 左边
        }
        return 1;
    }

    return 0;
}


extern uint16_t red_high;
cv::Mat get_roi_from_red_detection(uint16_t* image,
                                   uint16_t search_x1, uint16_t search_y1,
                                   uint16_t search_x2, uint16_t search_y2,
                                   uint16_t box_color,
                                   uint16_t roi_size,
                                   const cv::Range& red_height_range)
{
    (void)roi_size;  // 这里不再用 roi_size 决定截取尺寸，改为按红框长边取正方形

    if (image == nullptr) return cv::Mat();

    // 1. 裁剪搜索区域
    if (search_x1 >= UVC_WIDTH)  search_x1 = UVC_WIDTH - 1;
    if (search_y1 >= UVC_HEIGHT) search_y1 = UVC_HEIGHT - 1;
    if (search_x2 > UVC_WIDTH)   search_x2 = UVC_WIDTH;
    if (search_y2 > UVC_HEIGHT)  search_y2 = UVC_HEIGHT;
    if (search_x1 >= search_x2 || search_y1 >= search_y2) return cv::Mat();

    // 2. 检测红块
    uint16_t min_x = UVC_WIDTH, max_x = 0;
    uint16_t min_y = UVC_HEIGHT, max_y = 0;
    bool found = false;

    for (uint16_t y = search_y1; y < search_y2; ++y) {
        uint32_t row_offset = (uint32_t)y * (uint32_t)UVC_WIDTH;
        for (uint16_t x = search_x1; x < search_x2; ++x) {
            if (is_red(image[row_offset + x])) {
                if (!found) {
                    min_x = max_x = x;
                    min_y = max_y = y;
                    found = true;
                } else {
                    if (x < min_x) min_x = x;
                    if (x > max_x) max_x = x;
                    if (y < min_y) min_y = y;
                    if (y > max_y) max_y = y;
                }
            }
        }
    }

    if (!found) return cv::Mat();

    // 3. 红框宽高
    int red_box_width  = (int)max_x - (int)min_x + 1;
    int red_box_height = (int)max_y - (int)min_y + 1;
    red_high = red_box_height;

    if (red_box_width <= 0 || red_box_height <= 0) return cv::Mat();

    // 4. 先画红框
    if (car_star == 0) {
        ips200.draw_line(min_x, min_y, max_x, min_y, RGB565_RED);
        ips200.draw_line(max_x, min_y, max_x, max_y, RGB565_RED);
        ips200.draw_line(max_x, max_y, min_x, max_y, RGB565_RED);
        ips200.draw_line(min_x, max_y, min_x, min_y, RGB565_RED);
    }

    // 5. 高度不在范围内，只画红框，不截取
    if (red_box_height < red_height_range.start || red_box_height > red_height_range.end) {
        return cv::Mat();
    }

    // 6. 取“正上方正方形”
    // 正方形边长 = 红框长边
    int square_size = (red_box_width > red_box_height) ? red_box_width : red_box_height;

    // 水平按红框中心对齐
    int center_x = ((int)min_x + (int)max_x) / 2;

    int start_x = center_x - square_size / 2;
    int end_x   = start_x + square_size;

    // 正方形底边贴着红框上边
    int end_y   = (int)min_y;
    int start_y = end_y - square_size;

    // 越界则不截取，但红框已经画了
    if (start_x < 0 || start_y < 0 || end_x > UVC_WIDTH || end_y > UVC_HEIGHT) {
        return cv::Mat();
    }

    // 7. 画绿框
    if (car_star == 0) {
        uint16_t roi_color = (box_color == 0) ? RGB565_GREEN : box_color;
        ips200.draw_line(start_x, start_y, end_x - 1, start_y, roi_color);
        ips200.draw_line(end_x - 1, start_y, end_x - 1, end_y - 1, roi_color);
        ips200.draw_line(end_x - 1, end_y - 1, start_x, end_y - 1, roi_color);
        ips200.draw_line(start_x, end_y - 1, start_x, start_y, roi_color);
    }

    // 8. 提取正方形 ROI
    cv::Mat src_roi(square_size, square_size, CV_8UC3);
    for (int y = 0; y < square_size; ++y) {
        uint16_t* src_row = image + (start_y + y) * UVC_WIDTH + start_x;
        cv::Vec3b* dst_row = src_roi.ptr<cv::Vec3b>(y);

        for (int x = 0; x < square_size; ++x) {
            uint16_t pixel = src_row[x];

            uint8_t r = (pixel >> 11) & 0x1F;
            uint8_t g = (pixel >> 5)  & 0x3F;
            uint8_t b =  pixel        & 0x1F;

            r = (r << 3) | (r >> 2);
            g = (g << 2) | (g >> 4);
            b = (b << 3) | (b >> 2);

            // 如果后面还要用 cvtColor(..., COLOR_BGR2RGB)，这里就写 BGR
            dst_row[x] = cv::Vec3b(b, g, r);
        }
    }

    // 9. 缩放到 64x64
    cv::Mat roi_mat;
    cv::resize(src_roi, roi_mat, cv::Size(64, 64), 0, 0, cv::INTER_LINEAR);

    return roi_mat;
}

// cv::Mat get_roi_from_red_detection(uint16_t* image,
//                                    uint16_t search_x1, uint16_t search_y1,
//                                    uint16_t search_x2, uint16_t search_y2,
//                                    uint16_t box_color,
//                                    uint16_t roi_size)
// {
//     (void)roi_size;  // 保留形参，当前固定输出 64x64

//     // 1. 参数检查
//     if (image == nullptr) return cv::Mat();

//     // 2. 裁剪搜索区域
//     if (search_x1 >= UVC_WIDTH)  search_x1 = UVC_WIDTH - 1;
//     if (search_y1 >= UVC_HEIGHT) search_y1 = UVC_HEIGHT - 1;
//     if (search_x2 > UVC_WIDTH)   search_x2 = UVC_WIDTH;
//     if (search_y2 > UVC_HEIGHT)  search_y2 = UVC_HEIGHT;
//     if (search_x1 >= search_x2 || search_y1 >= search_y2) return cv::Mat();

//     // 3. 检测红块，获取边界框
//     uint16_t min_x = UVC_WIDTH, max_x = 0;
//     uint16_t min_y = UVC_HEIGHT, max_y = 0;
//     bool found = false;

//     for (uint16_t y = search_y1; y < search_y2; ++y) {
//         uint32_t row_offset = y * UVC_WIDTH;
//         for (uint16_t x = search_x1; x < search_x2; ++x) {
//             if (is_red(image[row_offset + x])) {
//                 if (!found) {
//                     min_x = max_x = x;
//                     min_y = max_y = y;
//                     found = true;
//                 } else {
//                     if (x < min_x) min_x = x;
//                     if (x > max_x) max_x = x;
//                     if (y < min_y) min_y = y;
//                     if (y > max_y) max_y = y;
//                 }
//             }
//         }
//     }

//     if (!found) {
//         return cv::Mat();
//     }

//     // 4. 红框宽度，以上边正上方截取同宽的正方形区域
//     int red_box_width = (int)max_x - (int)min_x + 1;
//     if (red_box_width <= 0) return cv::Mat();

//     int start_x = (int)min_x;
//     int end_x   = (int)max_x + 1;   // 右边界开区间
//     int end_y   = (int)min_y;       // ROI 底边贴着红框上边
//     int start_y = end_y - red_box_width;

//     // 超出边界则直接返回空
//     if (start_x < 0 || start_y < 0 || end_x > UVC_WIDTH || end_y > UVC_HEIGHT) {
//         return cv::Mat();
//     }

//     // 5. 画框：红块框画红色，ROI 框画绿色/传入颜色
//     if (car_star == 0) {
//         // 红框：检测到的红块
//         ips200.draw_line(min_x, min_y, max_x, min_y, RGB565_RED);
//         ips200.draw_line(max_x, min_y, max_x, max_y, RGB565_RED);
//         ips200.draw_line(max_x, max_y, min_x, max_y, RGB565_RED);
//         ips200.draw_line(min_x, max_y, min_x, min_y, RGB565_RED);

//         // 绿框：红框正上方截取区域
//         ips200.draw_line(start_x, start_y, end_x - 1, start_y, box_color);
//         ips200.draw_line(end_x - 1, start_y, end_x - 1, end_y - 1, box_color);
//         ips200.draw_line(end_x - 1, end_y - 1, start_x, end_y - 1, box_color);
//         ips200.draw_line(start_x, end_y - 1, start_x, start_y, box_color);
//     }

//     // 6. 先提取原始 ROI（宽=红框宽，高=红框宽）
//     cv::Mat src_roi(red_box_width, red_box_width, CV_8UC3);
//     for (int y = 0; y < red_box_width; ++y) {
//         uint16_t* src_row = image + (start_y + y) * UVC_WIDTH + start_x;
//         cv::Vec3b* dst_row = src_roi.ptr<cv::Vec3b>(y);

//         for (int x = 0; x < red_box_width; ++x) {
//             uint16_t pixel = src_row[x];

//             uint8_t r = (pixel >> 11) & 0x1F;
//             uint8_t g = (pixel >> 5)  & 0x3F;
//             uint8_t b =  pixel        & 0x1F;

//             r <<= 3;
//             g <<= 2;
//             b <<= 3;

//             // 按原函数习惯保持 RGB 顺序
//             dst_row[x] = cv::Vec3b(r, g, b);
//         }
//     }

//     // 7. 缩放到 64x64
//     cv::Mat roi_mat;
//     cv::resize(src_roi, roi_mat, cv::Size(64, 64), 0, 0, cv::INTER_LINEAR);

//     return roi_mat;
// }

// ------------------------------------------------------------
// 新函数：检测红块 → 画框 → 截取上方 40x40 ROI → 转成 cv::Mat
// ------------------------------------------------------------
// cv::Mat get_roi_from_red_detection(uint16_t* image,
//                                    uint16_t search_x1, uint16_t search_y1,
//                                    uint16_t search_x2, uint16_t search_y2,
//                                    uint16_t box_color,
//                                    uint16_t roi_size)
// {
//     // 1. 参数有效性检查
//     if (image == nullptr) return cv::Mat();
//     if (roi_size == 0) roi_size = 40;

//     // 2. 先检测红色块，获取其边界矩形（我们不直接画框，而是先得到坐标）
//     //    为了复用，我们在这里实现一个内部检测逻辑，直接返回矩形。
//     //    或者您可以将原有函数拆分为 detect 和 draw 两部分。
//     //    这里我直接写一个简单的检测循环，返回边界。

//     uint16_t min_x = UVC_WIDTH, max_x = 0;
//     uint16_t min_y = UVC_HEIGHT, max_y = 0;
//     bool found = false;

//     // 裁剪搜索区域
//     if (search_x1 >= UVC_WIDTH)  search_x1 = UVC_WIDTH - 1;
//     if (search_y1 >= UVC_HEIGHT) search_y1 = UVC_HEIGHT - 1;
//     if (search_x2 > UVC_WIDTH)   search_x2 = UVC_WIDTH;
//     if (search_y2 > UVC_HEIGHT)  search_y2 = UVC_HEIGHT;
//     if (search_x1 >= search_x2 || search_y1 >= search_y2) return cv::Mat();

//     for (uint16_t y = search_y1; y < search_y2; ++y) {
//         uint16_t row_offset = y * UVC_WIDTH;
//         for (uint16_t x = search_x1; x < search_x2; ++x) {
//             if (is_red(image[row_offset + x])) {
//                 if (!found) {
//                     min_x = max_x = x;
//                     min_y = max_y = y;
//                     found = true;
//                 } else {
//                     if (x < min_x) min_x = x;
//                     if (x > max_x) max_x = x;
//                     if (y < min_y) min_y = y;
//                     if (y > max_y) max_y = y;
//                 }
//             }
//         }
//     }

//     if (!found) {
//         return cv::Mat();   // 没有红色块，返回空
//     }

//     if(car_star==0)
//     {
//     // 3. 画绿框（使用原来的画线函数）
//         ips200.draw_line(min_x, min_y, max_x, min_y, box_color);
//         ips200.draw_line(max_x, min_y, max_x, max_y, box_color);
//         ips200.draw_line(max_x, max_y, min_x, max_y, box_color);
//         ips200.draw_line(min_x, max_y, min_x, min_y, box_color);
//     }

//     // 4. 计算 ROI 区域：以绿框上边中心点为底部中心，向上扩展 roi_size 像素
//     //    目标框：x 范围 [center_x - roi_size/2, center_x + roi_size/2)
//     //            y 范围 [top_y - roi_size, top_y)  （top_y 是绿框的上边 y）
//     uint16_t center_x = (min_x + max_x) / 2;
//     uint16_t top_y = min_y;   // 绿框的上边 y

//     // 防止越界
//     int start_x = (int)center_x - (int)roi_size / 2;
//     int end_x   = start_x + roi_size;
//     int start_y = (int)top_y - (int)roi_size;
//     int end_y   = (int)top_y;   // 底边 y = top_y

//     // 裁剪到图像有效区域（如果越界则返回空，或调整）
//     if (start_x < 0) start_x = 0;
//     if (start_y < 0) start_y = 0;
//     if (end_x > UVC_WIDTH) end_x = UVC_WIDTH;
//     if (end_y > UVC_HEIGHT) end_y = UVC_HEIGHT;
//     // 检查尺寸是否仍为 roi_size（如果截断了，可以调整 roi_size 或返回空）
//     if ((end_x - start_x) < (int)roi_size || (end_y - start_y) < (int)roi_size) {
//         // 如果越界导致尺寸不足，可以缩小 roi_size 或放弃
//         // 这里简单返回空
//         return cv::Mat();
//     }

//     // 5. 从 rgb_image 中提取 ROI 并转换为 RGB888 Mat
//     cv::Mat roi_mat(roi_size, roi_size, CV_8UC3);
//     for (int y = 0; y < roi_size; ++y) {
//         uint16_t* src_row = image + (start_y + y) * UVC_WIDTH + start_x;
//         cv::Vec3b* dst_row = roi_mat.ptr<cv::Vec3b>(y);
//         for (int x = 0; x < roi_size; ++x) {
//             uint16_t pixel = src_row[x];
//             uint8_t r = (pixel >> 11) & 0x1F;
//             uint8_t g = (pixel >> 5)  & 0x3F;
//             uint8_t b = pixel & 0x1F;
//             // 放大到 0~255
//             r = r << 3;
//             g = g << 2;
//             b = b << 3;
//             // OpenCV Mat 默认 BGR，但您说要 RGB，我们按 RGB 顺序填入
//             // 注意：如果 ncnn.Infer 期望 BGR，需调整顺序
//             dst_row[x] = cv::Vec3b(r, g, b);  // 这是 RGB 顺序
//         }
        
//     }
//     if(car_star==0)
//     {
//         ips200.draw_line(start_x, start_y, end_x-1, start_y, RGB565_RED); // 上边
//         ips200.draw_line(end_x-1, start_y, end_x-1, end_y-1, RGB565_RED); // 右边
//         ips200.draw_line(end_x-1, end_y-1, start_x, end_y-1, RGB565_RED); // 下边
//         ips200.draw_line(start_x, end_y-1, start_x, start_y, RGB565_RED); // 左边
//     }

//     return roi_mat;
// }

//调用
// // 从摄像头图像中获取 ROI（假设 rgb_image 是 uint16_t* 指向当前帧）
// // 搜索区域设为全图 (0,0) 到 (UVC_WIDTH, UVC_HEIGHT)
// // 绿框颜色用 RGB565_GREEN（需预先定义）
// cv::Mat image = get_roi_from_red_detection(rgb_image, 0, 0, UVC_WIDTH, UVC_HEIGHT, RGB565_GREEN, 40);

// if (image.empty()) {
//     printf("[%s] 未检测到红色块，或 ROI 越界，跳过本次推理\n", get_time_str().c_str());
//     // 可以继续下一帧，或者 break
//     return;  // 或者 continue
// }

// printf("[%s] ROI 尺寸: %d x %d\n", get_time_str().c_str(), image.cols, image.rows);

// // 然后直接使用 image 进行 NCNN 推理
// auto start = std::chrono::high_resolution_clock::now();
// std::string result = ncnn.Infer(image);
// // ... 后续不变
