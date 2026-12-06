#include "zf_common_headfile.hpp"
#include "tfilte.hpp"
#include "key.hpp"
#include "interrupt.hpp"
#include "encoder.hpp"
#include "motor.hpp"
#include "imu660rb.hpp"
#include "camera_send.hpp"
#include "rot.hpp"
#include "image.hpp"
#include "run.hpp"
#include "ring.hpp"
#include "pid.hpp"
#include "zebra.hpp"
#include "red.hpp"
#include "tof.hpp"
#include "lq_ncnn.hpp"
//减速识别绕行
using namespace cv;

zf_driver_pit pit_timer;
zf_device_ips200 ips200;

float angle;
int dir_red=0;
int red_state=0;
int red_juli=0;
int16 red_speed;
int red_zhen=0;
int nred_zhen=0;
uint16 red_high;
int tof_distance;
extern uint16 rood_wid;
extern int16 car_speed; 

extern uint8 yuzhi;
extern int Lout_count,Rout_count; 
extern int Lmidnum2,Rmidnum2,Rmidnum,Lmidnum;
extern float Luse_edge[100][2],Ruse_edge[100][2];     //左边界结构体
extern float Lout_MID[50][2],Rout_MID[50][2];
extern float Lin_MID[50][2],Rin_MID[50][2];

extern int xunxian_dir;
extern int qianzhan;
extern int qian;
extern bool car_star;
extern int souxian;
extern uint16 canshu_flag;

// 获取当前时间字符串（格式：YYYY-MM-DD HH:MM:SS）—— 改用标准库实现
static std::string get_time_str(void)
{
    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    std::tm* tm_now = std::localtime(&time_t_now);

    std::ostringstream oss;
    oss << std::put_time(tm_now, "%Y-%m-%d %H:%M:%S");
    return oss.str();
}
int main(int, char**) 
{
    motor_init();//电机初始化
    imu660rb_init();//陀螺仪初始化
    tof_init();
    ips200.init(FB_PATH);//屏幕初始化
    camera_init();//摄像头初始化
    // camera_send_init();//图传初始化
    pit_timer.init_ms(5, pit_callback);//定时器初始化   创建一个定时器5ms周期，回调函数为pit_callback

      // 模型配置
    std::string model_param = "tiny_classifier_fp32.ncnn.param";
    std::string model_bin   = "tiny_classifier_fp32.ncnn.bin";
    int input_width    = 40;
    int input_height   = 40;
    
    // 类别标签（顺序必须与训练时一致）
    std::vector<std::string> labels = {"supplies", "vehicle", "weapon"};//wu che wu
    
    // 归一化参数（ImageNet标准）
    float mean_vals[3] = {123.675f, 116.28f, 103.53f};
    float norm_vals[3] = {0.01712475f, 0.017507f, 0.01742919f};
    // =================================================

    // 创建NCNN对象并配置
    LQ_NCNN ncnn;
    ncnn.SetModelPath(model_param, model_bin);
    ncnn.SetInputSize(input_width, input_height);
    ncnn.SetLabels(labels);
    ncnn.SetNormalize(mean_vals, norm_vals);

    // 初始化模型
    printf("[%s] 正在加载模型...\n", get_time_str().c_str());
    if (!ncnn.Init()) {
        printf("[%s] 模型加载失败!\n", get_time_str().c_str());
        return -1 ;
    }
    printf("[%s] 模型加载成功!\n\n", get_time_str().c_str());


    while(1)
    {
        Image_Get();
        key_event_handler();
        yuzhi=otsuThreshold(image_use[0]);
        tof_distance=get_tof();
        
        // seekfree_assistant_camera_send();//发送图像到上位机    
        // printf("%f,%f\n", Measure_Speedl,Measure_Speedr);//转速对比滤波转速
        // motor(300, -300);
        // printf("%f,%f\n", Target_g,Measure_gyro);//pid目标与实际
        if(car_star==0)
        {           
            // show_image(0);// 显示图像到屏幕上
            // for (int y = 0; y < UVC_HEIGHT; y++)//逆透视
            // {
            //     for (int x = 0; x < UVC_WIDTH; x++)
            //     {
            //         // 1. 逆透视：显示坐标 → 原图坐标
            //         int src_x = (int)XShowRotimg(x, y);
            //         int src_y = (int)YShowRotimg(x, y);
            //         // 2. 判断是否有效区域
            //         if(src_x < 0 || src_x >= UVC_WIDTH || src_y < 0 || src_y >= UVC_HEIGHT)
            //         {
            //             continue;   //无效区域直接不画
            //         }
            //         // 3. 取原图像素
            //         if (image_use[src_y][src_x] > yuzhi)
            //         {
            //             ips200.draw_point(x, y + 16 * 9, RGB565_WHITE);
            //         }
            //         else
            //         {
            //             ips200.draw_point(x, y + 16 * 9, RGB565_BLACK);
            //         }
            //     }
            // }

             for (int y = 0; y < UVC_HEIGHT; y++)//逆透视白屏
            {
                for (int x = 0; x < UVC_WIDTH; x++)
                {
                    ips200.draw_point(x, y + 16 * 9, RGB565_WHITE);
                }
            }

             for (int y = 0; y < UVC_HEIGHT; y++)   //二值化原图
            {
                for (int x = 0; x < UVC_WIDTH; x++)
                {
                    if (image_use[y][x] > yuzhi)
                    {
                        ips200.draw_point(x, y, RGB565_WHITE);
                    }
                    else
                    {
                        ips200.draw_point(x, y, RGB565_BLACK);
                    }
                }
            }
            // for (int y = 0; y < UVC_HEIGHT; y++)  //红色二值化图
            // {
            //     for (int x = 0; x < UVC_WIDTH; x++)
            //     {
            //         uint16_t pixel = rgb_image[y * UVC_WIDTH + x];

            //         // 提取 RGB565 各分量（不放大）
            //         uint8_t r = (pixel >> 11) & 0x1F;
            //         uint8_t g = (pixel >> 5)  & 0x3F;
            //         uint8_t b = pixel & 0x1F;

            //         // 红色判定（与 is_red() 完全一致）
            //         if (r > RED_THRESHOLD_R && g < RED_THRESHOLD_GB && b < RED_THRESHOLD_GB)
            //         {
            //             ips200.draw_point(x, y, RGB565_WHITE);   // 红色 -> 白点
            //         }
            //         else
            //         {
            //             ips200.draw_point(x, y, RGB565_BLACK);   // 非红色 -> 黑点
            //         }
            //     }
            // }

            ips200.draw_line(        
            (uint16)0,
            (uint16)70,
            (uint16)160,
            (uint16)120,
            RGB565_RED
            );
        }
        if(luzhang==0)
        {
            switch (red_state)
            {
                case 0:
                    // 在全图范围（0,0）到（UVC_WIDTH, UVC_HEIGHT）寻找红色块，用绿色框标记
                    
                    if(find_and_highlight_red_block(rgb_image, 0, 60, UVC_WIDTH, UVC_HEIGHT, RGB565_GREEN))
                    {
                        printf("a\n");
                        red_speed=car_speed;
                        car_speed=-0.5*car_speed; //-0.5
                        red_state=1;
                    }
                    
                break;
                
                case 1:
                {
                    //减速，识别
                    red_juli=Measure_Speedl-Measure_Speedr;
                    if(red_juli<10)
                    {
                        car_speed=red_speed;//
                    }
                    
                    cv::Mat image = get_roi_from_red_detection(rgb_image, 0, 80, UVC_WIDTH, UVC_HEIGHT, RGB565_GREEN, 64, cv::Range(8, 25));
                    //   printf("%d\n",red_high);
                    if (image.empty())
                    {
                    //     nred_zhen++;
                    //     if(nred_zhen>30)
                    //     {
                    //         red_zhen=0;
                    //         nred_zhen=0;
                    //         red_state=0;
                    //         car_speed=red_speed;
                    //         printf("nred\n");
                    //     }
                    // // printf("[%s] 跳过推理\n", get_time_str().c_str());
                    }
                    else //if (Measure_Speedl<18&&Measure_Speedr<-18)
                    {   
                        printf("[%s] ROI 尺寸: %d x %d\n", get_time_str().c_str(), image.cols, image.rows);
                        // 直接使用 image 进行 NCNN 推理
                        auto start = std::chrono::high_resolution_clock::now();
                        std::string result = ncnn.Infer(image);
                        auto end = std::chrono::high_resolution_clock::now();
                        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
                        // 输出结果
                        printf("\n========================================\n");
                        printf("推理结果: %s\n", result.c_str());
                        printf("推理耗时: %ld ms\n", duration.count());
                        printf("========================================\n");//{"supplies", "vehicle", "weapon"};//zi che wu
                        
                        red_zhen++;
                        if(red_zhen>2)
                        {
                            red_zhen=0;
                            nred_zhen=0;
                            dir_red=-1;
                            red_state++;
                            rood_wid=30;
                            car_speed=red_speed;
                            printf("b\n");
                        }
                       
                      
                    }
                }
                break;

                case 2:
                    // red_juli+=Measure_Speedl-Measure_Speedr;
                    // if (red_juli>14000)
                    // {
                    //     red_state++;
                    //     rood_wid=45;
                    //     red_juli=0;
                    //     printf("c\n");
                    // }  
                break;

                case 3:
                    red_juli+=Measure_Speedl-Measure_Speedr;
                    if (red_juli>5000)
                    {
                        red_state=0;
                        red_juli=0;
                        dir_red=0;
                        printf("d\n");
                    }  
                break;                
            }
        }
        // ips200.show_int(50,16*17,red_state,4);
        // 从摄像头图像中获取 ROI（假设 rgb_image 是 uint16_t* 指向当前帧）
        // 搜索区域设为全图 (0,0) 到 (UVC_WIDTH, UVC_HEIGHT)
        // 绿框颜色用 RGB565_GREEN（需预先定义）
        // cv::Mat image = get_roi_from_red_detection(rgb_image, 0, 0, UVC_WIDTH, UVC_HEIGHT, RGB565_GREEN, 40);
        // if (image.empty()) {
        // printf("[%s] 跳过推理\n", get_time_str().c_str());
        // // // 可以继续下一帧，或者 break
        // // continue;  // 或者 continue
        // }
        // else
        // {   
        //     printf("[%s] ROI 尺寸: %d x %d\n", get_time_str().c_str(), image.cols, image.rows);
        //     // 然后直接使用 image 进行 NCNN 推理
        //     auto start = std::chrono::high_resolution_clock::now();
        //     std::string result = ncnn.Infer(image);
        //     // ... 后续不变
        //     auto end = std::chrono::high_resolution_clock::now();
        //     auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        //     // 输出结果
        //     printf("\n========================================\n");
        //     printf("推理结果: %s\n", result.c_str());
        //     printf("推理耗时: %ld ms\n", duration.count());
        //     printf("========================================\n");
        // }

         
        // ips200.show_int(50,16*19,tof_distance,4); 
//****************************** */
        ifzebra();
        if(ring_ctrl.kind == no_ring &&shizi==0 )  //80  13    10
        {
            qianzhan=qian;
            search_bianxian();
        }
        if(ring_ctrl.kind != no_ring)//&&canshu_flag==2
        {
            qianzhan=qian-2;
        }
        if_po();
        if_luzhang();
        if_shizi();
        Ring_Process();

        zhongxianhecheng();
        
        xunxain_celue();

        angle = get_angle();   
        if (Lmidnum2==0&&dir_red==-1&&red_state==1)
        {
            angle=-20;
            printf("<<-\n");
        }
        else if (Rmidnum2==0&&dir_red==1)
        {
            angle=20;
            printf("->>\n");
        }
//********************************************* */
        if(car_star==0)
        {
            if(ring_ctrl.kind == no_ring)
            {
                //左边界（红色）
                for (int i = 0; i < Lout_count; i++)
                {
                    int x = (int)Luse_edge[i][0];
                    int y = (int)Luse_edge[i][1];
                    // 判断是否有效区域
                    if(x < 0 ||  x >= UVC_WIDTH || y < 0 || y >= UVC_HEIGHT)
                    {
                        continue;   //无效区域直接不画
                    }
                    if (x >= 0 && x < UVC_WIDTH+1 && y >= 0 && y < UVC_HEIGHT)
                    {
                        ips200.draw_point(x, y+16*9, RGB565_RED);
                        ips200.draw_point(x+1, y+16*9, RGB565_RED);
                    }
                }
                    // 右边界（蓝色）
                for (int i = 0; i < Rout_count; i++)
                {
                    int x = (int)Ruse_edge[i][0];
                    int y = (int)Ruse_edge[i][1];
                    if(x < 0 ||  x >= UVC_WIDTH || y < 0 || y >= UVC_HEIGHT)
                    {
                        continue;   //无效区域直接不画
                    }
                    if (x >= 0 && x < UVC_WIDTH+1 && y >= 0 && y < UVC_HEIGHT)
                    {
                        ips200.draw_point(x, y+16*9, RGB565_BLUE);
                        ips200.draw_point(x+1, y+16*9, RGB565_BLUE);
                    }        
                }
            }
            //左中线
            for (int i = 0; i < Lmidnum2; i++)
            {
                int x = (int)Lout_MID[i][0];
                int y = (int)Lout_MID[i][1];
                 if(x < 0 ||  x >= UVC_WIDTH || y < 0 || y >= UVC_HEIGHT)
                {
                    continue;   //无效区域直接不画
                }
                if (x >= 0 && x < UVC_WIDTH && y >= 0 && y < UVC_HEIGHT)
                {
                    ips200.draw_point(x, y+16*9, RGB565_RED);
                    ips200.draw_point(x+1, y+16*9, RGB565_RED);
                }               
            }

            // 右中线
            for (int i = 0; i < Rmidnum2; i++)
            {
                int x = (int)Rout_MID[i][0];
                int y = (int)Rout_MID[i][1];
                 if(x < 0 ||  x >= UVC_WIDTH || y < 0 || y >= UVC_HEIGHT)
                {
                    continue;   //无效区域直接不画
                }
                if (x >= 0 && x < UVC_WIDTH && y >= 0 && y < UVC_HEIGHT)
                {
                    ips200.draw_point(x, y+16*9, RGB565_BLUE);
                    ips200.draw_point(x+1, y+16*9, RGB565_BLUE);
                }
            }

            int screen_offset = 16 * 9;  // 144
            if(xunxian_dir==-1)
            {
                if (Lmidnum2 > 0) 
                {
                    int line_x1=0;int line_y1=0;
                    if(Lmidnum2>qianzhan)
                    {
                        line_x1 = (int)Lout_MID[qianzhan][0];
                        line_y1 = (int)Lout_MID[qianzhan][1];
                    }
                    else line_x1 = (int)Lout_MID[Lmidnum2 - 1][0];
                    if (line_x1 >= 0 && line_x1 < UVC_WIDTH) {
                        ips200.draw_line(
                            (uint16)line_x1,
                            (uint16)(line_y1 + screen_offset),//起始行
                            (uint16)line_x1,
                            (uint16)((UVC_HEIGHT - 1) + screen_offset),
                            RGB565_BLACK
                        );
                    }
                }
            }
            if(xunxian_dir==1)
            {
                if (Rmidnum > 0) 
                {
                    int line_x2=0;int line_y2=0;
                    if (Rmidnum2>qianzhan)
                    {
                        line_x2 = (int)Rout_MID[qianzhan][0];
                        line_y2 = (int)Rout_MID[qianzhan][1];
                    }
                    else line_x2 = (int)Rout_MID[Rmidnum - 1][0];
                    if (line_x2 >= 0 && line_x2 < UVC_WIDTH) 
                    {
                        ips200.draw_line(
                            (uint16)line_x2,
                            (uint16)(line_y2 + screen_offset),
                            (uint16)line_x2,
                            (uint16)((UVC_HEIGHT - 1) + screen_offset),
                            RGB565_BLACK
                        );
                    }
                }
            }      
            
            ips200.draw_line(       //搜线起始行
                        (uint16)0,
                        (uint16)UVC_HEIGHT-souxian,//搜线起始行
                        (uint16)UVC_WIDTH,
                        (uint16)UVC_HEIGHT-souxian,
                        RGB565_RED
                    );
            // ips200.draw_line(   //中线
            //         (uint16)80,  //中线
            //         (uint16)(0 + screen_offset),
            //         (uint16)80,
            //         (uint16)((UVC_HEIGHT - 1) + screen_offset),
            //         RGB565_BLACK
            //     );
                
            //         float dx=Lout_MID[Lmidnum2-1][0]-UVC_WIDTH/2,dy=UVC_HEIGHT+20-Lout_MID[Lmidnum2-1][1];//5   +16 18
            //         float angle=1*atan2f(dx, dy) * 180 / PI;  

                    // ips200.show_int(0,16*17,xunxian_dir,2); //左右寻线标志位
                    // ips200.show_float(50,16*17,get_angle(), 3,3);//误差角度
            //         ips200.show_float(50,16*17,dx, 3,3);

            //         ips200.show_int(0,16*19,Lmidnum2, 3);//zhongxian 车的中心列位置是95
            //         ips200.show_float(50,16*19,Lout_MID[18][0], 3,3);


                    // printf("zf_encoder_left = %d.\r\n", speed_L);//20  占空比  编码器 90
                    // printf("zf_encoder_right = %d.\r\n", speed_R);//30 占空比  编码器 158

                    // printf("imu_gyro_x = %d\r\n", imu_gyro_x);
                    // printf("imu_gyro_y = %d\r\n", imu_gyro_y);
                    // printf("imu_gyro_z = %d\r\n", imu_gyro_z);
                    // printf("Measure_gyro = %f\r\n", Measure_gyro);
                    // ips200.show_int(0,0,imu_gyro_x,4);
                    // ips200.show_int(0,1*16,imu_gyro_y,4);
                    // ips200.show_int(2,2*16,imu_gyro_z,4);
                    // ips200.show_float(0,3*16,Measure_gyro,4,4);
        }
         
            // ips200.show_float(50,16*17,Target_g, 3,3);
    }

    return 0; 
}