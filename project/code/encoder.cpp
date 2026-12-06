#include "encoder.hpp"

zf_driver_encoder encoder_dir_1(ENCODER_DIR_1_PATH);
zf_driver_encoder encoder_dir_2(ENCODER_DIR_2_PATH);

int16 speed_L, speed_R;
float Measure_Speedl_least = 0, Measure_Speedr_least = 0;
float Measure_Speedl = 0, Measure_Speedr = 0;

void get_encoder(void)
{
    const float speed_filter_alpha = 0.4f;

    speed_L = encoder_dir_1.get_count();
    speed_R = encoder_dir_2.get_count();

    encoder_dir_1.clear_count();
    encoder_dir_2.clear_count();

    Measure_Speedl_least = speed_L;
    Measure_Speedr_least = speed_R;
    Measure_Speedl = Measure_Speedl * (1.0f - speed_filter_alpha) + Measure_Speedl_least * speed_filter_alpha;
    Measure_Speedr = Measure_Speedr * (1.0f - speed_filter_alpha) + Measure_Speedr_least * speed_filter_alpha;
}
