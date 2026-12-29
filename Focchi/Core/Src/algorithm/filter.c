#include "filter.h"

/* Ts为采样周期，tau为时间常数 */
float low_pass_filter(Filter *filter, float Ts, float input)
{
    float alpha = Ts / (Ts + filter->tau);

    filter->output = filter->output + alpha * (input - filter->output);

    return filter->output;
}
