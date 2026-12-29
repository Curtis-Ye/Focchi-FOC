#ifndef __FILTER_H
#define __FILTER_H

#include "main.h"

typedef struct
{
        float tau;
        float output;
} Filter;

float low_pass_filter(Filter *filter, float Ts, float input);

#endif
