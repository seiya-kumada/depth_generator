#ifndef RangeImageGeneratorParameters_INCLUDE_H
#define RangeImageGeneratorParameters_INCLUDE_H

#include "common.h"

struct RangeImageGeneratorParameters
{
    common::PathInfo    input_;
    common::PathInfo    output_;
    std::string         mode_;
    std::string         phase_;
    std::string         scale_;
    double              scale_value_;
    double              number_;
};

#endif // RangeImageGeneratorParameters_INCLUDE_H
