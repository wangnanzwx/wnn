#include "tf_frame.h"

TFFrame::TFFrame(const std::string& name)
    : name_(name)
    , parent_(nullptr)
{
}
