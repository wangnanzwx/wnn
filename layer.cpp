#include "layer.h"

Layer::Layer(const std::string& name, QObject *parent)
    : QObject(parent)
    , name_(name)
    , visible_(true)
    , color_(Qt::white)
    , alpha_(1.0f)
{
}
