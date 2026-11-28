#ifndef DETECTION_H
#define DETECTION_H

#include <string>

struct Detection
{
    int id;

    std::string type;

    double latitude;

    double longitude;
};

#endif