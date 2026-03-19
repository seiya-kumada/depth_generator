#include "Message.h"

void Message::print(const std::string& message, const cv::Point3d& p)
{
    std::cout << message << p.x << ", " << p.y << ", " << p.z << std::endl;
}

