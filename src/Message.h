#ifndef Message_INCLUDE_H
#define Message_INCLUDE_H

#include <string>
#include <iostream>
#include <opencv2/imgproc/imgproc.hpp>

class Message
{
public:
    template<typename T>
    static void print(const std::string& message, const T& value)
    {
        std::cout << message << value << std::endl;
    }

    static void print(const std::string& message, const cv::Point3d& p);
};

#if(MESSAGE_ON)
#define MESSAGE(x,y) Message::print(x,y)
#else
#define MESSAGE(x,y) 
#endif // MESSAGE_ON

#endif // Message_INCLUDE_H