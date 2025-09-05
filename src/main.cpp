#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>

using namespace cv;
using namespace std;

class UsbCameraNode : public rclcpp::Node
{
public:
    UsbCameraNode() : Node("usb_camera_node")
    {
        this->declare_parameter("camera_device_id", 0);
        this->declare_parameter("rate", 10);
        
        camera_device_id_ = this->get_parameter("camera_device_id").as_int();
        rate_ = this->get_parameter("rate").as_int();
        
        RCLCPP_INFO(this->get_logger(), "camera_device_id: %d rate: %d", camera_device_id_, rate_);
        
        image_transport::ImageTransport it(shared_from_this());
        image_pub_ = it.advertise("image", 10);
        
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000 / rate_),
            std::bind(&UsbCameraNode::timer_callback, this));
        
        cap_.open(camera_device_id_);
        if (!cap_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open camera device %d", camera_device_id_);
        }
    }

private:
    void timer_callback()
    {
        Mat frame;
        cap_ >> frame;
        
        if (!frame.empty()) {
            std_msgs::msg::Header header;
            header.stamp = this->get_clock()->now();
            header.frame_id = "camera_frame";
            
            sensor_msgs::msg::Image::SharedPtr msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
            image_pub_.publish(msg);
        }
    }
    
    image_transport::Publisher image_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    VideoCapture cap_;
    int camera_device_id_;
    int rate_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UsbCameraNode>());
    rclcpp::shutdown();
    return 0;
}