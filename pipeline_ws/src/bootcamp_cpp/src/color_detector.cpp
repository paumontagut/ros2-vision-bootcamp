// Color detector in C++ (rclcpp + cv_bridge + OpenCV). Same idea as the Python detector.
//
// Subscribes:  /camera/image_raw             (sensor_msgs/Image)
// Publishes:   /cpp/centroid                 (geometry_msgs/PointStamped, pixels: x = u, y = v, z = area)
//              /cpp/debug_image              (sensor_msgs/Image)
// Parameters:  h_min h_max s_min s_max v_min v_max (int, HSV), min_area (double)
//
//   ros2 run bootcamp_cpp color_detector --ros-args -p h_min:=90 -p h_max:=130
//   ros2 param set /color_detector h_min 100        (read on every image, so it applies live)

#include <algorithm>
#include <memory>
#include <vector>

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>   // Jazzy and newer
#else
#include <cv_bridge/cv_bridge.h>     // Humble
#endif
#include <geometry_msgs/msg/point_stamped.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

class ColorDetector : public rclcpp::Node
{
public:
  ColorDetector()
  : Node("color_detector")
  {
    // Default: red-ish low range. Red also lives at H 170-179, see 03_vision_chuleta.md.
    declare_parameter("h_min", 0);
    declare_parameter("h_max", 10);
    declare_parameter("s_min", 120);
    declare_parameter("s_max", 255);
    declare_parameter("v_min", 70);
    declare_parameter("v_max", 255);
    declare_parameter("min_area", 300.0);

    // SensorDataQoS = best effort: receives from best effort and reliable publishers.
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&ColorDetector::on_image, this, std::placeholders::_1));
    pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/cpp/centroid", 10);
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>("/cpp/debug_image", 10);
    RCLCPP_INFO(get_logger(), "color_detector ready");
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    cv_bridge::CvImagePtr cv;
    try {
      cv = cv_bridge::toCvCopy(msg, "bgr8");   // copy: we draw on it
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge: %s", e.what());
      return;
    }

    cv::Mat hsv, mask;
    cv::cvtColor(cv->image, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(
      hsv,
      cv::Scalar(get_parameter("h_min").as_int(), get_parameter("s_min").as_int(), get_parameter("v_min").as_int()),
      cv::Scalar(get_parameter("h_max").as_int(), get_parameter("s_max").as_int(), get_parameter("v_max").as_int()),
      mask);
    cv::Mat kernel = cv::Mat::ones(5, 5, CV_8U);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    const double min_area = get_parameter("min_area").as_double();

    // Largest contour above the minimum area.
    auto best = std::max_element(
      contours.begin(), contours.end(),
      [](const auto & a, const auto & b) {return cv::contourArea(a) < cv::contourArea(b);});
    if (best != contours.end() && cv::contourArea(*best) >= min_area) {
      const cv::Moments m = cv::moments(*best);
      if (m.m00 > 0) {
        const double cx = m.m10 / m.m00, cy = m.m01 / m.m00;
        geometry_msgs::msg::PointStamped out;
        out.header = msg->header;               // stamp and frame of the image
        out.point.x = cx;
        out.point.y = cy;
        out.point.z = cv::contourArea(*best);
        pub_->publish(out);

        cv::rectangle(cv->image, cv::boundingRect(*best), cv::Scalar(0, 255, 0), 2);
        cv::circle(cv->image, cv::Point(static_cast<int>(cx), static_cast<int>(cy)), 4, cv::Scalar(0, 0, 255), -1);
      }
    }
    debug_pub_->publish(*cv->toImageMsg());
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ColorDetector>());
  rclcpp::shutdown();
  return 0;
}
