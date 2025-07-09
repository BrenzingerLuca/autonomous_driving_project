#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <vector>

struct CameraTransform {
    std::string frame_id;
    std::string child_frame_id;
    double x, y, z;
};

class MultiCameraBroadcaster
{
public:
    MultiCameraBroadcaster()
    {
        publishStaticTransforms();
    }

private:
    tf2_ros::StaticTransformBroadcaster static_broadcaster_;

    tf2::Quaternion getCameraRotation()
    {
        tf2::Quaternion q;
        //tf2::Quaternion q_z, q_x;
        //q_z.setRPY(0.0, 0.0, -M_PI / 2);     // -90° um Z
        //q_x.setRPY(-M_PI / 2, 0.0, 0.0);     // -90° um X
        q.setRPY(-M_PI / 2.0, 0.0, -M_PI / 2.0);
        return q;
    }

    void publishStaticTransforms()
    {
        std::vector<CameraTransform> cameras = {
            {"OurCar/INS", "OurCar/Sensors/RGBCameraRight", 0.82, 0.0, 0.56},
            {"OurCar/INS", "OurCar/Sensors/RGBCameraLeft", 0.82, -0.0, 0.56},
            {"OurCar/INS", "OurCar/Sensors/DepthCamera", 0.82, 0.0, 0.56},
            {"OurCar/INS", "OurCar/Sensors/SemanticCamera", 0.82, 0.0, 0.56}
        };

        tf2::Quaternion shared_rotation = getCameraRotation();

        for (const auto& cam : cameras)
        {
            publishTransform(cam, shared_rotation);
        }
    }

    void publishTransform(const CameraTransform& cam, const tf2::Quaternion& rotation)
    {
        geometry_msgs::TransformStamped transformStamped;
        transformStamped.header.stamp = ros::Time::now();
        transformStamped.header.frame_id = cam.frame_id;
        transformStamped.child_frame_id = cam.child_frame_id;

        transformStamped.transform.translation.x = cam.x;
        transformStamped.transform.translation.y = cam.y;
        transformStamped.transform.translation.z = cam.z;

        transformStamped.transform.rotation.x = rotation.x();
        transformStamped.transform.rotation.y = rotation.y();
        transformStamped.transform.rotation.z = rotation.z();
        transformStamped.transform.rotation.w = rotation.w();

        static_broadcaster_.sendTransform(transformStamped);
        ROS_INFO("Published static transform: %s to %s", cam.frame_id.c_str(), cam.child_frame_id.c_str());
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "static_tf_ins_to_cameras");
    ros::NodeHandle nh;

    MultiCameraBroadcaster broadcaster;

    ros::spin();
    return 0;
}
