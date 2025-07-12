#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <vector>

/**
 * Struct holding frame names and position for each camera.
 */
struct CameraTransform {
    std::string frame_id;
    std::string child_frame_id;
    double x, y, z;
};

/**
 * Class to broadcast static transforms for multiple cameras
 *        mounted on the same vehicle frame.
 */
class MultiCameraBroadcaster {
public:
    MultiCameraBroadcaster() {
        publishStaticTransforms();
    }

private:
    tf2_ros::StaticTransformBroadcaster static_broadcaster_;

    /**
     * Returns a fixed rotation (static) for all cameras.
     * 
     * This assumes cameras are mounted facing forward with a 
     * -90° roll and -90° yaw, converting from vehicle to camera frame.
     * 
     * return tf2::Quaternion The common rotation for all cameras.
     */
    tf2::Quaternion getCameraRotation() {
        tf2::Quaternion q;
        q.setRPY(-M_PI / 2.0, 0.0, -M_PI / 2.0);
        return q;
    }

    /**
     * Publishes all static transforms for the defined cameras.
     */
    void publishStaticTransforms() {
        std::vector<CameraTransform> cameras = {
            {"OurCar/INS", "OurCar/Sensors/RGBCameraRight",
             0.82, -0.2, 0.56},
            {"OurCar/INS", "OurCar/Sensors/RGBCameraLeft",
             0.82,  0.2, 0.56},
            {"OurCar/INS", "OurCar/Sensors/DepthCamera",
             0.82,  0.0, 0.56},
            {"OurCar/INS", "OurCar/Sensors/SemanticCamera",
             0.82,  0.0, 0.56}
        };

        tf2::Quaternion rotation = getCameraRotation();

        for (const auto& cam : cameras) {
            publishTransform(cam, rotation);
        }
    }

    /**
     *  Publishes a single static transform between frames.
     * 
     *  cam The camera transform info.
     *  rotation The rotation to apply (shared for all).
     */
    void publishTransform(
        const CameraTransform& cam,
        const tf2::Quaternion& rotation
    ) {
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

        ROS_INFO("Published static transform: %s -> %s",
                 cam.frame_id.c_str(),
                 cam.child_frame_id.c_str());
    }
};

/**
 * ROS node entry point.
 */
int main(int argc, char **argv) {
    ros::init(argc, argv, "static_tf_ins_to_cameras");
    ros::NodeHandle nh;

    MultiCameraBroadcaster broadcaster;

    ros::spin();
    return 0;
}
