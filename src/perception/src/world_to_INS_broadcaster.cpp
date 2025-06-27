#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>

class WorldToInsBroadcaster
{
//When the class is created the constructor will automatically publish the transform.
public:
    WorldToInsBroadcaster()
    {
        publishStaticTransform();
    }


private:
    //create a static transform broadcaster object -> only transformsonce no updates
    tf2_ros::StaticTransformBroadcaster static_broadcaster_world_;

    void publishStaticTransform()
    {
        geometry_msgs::TransformStamped transformStamped;
        
        //Transform between world and INS
        transformStamped.header.stamp = ros::Time::now();
        transformStamped.header.frame_id = "world";
        transformStamped.child_frame_id = "ins";

        //Translation between world and INS 
        transformStamped.transform.translation.x = 1.0;
        transformStamped.transform.translation.y = 0.0;
        transformStamped.transform.translation.z = 0.0;

        //Rotation between world and INS 
        transformStamped.transform.rotation.x = 0.0;
        transformStamped.transform.rotation.y = 0.0;
        transformStamped.transform.rotation.z = 0.0;
        transformStamped.transform.rotation.w = 1.0;
        
        //ssend the transformation to tf2 
        static_broadcaster_world_.sendTransform(transformStamped);
        ROS_INFO("Published static transform: world to ins");
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "static_tf_world_to_ins");
    ros::NodeHandle nh;

    WorldToInsBroadcaster broadcaster;

    ros::spin();
    return 0;
}
