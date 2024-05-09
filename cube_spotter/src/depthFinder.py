import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import sys
from dpt import function_name
# from depth_anything.dpt import DepthAnything
# sys.path.append('/home/lunet/wszd/catkin_ws/src/Robotics-Planning-and-Control-Coursework/Robotics-Planning-and-Control-Coursework/Depth-Anything/depth_anything')
sys.path.insert(0, '/home/lunet/wszd/catkin_ws/src/Robotics-Planning-and-Control-Coursework/Robotics-Planning-and-Control-Coursework/Depth-Anything/depth_anything')
 


# Create a CvBridge object for converting ROS images to OpenCV images
bridge = CvBridge()

def image_callback(msg):
    # Convert the ROS image message to an OpenCV image
    cv_image = bridge.imgmsg_to_cv2(msg, "bgr8")

    # Save the image
    cv2.imwrite('cube_spotter/src/images/image.png', cv_image)

def main():
    rospy.init_node('image_saver')

    # Subscribe to the camera image topic
    image_sub = rospy.Subscriber("/usb_cam/image_raw", Image, image_callback)

    # Spin until the node is stopped
    rospy.spin()

if __name__ == '__main__':
    main()