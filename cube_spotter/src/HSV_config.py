import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

#!/usr/bin/env python


def image_callback(msg):
    # Convert ROS Image message to OpenCV image
    bridge = CvBridge()
    cv_image = bridge.imgmsg_to_cv2(msg, "bgr8")

    # Save the image
    cv2.imshow("IMAGE", cv_image)

def image_saver():
    rospy.init_node("image_saver", anonymous=True)

    # Subscribe to the image topic
    rospy.Subscriber("/usb_cam/image_raw", Image, image_callback)

    # Spin until node is shutdown
    rospy.spin()

if __name__ == "__main__":
    image_saver()