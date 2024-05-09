import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from transformers import pipeline
from PIL import Image as Im
import numpy as np
import requests
import cv2


# load pipe
pipe = pipeline(task="depth-estimation", model="LiheYoung/depth-anything-small-hf")


# Create a CvBridge object for converting ROS images to OpenCV images
bridge = CvBridge()

def image_callback(msg):
    # Convert the ROS image message to an OpenCV image
    cv_image = bridge.imgmsg_to_cv2(msg, "bgr8")

    # load image
    # url = 'http://images.cocodataset.org/val2017/000000039769.jpg'
    # image = Image.open(requests.get(url, stream=True).raw)
    # image = Image.open('cube_spotter/src/images/image.png')

    # Convert the OpenCV image to a PIL image
    pil_image = Im.fromarray(cv_image)

    # inference
    depth = pipe(pil_image)["depth"]

    # Convert the PIL image back to an OpenCV image
    depth_cv_image = np.array(depth)

    # Save the image
    cv2.imwrite('cube_spotter/src/images/image.png', cv_image)
    cv2.imwrite('cube_spotter/src/images/depth.png', depth_cv_image)

def main():
    rospy.init_node('image_saver')

    # Subscribe to the camera image topic
    image_sub = rospy.Subscriber("/usb_cam/image_raw", Image, image_callback)

    # Spin until the node is stopped
    rospy.spin()



if __name__ == '__main__':
    main()
