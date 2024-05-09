import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from transformers import pipeline
from PIL import Image as Im
import numpy as np
import requests
import cv2
from cv2 import reprojectImageTo3D


# load pipe
pipe = pipeline(task="depth-estimation", model="LiheYoung/depth-anything-small-hf")

# focal lengths in x and y direction
fx = 651.760354
fy = 652.707229
# optical center in x and y direction
cx = 297.798112
cy = 211.686368

camera_matrix = np.array([[651.760354, 0.000000, 297.798112],   
                [0.000000, 652.707229, 211.686368],
                [0.000000, 0.000000, 1.000000]])

projection = np.array([[669.932312, 0.000000, 291.750528, 0.000000],
                       [0.000000, 671.071350, 206.404042, 0.000000],
                       [0.000000, 0.000000, 1.000000, 0.000000]])

# Q = np.array([[1, 0, 0, -width / 2.0],
#               [0, -1, 0, height / 2.0],
#               [0, 0, 0, -focal_length],  # focal_length should be in pixel units
#               [0, 0, 1, 0]])

'''
This code should give the X, Y, Z coords of the point in the cams coord system. 
The Z-axis points forward from the camera, the X-axis points to the right of the camera, and the Y-axis points down from the camera.
The origin of the camera's coordinate system is at the optical center of the camera.
'''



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
    cv_depth_map = np.array(depth)
    # print(cv_depth_map[100][100])
    colored_depth_map = cv2.applyColorMap(cv_depth_map, cv2.COLORMAP_INFERNO)


    height, width = cv_depth_map.shape
    center_distance = cv_depth_map[height // 2, width // 2]
    print("Distance at center:", center_distance)

    # pixel coords of point we want to find XYZ coords for
    u, v = width // 2, height // 2

    # Get the depth (Z-coordinate) from the depth map 
    Z = cv_depth_map[v, u]

    # Calculate the X and Y coordinates (based on pixel coords and depth)
    X = (u - cx) * Z / fx
    Y = (v - cy) * Z / fy

    print(f"X: {X}, Y: {Y}, Z: {Z}")

    # Reproject image to 3D
    # points_3D = reprojectImageTo3D(cv_depth_map, projection)
    # # Get 3D coordinates of a point
    # x, y, z = points_3D[y, x]

    # Save the image
    cv2.imwrite('cube_spotter/src/images/image.png', cv_image)
    cv2.imwrite('cube_spotter/src/images/depth.png', cv_depth_map)
    cv2.imwrite('cube_spotter/src/images/colored_depth.png', colored_depth_map)

def main():
    rospy.init_node('image_saver')

    # Subscribe to the camera image topic
    image_sub = rospy.Subscriber("/usb_cam/image_raw", Image, image_callback)

    # Spin until the node is stopped
    rospy.spin()



if __name__ == '__main__':
    main()
