#!/usr/bin/env python
from __future__ import print_function

import roslib
roslib.load_manifest('cube_spotter')
import sys
import rospy
import cv2 # Melodic might be cv3
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cube_spotter.msg import cubeData
from cube_spotter.msg import cubeArray
from cv_bridge import CvBridge, CvBridgeError
import numpy as np;
import imutils
from imutils import paths
import depthFinder

knownWidth = 0.031 # mm - if upwards
knownHeight = 0.058 # mm - if upwards

focalLength = 652.224 # Worked out from camera calibration (is focal length in pixel units?)
# knownWidth = 2.25 # inches - if sideways

# depthFinder = depthFinder.DepthFinder(320, 240)
# rospy.wait_for_message("/usb_cam/image_raw", Image)

class cube:
  def __init__(self):
    self.centreX=0.0
    self.centreY=0.0  
    self.area=0.0
    ####
    # global cube_width_pixels
    # self.centreX = centreX
    # self.centreY = centreY
    # self.width = width
    # self.length = length
    # self.height = height
    # self.area = area
    ####


# Function for finding boxes and drawing on the output image
def mask2box(mask,colour,canvas,minArea):
  
  # uncomment to see the masks:
  # cv2.imshow(f'Mask - {colour}', mask) # This is the mask that is used to find the contours

  # convert image into contours
  contours, hierachy = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
  # cntrs = imutils.grab_contours(contours)
  # largestCntr = max(cntrs, key = cv2.contourArea)
  

  cubeList=dict()

  # Remove small areas
  minRect = []
  for i, c in enumerate(contours):

      if cv2.contourArea(c) > minArea:
        minRect.append(cv2.minAreaRect(c))

    
  for i, c in enumerate(minRect):
    tempCube=cube()  
    box = cv2.boxPoints(minRect[i])
    centre=minRect[i][0]
    size=minRect[i][1]
    tempCube.centreX=centre[0]
    tempCube.centreY=centre[1]
    tempCube.area=size[0]*size[1]
    cubeList[i]=tempCube
    box = np.intp(box) #np.intp: Integer used for indexing (same as C ssize_t; normally either int32 or int64)
    cv2.drawContours(canvas, [box], 0, colour)

    print(tempCube.area)
    # cv2.drawContours(canvas, [box], -1, (0, 255, 0), 2)


  return canvas, cubeList, minRect

# calculate the distance from the camera to the object
def distanceToCamera(knownSize, focalLength, pixelSize): # pixelWidth is the width of the object in pixels  
	return (knownSize * focalLength) / pixelSize # return distance from marker to camera

# Image erosion (remove edge of shapes and small blobs)
def erode(image,erosion_size):

    erosion_shape = cv2.MORPH_ELLIPSE
    
    element = cv2.getStructuringElement(erosion_shape, (2 * erosion_size + 1, 2 * erosion_size + 1),
                                       (erosion_size, erosion_size))
    
    eroded = cv2.erode(image, element)

    return eroded

# Image dilation (make blobs bigger)
def dilate(image, dilation_size):

    dilation_shape = cv2.MORPH_ELLIPSE
    element = cv2.getStructuringElement(dilation_shape, (2 * dilation_size + 1, 2 * dilation_size + 1),
                                       (dilation_size, dilation_size))
    dilated = cv2.dilate(image, element)

    return dilated


class cubeSpotter:

  def __init__(self):

    # Define the colour ranges used to detect the blocks
    # Looking at the hsv image can be used to tune the values
    # When looking at the colours in an image, the colour channels are always labelled as RGB
    # OpenCv uses BGR image format, so when passing through colours the channels are actually mapped as:
    # B = Hue
    # G = Sat
    # R = Val

    # Yellow 
    #self.hsvYellowLow=(21.0000, 95.0000, 55.0000) #bright light
    #self.hsvYellowHigh=(36.0000, 255.0000, 255.0000) #bright light
    self.hsvYellowLow=(20.0000, 100.0000, 76.0000) #dark light
    self.hsvYellowHigh=(35.0000, 255.0000, 255.0000) #dark light

    # Blue
    #self.hsvBlueLow=(93.0000, 105.0000, 45.0000) #brigt light
    #self.hsvBlueHigh=(120,255,255) #bright light
    self.hsvBlueLow=(92.0000, 44.0000, 53.0000) #dark light
    self.hsvBlueHigh=(130,255,255)#dark light

    # Red
    #self.hsvRedLow1=(0.0000, 75.0000, 35.0000) #in bright light
    self.hsvRedLow1=(0.0000, 85.0000, 33.0000) #in dim light
    self.hsvRedHigh1=(5.000,255,255)
    #self.hsvRedLow2=(170.0000, 75.0000, 36.0000) #bright light
    self.hsvRedLow2=(165.0000, 85.0000, 33.0000)#dim light
    self.hsvRedHigh2=(180,255,255)

    #green
    self.hsvGreenLow=(32.0000, 59.0000, 49.0000)
    self.hsvGreenHigh=(77.000 ,255.000 ,255.000)

    #orange
    #self.hsvOrangeLow=(8.0000, 148.0000, 109.0000) #bright light
    #self.hsvOrangeHigh=(19.000 ,255.000 ,255.000) #bright light
    self.hsvOrangeLow=(6.0000, 86.0000, 80.0000) #dim light
    self.hsvOrangeHigh=(19.000 ,255.000 ,255.000) #dim light

    #purple
    #self.hsvPurpleLow=(121.0000, 26.0000, 40.0000)#bright
    #self.hsvPurpleHigh=(163.000 ,255.000 ,255.000)#bright
    self.hsvPurpleLow=(122.0000, 3.0000, 13.0000)#dim
    self.hsvPurpleHigh=(175.000 ,255.000 ,255.000)#dim

    #black
    # self.hsvBlackLow=(0.0000, 0.0000, 0.0000)
    # self.hsvBlackHigh=(179.000 ,255.000 ,44.000)
    self.hsvBlackLow=(0.0000, 0.0000, 11.0000)
    self.hsvBlackHigh=(179.000 ,21.000 ,51.000)

    # Use the openCV bridge
    self.bridge = CvBridge()

    # Create a subscriber
    self.image_sub = rospy.Subscriber("/usb_cam/image_raw",Image,self.callback)

    # Create a publisher
    self.cube_pub = rospy.Publisher('cubes',cubeArray,queue_size=10) # published at the end of callback function




  # Cubes are detected in every frame that is sent by the camera.
  def callback(self,data):
    try:
      cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
    except CvBridgeError as e:
      print(e)

    # Using cv_image as the image
    # Convert to HSV colorspace
    hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

    # Create a mask for each colour being tracked
    # mask = cv2.inRange(hsv_image, darkerColour, brighterColour)

    maskYellow = cv2.inRange(hsv_image, self.hsvYellowLow, self.hsvYellowHigh)
    maskBlue = cv2.inRange(hsv_image, self.hsvBlueLow, self.hsvBlueHigh)
    maskGreen = cv2.inRange(hsv_image, self.hsvGreenLow, self.hsvGreenHigh)
    maskOrange = cv2.inRange(hsv_image, self.hsvOrangeLow, self.hsvOrangeHigh)
    maskPurple = cv2.inRange(hsv_image, self.hsvPurpleLow, self.hsvPurpleHigh)
    maskBlack = cv2.inRange(hsv_image, self.hsvBlackLow, self.hsvBlackHigh)

    # Red is the difficult case, as it wraps around the zero point
    maskRed1 = cv2.inRange(hsv_image, self.hsvRedLow1, self.hsvRedHigh1)
    maskRed2 = cv2.inRange(hsv_image, self.hsvRedLow2, self.hsvRedHigh2)
    maskRed = maskRed1+maskRed2

    # Erode then Dilate the image to remove small elements
    erodedMaskRed=erode(maskRed, 11)
    erodedMaskBlue=erode(maskBlue, 11)
    erodedMaskYellow=erode(maskYellow, 11)
    erodedMaskGreen=erode(maskGreen, 11)  
    erodedMaskOrange=erode(maskOrange, 11)
    erodedMaskPurple=erode(maskPurple, 11)
    erodedMaskBlack=erode(maskBlack, 11)

    dilatedMaskRed=dilate(erodedMaskRed, 11)
    dilatedMaskBlue=dilate(erodedMaskBlue, 11)
    dilatedMaskYellow=dilate(erodedMaskYellow, 11)
    dilatedMaskGreen=dilate(erodedMaskGreen, 11)
    dilatedMaskOrange=dilate(erodedMaskOrange, 11)
    dilatedMaskPurple=dilate(erodedMaskPurple, 11)
    dilatedMaskBlack=dilate(erodedMaskBlack, 11)


    # Minimum area of objects to find in pixels
    minArea=1000

    # Draw onto the original image
    canvas=cv_image

    # Find the objects in each mask - colours are BGR - draw on the "canvas"
    canvas,cubeListRed, boundaryBoxRed = mask2box(dilatedMaskRed,(0,0,255),canvas,minArea)
    canvas,cubeListBlue, boundaryBoxBlue = mask2box(dilatedMaskBlue,(255,0,0),canvas,minArea)
    canvas,cubeListYellow, boundaryBoxYellow = mask2box(dilatedMaskYellow,(0,255,255),canvas,minArea)
    canvas,cubeListGreen, boundaryBoxGreen = mask2box(dilatedMaskGreen,(0,255,0),canvas,minArea) 
    canvas,cubeListOrange, boundaryBoxOrange = mask2box(dilatedMaskOrange,(0,128,255),canvas,minArea)
    canvas,cubeListPurple, boundaryBoxPurple = mask2box(dilatedMaskPurple,(255,0,126),canvas,minArea)
    canvas,cubeListBlack, boundaryBoxBlack = mask2box(dilatedMaskBlack,(0,0,0),canvas,minArea)

    # rBoxCentre, (rBoxWidth, rBoxHeight), rBoxAngle = boundaryBoxRed

    ####
    cv_image[240,320] = [0,255,0]
    ####

    if len(boundaryBoxRed) > 0:
      boundaryBoxRed = max(boundaryBoxRed)
      # print(f'Red boundary box: {boundaryBoxRed}')
      self.distanceRed = distanceToCamera(knownWidth, focalLength, min(boundaryBoxRed[1])) # in mm
      print(f'RED DISTANCE: {self.distanceRed}')
      # cv2.putText(cv_image, str(distance), (cv_image.shape[1] - 200, cv_image.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (0, 255, 0), 3)	  
    
    if len(boundaryBoxBlue) > 0:
      boundaryBoxBlue = max(boundaryBoxBlue)
      # print(f'Blue boundary box: {boundaryBoxBlue}')
      self.distanceBlue = distanceToCamera(knownWidth, focalLength, min(boundaryBoxBlue[1])) # flipped width and height ?
      print(f'BLUE DISTANCE: {self.distanceBlue}')
      # cv2.putText(cv_image, str(distance), (cv_image.shape[1] - 200, cv_image.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (0, 255, 0), 3)
    
    if len(boundaryBoxYellow) > 0: 
      boundaryBoxYellow = max(boundaryBoxYellow)
      # print(f'Yellow boundary box: {boundaryBoxYellow}')
      self.distanceYellow = distanceToCamera(knownWidth, focalLength, min(boundaryBoxYellow[1])) # flipped width and height ?
      print(f'YELLOW DISTANCE: {self.distanceYellow}')
      # cv2.putText(cv_image, str(distance), (cv_image.shape[1] - 200, cv_image.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (0, 255, 0), 3)

    if len(boundaryBoxGreen) > 0:
      boundaryBoxGreen = max(boundaryBoxGreen)
      # print(f'Green boundary box: {boundaryBoxGreen}')
      self.distanceGreen = distanceToCamera(knownWidth, focalLength, min(boundaryBoxGreen[1]))
      print(f'GREEN DISTANCE: {self.distanceGreen}')
      # cv2.putText(cv_image, str(distance), (cv_image.shape[1] - 200, cv_image.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (0, 255, 0), 3)

    if len(boundaryBoxOrange) > 0:
      boundaryBoxOrange = max(boundaryBoxOrange)
      # print(f'Orange boundary box: {boundaryBoxOrange}')
      self.distanceOrange = distanceToCamera(knownWidth, focalLength, min(boundaryBoxOrange[1]))
      print(f'ORANGE DISTANCE: {self.distanceOrange}')
      # cv2.putText(cv_image, str(distance), (cv_image.shape[1] - 200, cv_image.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (0, 255, 0), 3)

    if len(boundaryBoxPurple) > 0:
      boundaryBoxPurple = max(boundaryBoxPurple)
      # print(f'Purple boundary box: {boundaryBoxPurple}')
      self.distancePurple = distanceToCamera(knownWidth, focalLength, min(boundaryBoxPurple[1]))
      print(f'PURPLE DISTANCE: {self.distancePurple}')
      # cv2.putText(cv_image, str(distance), (cv_image.shape[1] - 200, cv_image.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (0, 255, 0), 3)

    if len(boundaryBoxBlack) > 0:
      boundaryBoxBlack = max(boundaryBoxBlack)
      # print(f'Black boundary box: {boundaryBoxBlack}')
      self.distanceBlack = distanceToCamera(knownWidth, focalLength, min(boundaryBoxBlack[1]))
      print(f'BLACK DISTANCE: {self.distanceBlack}')
      # cv2.putText(cv_image, str(distance), (cv_image.shape[1] - 200, cv_image.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (0, 255, 0), 3)

    cv2.imshow("Detected Objects", cv_image)
    cv2.waitKey(3) # This redraws the window

    # Get the size of the image to normalise the output
    (rows,cols,channels) = cv_image.shape

    # Return the cube data
    returnCubeArray=cubeArray()
    
    for c in range(len(cubeListRed)):
      tempCube=cubeData()
      tempCube.cube_colour='red'
      tempCube.area=cubeListRed[c].area
      tempCube.normalisedCoordinateX=cubeListRed[c].centreX/cols
      tempCube.normalisedCoordinateY=cubeListRed[c].centreY/rows
      tempCube.distance = self.distanceRed
      returnCubeArray.cubes.append(tempCube)

    for c in range(len(cubeListBlue)):
      tempCube=cubeData()
      tempCube.cube_colour='blue'
      tempCube.area=cubeListBlue[c].area
      tempCube.normalisedCoordinateX=cubeListBlue[c].centreX/cols
      tempCube.normalisedCoordinateY=cubeListBlue[c].centreY/rows
      tempCube.distance = self.distanceBlue
      returnCubeArray.cubes.append(tempCube)

    for c in range(len(cubeListYellow)):
      tempCube=cubeData()
      tempCube.cube_colour='yellow'
      tempCube.area=cubeListYellow[c].area
      tempCube.normalisedCoordinateX=cubeListYellow[c].centreX/cols
      tempCube.normalisedCoordinateY=cubeListYellow[c].centreY/rows
      tempCube.distance = self.distanceYellow
      returnCubeArray.cubes.append(tempCube)   

    for c in range(len(cubeListGreen)):
      tempCube=cubeData()
      tempCube.cube_colour='green'
      tempCube.area=cubeListGreen[c].area
      tempCube.normalisedCoordinateX=cubeListGreen[c].centreX/cols
      tempCube.normalisedCoordinateY=cubeListGreen[c].centreY/rows
      tempCube.distance = self.distanceGreen
      returnCubeArray.cubes.append(tempCube)

    for c in range(len(cubeListOrange)):
      tempCube=cubeData()
      tempCube.cube_colour='orange'
      tempCube.area=cubeListOrange[c].area
      tempCube.normalisedCoordinateX=cubeListOrange[c].centreX/cols
      tempCube.normalisedCoordinateY=cubeListOrange[c].centreY/rows
      tempCube.distance = self.distanceOrange
      returnCubeArray.cubes.append(tempCube)

    for c in range(len(cubeListPurple)):
      tempCube=cubeData()
      tempCube.cube_colour='purple'
      tempCube.area=cubeListPurple[c].area
      tempCube.normalisedCoordinateX=cubeListPurple[c].centreX/cols
      tempCube.normalisedCoordinateY=cubeListPurple[c].centreY/rows
      tempCube.distance = self.distancePurple
      returnCubeArray.cubes.append(tempCube)

    for c in range(len(cubeListBlack)):
      tempCube=cubeData()
      tempCube.cube_colour='black'
      tempCube.area=cubeListBlack[c].area
      tempCube.normalisedCoordinateX=cubeListBlack[c].centreX/cols
      tempCube.normalisedCoordinateY=cubeListBlack[c].centreY/rows
      tempCube.distance = self.distanceBlack
      returnCubeArray.cubes.append(tempCube)

    try:
      self.cube_pub.publish(returnCubeArray)
    except CvBridgeError as e:
      print(e)



def main(args):
  ic = cubeSpotter()
  rospy.init_node('cube_spotter', anonymous=True)
  try:
    rospy.spin()
  except KeyboardInterrupt:
    print("Shutting down")
  cv2.destroyAllWindows()

if __name__ == '__main__':
    main(sys.argv)
