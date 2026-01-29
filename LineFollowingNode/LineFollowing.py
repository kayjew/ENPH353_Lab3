#!/usr/bin/env python3

import rospy
import cv2
import numpy as np
import sys

from std_msgs.msg import String
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

class linefollowing:
    def __init__(self):
       self.bridge = CvBridge()

       #Set-up publisher subscriber relationship
       self.cmd_pub = rospy.Publisher('/cmd_vel', Twist,queue_size=1)
       self.image_sub = rospy.Subscriber('/robot/camera1/image_raw',Image,self.callback)
   
    def callback(self,data):
       cmd = Twist()
       p=200

       #Attempts to convert image to something readable by cv2, if not possible throws 'e' for error
       try:
         cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
       except CvBridgeError as e:
         print(e)

       width = cv_image.shape[1]
   
       #Convert image to binary
       gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)

       thresh = 200
      
       _, img_bin = cv2.threshold(
           gray, thresh, 255, cv2.THRESH_BINARY_INV
       )

       #Find contours
       contours, _ = cv2.findContours(
           img_bin, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE
       )
       
       cv2.imshow("Original Camera", cv_image)
       cv2.imshow("Thresholded Image", img_bin)
       cv2.waitKey(1)

       #If there are no contours, twist 90 degrees
       if len(contours) == 0:
          cmd.linear.x = 0
          cmd.angular.z = .5
          try:
            self.cmd_pub.publish(cmd)
          except CvBridgeError as e:
            print(e)
          return

       #Find the lowest y contour
       contour_maxy = 0
       lowest_contour = None

       for contour in contours:
            maxy = np.max(contour[:, 0, 1])
            if maxy > contour_maxy:
                contour_maxy = maxy
                lowest_contour = contour

       #Find the x-coordinates of the midle of the line for the lowest y contour
       bottom_line = lowest_contour[lowest_contour[:, 0, 1] == contour_maxy]
       min_x = np.min(bottom_line[:, 0, 0])
       max_x = np.max(bottom_line[:, 0, 0])
       center_pt = (int((max_x+min_x)/2), int(contour_maxy))

       allign_to_centre = center_pt[0]-(width/2)

       cmd.linear.x = .2
       cmd.angular.z = -allign_to_centre/p

       try:
          self.cmd_pub.publish(cmd)
       except CvBridgeError as e:
          print(e)

def main(args):
   rospy.init_node('LineFollowing', anonymous=True)
   lf = linefollowing()
   rospy.spin()
   

if __name__ == '__main__':
    main(sys.argv)          

   
     