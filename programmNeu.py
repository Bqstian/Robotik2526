# Imports:
from controller import Robot, GPS, Camera, Emitter, Receiver, Gyro, DistanceSensor, PositionSensor
# from skimage.metrics import structural_similarity as ssim
import numpy as np
#import pytesseract             #### TODO: 3 4x4 Bereiche nach schwarzen Pixeln durchsuchen: Oben, Mitte und Unten
import cv2                      #### TODO: Daraus folgt: S, H und U (s. Funktion getSign)
import math
import struct

# Settings

# Var:
timeStep:int = 32       # Zeit für einen Simulationsschritt 
max_velocity:float = 3  #6.27 # Maximale Geschwindigkeit des Roboters. s.Dokumentation (eig. 6,28...) 
image, r, g, b, gpsX, gpsY, gpsZ, img_l, img_c, img_r, cam_img_l, cam_img_c, cam_img_r = (None,)*13
imagePath:str = "/home/webots/Image"

# Objekte:
robot:Robot = Robot()
#cam = erkennen (s. unten)
wheel1 = robot.getDevice("wheel1 motor")   # Motor  linkes Rad
wheel2 = robot.getDevice("wheel2 motor")   # Motor rechtes Rad
rotationsSensorLinks:PositionSensor = wheel1.getPositionSensor()    # Rotationssensoren
rotationsSensorRechts:PositionSensor = wheel2.getPositionSensor()
usVorne:DistanceSensor = robot.getDevice("distance sensor1")        # US-Sensoren (0-8)
gps:GPS = robot.getDevice("gps")                    # GPS-Sensor
colorSensor = robot.getDevice("colour_sensor")  # Farb-Sensor
cam_c:Camera = robot.getDevice("camera2")
cam_r:Camera = robot.getDevice("camera3")
cam_l:Camera = robot.getDevice("camera1")
lidar = robot.getDevice("lidar")

# Setup:
wheel1.setPosition(float("inf"))       # Unendliche Rotation
wheel2.setPosition(float("inf"))
rotationsSensorLinks.enable(timeStep)
rotationsSensorRechts.enable(timeStep)
usVorne.enable(timeStep)        # US-Sensor
gps.enable(timeStep)                    # GPS-Sensor
colorSensor.enable(timeStep)            # Farb-Sensor
startZeit = robot.getTime()             # Startzeit für spätere Berechnungen
cam_c.enable(timeStep)
cam_r.enable(timeStep)
cam_l.enable(timeStep)
lidar.enable(timeStep)


counter:int = 0
while robot.step(timeStep) != -1:
    
    rangeImage = lidar.getRangeImage();
    
    print(str(round(rangeImage[1024],3)) + " ", end='')
    print(str(round(rangeImage[1152],3)) + " ", end='')
    print(str(round(rangeImage[1280],3)) + " ", end='')
    print(str(round(rangeImage[1408],3)) + " ", end='')