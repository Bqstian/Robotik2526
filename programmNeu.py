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

max = ""
start = 0

counter:int = 0

#Definiere die Rotationssensoren
rotationsSensorLinks = wheel1.getPositionSensor()    # Encoder initialization
rotationsSensorRechts = wheel2.getPositionSensor()

#Aktiviere die Rotationssensoren (ACHTUNG: Alle Sensoren müssen aktiviert werden, damit man sie nutzen kann).
rotationsSensorLinks.enable(timeStep)   
rotationsSensorRechts.enable(timeStep)

#Setzte die Motoren der Räder auf unendliche Roration, d. h. die Räder hören nicht auf zu drehen, fallls mit einer bestimmten Geschwindigkeit angestellt wurden 
wheel1.setPosition(float("inf"))       
wheel2.setPosition(float("inf"))



def groeßte_richtung():
    fahren = 0
    global start
    global max
    if start != 1:
        if (round(rangeImage[1024],3) > round(rangeImage[1280],3) and round(rangeImage[1024],3) > round(rangeImage[640],3) and round(rangeImage[1024],3) > round(rangeImage[1408],3)):
            max = "links"
            
        elif(round(rangeImage[1280],3) > round(rangeImage[640],3) and round(rangeImage[1280],3) > round(rangeImage[1408],3)):
            max = "rechts"
        
        elif(round(rangeImage[640],3) > round(rangeImage[1408],3)):
            max = "vorne"
        
        else:
            max = "hinten"
    if (round(rangeImage[640],3) >0.06):
        fahren = 1
    else:
        fahren = 0
        start = 0
    if max == "vorne" and fahren == 1:
        start = 1
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(6.0)
        print(fahren)
    print(max)


def drehe_rechts():
    wheel1.setVelocity(3.0)
    wheel2.setVelocity(-3.0)

def drehe_links():
    wheel1.setVelocity(-3.0)
    wheel2.setVelocity(3.0)


while robot.step(timeStep) != -1:
    
    rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image

    print(str(len(rangeImage)) + " ", end='')
    
    # Print the first 10 values of the range image.
    # The range image stores the distances from left to right, from first to last layer
   # for i in range(0, len(rangeImage), 204) :
   #     print(str(round(rangeImage[i],3)) + " ", end='')
   #   i = i +10        
    wheel1.setVelocity(0)
    wheel2.setVelocity(0) 
    #if (round(rangeImage[1152],3)) < 0.1:
        #print("Wand !!!")
        #wheel1.setVelocity(6.0)
        #wheel2.setVelocity(-6.0) 

    #if (round(rangeImage[0],3)) < 100:
    print("Wand links: " + str((round(rangeImage[1024],3))))

    #if (round(rangeImage[512],3)) < 100:
    print("Wand vorne: " +str(round(rangeImage[600],3)))

    #if (round(rangeImage[1024],3)) < 100:
    print("Wand rechts: " + str(round(rangeImage[1280],3)))

    #if (round(rangeImage[1536],3)) < 100:
    print("Wand hinten: " + str(round(rangeImage[1408],3)))

    #max = "links" if (rangeImage[1024],3 > rangeImage[1280],3 and rangeImage[1024],3 > rangeImage[640],3 and rangeImage[1024],3 > rangeImage[1408],3) else "rechts" if (rangeImage[1280],3 > rangeImage[640],3 and rangeImage[1280],3 > rangeImage[1408],3) else "vorne" if (rangeImage[640],3 > rangeImage[1408],3) else "hinten"

    groeßte_richtung()


    print(max)

