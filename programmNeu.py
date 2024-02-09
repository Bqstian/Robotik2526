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


min = str("")
max = str("")
start = 1
fahren = 0

vorne = str("")
links = str("")
rechts = str("")
hinten = str("")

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



class erkennen():
    rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image

    print(str(len(rangeImage)) + " ", end='')
    
    def groeßte_richtung():
        global max
        if start != 0:     
            
            if (round(rangeImage[1024],3) > round(rangeImage[1280],3) and round(rangeImage[1024],3) > round(rangeImage[640],3) and round(rangeImage[1024],3) > round(rangeImage[1408],3)):
                max = "links"
                
            elif(round(rangeImage[1280],3) > round(rangeImage[640],3) and round(rangeImage[1280],3) > round(rangeImage[1408],3)):
                max = "rechts"
            
            elif(round(rangeImage[640],3) > round(rangeImage[1408],3)):
                max = "vorne"
            
            else:
                max = "hinten"
            print("ich bin in groeßte")


    def wand():
        global fahren
        global start
        print("gggggggggggggg")
        """if (round(rangeImage[0],3)) < 100:
         print("Wand linkut s: " + str((round(rangeImage[1024],3))))

        if (round(rangeImage[512],3)) < 100:
         print("Wand vorne: " + str(round(rangeImage[1152],3))+  str(round(rangeImage[600],3)))

        if (round(rangeImage[1024],3)) < 100:
         print("Wand rechts: " + str(round(rangeImage[1280],3)))

        if (round(rangeImage[1536],3)) < 100:
         print("Wand hinten: " + str(round(rangeImage[1408],3)))
        """
        if (round(rangeImage[640],3) >0.06):
            fahren = 1
        else:
            fahren = 0
            start = 0
        
        print((fahren))
        
    def floor(r, g, b) -> int:
        #0: keine zone, die man erkennen soll
        #1: Loch
        #2: Swampland
        #3: Blaue Flaeche, Verbindung Flaeche 1 und 2
        #4: Lilafarbene Flaeche, Verbindung Flaeche 2 und 3 
        #6: Rot Flaeche, Verbindung Flaeche 3 und 4 
        #7: Gruene Flaeche, Verbindung Flaeche 4 und 1 
        #8: Checkpoints
    
        if (r >= 180 and r <= 255) and (g >= 180 and g <= 255) and (b >= 180 and b <= 255):
            return 0
        elif ((r < 50) and (g < 50) and (b < 50)):    
            return 1
        elif (r >= 190 and r <= 225) and (g >= 160 and g <= 190) and (b >= 90 and b <= 115):
            return 2
        elif (r >= 50 and r <= 80) and (g >= 50 and g <= 80) and (b >= 245 and b <= 255): 
            return 3
        elif (r >= 130 and r <= 160) and (g >= 50 and g <= 90) and (b >= 210 and b <= 255):
            return 4
        elif (r >= 245) and (g >= 50 and g <= 100) and (b >= 50 and b <= 100):      #118=90
            return 6
        elif (r >= 30 and r <= 55) and (g >= 240) and ( b >= 30 and b <= 55):
            return 7
        elif (r >= 45 and r <= 90) and (g >= 70 and g <= 90) and (b >= 80 and b <= 110):
            return 8

class bewegen(): 

    anzahlDrehungRechts = 0  

    def drehe_rechts():
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(-6.0)
    def drehe_links():
        wheel1.setVelocity(-6.0)
        wheel2.setVelocity(6.0)
    def fahre_vorwaerts():
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(6.0)
    def fahre_zurueck():
        wheel1.setVelocity(-6.0)
        wheel2.setVelocity(-6.0)
    def stoppen():
        wheel1.setVelocity(0.0)
        wheel2.setVelocity(0.0)
    
    def neunzigGradDrehung_rechts(): 
        startwert = rotationsSensorLinks.getValue() 
        bewegen.drehe_rechts()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorLinks.getValue() < (startwert + math.pi/2 + math.pi/6):
            bewegen.drehe_rechts()
            print("Drehe rechts")
            bewegen.delay(20)
            i+= 1
            pass
        robot.step(timeStep)
        bewegen.stoppen()
    
    def neunzigGradDrehung_links():
        startwert = rotationsSensorRechts.getValue() 
        bewegen.drehe_links()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorRechts.getValue() < (startwert + math.pi/2 + math.pi/6):
            bewegen.drehe_links()
            print("Drehe links")
            bewegen.delay(20)
            i+= 1
            pass
        robot.step(timeStep)
        bewegen.stoppen()
    def delay(time:int):
        initTime = robot.getTime()
        #while robot.step(timeStep) != -1:
        #    image = colorSensor.getImage()            
        #    r = colorSensor.imageGetRed(image, 1, 0, 0)
        #    g = colorSensor.imageGetGreen(image, 1, 0, 0)
        #    b = colorSensor.imageGetBlue(image, 1, 0, 0)  
            #if zonen.erkennen(r,g,b) == 1:
            #    print("Loch während der Fahrt gefunden!")
            #     zonen.lochUmfahren()
            #    return True # Wenn Loch dann True, sonst None (False kann noch für andere Situation benutzt werden)
            #if (robot.getTime() - initTime) * 1000.0 > time:
            #    return None
        
    def fahr_max():
        global start
        global max
        global fahren
        if max == "vorne" and fahren == 1:
            start = 2
            wheel1.setVelocity(6.0)
            wheel2.setVelocity(6.0)
            print(fahren)

        if max == "hinten" and fahren == 1:
            start = 2
            bewegen.neunzigGradDrehung_rechts()
            bewegen.neunzigGradDrehung_rechts()
            bewegen.fahre_vorwaerts()

        if max == "rechts" and fahren == 1:
            start = 2
            bewegen.neunzigGradDrehung_rechts()
            bewegen.fahre_vorwaerts()

        if max == "links" and fahren == 1:
            start = 2
            bewegen.neunzigGradDrehung_links()
            bewegen.fahre_vorwaerts()
            
            print(fahren)

        print(max)

        


while robot.step(timeStep) != -1:

    image = colorSensor.getImage()     
    r = colorSensor.imageGetRed(image, 1, 0, 0)
    g = colorSensor.imageGetGreen(image, 1, 0, 0)
    b = colorSensor.imageGetBlue(image, 1, 0, 0)
    #print (str(r)+ str(g)+ str(b))
    rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image
    #print(str(len(rangeImage)) + " ", end='')
    
    #bewegen.neunzigGradDrehung_rechts()
    #bewegen.fahre_vorwaerts()
    #bewegen.delay(20)
        
        
    erkennen.groeßte_richtung()
    erkennen.wand()
    bewegen.fahr_max()

    

    print(max)
