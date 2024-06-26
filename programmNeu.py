# Imports:
from controller import Robot, GPS, Camera, Emitter, Receiver, Gyro, DistanceSensor, PositionSensor
from operator import length_hint
# from skimage.metrics import structural_similarity as ssim
import numpy as np
#import pytesseract             #### TODO: 3 4x4 Bereiche nach schwarzen Pixeln durchsuchen: Oben, Mitte und Unten
import cv2                      #### TODO: Daraus folgt: S, H und U (s. Funktion getSign)
import math
import struct


# Settings
collectImages: bool = True 
debug: bool = True 
saveImages: bool = True 
saveMap: bool = True 
endGameTime: bool = True 

# Var:
timeStep:int = 32       # Zeit für einen Simulationsschritt 
max_velocity:float = 3  #6.27 # Maximale Geschwindigkeit des Roboters. s.Dokumentation (eig. 6,28...) 
image, r, g, b, gpsX, gpsY, gpsZ, img_l, img_c, img_r, cam_img_l, cam_img_c, cam_img_r = (None,)*13
#imagePath:str = "/home/webots/Image.png"

allowEnter = False
lidarFeldlaenge = 0.12
anzahlStartFelder = 1   # weil das Startfeld ja auch ein Feld ist un der Raum nie nll sein kann


# Objekte:
robot:Robot = Robot()
#cam = identify (s. unten)
wheel1 = robot.getDevice("wheel1 motor")   # Motor  linkes Rad
wheel2 = robot.getDevice("wheel2 motor")   # Motor rechtes Rad
rotationsSensorLeft:PositionSensor = wheel1.getPositionSensor()    # Rotationssensoren
rotationsSensorRight:PositionSensor = wheel2.getPositionSensor()
usfront:DistanceSensor = robot.getDevice("distance sensor1")        # US-Sensoren (0-8)
gps:GPS = robot.getDevice("gps")                    # GPS-Sensor
colorSensor = robot.getDevice("colour_sensor")  # Farb-Sensor
cam_c:Camera = robot.getDevice("camera2")
cam_r:Camera = robot.getDevice("camera3")
cam_l:Camera = robot.getDevice("camera1")
lidar = robot.getDevice("lidar")

# Setup:
wheel1.setPosition(float("inf"))       # Unendliche Rotation
wheel2.setPosition(float("inf"))
rotationsSensorLeft.enable(timeStep)
rotationsSensorRight.enable(timeStep)
usfront.enable(timeStep)        # US-Sensor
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

front = str("")
left = str("")
right = str("")
behind = str("")

counter:int = 0

maxAbstandLidar = lidar.getMaxRange()

#Definiere die Rotationssensoren
rotationsSensorLeft = wheel1.getPositionSensor()    # Encoder initialization
rotationsSensorRight = wheel2.getPositionSensor()

#Aktiviere die Rotationssensoren (ACHTUNG: Alle Sensoren müssen aktiviert werden, damit man sie nutzen kann).
rotationsSensorLeft.enable(timeStep)   
rotationsSensorRight.enable(timeStep)

#Setzte die Motoren der Räder auf unendliche Roration, d. h. die Räder hören nicht auf zu drehen, fallls mit einer bestimmten Geschwindigkeit angestellt wurden 
wheel1.setPosition(float("inf"))       
wheel2.setPosition(float("inf"))


class recognize():
    rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image

    ##print(str(len(rangeImage)) + " ", end='')
    
    def biggest_direction() -> int: 
        rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image


      #  #print("LIDAR: left:" + str(round(rangeImage[1024],3)) + " frontlinks:" + str(round(rangeImage[1088] , 3)) + " front:" + str(round(rangeImage[1152],3)) + " frontrechts:" + str(round(rangeImage[1216] ,3)) + " right:" + str(round(rangeImage[1280],3)) + "hintenrechts:" + str(round(rangeImage[1344],3)) + " behind: " + str(round(rangeImage[1408],3)) + "hintenlinks" + str(round(rangeImage[1472],3)))
       # #print("Lidar: lv" + str(round(rangeImage[1184] ,3)) + " rv " + str(round(rangeImage[1120] ,3)))
        if (round(rangeImage[1152], 3)) > 0.065 : # Wert vorher: 0.06 für front 
        #    #print("front groeßte Richtung, if")
            return 1
        elif  (round(rangeImage[1024],3) > round(rangeImage[1280],3) and round(rangeImage[1024],3) > round(rangeImage[1152],3)):
         #   #print("left groeßte Richtung")
            return 4
        elif(round(rangeImage[1280],3) > round(rangeImage[1152],3)):
          #  #print("right groeßte Richtung")
            return 2
        else:
           # #print("front groeßte Richtung")
            return 1 
        # mithilfe des Lidars am Hindernis  / halfwall vorbei fahren und Kurs halten, Nutzung von front lidar Werten (d.h.: zusätzliche werte für lidar)
    
    
    def floor(r, g, b) -> int:
        #0: keine zone, die man recognize soll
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
        
        
    # 9: Abstand mindestens eine Feldlaenge
    # 1: Abstand zwischen einm halben Feld und einem Feld
    # 2: Abstand unter einem halben Feld
    # 3: Abstand für die Bilderkennung
    
    # return: right, left, front, 
    def corner() -> 'list[int]':
        front, behind, right, left = (0,) *4
        #Ausgabe von Werten right
        if ((round(rangeImage[1280] ,3)) >= 0.154):
            right = 9 
        elif ((round(rangeImage[1280] ,3)) >= 0.0981  and  (round(rangeImage[1280] ,3)) <= 0.153):
            right = 1 
        elif ((round(rangeImage[1280] ,3))  <= 0.098):
            right = 2
        else: 
            right = 5 
        
        #Ausgabe von Werten left
        if ((round(rangeImage[1024] ,3)) >=  0.154):
            left = 9 
        elif ((round(rangeImage[1024] ,3)) >= 0.0981 and  (round(rangeImage[1024] ,3)) <= 0.153):
            left = 1 
        elif ((round(rangeImage[1024] ,3))  <= 0.98):
            left = 2
        else: 
            left = 5 
        
        #Ausgabe von Werten front 
        if ((round(rangeImage[1152] ,3)) >= 0.154):
            front = 9 
        elif ((round(rangeImage[1152] ,3)) >= 0.0981 and  (round(rangeImage[1152] ,3)) <= 0.153):
            front = 1 
        elif ((round(rangeImage[1152] ,3)) <= 0.98):
            front = 2
        else: 
            front = 5 
        
        #Ausgabe von Werten behind
        if ((round(rangeImage[1408] ,3)) >=  0.154):
            behind = 9 
        elif ((round(rangeImage[1408] ,3)) >= 0.0981 and  (round(rangeImage[1408] ,3)) <= 0.153):
            behind = 1 
        elif ((round(rangeImage[1408] ,3))  <= 0.98):
            behind = 2
        else: 
            behind = 5 
        return [right, left, front, behind]
    
    def out_biggest_direction() -> int:
        rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image
        if (round(rangeImage[1024],3) + round(rangeImage[1280],3)) < 0.05 or round(rangeImage[1185],3) + round(rangeImage[1119],3) < 0.05:
            return 3
        
        elif (round(rangeImage[1024],3) > round(rangeImage[1280],3)):
            return 4

        else:
            return 2
    

    def halfwall_rec() -> int:
        #Winkel left: 1119, right: 1185; 33 Grad
        #0.109
        rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image
        #print(str(round(rangeImage[1119],3)) + str(round(rangeImage[1185],3)))
        if round(rangeImage[1119],3) < 0.05:
            #print("halfwall left front")
            return 1
        elif round(rangeImage[1185],3) < 0.05:
            #print("halfwall right front")
            return 1
        
    def floorloch() -> int:
        image = colorSensor.getImage()            
        r = colorSensor.imageGetRed(image, 1, 0, 0)
        g = colorSensor.imageGetGreen(image, 1, 0, 0)
        b = colorSensor.imageGetBlue(image, 1, 0, 0) 

        if ((r < 50) and (g < 50) and (b < 50)):    
            #print("loch colour")
            return 1
        

class move(): 


    def turn_right():
        wheel2.setVelocity(6.0)
        wheel1.setVelocity(-6.0)
    def turn_left():
        wheel2.setVelocity(-6.0)
        wheel1.setVelocity(6.0)
    def drive_forward():
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(6.0)
    def drive_back():
        wheel1.setVelocity(-6.0)
        wheel2.setVelocity(-6.0)
    def stop():
        wheel1.setVelocity(0.0)
        wheel2.setVelocity(0.0)
    def drive_right():
        wheel1.setVelocity(3.0)
        wheel2.setVelocity(6.0)
    def drive_left():
        wheel1.setVelocity(6.0)    
        wheel2.setVelocity(3.0)
    def littel_right():
        wheel1.setVelocity(5.5)
        wheel2.setVelocity(6.0)
    def littel_left():
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(5.5)
    
    def ninetydegrees_right(): 
        startwert = rotationsSensorRight.getValue() 
        move.turn_right()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorRight.getValue() < (startwert + math.pi/2 + math.pi/6):
            move.turn_right()
            move.delay(20)
            i+= 1
            pass
        robot.step(timeStep)
        move.stop()
    
    def ninetydegrees_left():
        startwert = rotationsSensorLeft.getValue() 
        move.turn_left()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorLeft.getValue() < (startwert + math.pi/2 + math.pi/6):
            move.turn_left()
            move.delay(20)
            i+= 1
            pass
        robot.step(timeStep)
        move.stop()
    def delay(time:int):
        initTime = robot.getTime()
        while robot.step(timeStep) != -1:
            image = colorSensor.getImage()            
            r = colorSensor.imageGetRed(image, 1, 0, 0)
            g = colorSensor.imageGetGreen(image, 1, 0, 0)
            b = colorSensor.imageGetBlue(image, 1, 0, 0)  
            #if zonen.recognize(r,g,b) == 1:
            #    #print("found hole during run!")
            #     zonen.lochUmfahren()
            #    return True # Wenn Loch dann True, sonst None (False kann noch für andere Situation benutzt werden)
            if (robot.getTime() - initTime) * 1000.0 > time:
                return None
        
    def tiles_x_direction() -> int:
        tileWidth = 0.11
        robot.step(timeStep)
        help = (gps.getValues()[0]) / (tileWidth)   # before: ((gps.getValues()[0]) -(startwertgpsx)) / (kästchen)
        return int(help)
    def tiles_z_direction() -> int:
        tileWidth = 0.11 
        robot.step(timeStep)
        help = (gps.getValues()[2]) / (tileWidth) # before: ((gps.getValues()[2]) - (startwertgpsz)) / (kästchen)
        #print(str(hilf))
        return int(help)
    def driveToTile(xCoordinate:int, zCoordinate:int):
        startValueX = move.tiles_x_direction()
        startValueZ = move.tiles_z_direction()
        # navigate to a certain field with the lidar
    def ninetyDegreeRightTurn():
        startValue = rotationsSensorRight.getValue() 
        move.turn_right()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorRight.getValue() < (startValue + math.pi/2 + math.pi/6):
            move.turn_right()
            #print("turn right")
            move.delay(20)
            i+= 1
            pass
        robot.step(timeStep)
        move.stop()
    """
    def ninetydegrees_left():
        startwertrechts = rotationsSensorRight.getValue() 
        #print("Start: " + str(startwertrechts))
        #print("Stop: " + str(startwertrechts + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi))
        while rotationsSensorRight.getValue() < (startwertrechts + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi) and robot.step(timeStep) != -1:
            robot.step(timeStep)
            print ("rotation:"  + str(rotationsSensorRight.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            move.turn_left()
    """
    def ninetyDegreeLeftTurn():
        aZ = move.tiles_z_direction()
        aX = move.tiles_x_direction()
        startValue = rotationsSensorLeft.getValue() 
        number = 0
        while rotationsSensorLeft.getValue() < (startValue + math.pi/2 + math.pi/6) and robot.step(timeStep) != -1:
            #print ("rotation:"  + str(rotationsSensorLeft.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            move.turn_left()
            ##print("turn left" + str(rotationsSensorRight.getValue()))
            number = number + 1
            ##print("number left turns: " + str(number))
            """
            if number > 12 and letztesX == aX and letztesY == aZ:
                #print("stuck") 
                x = 0
                while x < 11:
                    x += 1
                    image = colorSensor.getImage()  
                    r = colorSensor.imageGetRed(image, 1, 0, 0)
                    gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                    b = colorSensor.imageGetBlue(image, 1, 0, 0)
                    #print(str(r) + str(gr) + str(b))
                    if zonen.recognize(r, gr, b):
                        #print(" we found a hole")
                        break
                    move.drive_forward()
                    move.delay(50)
            """
        move.stop()

    
    def drive_max() -> int : 
        getInformation.general()
        while robot.step(timeStep) != -1 and  recognize.biggest_direction():
            move.drive_forward()
            getInformation.general()
            break 
        if  recognize.biggest_direction() == 4: 
            move.ninetydegrees_left()
            #move.correctlinks()
        elif recognize.biggest_direction() == 2: 
            move.ninetydegrees_right()
            #move.correctrechts()
            
    
    '''

    def sfahr_max(xK:int, zK:int, richtung:int, wohin:list):    #-> int:
        #print(" bin in fahre max")
        #print("Loch? " + str(driveAround.loch()))
    
        # groeßterAbstand = recognize.biggest_direction() 
        if  navigation.richtungMeisteUnbekannteFelder(nav, xK, zK) == 2:    # wenn left die meisten unbekannte Felder sind
            move.ninetydegrees_left()
            wohin = 1
            move.felderInXRichtung(xK, zK, richtung, wohin)  # es wird die Richtung verwendet, in die wir gerade gefahren sind, z.B. sind wirgerade nach right gefahren und er sieht, dass er left die meisten Felder hat, die er noch nicht kennt dann faehrt er eine bestimte number an Feldern nach oben. 
            #return 1                                               keine Ahnung, ob wir diereturn Statements noch brauchen. Ich glaube, die hatten wir da vorher drin, weil wir vorher noch in fahr max die großete Richtung ermittelt haben, aber das ist ja jetzt ausgelagert. 
            #move.correctrechts()
        elif navigation.richtungMeisteUnbekannteFelder(nav, xK, zK) == 1: 
            move.ninetydegrees_right()
            wohin = 2
            move.felderInXRichtung(xK, zK, richtung, wohin)
            #return 2
            #move.correctlinks()
        else:
            #print("Front groeßte Richtung front")
            wohin = 0
            move.felderInXRichtung(xK, zK, richtung, wohin)
            #return 0
    '''
    
    def correctright(): 
        if abs((round(rangeImage[1216],3)) - (round(rangeImage[1344],3)))  > 0.1:
                #print("correctright: " + str(round(rangeImage[1216] ,3))+ " " + str(round(rangeImage[1344] ,3)))
                if (round(rangeImage[1216],3)) < (round(rangeImage[1344],3)):
                    #print("correct right left")
                    move.drive_left()
                else:
                    move.drive_right()
                    #print("correct right right ")


    def correctleft():
        if abs((round(rangeImage[1088],3)) - (round(rangeImage[1472],3))) > 0.1 :
                #print("correctlinks: " + str(round(rangeImage[1088] ,3)) + " " + str(round(rangeImage[1472] ,3)))
                if (round(rangeImage[1088],3)) < (round(rangeImage[1472],3)):
                    #print("correct left right")
                    move.drive_right()
                else:
                    move.turn_left()
                    #print("correct left left ")
            
    def wall(): 
        if (round(rangeImage[1280] ,3)) < 0.045: 
            #print("right wall und correct")
            move.littel_left()
        if (round(rangeImage[1024] ,3)) < 0.045: 
            #print("left wall und correct")
            move.littel_right()
    
    '''

    def felderInXRichtung(xK:int, zK:int, richtung:int, wohin:list):
        
        # hier findet das tatsaechloche fahren statt, nach number von Feldern, die mit dem lidar gemessen werden. 
        startwertX = gps.getValues()[0]
        startwertZ = gps.getValues()[1]
        #print("StartwertX: " + str(startwertX))
        #print("StartwertZ: " + str(startwertZ))
        
        # 40: wir muessen nach left fahren
        # 50: wir muesse nach unten fahren
        # 60: wir muessen nach oben fahren 
        # 70: wir muesssen nach right fahren

        dahin = navigation.inWelcheRichtungFahren(richtung, wohin[0])
        anzahlFelder = navigation.inWelcheRichtungFahren(richtung, wohin[1])

        #print("Dahin: " + str(dahin) + " und wie viele Felder?: " + str(anzahlFelder))
        
        if dahin == 40:
            while (gps.getValues()[0] > startwertX - anzahlFelder) and robot.step(timeStep) != -1 and driveAround.loch() ==False:  # un keine Bilder gesehen werden. an braucht hier nicht mehr auf Waende front ueberprufen, weil man ja vorher mt den Lidar die Entfernung bis zur naechsten Wand misst und nur so lange faehrt. 
                if gps.getValues()[1] == startwertZ:
                    move.drive_forward()
                    karte.ueberpruefeFeld(xK, zK)
                    #print("Sie haben Ihr Ziel bald erreicht. Folgen Sie dem Straßenverlauf.")
                elif round(gps.getValues()[1], 3) > round(startwertZ, 3):
                        move.drive_left()
                        #print("Btte faren Sie left")
                elif round(gps.getValues()[1], 3) < round(startwertZ, 3):
                        move.drive_right()
                        #print("Bitte fahren Sie right")
        elif dahin == 70:
            while gps.getValues()[0] < startwertX + anzahlFelder and robot.step(timeStep) != -1 and driveAround.loch() ==False:
                if gps.getValues()[1] == startwertZ:
                    karte.ueberpruefeFeld(xK, zK)
                    move.drive_forward()
                elif gps.getValues()[1] > startwertZ:
                        move.drive_right()
                        #print("ZWert zu groß, wir korrigieren nach right")
                elif gps.getValues()[1] < startwertZ:
                        move.drive_left()
                        #print("ZWert zu klein, wir korrigieren nach left")
        elif dahin == 60:
            while gps.getValues()[1] < startwertZ + anzahlFelder and robot.step(timeStep) != -1 and driveAround.loch() ==False:    
                if gps.getValues()[0] == startwertX:
                    karte.ueberpruefeFeld(xK, zK)
                    move.drive_forward()
                elif gps.getValues()[0] > startwertX:
                    move.drive_left()
                    #print("ZWert zu groß, wir korrigieren nach left")
                elif gps.getValues()[0] < startwertX:
                    move.drive_right()
                    #print("ZWert zu klein, wir korrigieren nach right")
        elif dahin == 50:
            while gps.getValues()[1] > startwertZ - anzahlFelder and robot.step(timeStep) != -1 and driveAround.loch() ==False:  
                if gps.getValues()[0] == startwertX:
                    karte.ueberpruefeFeld(xK, zK)
                    move.drive_forward()
                    #print("XWert passt, fahre vorwaerts")
                elif gps.getValues()[0] > startwertX:
                        move.drive_right()
                        #print("ZWert zu groß, wir korrigieren nach left")
                elif gps.getValues()[0] < startwertX:
                        move.drive_left()
                        #print("ZWert zu klein, wir korrigieren nach right")   
        if dahin == 40:
            if gps.getValues()[1] == startwertZ:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (driveAround.loch() == False) and (recognize.corner()[2] != 2): 
                    ##print("in der while schleife, Wand front: " + str(recognize.corner()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    #print("startwertz : " + str(startwertX) + " aktuellesz: " + str(gps.getValues()[1]))
                    karte.ueberpruefeFeld(xK, zK)
                    move.drive_forward()
                    #print("ZWert gerundet passt, fahre vorwaerts")
            elif round(gps.getValues()[1], 3) > round(startwertZ, 3):
                while gps.getValues()[0] != startwertX:
                    move.drive_left()
                    #print("ZWert zu groß, wir korrigieren nach left")
            elif round(gps.getValues()[1], 3) < round(startwertZ, 3):
                while gps.getValues()[1] != startwertZ:
                    move.drive_right()
                    #print("ZWert zu klein, wir korrigieren nach right")
        elif dahin == 70:
            if gps.getValues()[1] == startwertZ:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (driveAround.loch() == False) and (recognize.corner()[2] != 2) and gps.getValues()[1] == startwertZ: 
                    ##print("in der while schleife, Wand front: " + str(recognize.corner()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    #print("startwertZ : " + str(startwertZ) + " aktuellesZ: " + str(gps.getValues()[1]))
                    karte.ueberpruefeFeld(xK, zK)
                    move.drive_forward()
                    #print("ZWert passt, fahre vorwaerts")
            elif gps.getValues()[1] > startwertZ:
                while gps.getValues()[1] != startwertZ:
                    move.drive_right()
                    #print("ZWert zu groß, wir korrigieren nach left")
            elif gps.getValues()[1] < startwertZ:
                while gps.getValues()[1] != startwertZ:
                    move.drive_left()
                    #print("ZWert zu klein, wir korrigieren nach right")
        elif dahin ==60:
            if gps.getValues()[0] == startwertX:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (driveAround.loch() == False) and (recognize.corner()[2] != 2) and round(gps.getValues()[0], 3) == round(startwertX, 3): 
                    ##print("in der while schleife, Wand front: " + str(recognize.corner()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    #print("startwertX : " + str(startwertZ) + " aktuellesX: " + str(gps.getValues()[1]))
                    karte.ueberpruefeFeld(xK, zK)
                    move.drive_forward()
                    #print("XWert passt, fahre vorwaerts")
            if gps.getValues()[0] > startwertX:
                while gps.getValues()[0] != startwertX:
                    move.drive_left()
                    #print("ZWert zu groß, wir korrigieren nach left")
            elif gps.getValues()[0] < startwertX:
                while gps.getValues()[0] != startwertX:
                    move.drive_right()
                    #print("ZWert zu klein, wir korrigieren nach right")
        elif dahin == 50:
            if gps.getValues()[0] == startwertX:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (driveAround.loch() == False) and (recognize.corner()[2] != 2) and gps.getValues()[0] == startwertX: 
                    ##print("in der while schleife, Wand front: " + str(recognize.corner()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    #print("startwertZ : " + str(startwertZ) + " aktuellesZ: " + str(gps.getValues()[1]))
                    karte.ueberpruefeFeld(xK, zK)
                    move.drive_forward()
                    #print("XWert passt, fahre vorwaerts")
            elif gps.getValues()[0] > startwertX:
                while gps.getValues()[1] != startwertZ:
                    move.drive_right()
                    #print("ZWert zu groß, wir korrigieren nach left")
            elif gps.getValues()[0] < startwertX:
                while gps.getValues()[1] != startwertX:
                    move.drive_left()
                    #print("ZWert zu klein, wir korrigieren nach right")
    """
'''
    
    def driveToTile(xCoordinate:int, zCoordinate:int):
        startValueX = move.tiles_x_direction()
        startValueZ = move.tiles_z_direction()
        
        differenceX = abs(xCoordinate - startValueX)
        differenceZ = abs(zCoordinate - startValueZ)
            
        # while no wall, obstacle or hole in front:
        #   if xCoordinate > startwertX:
        #       move.driveToCoordinate_xDirection_right()
        #       
        #   if image on the wall:
        #       start image recognition
        #   


         
        


class driveAround: 
    def loch(): 
        image = colorSensor.getImage()
        if (usfront.getValue() > 0.5348 and usfront.getValue() < 0.8)  or recognize.floorloch()==1:
            #print("hole")
            while usfront.getValue() > 0.5315 and robot.step(timeStep) != -1 and recognize.floorloch() != 1:
                    move.drive_forward()
                    #print("Loch.delay")
            move.stop()

            if recognize.out_biggest_direction() == 3:
                #print("Loch-SACKGASSE: Umdrehen (doppelrechts)")
                move.ninetydegrees_right()
                move.ninetydegrees_right()

            elif recognize.out_biggest_direction() == 4:
                #print("hole after driving around on the left")
                move.ninetydegrees_left()

            else:
                #print("hole after driving around on the right")
                move.ninetydegrees_right()

            return True
        
    def halfwall():
        #print("hw_abfrage")
        if recognize.halfwall_erk() == 1:
            """if recognize.out_biggest_direction() == 3:
                #print("halfwall-SACKGASSE: Umdrehen (doppelrechts)")
                move.ninetydegrees_right()
                #move.correctrechts()
                move.ninetydegrees_right()
                #move.correctrechts()
            """
            if recognize.out_biggest_direction() == 4:
                #print("halfwall after driving around on the left")
                move.ninetydegrees_left()
                #move.correctlinks()

            else:
                #print("halfwall after driving around on the right")
                move.ninetydegrees_right()
                #move.correctrechts()
            return True

class getInformation: 
    
    def general():
        driveAround.loch()
        driveAround.halfwall()
        move.wand()
        #print("abfrage abgeschlossen")


class identify: 
    
    def __init__(self):
        pass

    def Bild(): 
        cam.check()
        
    def getImage(self, cam) -> np.ndarray:
        return np.frombuffer( cam.getImage() , np.uint8).reshape(cam.getHeight(), cam.getWidth(), 4)
    
    def crop_pos(self, img:np.ndarray, posX, posY) -> np.ndarray:
        y,x = img.shape[0], img.shape[1]
        if posY <= y or posX <= x:
            return img[posY:posY+1,posX:posX+1]
        else:
            #print("Dimensions!!!")
            robot.step(timeStep)
            return None     # Error - Dimensions wrong
    
    def crop_center(img:np.ndarray) -> np.ndarray:
        return identify().crop_pos(img, 32, 20)
    
    def crop_right(img:np.ndarray, cropx:int, cropy:int): 
        y,x = img.shape[0], img.shape[1]
        startx = (x-x//4)-(cropx//2)
        starty = y//2-(cropy//2)    
        return img[starty:starty+cropy,startx:startx+cropx]
    
    def crop_left(img:np.ndarray, cropx:int, cropy:int):
        y,x = img.shape[0], img.shape[1]
        startx = (x-(3*x//4))-(cropx//2)
        starty = y//2-(cropy//2)    
        return img[starty:starty+cropy,startx:startx+cropx]
    
    def text(self, img) -> str:
        return "" #pytesseract.image_to_string(img, config=("--psm 10")).strip()
    
    def scanSide(self, img:np.ndarray, side:str) -> bool:
        if side == "r":
            img_new:np.ndarray = identify.crop_center(img)
        elif side == "c":
            img_new:np.ndarray = identify.crop_center(img)
        elif side == "l":
            img_new:np.ndarray = identify.crop_center(img)
        else:
            pass
            #print("Missing or wrong parameter for scanWhite(); side:str")
        return self.scanWhite(img_new)
    
    def scanWhite(self, img_new:np.ndarray) -> bool:
        ##print(img_new [0, 0])         ## Debugging / testing
        b, g, r, a = img_new[0, 0]
        if (b > 200) and (g > 200) and (r > 200):
            return True
        return False
    
    def scanColor(self, img_new:np.ndarray) -> str:    #(schwarz) / rot / gelb / white
        #print(img_new [0, 0])         ## Debugging / testing
        b, g, r, a = img_new[0, 0]
        if (b > 200) and (g > 200) and (r > 200):
            return "w"
        if ( 65 < b < 85) and (0 < g < 15) and (190 < r < 210):       # rot
            return "r"
        if ( 0 < b < 10) and (180 < g < 200) and (190 < r < 215):       # Gelb / Gold
            return "g"
        if ( 0 < b < 15) and (0 < g < 15) and (0 < r < 15):       # Schwarz (Aufpassen! - besser weiß suchen und schwarz finden)
            return "s"
        return ""
    
    def abstand_c(self, img_c): 
        place, dirpx, direction = 0, 0, "r"      #place == px von mitte zum Rand des Bildes (y=20 == Mitte)
        while robot.step(timeStep) == 0 and place<32 and self.scanWhite(self.crop_pos(img_c, 32+place, 20)) and self.scanWhite(self.crop_pos(img_c, 32-place, 20)):
            place += 1                      # dirpx == px with only one side with white (difference); direction = side
        while robot.step(timeStep) == 0 and place<32 and (self.scanWhite(self.crop_pos(img_c, 32+place+dirpx, 20)) or self.scanWhite(self.crop_pos(img_c, 32-place-dirpx, 20))):
            dirpx += 1
        if dirpx != 0:
            if self.scanWhite(self.crop_pos(img_c, 32-place, 20)):
                direction = "l"
        else:
            direction = ""
        return [place, dirpx, direction]
    
    def abstand_l(self, img_l): 
        place, dirpx, direction = 0, 0, "r"      #place == px von mitte zum Rand des Bildes (y=20 == Mitte)
        while robot.step(timeStep) == 0 and place<32 and self.scanWhite(self.crop_pos(img_l, 32+place, 20)) and self.scanWhite(self.crop_pos(img_l, 32-place, 20)):
            place += 1                      # dirpx == px with only one side with white (difference); direction = side
        while robot.step(timeStep) == 0 and place<32 and (self.scanWhite(self.crop_pos(img_l, 32+place+dirpx, 20)) or self.scanWhite(self.crop_pos(img_l, 32-place-dirpx, 20))):
            dirpx += 1
        if dirpx != 0:
            if self.scanWhite(self.crop_pos(img_l, 32-place, 20)):
                direction = "l"
        else:
            direction = ""
        return [place, dirpx, direction]
    
    def abstand_r(self, img_r): 
        place, dirpx, direction = 0, 0, "r"      #place == px von mitte zum Rand des Bildes (y=20 == Mitte)
        while robot.step(timeStep) == 0 and place<32 and self.scanWhite(self.crop_pos(img_r, 32+place, 20)) and self.scanWhite(self.crop_pos(img_r, 32-place, 20)):
            place += 1                      # dirpx == px with only one side with white (difference); direction = side
        while robot.step(timeStep) == 0 and place<32 and (self.scanWhite(self.crop_pos(img_r, 32+place+dirpx, 20)) or self.scanWhite(self.crop_pos(img_r, 32-place-dirpx, 20))):
            dirpx += 1
        if dirpx != 0:
            if self.scanWhite(self.crop_pos(img_r, 32-place, 20)):
                direction = "l"
        else:
            direction = ""
        return [place, dirpx, direction]
    
    def getImgType_c(self, img_c, abst) -> bool:  # True == H/S/U bzw. Rechteck ; darf nicht nur camera c sein  
        # besser am Grayscale berechnen
        randl, randr, count, hoehe = 0, 0, 0, 5
        place, dirpx, direction = abst
        if direction == "l":
            randl = 32 - place - dirpx
            randr = 32 + place
        elif direction == "r":
            randl = 32 - place
            randr = 32 + place + dirpx     
        if self.scanWhite(self.crop_pos(img_c, randl+5, 20+hoehe)):
            count += 1
        if self.scanWhite(self.crop_pos(img_c, randl+5, 20-hoehe)):
            count += 1
        if self.scanWhite(self.crop_pos(img_c, randr-5, 20+hoehe)):
            count += 1
        if self.scanWhite(self.crop_pos(img_c, randr-5, 20-hoehe)):
            count += 1
        if count >= 2:
            return True
        return False
    
    def getImgType_l(self, img_l, abst) -> bool:  # True == H/S/U bzw. Rechteck ; darf nicht nur camera c sein  
        # besser am Grayscale berechnen
        randl, randr, count, hoehe = 0, 0, 0, 5
        place, dirpx, direction = abst
        if direction == "l":
            randl = 32 - place - dirpx
            randr = 32 + place
        elif direction == "r":
            randl = 32 - place
            randr = 32 + place + dirpx     
        if self.scanWhite(self.crop_pos(img_l, randl+5, 20+hoehe)):
            count += 1
        if self.scanWhite(self.crop_pos(img_l, randl+5, 20-hoehe)):
            count += 1
        if self.scanWhite(self.crop_pos(img_l, randr-5, 20+hoehe)):
            count += 1
        if self.scanWhite(self.crop_pos(img_l, randr-5, 20-hoehe)):
            count += 1
        if count >= 2:
            return True
        return False
    
    def getImgType_r(self, img_r, abst) -> bool:  # True == H/S/U bzw. Rechteck ; darf nicht nur camera c sein  
        # besser am Grayscale berechnen
        randl, randr, count, hoehe = 0, 0, 0, 5
        place, dirpx, direction = abst
        if direction == "l":
            randl = 32 - place - dirpx
            randr = 32 + place
        elif direction == "r":
            randl = 32 - place
            randr = 32 + place + dirpx     
        if self.scanWhite(self.crop_pos(img_r, randl+5, 20+hoehe)):
            count += 1
        if self.scanWhite(self.crop_pos(img_r, randl+5, 20-hoehe)):
            count += 1
        if self.scanWhite(self.crop_pos(img_r, randr-5, 20+hoehe)):
            count += 1
        if self.scanWhite(self.crop_pos(img_r, randr-5, 20-hoehe)):
            count += 1
        if count >= 2:
            return True
        return False
    
    def check(self) -> str:
        bild:list = []
        img_l:np.ndarray = np.frombuffer(cam_l.getImage(), np.uint8).reshape((cam_l.getHeight(), cam_l.getWidth(), 4))
        img_c:np.ndarray = np.frombuffer(cam_c.getImage(), np.uint8).reshape((cam_c.getHeight(), cam_c.getWidth(), 4))
        img_r:np.ndarray = np.frombuffer(cam_r.getImage(), np.uint8).reshape((cam_r.getHeight(), cam_r.getWidth(), 4))

        bildL:list[int] = []
        bildC:list[int] = []        
        bildR:list[int] = []

        #print( "left:" + str(recognize.corner()[1]))
        #print("right:" + str(recognize.corner()[0]))
        # zonen.corner kleiner halb Feld (2) oder kleiner ein Feld (1,2)
        if recognize.corner()[2] == 2 :             #usFrontRechts_0.getValue() < 0.2: # or True:
            if debug: #print("Überprüfe Front")
                pass
            bildR:list[int] == self.checkImg(img_c)
        if recognize.corner()[1] == 2:             #usHalbFrontLinks_6.getValue() < 0.7:
            if debug: #print("Überprüfe left")
                pass
            bildL:list[int] = self.checkImg(img_l)
        if recognize.corner()[0] == 2 :             #usHalbfrontRechts_1.getValue() < 0.7 and usfrontRechts_0.getValue() < 0.2:
            if debug: #print("Überprüfe right")
                pass
            bildR:list[int] = self.checkImg(img_r)
        
        waende:list = recognize.corner()  # [right, left, front]
        
        if len(bildC) > 5 and waende[2] == 2 :       # != 9
            bild = ["c", str(bildC[0]), str(bildC[1]), str(bildC[2]), str(bildC[3]), str(bildC[4]), str(bildC[5])]
        if len(bildL) > 5 and waende[1] == 2 :
            bild = ["l", str(bildL[0]), str(bildL[1]), str(bildL[2]), str(bildL[3]), str(bildL[4]), str(bildL[5])]
        if len(bildR) > 5 and waende[0] == 2 :
            bild = ["r", str(bildR[0]), str(bildR[1]), str(bildR[2]), str(bildR[3]), str(bildR[4]), str(bildR[5])]
        
        if len(bild) > 0:
            print("Bild auf Kamera " + str(bild[0]) + ": " + str(bild))
            
            self.scanImageOld(bild[0])  # ,bild
            return True
        return ""
    
    def checkImg(self, img:np.ndarray) -> list:
        "@return Liste mit den Werten [x, y, w, h, area, ratio] des gefundenen Zeichens"
        or_img:np.ndarray = img.copy()      # Originalbild sichern
        o2_img:np.ndarray = img.copy()      # Originalbild sichern
        img:cv2.Mat = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) # Grayscale image
        #if saveImages:
            #cv2.imwrite(imagePath + "grayscale.png", img)
        #    pass
        img, thresh = cv2.threshold(img, 120, 255, cv2.THRESH_BINARY_INV) # Inverse threshold image (0-80 -> white; 80-255 -> black)
        contours, hierarchy = cv2.findContours(thresh, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE) # Find all shapes within thresholded image
        if debug:                     #120 -255                      #cv2.CHAIN_APPROX_NONE  #SIMPLE
            pass
            #print(len(contours)) #gibt wieder wie oft wir auf ein Bild prüfen  
        #if saveImages:
         #   cam_r.saveImage(imagePath + ".png", 100)
          #  cv2.drawContours(or_img, contours, -1, (0, 255, 0), 3)  # Erst einzeichnen und dann als Bild speichern (Vergleichsbild zu Image.png)
            #cv2.imwrite(imagePath + "_contours.png", or_img)
            
        for cnt in contours:
            x, y, w, h = cv2.boundingRect(cnt)   # Find width and height of contour
            contArea = cv2.contourArea(cnt)   # Area covered by the shape
            ratio = w / h    # Calculate width to height ratio of contour
            
            # Wenn Kamera auf Bild zeigt: contArea > 400 and contArea < 900 and ratio > 0.5 and ratio < 1.5
            #if contArea > 200 and contArea < 900 and ratio > 0.5 and ratio < 1.5 and (x != 0 and y != 0 and x+w != 64 and y+h != 40):
            if ((contArea > 90 and contArea < 900 and ratio > 0.5 and ratio < 1.5) or ( contArea > 35 and ratio > 0.95 and ratio < 1.05)) : #sand (x != 0 and y != 0 and x+w != 64):  # y+h != 40)
                if debug:
                    print("Bild x;y: " + str(x) + ";" + str(y) + "  w;h: " + str(w) + ";" + str(h))
                    print("Flaeche: " + str(contArea))
                    print("w/h Verhaeltnis: " + str(ratio))
                    pass
                    
                colours:list = self.countColour(o2_img)
                print("Farben auf Kamera: " + str(colours))
                if colours == [0,0,0,0]: return ""
                
                timeNew = com.timeLeft
                return [x, y, w, h, contArea, ratio]
            else:
                if debug:
                    pass
                    print("Nichts")
                    print("Bild x;y: " + str(x) + ";" + str(y) + "  w;h: " + str(w) + ";" + str(h))
                    print("Flaeche: " + str(contArea))
                    print("w/h Verhaeltnis: " + str(ratio))
                    print("Nichts2")
        timeNew = com.timeLeft
        return []
    
    def countColour(self, img) -> list:
        '''
        Counts pixels of specific power
        Returns:
        list of pixels: red, orange, black, white
        '''
        lower_red = np.array([ 60,  0, 185,   0], dtype = "uint8") 
        upper_red = np.array([100, 20, 240, 255], dtype = "uint8")
        mask_red:cv2.Mat = cv2.inRange(img, lower_red, upper_red)
        count_red = cv2.countNonZero(mask_red)
        
        lower_orange = np.array([0, 170, 185,   0], dtype = "uint8") 
        upper_orange = np.array([20, 220, 240, 255], dtype = "uint8") 
        mask_orange:cv2.Mat = cv2.inRange(img, lower_orange, upper_orange)
        count_orange = cv2.countNonZero(mask_orange)
        
        lower_black = np.array([ 0,  0,  0,   0], dtype = "uint8") 
        upper_black = np.array([20, 20, 20, 255], dtype = "uint8")
        mask_black:cv2.Mat = cv2.inRange(img, lower_black, upper_black)
        count_black = cv2.countNonZero(mask_black)
        
        lower_white = np.array([200, 200, 200, 0  ], dtype = "uint8") 
        upper_white = np.array([255, 255, 255, 255], dtype = "uint8")
        mask_white:cv2.Mat = cv2.inRange(img, lower_white, upper_white)
        count_white = cv2.countNonZero(mask_white)
        
        return[count_red, count_orange, count_black, count_white]
    
    def getsign(self, colours:list) -> str:
        
        teil_a:(teil | None) = karte.getTeil(int(move.tiles_x_direction()), int(move.tiles_z_direction()))
        if (teil_a == None): 
            print("Koordinate unbekannt!!!")
        else:
            if teil_a.victims != "":     
                return ""

        #rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image
        if cam_c: #and round(rangeImage[1152] ,3) < 0.5: 
            img_c = self.getImage(cam_c)
            abst = self.abstand_c(img_c) 
        if cam_l : #and round(rangeImage[1024] ,3) < 0.5: 
            img_l = self.getImage(cam_l)
            abst = self.abstand_l(img_l)
        if cam_r: # and round(rangeImage[1280] ,3) < 0.5:
            img_r = self.getImage(cam_r)
            abst = self.abstand_r(img_r)

        if debug: 
            print(abst)
        
        if (abst[0] + abst[1]) > 32:
            return ""

        #colours:list = self.countColour(img_c)
        
        count_red = colours[0] 
        count_orange = colours[1]
        count_black = colours[2]
        count_white = colours[3]

        if debug or True:  # Testweise immer ausgeben
            print("Red:    " + str(count_red))
            print("Orange: " + str(count_orange))
            print("Black:  " + str(count_black))
            print("White:  " + str(count_white))
            pass
        
        if (count_black == 0 and count_white == 0 and count_red == 0 and count_orange == 0):
            return ""   # Keine Pixel erkannt. Wahrscheinlich von Wand weggedreht

            ## TODO TODO TODO
            ##      Hier noch die anderen Kameras auf Farbe testen
            ## TODO TODO TODO
        
        # Wenn nicht Rechteck an Farbe recognize
        if debug: print("F, P, C, O")
        #if saveImages: cam_c.saveImage(imagePath + "_red.png", 1)
    
        
        if (int(count_orange) > 5):
            com.sendPos("O")
        elif (int(count_red) > 5):
            com.sendPos("F")
        elif (800 < int(count_white) < 980) and (300 < int(count_black) < 450):
            com.sendPos("H")
        elif (230 < int(count_black) < 280) and (530 < int(count_white) < 570):
            com.sendPos("H")
        elif ( 900 < int(count_white) < 1100) and (450 < int(count_black) < 550):
            com.sendPos("U") 
        elif (460 < int(count_black) < 500) and (1100 < int(count_white) < 1200):
            com.sendPos("U")
        elif (880 < int(count_white)) and (370 < int(count_black) < 480):
            com.sendPos("S")
        elif (330 < int(count_black) < 480) and (680 < int(count_white) < 940):
            com.sendPos("S")
        elif (int(count_black) >= int(count_white)) and count_white > 10 and count_black > 20:
            com.sendPos("C")
      #  elif (int(count_black) < 100) and (int(count_white < 350)) :
       #     com.sendPos("P") 
        elif (int(count_orange == 0)) and (int(count_red == 0)) and (int(count_black < 10)) and (60 < int(count_white) < 300) : 
            com.sendPos("P")
        else: 
            print("Nicht erkennbar")
            pass

        if count_white > 0 and count_black > 0:
            #print("Verhältnis: " + str(int(count_white) / int(count_black) ))
            pass
        
        try:
            img_c:np.ndarray = np.frombuffer(cam_c.getImage(), np.uint8).reshape((cam_c.getHeight(), cam_c.getWidth(), 4))
            data:list = self.checkImg(img_c)

            if len(data) < 3:
                return ""
                                   #     y   :   y    +    h    /2     x   :   x    +    w    /2        -> Obere linke corner
            img_crop:np.ndarray = img_c[data[1]:data[1] + data[3] /2, data[0]:data[0] + data[2] /2]
            lower = np.array([200, 200, 200, 0  ], dtype = "uint8") 
            upper = np.array([255, 255, 255, 255], dtype = "uint8")
            mask:cv2.Mat = cv2.inRange(img_crop, lower, upper)
            count = cv2.countNonZero(mask)

            # Schwarz und Weiß vergleichen. Vorsicht: Blau/Grau (Wand/Himmer) nicht mit zählen

            # Mittleres Drittel in 3 Teile teilen (besser: 3 4x4 Bereiche)

            # H Nur Mitte 
            # S Mitte, Oben und Unten
            # U Nur Unten


            if debug: print (count)
        except:
            return ""

        return "U"
        
    def scanImageOld(self, img_side:str):
        print("Bild auf Seite: " + str(img_side))
        move.stop()
        move.delay(30)
        
        if img_side == "c": 
            colours:list = self.countColour(self.getImage(cam_c))
            img_c = self.getImage(cam_c)
            #print("Farben auf Kamera 'C': " + str(colours))
        
            robot.step(timeStep)
            move.delay(1000)
            if(not self.scanSide(img_c, "c")):         # Wenn nicht 1px weiß in der Mitte
                #das move raus und schauen,dass das mithilfe der Lidarwerten vergleichen
                if self.scanWhite(self.crop_pos(img_c, 6, 20)):      # Weiß left mitte
                    #move.turn_left()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_c, "c") and j < 41:
                        img_c = self.getImage(cam_c)
                        j += 1
                elif self.scanWhite(self.crop_pos(img_c, 60, 20)):    # Weiß right mitte
                    #move.turn_right()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_c, "c") and j < 41:
                        img_c = self.getImage(cam_c)
                        j += 1

            move.stop()
            robot.step(timeStep)
            move.delay(2000)
        
            sign:str = self.getsign(colours)
            if (sign != ""):
              com.send(sign)

            move.drive_forward()
            move.delay(500)

        if img_side == "r": 
            colours:list = self.countColour(self.getImage(cam_r))
            img_r = self.getImage(cam_r)
            #print("Farben auf Kamera 'R': " + str(colours))
        
            robot.step(timeStep)
            move.delay(1000)
            if(not self.scanSide(img_r, "r")):         # Wenn nicht 1px weiß in der Mitte
                # das move raus und schauen, dass das mithilfe der Lidarwerte vergleicht
                if self.scanWhite(self.crop_pos(img_r, 6, 20)):      # Weiß left mitte
                    #move.turn_left()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_r, "r") and j < 41:
                        img_c = self.getImage(cam_r)
                        j += 1
                elif self.scanWhite(self.crop_pos(img_r, 60, 20)):    # Weiß right mitte
                    #move.turn_right()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_r, "r") and j < 41:
                        img_r = self.getImage(cam_r)
                        j += 1

            move.stop()
            robot.step(timeStep)
            move.delay(2000)
        
            sign:str = self.getsign(colours)
            if (sign != ""):
              com.send(sign)
            
            move.drive_forward()
            move.delay(500)

        if img_side == "l": 
            colours:list = self.countColour(self.getImage(cam_l))
            img_l = self.getImage(cam_l)
            #print("Farben auf Kamera 'C': " + str(colours))
        
            robot.step(timeStep)
            move.delay(1000)
            if(not self.scanSide(img_l, "l")):         # Wenn nicht 1px weiß in der Mitte
                # das move raus und schauen, dass das mithilfe der Lidarwerte vergleicht
                if self.scanWhite(self.crop_pos(img_l, 6, 20)):      # Weiß left mitte
                    #move.turn_left()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_l, "l") and j < 41:
                        img_c = self.getImage(cam_l)
                        j += 1
                elif self.scanWhite(self.crop_pos(img_l, 60, 20)):    # Weiß right mitte
                    #move.turn_right()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_l, "l") and j < 41:
                        img_l = self.getImage(cam_l)
                        j += 1

            move.stop()
            robot.step(timeStep)
            move.delay(2000)
        
            sign:str = self.getsign(colours)
            if (sign != ""):
              com.send(sign)
            
            move.drive_forward()
            move.delay(500)
        


class teil: 
    x:int = 0
    z:int = 0
    besuche:int = 0
    start:bool = False
    loch = False
    wandRechts = False
    wandLinks = False 
    wandOben = False
    wandUnten = False 
    swamp = False
    checkpoint = False
    connectionTile = 0
    victims = ""
    otherLeft = False
    othersRight = False
    othersFront = False
    othersBack = False
    number = 0  # number an befreien auf diesem Feld

    def __init__(self, x:int, z:int) -> None:
        self.x = x
        self.z = z

    def __eq__(self, __o: object) -> bool:
        try:
            #__o:teil = __o
            ##print("Vergleiche: " + str(self.x) + ":" + str(self.y) + " - " + str(__o.x) + ":" + str(__o.y))
            return (self.x, self.z) == (__o.x, __o.z)
        except AttributeError:
            return NotImplemented
        
class map:
    # Y ist eigentlich Z
    
    tiles: list = []
    startingTile:teil
    map: np.ndarray = []
    groeßtesX:int
    groeßtesY:int
    kleinstesX:int
    kleinstesY:int
    letztesX:int         # speichert die Koordinaten vom letzten Feld zwischen
    letztesY:int
    
    def __init__(self) -> None:
        self.letztesX = move.tiles_x_direction()  
        self.letztesY = move.tiles_z_direction()
        self.kleinstesX = move.tiles_x_direction()    
        self.kleinstesY = move.tiles_z_direction()
        self.groeßtesX = move.tiles_x_direction()    
        self.groeßtesY = move.tiles_z_direction()
        self.startingTile = self.neuesTeil(True)
        

    def getTeil(self, x:int, y:int) -> (teil | None):
        t = teil(x, y)
        for a in self.tiles:
            if a == t:
                return a
        return None

    def richtung(self, x: int, y: int) -> int:
        #print(str(x) + " " + str(y) + " " + str(self.letztesX) + " " + str(self.letztesY))

        if(y < self.letztesY and x == self.letztesX):

            #print("wir sind nach oben gefahren")
            return 10
            # das, was der Roboter front sieht, muss nicht verschoben werden

        elif(y > self.letztesY and x == self.letztesX):

            #print("wir sind nach unten gefahren")
            return -10
            # das, was der Roboter front sieht, muss um zwei nach right oder left verschoben werden
    
        elif(x < self.letztesX and y == self.letztesY):  
        
           #print("wir sind nach left gefahren")
           return 20
            # das, was der Roboter jetzt front sieht, muss um einen nach left geschoben werden
            
        elif(x > self.letztesX and y == self.letztesY):

            #print("wir sind nach right gefahren")
            return -20
            # das, was der Roboter front sieht, muss um einen nach right verschoben werden
        return 0
    
    def ueberpruefeFeld(self, x:int, y:int):
        #print("Checking Position: " + str(x) + " - " + str(y))
        # startDrehung = rotationsSensorRight.getValue()
        if(x == self.letztesX and y == self.letztesY):
            return

        if(teil(x, y) in self.tiles):
            ##print("Schon in der Tiles-Liste")
            return 
        self.neuesTeil(False)

        # Damit auch bei bekannten Feldern die Variablen noch stimmen?
        self.letztesX:int = move.tiles_x_direction()  
        self.letztesY:int = move.tiles_z_direction()
        
        
        # drehe einmal im Kreis (in der Mitte des Feldes)
    
    def lochHinzufügen(self):
        #Richtung usw. Loch ist immer ein Feld vor dem Roboter
        # Vielleicht etwas schwer zu bestimmen
        pass

    def neuesTeil(self, startingTile: bool):   
        #move.drive_forward()
        #if move.delay(500):
        #    return

        #print(str(move.tiles_ x_direction()) + " - " + str(move.tiles_ z_direction()) + " wurde erkannt")
        richtung:int = self.richtung(move.tiles_x_direction(),  move.tiles_z_direction())
        self.letztesX:int = move.tiles_x_direction()    
        self.letztesY:int = move.tiles_z_direction()
        tile = teil(self.letztesX, self.letztesY)
        if tile in self.tiles:  
            #print("In Listes")
            return None
        self.tiles.append(tile)
        """
        for i in [-2,-1,0]:   # ,1    # hintere Sensoren ignorieren
            if(zonen.corner()[i+2] == 2):
                #print("Richtung: " + str(richtung) + " Wert i: " + str(i))
                stelle:int = richtung + i #self.verschiebenBerechnen(richtung, i)
                if (stelle == 8) or (stelle == -11) or (stelle == 21) or (stelle == -20):
                    #print("Wand right")
                    tile.wandRechts = True
                elif (stelle == 9) or (stelle == -12) or (stelle == 20) or (stelle == -19):
                    #print("Wand left")
                    tile.wandLinks = True
                elif (stelle == 10) or (stelle == -9) or (stelle == 18) or (stelle == -21):
                    #print("Wand Oben")
                    tile.wandOben = True
                elif (stelle == 11) or (stelle == -10) or (stelle == 19) or (stelle == -22):
                    #print("Wand Unten")
                    tile.wandUnten = True
        """            
            # Bilder sind auch richtungsabhängig
        """
        if zonen.recognize(r, g,b ) == 1:
            tile.loch = True
        if zonen.recognize(r, g, b) == 2:
            tile.swamp = True
        if zonen.recognize(r, g, b) == 3:
            tile.connectionTile = 7
        if zonen.recognize(r, g, b) == 4:
            tile.connectionTile = 8
        if zonen.recognize(r, g, b) == 6:
            tile.connectionTile = 9
        if(startingTile): tile.start = True
        #if zonen.recognize(r, g, b) == 7:
        #    tile.connectionTile

        #punkteStandAktuell 
        #if (punkteStandAktuell - punktestandBevor) == 10:
        #    tile.checkpoint == True
        """
        if tile.x > self.groeßtesX:
            self.groeßtesX = tile.x
        if tile.x < self.kleinstesX:
            self.kleinstesX = tile.x
        if tile.z < self.kleinstesY:
            self.kleinstesY = tile.z
        if tile.z > self.groeßtesY:
            self.groeßtesY = tile.z
        
        """
        for i in range(3):
            move.ninetydegrees_right()
        
        """
        #move.drive_back()
        #move.delay(500)
        #print("Verlasse neuesTeil")
        return tile
        pass 
    

    def verschiebenBerechnen(self, richtung: int, seite: int) ->int:
        wert = richtung + seite
        if wert == -3:
            return 1
        if wert == 2:
            return -2
        if wert == -4:
            return 0
        return wert

    def stelleImArrayBerechnen(self, cord:int, kleinste:int)->int:
        return ((cord- kleinste)*4) 

   # def speichern(self, karte:np.ndarray):
    #    np.savetxt(imagePath + "karte.txt", karte, fmt="%s") # sep=";")

    def uebersetzung(self):
        move.stop()
        robot.step(timeStep)
        #self.map:list = []    

        arrayX:int = self.stelleImArrayBerechnen(self.groeßtesX +1, self.kleinstesX) +1
        arrayY:int = self.stelleImArrayBerechnen(self.groeßtesY +1, self.kleinstesY) +1
        self.map:np.ndarray = np.zeros((arrayY,arrayX), int)     # Besser so?
        #print("X: " + str(arrayX) + " - Y: " + str(arrayY))
        #for i in range(self.stelleImArrayBerechnen(self.groeßtesX +1, self.kleinstesX) -1):
        #    y:list = []
        #    for j in range(self.stelleImArrayBerechnen(self.groeßtesY +1, self.kleinstesY) -1):
        #        y.append(0)
        #    self.map.append(y)
        

        # Stört bei Tests erst
        #for i in range(len(self.map)):  #Vorher außen 1 schreiben. Wenn Fehlerhaft wird es wahrscheinlich überschrieben
        #    i -= 1
        #    self.map[i][0] = 1
        #    self.map[i][len(self.map)-1]


        #print(self.map[0][0])

        t:teil
        for t in self.tiles:
            xStelle = self.stelleImArrayBerechnen((t.x), self.kleinstesX)
            yStelle = self.stelleImArrayBerechnen((t.y), self.kleinstesY) 
            ##print(str(t.x) + ":" + str(t.y) + " - " + str(xStelle) + ":" + str(yStelle))
            #robot.step(timeStep)
            if t.start:
                self.map[yStelle + 1][xStelle + 1] = 5
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 5
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 5
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 5
            if t.wandOben or t.wandLinks:
                self.map[yStelle][xStelle] = 1
                if t.wandLinks:
                    self.map[yStelle + 1] [xStelle] = 1
                    self.map[yStelle + 2] [xStelle] = 1
                    self.map[yStelle + 3] [xStelle] = 1
                if t.wandOben:
                    self.map[yStelle] [xStelle + 1] = 1
                    self.map[yStelle] [xStelle + 2] = 1
                    self.map[yStelle] [xStelle + 3] = 1
            if t.wandRechts or t.wandUnten:
                self.map[yStelle + 4][xStelle + 4] = 1
                if t.wandUnten:
                        self.map[yStelle + 4][xStelle + 1] = 1
                        self.map[yStelle + 4][xStelle + 2] = 1
                        self.map[yStelle + 4][xStelle + 3] = 1
                if t.wandRechts:
                        self.map[yStelle + 1][xStelle + 4] = 1
                        self.map[yStelle + 2][xStelle + 4] = 1
                        self.map[yStelle + 3][xStelle + 4] = 1                       
            if t.loch:
                self.map[yStelle + 1][xStelle + 1] = 2
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 2
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 2
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 2
            if t.swamp:
                self.map[yStelle + 1][xStelle + 1] = 3
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 3
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 3
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 3
            if t.connectionTile == 7:
                self.map[yStelle + 1][xStelle + 1] = 6
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 6
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 6
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 6
            if t.connectionTile == 8:
                self.map[yStelle + 1][xStelle + 1] = 7
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 7
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 7
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 7
            if t.connectionTile == 9:
                self.map[yStelle + 1][xStelle + 1] = 8
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 8
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 8
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 8
            
            if t.connectionTile == 10:
                self.map[yStelle + 1][xStelle + 1] = 9
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 9
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 9
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 9
                

        #print(self.map)
        #com.sendMap(self.map)
        #for x in self.map:
        #    #print(str(self.map[x]))
class comunication:
    mapSend = False
    rec = None
    emi = None
    score = 0.0
    timeLeft = 0
    maxTime:int = 0
    def __init__(self) -> None:
        self.rec:Receiver = robot.getDevice("receiver")
        self.rec.enable(timeStep)
        self.emi:Emitter = robot.getDevice("emitter")

        self.receive()
        self.sendGameInfo()
        self.receive()
        self.maxTime = self.timeLeft
    
    def sendPos(self, victimType:str):
        a:(teil | None) = karte.getTeil(int(move.tiles_x_direction()), int(move.tiles_z_direction()))
        if (a == None):
            #print("Koordinate unbekannt!!!")
            pass
        else:
            a.victims = victimType
        if victimType.isspace():
            #print("Fehler: Kein VictimType angegeben, abbrechen")
            return
        #print("Position für " + victimType + " wird gesendet")
        move.delay(1500)
        self.send(struct.pack("i i c", int(gps.getValues()[0] * 100), int(gps.getValues()[2] * 100), bytes(victimType, "utf-8")))
        move.delay(1500)

    def sendLoP(self):
        self.send(struct.pack('c', 'L'.encode()))
    
    def sendEnd(self):
        self.send(struct.pack('c', b'E'))
        #self.send(bytes('E', "utf-8"))
        #self.send(b'E')

    def sendGameInfo(self):
        self.send(struct.pack('c', 'G'.encode()))
    
    def send(self, mes) -> bool:
        self.emi.send(mes)
    
    def sendMap(self, array:np.ndarray) -> None:
        ## Get shape
        s = array.shape
        ## Get shape as bytes
        s_bytes = struct.pack('2i',*s)
        array = array.flatten()
        ## Flattening the matrix and join with ','
        flatMap = ','.join(str(v) for v in array)
        #flatMap = ','.join(map(str, array))
        ## Encode
        sub_bytes = flatMap.encode('utf-8')
        ## Add together, shape + map
        a_bytes = s_bytes + sub_bytes
        ## Send map data
        self.emi.send(a_bytes)
        robot.step(timeStep)
        #STEP3 Send map evaluate request
        map_evaluate_request = struct.pack('c', b'M')
        self.emi.send(map_evaluate_request)
    
    def receive(self) -> int:
        while self.rec.getQueueLength() > 0:
            data = self.rec.getBytes()
            if len(data) > 3:       # G:12      L:1
                tup = struct.unpack('c f i', data)
            else:
                tup = struct.unpack('c', data)
            sign:str = tup[0].decode("utf-8")
            if sign == "L":
                self.onLOP()
            elif sign == "G":
                if(self.score != tup[1]):
                    self.onChangePoints(self.score, tup[1])
                self.score = float(tup[1])
                self.timeLeft = int(tup[2])
                ##print(self.timeLeft)
                ##print(self.timeLeft <= endGameTime)
                if(self.timeLeft <= endGameTime):
                    self.onGameEnd()
                if(self.timeLeft <= (self.maxTime / 3) *2 and not allowZone2):
                    allowZone2 = True
                if(self.timeLeft <= (self.maxTime / 3) and allowZone2 and not allowZone3):
                    allowZone3 = True
            else:
                pass
                #print(tup)
            self.rec.nextPacket()
        return 0
    
    def onLOP(self):
        #print("LOP")
        pass

    def onChangePoints(self, vorher:int, nachher:int):
        #print("Von " + str(vorher) + " zu " + str(nachher))
        pass

    def onGameEnd(self):
        if self.mapSend: 
            self.sendEnd()
            return 
        #print("Beende die Runde")
        karte.uebersetzung()
        #if saveMap: karte.speichern(karte.map)
        self.sendMap(karte.map)
        self.mapSend = True
        self.sendEnd()
        robot.step(timeStep)
        pass

class map:
    # Y ist eigentlich Z
    
    tiles: list = []
    startingTile:teil
    map: np.ndarray = []
    groeßtesX:int
    groeßtesY:int
    kleinstesX:int
    kleinstesY:int
    letztesX:int         # speichert die Koordinaten vom letzten Feld zwischen
    letztesY:int
    
    def __init__(self) -> None:
        self.letztesX = move.tiles_x_direction()  
        self.letztesY = move.tiles_z_direction()
        self.kleinstesX = move.tiles_x_direction()    
        self.kleinstesY = move.tiles_z_direction()
        self.groeßtesX = move.tiles_x_direction()    
        self.groeßtesY = move.tiles_z_direction()
        self.startingTile = self.neuesTeil(True)
        

    def getTeil(self, x:int, y:int) -> (teil | None):
        t = teil(x, y)
        for a in self.tiles:
            if a == t:
                return a
        return None

    def richtung(self, x: int, y: int) -> int:
        #print(str(x) + " " + str(y) + " " + str(self.letztesX) + " " + str(self.letztesY))

        if(y < self.letztesY and x == self.letztesX):

            #print("wir sind nach oben gefahren")
            return 10
            # das, was der Roboter front sieht, muss nicht verschoben werden

        elif(y > self.letztesY and x == self.letztesX):

            #print("wir sind nach unten gefahren")
            return -10
            # das, was der Roboter front sieht, muss um zwei nach right oder left verschoben werden
    
        elif(x < self.letztesX and y == self.letztesY):  
        
           #print("wir sind nach left gefahren")
           return 20
            # das, was der Roboter jetzt front sieht, muss um einen nach left geschoben werden
            
        elif(x > self.letztesX and y == self.letztesY):

            #print("wir sind nach right gefahren")
            return -20
            # das, was der Roboter front sieht, muss um einen nach right verschoben werden
        return 0
    
    def ueberpruefeFeld(self, x:int, y:int):
        #print("Checking Position: " + str(x) + " - " + str(y))
        # startDrehung = rotationsSensorRight.getValue()
        if(x == self.letztesX and y == self.letztesY):
            #richtung:int = self.richtung(move.tiles_ x_direction(),  move.tiles_ z_direction())
            #nav.anzahlFelderVonHier(1, richtung)
            return

        if(teil(x, y) in self.tiles):
            ##print("Schon in der Tiles-Liste")
            return 
        self.neuesTeil(False)

        # Damit auch bei bekannten Feldern die Variablen noch stimmen?
        self.letztesX:int = move.tiles_x_direction()  
        self.letztesY:int = move.tiles_z_direction()
        
        
        # drehe einmal im Kreis (in der Mitte des Feldes)
    
    def lochHinzufügen(self):
        #Richtung usw. Loch ist immer ein Feld vor dem Roboter
        # Vielleicht etwas schwer zu bestimmen
        pass

    def neuesTeil(self, startingTile: bool):   
        #move.drive_forward()
        #if move.delay(500):
        #    return

        #print(str(move.tiles_ x_direction()) + " - " + str(move.tiles_ z_direction()) + " wurde erkannt")
        richtung:int = self.richtung(move.tiles_x_direction(),  move.tiles_z_direction())
        self.letztesX:int = move.tiles_x_direction()    
        self.letztesY:int = move.tiles_z_direction()
        tile = teil(self.letztesX, self.letztesY)
        if tile in self.tiles:  
            #print("In Listes")
            return None
        self.tiles.append(tile)
        #if ((richtung == 10 or richtung == -10) and self.letztesX == nav.anfangsX) or ((richtung == 20 or richtung == -20) and self.letztesY == nav.anfangsZ):
         #   nav.anzahlFelderVonHier(0, richtung)
        #else:
         #   nav.anzahlFelderVonHier(1, richtung)

        """
        for i in [-2,-1,0]:   # ,1    # hintere Sensoren ignorieren
            if(zonen.corner()[i+2] == 2):
                #print("Richtung: " + str(richtung) + " Wert i: " + str(i))
                stelle:int = richtung + i #self.verschiebenBerechnen(richtung, i)
                if (stelle == 8) or (stelle == -11) or (stelle == 21) or (stelle == -20):
                    #print("Wand right")
                    tile.wandRechts = True
                elif (stelle == 9) or (stelle == -12) or (stelle == 20) or (stelle == -19):
                    #print("Wand left")
                    tile.wandLinks = True
                elif (stelle == 10) or (stelle == -9) or (stelle == 18) or (stelle == -21):
                    #print("Wand Oben")
                    tile.wandOben = True
                elif (stelle == 11) or (stelle == -10) or (stelle == 19) or (stelle == -22):
                    #print("Wand Unten")
                    tile.wandUnten = True
        """            
            # Bilder sind auch richtungsabhängig
        """
        if zonen.recognize(r, g,b ) == 1:
            tile.loch = True
        if zonen.recognize(r, g, b) == 2:
            tile.swamp = True
        if zonen.recognize(r, g, b) == 3:
            tile.connectionTile = 7
        if zonen.recognize(r, g, b) == 4:
            tile.connectionTile = 8
        if zonen.recognize(r, g, b) == 6:
            tile.connectionTile = 9
        if(startingTile): tile.start = True
        #if zonen.recognize(r, g, b) == 7:
        #    tile.connectionTile

        #punkteStandAktuell 
        #if (punkteStandAktuell - punktestandBevor) == 10:
        #    tile.checkpoint == True
        """
        if tile.x > self.groeßtesX:
            self.groeßtesX = tile.x
        if tile.x < self.kleinstesX:
            self.kleinstesX = tile.x
        if tile.z < self.kleinstesY:
            self.kleinstesY = tile.z
        if tile.z > self.groeßtesY:
            self.groeßtesY = tile.z
        
        """
        for i in range(3):
            move.ninetydegrees_right()
        
        """
        #move.drive_back()
        #move.delay(500)
        #print("Verlasse neuesTeil")
        return tile
        pass 
    

    def verschiebenBerechnen(self, richtung: int, seite: int) ->int:
        wert = richtung + seite
        if wert == -3:
            return 1
        if wert == 2:
            return -2
        if wert == -4:
            return 0
        return wert

    def stelleImArrayBerechnen(self, cord:int, kleinste:int)->int:
        return ((cord- kleinste)*4) 

    #def speichern(self, karte:np.ndarray):
     #   np.savetxt(imagePath + "karte.txt", karte, fmt="%s") # sep=";")

    def uebersetzung(self):
        move.stop()
        robot.step(timeStep)
        #self.map:list = []    

        arrayX:int = self.stelleImArrayBerechnen(self.groeßtesX +1, self.kleinstesX) +1
        arrayY:int = self.stelleImArrayBerechnen(self.groeßtesY +1, self.kleinstesY) +1
        self.map:np.ndarray = np.zeros((arrayY,arrayX), int)     # Besser so?
        #print("X: " + str(arrayX) + " - Y: " + str(arrayY))
        #for i in range(self.stelleImArrayBerechnen(self.groeßtesX +1, self.kleinstesX) -1):
        #    y:list = []
        #    for j in range(self.stelleImArrayBerechnen(self.groeßtesY +1, self.kleinstesY) -1):
        #        y.append(0)
        #    self.map.append(y)
        

        # Stört bei Tests erst
        #for i in range(len(self.map)):  #Vorher außen 1 schreiben. Wenn Fehlerhaft wird es wahrscheinlich überschrieben
        #    i -= 1
        #    self.map[i][0] = 1
        #    self.map[i][len(self.map)-1]


        #print(self.map[0][0])

        t:teil
        for t in self.tiles:
            xStelle = self.stelleImArrayBerechnen((t.x), self.kleinstesX)
            yStelle = self.stelleImArrayBerechnen((t.y), self.kleinstesY) 
            ##print(str(t.x) + ":" + str(t.y) + " - " + str(xStelle) + ":" + str(yStelle))
            #robot.step(timeStep)
            if t.start:
                self.map[yStelle + 1][xStelle + 1] = 5
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 5
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 5
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 5
            if t.wandOben or t.wandLinks:
                self.map[yStelle][xStelle] = 1
                if t.wandLinks:
                    self.map[yStelle + 1] [xStelle] = 1
                    self.map[yStelle + 2] [xStelle] = 1
                    self.map[yStelle + 3] [xStelle] = 1
                if t.wandOben:
                    self.map[yStelle] [xStelle + 1] = 1
                    self.map[yStelle] [xStelle + 2] = 1
                    self.map[yStelle] [xStelle + 3] = 1
            if t.wandRechts or t.wandUnten:
                self.map[yStelle + 4][xStelle + 4] = 1
                if t.wandUnten:
                        self.map[yStelle + 4][xStelle + 1] = 1
                        self.map[yStelle + 4][xStelle + 2] = 1
                        self.map[yStelle + 4][xStelle + 3] = 1
                if t.wandRechts:
                        self.map[yStelle + 1][xStelle + 4] = 1
                        self.map[yStelle + 2][xStelle + 4] = 1
                        self.map[yStelle + 3][xStelle + 4] = 1                       
            if t.loch:
                self.map[yStelle + 1][xStelle + 1] = 2
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 2
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 2
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 2
            if t.swamp:
                self.map[yStelle + 1][xStelle + 1] = 3
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 3
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 3
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 3
            if t.connectionTile == 7:
                self.map[yStelle + 1][xStelle + 1] = 6
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 6
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 6
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 6
            if t.connectionTile == 8:
                self.map[yStelle + 1][xStelle + 1] = 7
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 7
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 7
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 7
            if t.connectionTile == 9:
                self.map[yStelle + 1][xStelle + 1] = 8
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 8
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 8
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 8
            
            if t.connectionTile == 10:
                self.map[yStelle + 1][xStelle + 1] = 9
                self.map[yStelle + 1][xStelle + 2] = 0
                self.map[yStelle + 1][xStelle + 3] = 9
                self.map[yStelle + 2][xStelle + 1] = 0
                self.map[yStelle + 2][xStelle + 2] = 0
                self.map[yStelle + 2][xStelle + 3] = 0
                self.map[yStelle + 3][xStelle + 1] = 9
                self.map[yStelle + 3][xStelle + 2] = 0
                self.map[yStelle + 3][xStelle + 3] = 9
                

        #print(self.map)
        #com.sendMap(self.map)
        #for x in self.map:
        #    #print(str(self.map[x]))
    '''
    
class navigation:
    teilX = 0
    teilZ = 0
    groeßeRaumAktuell = 1
    anteilGesehen = 0
    geseheneTiles:list = []
    besuchteTiles:list = []
    unbekannteTiles:list = []
    tilesRaum1: list = []
    tilesRaum2: list = []
    tilesRaum3: list = []
    letzterRaum = 0
    anfangsX = 0
    anfangsZ = 0

    def __init__(self, x:int, z:int) -> None:
        #self.teilX = 0
        #self.teilZ = 0
        self.anfangsX = x
        self.anfangsZ = z
        
        #print("AnfangsX: " + str(self.anfangsX) + " anfangsZ: " + str(self.anfangsZ))
        # self.groeßeRaumAktuell = [self.teilX,self.teilZ]
        # self.flaecheraumAktuell = self.groeßeRaumAktuell[0] * self.groeßeRaumAktuell[1]
    
    def anzahlFelderVonHier(self, case:int, richtung:int):   
        jetztX = move.tiles_ x_direction()
        jetztZ = move.tiles_ z_direction()
        #print("case: " + str(case) + " richtung: " + str(richtung))
        if case == 0:
            if recognize.corner()[0] != 9 and recognize.corner()[1] == 9:
                #print("right Wand, left nicht")
                if rangeImage[1024] != float('inf'):
                    self.groeßeRaumAktuell = self.groeßeRaumAktuell + int((round(rangeImage[1024], 3) / lidarFeldlaenge))
                else: 
                    #print("Unendlich viel Abstand zur naechsten Wand")
                    #self.groeßeRaumAktuell = self.groeßeRaumAktuell + int(round(maxAbstandLidar), 3 / lidarFeldlaenge)
                    self.groeßeRaumAktuell = self.groeßeRaumAktuell + 7
                #print("neu dazu gekommene Felder: " + str(int((round(rangeImage[1024], 3) / lidarFeldlaenge))))
                if richtung == 10 or richtung == -10: 
                    if rangeImage[1024] != float('inf'):
                        c = int((round(rangeImage[1024], 3) / lidarFeldlaenge))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = teil((jetztX - i), jetztZ)
                            self.geseheneTiles.append(t)
                    #print("Moving onn")
                
                elif richtung == 20 or richtung == -20:
                    if rangeImage[1024] != float('inf'):
                        c = int((round(rangeImage[1024], 3) / lidarFeldlaenge))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = teil(jetztX, jetztZ + i)
                            self.geseheneTiles.append(t)
            
            elif recognize.corner()[1] != 9 and recognize.corner()[0] == 9:
                self.groeßeRaumAktuell = self.groeßeRaumAktuell + int((round(rangeImage[1280], 3) / lidarFeldlaenge))
                #print("neu dazu gekommene Felder: " + str(int((round(rangeImage[1280], 3) / lidarFeldlaenge))))
                if richtung == 10 or richtung == -10: 
                    if rangeImage[1280] != float ('inf'):
                        c = int((round(rangeImage[1280], 3) / lidarFeldlaenge))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = teil(jetztX + i, jetztZ)
                            self.geseheneTiles.append(t)
                
                elif richtung == 20 or richtung == -20:
                    if rangeImage[1280] !=  float('inf'):
                        c = int((round(rangeImage[1280], 3) / lidarFeldlaenge))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = teil(jetztX, jetztZ + i)
                            self.geseheneTiles.append(t)
            
            elif recognize.corner()[0] == 9 and recognize.corner()[1] == 9:
                self.groeßeRaumAktuell = self.groeßeRaumAktuell + int(((round(rangeImage[1024], 3) / lidarFeldlaenge)) + int((round(rangeImage[1280], 3) / lidarFeldlaenge)))
                #print("neu dazu gekommene Felder: " + str(int((round(rangeImage[1024], 3) / lidarFeldlaenge))))
                if richtung == 10 or richtung == -10:
                    if rangeImage[1024] != float('inf'):
                        c = int((round(rangeImage[1024], 3) / lidarFeldlaenge))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = teil(jetztX - i, jetztZ)
                            self.geseheneTiles.append(t)
                    if rangeImage[1280] != float ('inf'):
                        d = int((round(rangeImage[1280], 3) / lidarFeldlaenge))
                    else:
                        d = 7
                    for i in range(d):
                        if i != 0:
                            t = teil(jetztX + i, jetztZ)
                            self.geseheneTiles.append(t)
        
        elif case == 1:
            
            t = teil(jetztX, jetztZ)
            if t not in self.geseheneTiles:
                self.groeßeRaumAktuell  += 1
                #print("Wir haben dieses Feld noch nicht gesehen")
            if recognize.corner()[0] != 9 and recognize.corner()[1] == 9:
                if richtung == 10:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    for i in range(d):
                        hilfsteil = teil((jetztX - i + 1), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                if richtung == - 10:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    for i in range(d):
                        hilfsteil = teil((jetztX + i + 1), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
               
                if richtung == 20:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    for i in range(d):
                        hilfsteil = teil(jetztX, jetztZ - (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                if richtung == - 20:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    for i in range(d):
                        hilfsteil = teil(jetztX, jetztZ + (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
           
            if recognize.corner()[1] != 9 and recognize.corner()[0] == 9:
                if richtung == 10:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    for i in range(d):
                        hilfsteil = teil((jetztX + i + 1), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
    
                if richtung == - 10:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    for i in range(d):
                        hilfsteil = teil((jetztX - i + 1), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
               
                if richtung == 20:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    for i in range(d):
                        hilfsteil = teil(jetztX, jetztZ + (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                if richtung == - 20:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    for i in range(d):
                        hilfsteil = teil(jetztX, jetztZ - (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
            
            if recognize.corner()[1] == 9 and recognize.corner()[0] == 9:
                if richtung == 10:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    if rangeImage[1280] != float('inf'):
                        e = int(round(rangeImage[1280], 3) / lidarFeldlaenge)
                    else:
                        e = 7
                    for i in range(d):
                        hilfsteil = teil((jetztX - (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                    for i in range(e):
                        hilfsteil = teil((jetztX + (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
    
                if richtung == - 10:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    if rangeImage[1280] != float('inf'):
                        e = int(round(rangeImage[1280], 3) / lidarFeldlaenge)
                    else:
                        e = 7
                    d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    e = int(round(rangeImage[1280], 3) / lidarFeldlaenge)
                    for i in range(d):
                        hilfsteil = teil((jetztX + (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                    for i in range(e):
                        hilfsteil = teil((jetztX - (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
               
                if richtung == 20:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    if rangeImage[1280] != float('inf'):
                        e = int(round(rangeImage[1280], 3) / lidarFeldlaenge)
                    else:
                        e = 7
                    for i in range(d):
                        hilfsteil = teil(jetztX, jetztZ - (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                    for i in range(e):
                        hilfsteil = teil((jetztX + (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                if richtung == - 20:
                    c = length_hint(self.geseheneTiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
                    else:
                        d = 7
                    if rangeImage[1280] != float('inf'):
                        e = int(round(rangeImage[1280], 3) / lidarFeldlaenge)
                    else:
                        e = 7
                    for i in range(d):
                        hilfsteil = teil(jetztX, jetztZ + (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                    for i in range(e):
                        hilfsteil = teil(jetztX, jetztZ - (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            #print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
            
            #print("GroeßeRaumaktuell: " + str(self.groeßeRaumAktuell))
           

    
    def aktuelleFelderInRaumFuellen(self, tilesInMap:list):
        # hier soll die tiles Liste der Map in die Liste der besuchtenTiles reinkommen, die der Methode gesehenAnteilRaum uebergeben werden soll
        c = length_hint(tilesInMap)
        for i in range(c):
            self.besuchteTiles.append(tilesInMap[i])
            #print("Besuchtes Feld: x: " + str(self.besuchteTiles[i].x) + " z: " + str(self.besuchteTiles[i].z) )
        #if self.letzterRaum == 3:
        #    d = length_hint(self.besuchteTiles)
            #for i in range(d):
               # if self.besuchteTiles[i] == :
                     # Stellen aendern sch ja, also beim ersten Raum nicht, aber nach dem zweiten Raum sind ja die Felder in der besuchtenTiles Liste verrutscht? Auf jeden Fall die gleichen Felder aus der besuchtenTiles lIste
    def gesehenenAnteilRaum(self, x:int, z:int, listeFelder:list) -> float:
        self.groeßeRaumAktuell += anzahlStartFelder
        #print("number Felder im Raum: " + str(self.groeßeRaumAktuell))
        self.aktuelleFelderInRaumFuellen(listeFelder)
        c = length_hint(self.besuchteTiles)
        self.anteilGesehen = c / self.groeßeRaumAktuell
        return round(self.anteilGesehen, 2)
       
    def ungeseheneFelderInRaumBesuchen(self, tilesInMaps:list):
        
        c = length_hint(self.geseheneTiles)
        for i in range(c):
            if self.geseheneTiles[i] not in self.besuchteTiles:
                self.unbekannteTiles.append(self.geseheneTiles[i])
        
        d = length_hint(self.unbekannteTiles)
        for i in range(d):
            #print("Fahre zu unbekanntem Feld Nr. " + str(i))
            move.fahreZuFeld(self.unbekannteTiles[i].x, self.unbekannteTiles[i].z)
        """
        xAnzahl = self.groeßeRaumAktuell[0] + 1
        zAnzahl = self.groeßeRaumAktuell[1] + 1
        #print("xAnzahl: " + str(xAnzahl) + " zAnzahl: " + str(zAnzahl))
        d = length_hint(tilesInMaps)
        #print("Besuchte Felder:")
        for i in range(d):
            #print(str(tilesInMaps[i].x) + " " + str(tilesInMaps[i].z))
        for i in range(xAnzahl):
            for g in range(zAnzahl):
                if teil(i, g) not in tilesInMaps:
                    if (i==0 and g ==0) or (i == self.anfangsX and i == self.anfangsZ):
                        pass
                    else:
                        #print("wir kennen das Feld mit x " + str(i) + " und z " + str(g) + " nicht")
                        self.unbekannteTiles.append(teil(i, g))
        c = length_hint(self.unbekannteTiles)
        for i in range(c):
            #print("Auf zu neuen Ufern!")
            move.fahreZuFeld(self.unbekannteTiles[i].x, self.unbekannteTiles[i].z)
        """
        

    def neuerRaumBetreten(self, connectiontile: int):
        c = length_hint(nav.besuchteTiles)
        if connectiontile == 3:
            for i in range(c):
                self.tilesRaum1.append(self.besuchteTiles[i])
        elif connectiontile == 4:
            for i in range(c):
                self.tilesRaum2.append(self.besuchteTiles[i])
        elif connectiontile == 6:
            for i in range(c):
                self.tilesRaum3.append(self.besuchteTiles[i])
        self.teilX = 0
        self.teilZ = 0
        self.besuchteTiles = []
        self.flaecheraumAktuell = 0
        self.groeßeRaumAktuell = []
        letzterRaum = connectiontile


    def inWelcheRichtungFahren(richtung:int, wohin:int) -> list:

        # 40: wir muessen nach left fahren
        # 50: wir muesse nach unten fahren
        # 60: wir muessen nach oben fahren 
        # 70: wir muesssen nach right fahren

        #print("Roboter ist nach " + str(richtung) + "gefahren. Er soll nach: " + str(wohin))
        if richtung == 10 and wohin == 1:
            return 40   
        elif richtung == 20 and wohin == 1:
            return 50
        elif richtung == -20 and wohin == 1:
            return 60
        elif richtung == - 10 and wohin == 1:
            return 70   
        if richtung == 10 and wohin == 2:
            return 70
        elif richtung == -10 and wohin == 2:
            return 40
        elif richtung == 20 and wohin == 2:
            return 60
        elif richtung == -20 and wohin == 2:
            return 50
        if richtung == 10 and wohin == 0:
            return 60
        elif richtung == -10 and wohin == 0:
            return 50  
        elif richtung == 20 and wohin == 0:
            return 40    
        if richtung == -20 and wohin == 0:
            return 70      
        else:
            return 0      

    def richtungMeisteUnbekannteFelder(self, xj:int, zj:int)    -> list:
        
        # c = length_hint(tilesMap)
        ungeseheneTeileRechts = 0
        ungeseheneTeileLinks = 0
        ungeseheneTeilefront = 0

        richtung = map.richtung(karte, xj, zj)

        if rangeImage[1280] == float('inf'):
            #d = int(round(lidar.getMaxRange(), 3) / lidarFeldlaenge)
            d = 7
        else:
            d = int(round(rangeImage[1280], 3) / lidarFeldlaenge)

        if rangeImage[1024] == float('inf'):
            #e = int(round(lidar.getMaxRange(), 3) / lidarFeldlaenge)
            e = 7
        else:
            e = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
        #print(str(float(rangeImage[1152])))
        if str(float(rangeImage[1152])) == str(float('inf')) and str(float(rangeImage[1153] ))== str(float('inf')):
            #f = int(round(lidar.getMaxRange(), 3) / lidarFeldlaenge)
            f = 7
        else:
            f = int(round(rangeImage[1152], 3) / lidarFeldlaenge)

        
        
        
        if richtung == 10:  # nach oben gefahren
            for i in range(d):
                hilfsteil = teil((xj+ i + 1), zj)
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeileRechts += 1
        
            for i in range(e):
                    hilfsteil = teil(((xj - (i + 1))), zj)
                    if hilfsteil not in self.geseheneTiles:
                        ungeseheneTeileLinks += 1
                        
            for i in range(f):
                    hilfsteil = teil(xj, (zj + (i + 1)))
                    if hilfsteil not in self.geseheneTiles:
                        ungeseheneTeilefront += 1
            #print("nach oben, ungeseheneTeile right: " + str(ungeseheneTeileRechts) + " left: " + str(ungeseheneTeileLinks) + " front: " + str(ungeseheneTeilefront))
                        
            
        elif richtung == -10:    # nach unten gefahren
            for i in range(d):
                hilfsteil = teil((xj-( i + 1)), zj)
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeileRechts += 1
                    
            for i in range(e):
                hilfsteil = teil((xj + ( i + 1)), zj)
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeileLinks += 1
            for i in range(f):
                hilfsteil = teil(xj, (zj - (i + 1)))
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeilefront += 1
            #print("nach unten, ungeseheneTeile right: " + str(ungeseheneTeileRechts) + " left: " + str(ungeseheneTeileLinks) + " front: " + str(ungeseheneTeilefront))
            
        elif richtung == 20:    # nach left gefahren, also right ist oben aus Karte
            for i in range(d):
                hilfsteil = teil(xj, (zj + (i + 1)))
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeileRechts += 1
                        
            for i in range(e):
                hilfsteil = teil(xj, (zj - (i + 1)))
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeileLinks += 1
                        
            for i in range(f):
                hilfsteil = teil((xj - (i + 1)), zj)
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeilefront += 1
            #print("nach left, ungeseheneTeile right: " + str(ungeseheneTeileRechts) + " left: " + str(ungeseheneTeileLinks) + " front: " + str(ungeseheneTeilefront))
            
        elif richtung == -20:    # nach right gefahren, also right ist unten aus Karte
            for i in range(d):
                hilfsteil = teil(xj, (zj - (i + 1)))
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeileRechts += 1
                        
            for i in range(e):
                hilfsteil = teil(xj, (zj + (i + 1)))
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeileLinks += 1
            for i in range(f):
                hilfsteil = teil((xj + (i +1)), zj)
                if hilfsteil not in self.geseheneTiles:
                    ungeseheneTeilefront += 1
            #print("nach right, ungeseheneTeile right: " + str(ungeseheneTeileRechts) + " left: " + str(ungeseheneTeileLinks) + " front: " + str(ungeseheneTeilefront))
            
    
        if ungeseheneTeileLinks > ungeseheneTeileRechts and ungeseheneTeileLinks > ungeseheneTeilefront:
            #print("groeßte Richtung left")
            return [2, ungeseheneTeileLinks]
        elif ungeseheneTeileRechts > ungeseheneTeileLinks and ungeseheneTeileRechts > ungeseheneTeilefront:
            #print("groeßte Richtung right")
            return [1, ungeseheneTeileRechts]
        else:
            #print("groeßte Richtung front")
            return [3, ungeseheneTeilefront]
'''
        

       



counter:int = 0
karte:map = map()
image = colorSensor.getImage()  
img_l = cam_l.getImage()
img_c = cam_c.getImage()
img_r = cam_r.getImage()
r = colorSensor.imageGetRed(image, 1, 0, 0)
g = colorSensor.imageGetGreen(image, 1, 0, 0)
b = colorSensor.imageGetBlue(image, 1, 0, 0)
cam_img_l = np.frombuffer( img_l , np.uint8).reshape(cam_l.getHeight(), cam_l.getWidth(), 4)
cam_img_c = np.frombuffer( img_c , np.uint8).reshape(cam_c.getHeight(), cam_c.getWidth(), 4)
cam_img_r = np.frombuffer( img_r , np.uint8).reshape(cam_r.getHeight(), cam_r.getWidth(), 4)
cam = identify()

#nav:navigation = navigation(move.tiles_ x_direction(), move.tiles_ z_direction())
#print("Navigatoins-Objekt erstellt")

com = comunication()
'''
#print("jetzt werden die startfelder gemessen: ")
if recognize.corner()[0] != 9 and recognize.corner()[1] == 9:
    if rangeImage[1024] != float('inf') and rangeImage[1025] != float('inf'):
        anzahlStartFelder = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
    else:
        anzahlStartFelder = 7
elif recognize.corner()[1] != 9 and recognize.corner()[0] == 9:
    if rangeImage[1280] != float('inf') and rangeImage[1281] != float('inf'):
        anzahlStartFelder = int(round(rangeImage[1280], 3) / lidarFeldlaenge)
    else:
        anzahlStartFelder = 7
elif recognize.corner()[0] == 9 and recognize.corner()[1] == 9:
    if rangeImage[1024] != float('inf') and rangeImage[1025] != float('inf') and rangeImage[1280] != float('inf') and rangeImage[1281] != float('inf'):
        anzahlStartFelder = int((round(rangeImage[1024], 3) / lidarFeldlaenge)) + int((round(rangeImage[1280], 3) / lidarFeldlaenge))
#print("AnzahlStartfelder: " + str(anzahlStartFelder))

'''

timeNew = com.timeLeft
counter:int = 0

timeNew = com.timeLeft
counter:int = 0


while robot.step(timeStep) != -1:

    image = colorSensor.getImage()  
    img_l = cam_l.getImage()
    img_c = cam_c.getImage()
    img_r = cam_r.getImage()
    cam_img_l = np.frombuffer( img_l , np.uint8).reshape(cam_l.getHeight(), cam_l.getWidth(), 4)
    cam_img_c = np.frombuffer( img_c , np.uint8).reshape(cam_c.getHeight(), cam_c.getWidth(), 4)
    cam_img_r = np.frombuffer( img_r , np.uint8).reshape(cam_r.getHeight(), cam_r.getWidth(), 4)
    r = colorSensor.imageGetRed(image, 1, 0, 0)
    g = colorSensor.imageGetGreen(image, 1, 0, 0)
    b = colorSensor.imageGetBlue(image, 1, 0, 0)

    #print (str(r)+ str(g)+ str(b))
    rangeImage = lidar.getRangeImage()  # Step 4: Retrieve the range image
    ##print(" LIDAR: " + str(len(rangeImage)) + " ", end='')
    print("LIDAR: left:" + str(round(rangeImage[1024],3)) + "front " + str(round(rangeImage[1152],3)) + " right:" + str(round(rangeImage[1280],3)) + "behind" + str(round(rangeImage[1408],3)) )
   # #print("start:" +str(start))
    ##print("Distance:" + str(usfront.getValue()))
    #aktuellesX = move.tiles_ x_direction()
    #aktuellesZ = move.tiles_ z_direction()
    teil_a:(teil | None) = karte.getTeil(int(move.tiles_x_direction()), int(move.tiles_z_direction()))
    timeLeft = com.timeLeft
    #karte:map = map()
    #print( "left:" + str(recognize.corner()[1]))
    #print("right:" + str(recognize.corner()[0]))
    #print("corner front: " + str(recognize.corner()[2]))
    # #print("int inf: " + int(rangeImage[1152]))
    #print("float inf: "+ str(float(rangeImage[1152])))

    ##print("richtung gefahren: " + str(karte.richtung(aktuellesX, aktuellesZ)))
    ##print(" jetzt nach neuer Funktion fahren")
    #print("der Spaß beginnt")
    
    #karte.ueberpruefeFeld(aktuellesX, aktuellesX)

    #move.fahr_max(aktuellesX, aktuellesZ, karte.richtung(aktuellesX, aktuellesZ), nav.richtungMeisteUnbekannteFelder(aktuellesX, aktuellesZ))    # in fahr max soll die Richtung der meisten unbekannten Feldern und die Richtung, in die wir gefahren sind, verwendet erden. Dazu werden diese beiden Funktionen als Parameter uebergeben. 

    ##print("fertisch")
    

    """

    #print(recognize.floor(r, g, b))
    #if zonen.lochVorUns:
    #    nav.lochUmfahren()
    #    #print("Hier koennte Ihre Werbung stehen")
    if recognize.floor(r, g, b ) != 0 and recognize.floor(r,g, b) != 1 and recognize.floor (r, g, b) != 2:
        if round(nav.gesehenenAnteilRaum(aktuellesX, aktuellesZ, karte.tiles), 2) < 0.8:
            allowEnter = False
            move.stop()
            #print("Stoppppppp")
            nav.ungeseheneFelderInRaumBesuchen(karte.tiles)
            # mit der Map arbeiten und zu ungesehenen Feldern fahren
        else:
            allowEnter = True
            raum = recognize.floor(r, g, b)
            nav.neuerRaumBetreten(raum)
    """

    
    if (timeNew - timeLeft >= 10) and robot.step(timeStep) != 1 and ((teil_a != None and teil_a.number < 3) or teil_a == None):
        if teil_a != None:
            teil_a.number += 1
            #print("number ueberschritten")
    
    if recognize.floor(r, g, b) == 3 or recognize.floor(r,g, b) == 4:
        move.stop()
        rangeImage = lidar.getRangeImage(); 
        while robot.step(timeStep) != -1 and recognize.corner()[2] != 9:
            move.turn_left()
            rangeImage = lidar.getRangeImage(); 
        move.drive_forward()
        move.delay(50)
        ht = teil(move.tiles_x_direction(), move.tiles_z_direction())
        if ht in karte.tiles:
            move.stop()
            move.ninetydegrees_right()
            move.ninetydegrees_right()
            move.drive_forward()
            move.delay(60)

    
    
    '''
    #com.receive()
    #com.sendGameInfo()

    letztesX = move.tiles_ x_direction()
    letztesY = move.tiles_ z_direction()
   # recognize.printUmgebung(recognize.corner())
    karte.ueberpruefeFeld(letztesX, letztesY)   # Weder runden noch verschieben an dieser Stelle
    
    com.receive()
    com.sendGameInfo()
    #if debug:
     #   if recognize.floor(r,g,b) == None:   
      #      #print(str(r) + str(g) + str(b))
        ##print("Position X: " + str(int(move.tiles_ x_direction())) + "; Position Z: " + str(int(move.tiles_ z_direction())))
        ##print("Umgebung: " + str(zonen.corner()))
        ##print("letztesY: " + str(letztesY) + "letztesX: " + str(letztesX) + str(gpsX) + str(gpsY))
        ##print(round(usfrontRechts_0.getValue(), 2),round(usHalbfrontRechts_1.getValue(), 2),round(usRechts_2.getValue(), 2),round(usHintenRechts_3.getValue(), 2), round(usHintenLinks_4.getValue(), 2),  round(usLinks_5.getValue(), 2),round(usHalbfrontLinks_6.getValue(), 2),round(usfrontLinks_7.getValue(), 2))
    '''
    if collectImages:   
        if (teil_a == None): # or teil_b == None):
            pass
            print("Koordinate unbekannt!!!")
        else:
            if teil_a.victims == "" and teil_a.besuche <= 3: # and teil_b.victims == "":    
                img_side = cam.check()
                if img_side != "":  # and debug:
                    teil_a.besuche += 1
                    print("Bild gefunden auf Seite: " +str(img_side))
                    timeNew = com.timeLeft
            elif debug: 
                print("Bereits Bild an dieser Stelle gefunden: " + str(teil_a.victims) + ":" + str(teil_a.besuche)) # Doch mit Punkten arbeiten?

    
    com.receive()
    com.sendGameInfo
    identify.Bild()
    move.fahr_max()

