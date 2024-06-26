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
lidartilelength = 0.12
numberofstartingtile = 1   # weil das Startfeld ja auch ein Feld ist un der Raum nie nll sein kann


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

maxdistanceLidar = lidar.getMaxRange()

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
        if (round(rangeImage[1152], 3)) > 0.065 : # value vorher: 0.06 für front 
        #    #print("front groeßte direction, if")
            return 1
        elif  (round(rangeImage[1024],3) > round(rangeImage[1280],3) and round(rangeImage[1024],3) > round(rangeImage[1152],3)):
         #   #print("left groeßte direction")
            return 4
        elif(round(rangeImage[1280],3) > round(rangeImage[1152],3)):
          #  #print("right groeßte direction")
            return 2
        else:
           # #print("front groeßte direction")
            return 1 
        # mithilfe des Lidars am Hindernis  / halfwall vorbei fahren und Kurs halten, Nutzung von front lidar valueen (d.h.: zusätzliche valuee für lidar)
    
    
    def floor(r, g, b) -> int:
        #0: keine zone, die man recognize soll
        #1: hole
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
        #Ausgabe von valueen right
        if ((round(rangeImage[1280] ,3)) >= 0.154):
            right = 9 
        elif ((round(rangeImage[1280] ,3)) >= 0.0981  and  (round(rangeImage[1280] ,3)) <= 0.153):
            right = 1 
        elif ((round(rangeImage[1280] ,3))  <= 0.098):
            right = 2
        else: 
            right = 5 
        
        #Ausgabe von valueen left
        if ((round(rangeImage[1024] ,3)) >=  0.154):
            left = 9 
        elif ((round(rangeImage[1024] ,3)) >= 0.0981 and  (round(rangeImage[1024] ,3)) <= 0.153):
            left = 1 
        elif ((round(rangeImage[1024] ,3))  <= 0.98):
            left = 2
        else: 
            left = 5 
        
        #Ausgabe von valueen front 
        if ((round(rangeImage[1152] ,3)) >= 0.154):
            front = 9 
        elif ((round(rangeImage[1152] ,3)) >= 0.0981 and  (round(rangeImage[1152] ,3)) <= 0.153):
            front = 1 
        elif ((round(rangeImage[1152] ,3)) <= 0.98):
            front = 2
        else: 
            front = 5 
        
        #Ausgabe von valueen behind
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
            #print("hole colour")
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
        startvalue = rotationsSensorRight.getValue() 
        move.turn_right()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorRight.getValue() < (startvalue + math.pi/2 + math.pi/6):
            move.turn_right()
            move.delay(20)
            i+= 1
            pass
        robot.step(timeStep)
        move.stop()
    
    def ninetydegrees_left():
        startvalue = rotationsSensorLeft.getValue() 
        move.turn_left()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorLeft.getValue() < (startvalue + math.pi/2 + math.pi/6):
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
            #    return True # Wenn hole dann True, sonst None (False kann noch für andere Situation benutzt werden)
            if (robot.getTime() - initTime) * 1000.0 > time:
                return None
        
    def tiles_x_direction() -> int:
        tileWidth = 0.11
        robot.step(timeStep)
        help = (gps.getValues()[0]) / (tileWidth)   # before: ((gps.getValues()[0]) -(startvaluegpsx)) / (kästchen)
        return int(help)
    def tiles_z_direction() -> int:
        tileWidth = 0.11 
        robot.step(timeStep)
        help = (gps.getValues()[2]) / (tileWidth) # before: ((gps.getValues()[2]) - (startvaluegpsz)) / (kästchen)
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
        startvaluerechts = rotationsSensorRight.getValue() 
        #print("Start: " + str(startvaluerechts))
        #print("Stop: " + str(startvaluerechts + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi))
        while rotationsSensorRight.getValue() < (startvaluerechts + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi) and robot.step(timeStep) != -1:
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
            if number > 12 and lastX == aX and lastY == aZ:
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

    def sfahr_max(xK:int, zK:int, direction:int, wohin:list):    #-> int:
        #print(" bin in fahre max")
        #print("hole? " + str(bypass.hole()))
    
        # groeßterAbstand = recognize.biggest_direction() 
        if  navigation.directionmostunknowntiles(nav, xK, zK) == 2:    # wenn left die meisten unbekannte tiles sind
            move.ninetydegrees_left()
            wohin = 1
            move.tilesInXdirection(xK, zK, direction, wohin)  # es wird die direction verwendet, in die wir gerade gefahren sind, z.B. sind wirgerade nach right gefahren und er sieht, dass er left die meisten tiles hat, die er noch nicht kennt dann faehrt er eine bestimte number an tilesn nach oben. 
            #return 1                                               keine Ahnung, ob wir diereturn Statements noch brauchen. Ich glaube, die hatten wir da vorher drin, weil wir vorher noch in fahr max die großete direction ermittelt haben, aber das ist ja jetzt ausgelagert. 
            #move.correctrechts()
        elif navigation.directionmostunknowntiles(nav, xK, zK) == 1: 
            move.ninetydegrees_right()
            wohin = 2
            move.tilesInXdirection(xK, zK, direction, wohin)
            #return 2
            #move.correctlinks()
        else:
            #print("Front groeßte direction front")
            wohin = 0
            move.tilesInXdirection(xK, zK, direction, wohin)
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

    def tilesInXdirection(xK:int, zK:int, direction:int, wohin:list):
        
        # hier findet das tatsaechloche fahren statt, nach number von tilesn, die mit dem lidar gemessen werden. 
        startvalueX = gps.getValues()[0]
        startvalueZ = gps.getValues()[1]
        #print("StartvalueX: " + str(startvalueX))
        #print("StartvalueZ: " + str(startvalueZ))
        
        # 40: wir muessen nach left fahren
        # 50: wir muesse nach unten fahren
        # 60: wir muessen nach oben fahren 
        # 70: wir muesssen nach right fahren

        dahin = navigation.driveofdirection(direction, wohin[0])
        anzahltiles = navigation.driveofdirection(direction, wohin[1])

        #print("Dahin: " + str(dahin) + " und wie viele tiles?: " + str(anzahltiles))
        
        if dahin == 40:
            while (gps.getValues()[0] > startvalueX - anzahltiles) and robot.step(timeStep) != -1 and bypass.hole() ==False:  # un keine Bilder gesehen werden. an braucht hier nicht mehr auf walls front ueberprufen, weil man ja vorher mt den Lidar die Entfernung bis zur naechsten wall misst und nur so lange faehrt. 
                if gps.getValues()[1] == startvalueZ:
                    move.drive_forward()
                    map.checkfield(xK, zK)
                    #print("Sie haben Ihr Ziel bald erreicht. Folgen Sie dem Straßenverlauf.")
                elif round(gps.getValues()[1], 3) > round(startvalueZ, 3):
                        move.drive_left()
                        #print("Btte faren Sie left")
                elif round(gps.getValues()[1], 3) < round(startvalueZ, 3):
                        move.drive_right()
                        #print("Bitte fahren Sie right")
        elif dahin == 70:
            while gps.getValues()[0] < startvalueX + anzahltiles and robot.step(timeStep) != -1 and bypass.hole() ==False:
                if gps.getValues()[1] == startvalueZ:
                    map.checkfield(xK, zK)
                    move.drive_forward()
                elif gps.getValues()[1] > startvalueZ:
                        move.drive_right()
                        #print("Zvalue zu groß, wir korrigieren nach right")
                elif gps.getValues()[1] < startvalueZ:
                        move.drive_left()
                        #print("Zvalue zu klein, wir korrigieren nach left")
        elif dahin == 60:
            while gps.getValues()[1] < startvalueZ + anzahltiles and robot.step(timeStep) != -1 and bypass.hole() ==False:    
                if gps.getValues()[0] == startvalueX:
                    map.checkfield(xK, zK)
                    move.drive_forward()
                elif gps.getValues()[0] > startvalueX:
                    move.drive_left()
                    #print("Zvalue zu groß, wir korrigieren nach left")
                elif gps.getValues()[0] < startvalueX:
                    move.drive_right()
                    #print("Zvalue zu klein, wir korrigieren nach right")
        elif dahin == 50:
            while gps.getValues()[1] > startvalueZ - anzahltiles and robot.step(timeStep) != -1 and bypass.hole() ==False:  
                if gps.getValues()[0] == startvalueX:
                    map.checkfield(xK, zK)
                    move.drive_forward()
                    #print("Xvalue passt, fahre vorwaerts")
                elif gps.getValues()[0] > startvalueX:
                        move.drive_right()
                        #print("Zvalue zu groß, wir korrigieren nach left")
                elif gps.getValues()[0] < startvalueX:
                        move.drive_left()
                        #print("Zvalue zu klein, wir korrigieren nach right")   
        if dahin == 40:
            if gps.getValues()[1] == startvalueZ:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (bypass.hole() == False) and (recognize.corner()[2] != 2): 
                    ##print("in der while schleife, wall front: " + str(recognize.corner()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    #print("startvaluez : " + str(startvalueX) + " currentz: " + str(gps.getValues()[1]))
                    map.checkfield(xK, zK)
                    move.drive_forward()
                    #print("Zvalue gerundet passt, fahre vorwaerts")
            elif round(gps.getValues()[1], 3) > round(startvalueZ, 3):
                while gps.getValues()[0] != startvalueX:
                    move.drive_left()
                    #print("Zvalue zu groß, wir korrigieren nach left")
            elif round(gps.getValues()[1], 3) < round(startvalueZ, 3):
                while gps.getValues()[1] != startvalueZ:
                    move.drive_right()
                    #print("Zvalue zu klein, wir korrigieren nach right")
        elif dahin == 70:
            if gps.getValues()[1] == startvalueZ:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (bypass.hole() == False) and (recognize.corner()[2] != 2) and gps.getValues()[1] == startvalueZ: 
                    ##print("in der while schleife, wall front: " + str(recognize.corner()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    #print("startvalueZ : " + str(startvalueZ) + " currentZ: " + str(gps.getValues()[1]))
                    map.checkfield(xK, zK)
                    move.drive_forward()
                    #print("Zvalue passt, fahre vorwaerts")
            elif gps.getValues()[1] > startvalueZ:
                while gps.getValues()[1] != startvalueZ:
                    move.drive_right()
                    #print("Zvalue zu groß, wir korrigieren nach left")
            elif gps.getValues()[1] < startvalueZ:
                while gps.getValues()[1] != startvalueZ:
                    move.drive_left()
                    #print("Zvalue zu klein, wir korrigieren nach right")
        elif dahin ==60:
            if gps.getValues()[0] == startvalueX:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (bypass.hole() == False) and (recognize.corner()[2] != 2) and round(gps.getValues()[0], 3) == round(startvalueX, 3): 
                    ##print("in der while schleife, wall front: " + str(recognize.corner()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    #print("startvalueX : " + str(startvalueZ) + " currentX: " + str(gps.getValues()[1]))
                    map.checkfield(xK, zK)
                    move.drive_forward()
                    #print("Xvalue passt, fahre vorwaerts")
            if gps.getValues()[0] > startvalueX:
                while gps.getValues()[0] != startvalueX:
                    move.drive_left()
                    #print("Zvalue zu groß, wir korrigieren nach left")
            elif gps.getValues()[0] < startvalueX:
                while gps.getValues()[0] != startvalueX:
                    move.drive_right()
                    #print("Zvalue zu klein, wir korrigieren nach right")
        elif dahin == 50:
            if gps.getValues()[0] == startvalueX:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (bypass.hole() == False) and (recognize.corner()[2] != 2) and gps.getValues()[0] == startvalueX: 
                    ##print("in der while schleife, wall front: " + str(recognize.corner()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    #print("startvalueZ : " + str(startvalueZ) + " currentZ: " + str(gps.getValues()[1]))
                    map.checkfield(xK, zK)
                    move.drive_forward()
                    #print("Xvalue passt, fahre vorwaerts")
            elif gps.getValues()[0] > startvalueX:
                while gps.getValues()[1] != startvalueZ:
                    move.drive_right()
                    #print("Zvalue zu groß, wir korrigieren nach left")
            elif gps.getValues()[0] < startvalueX:
                while gps.getValues()[1] != startvalueX:
                    move.drive_left()
                    #print("Zvalue zu klein, wir korrigieren nach right")
    """
'''
    
    def driveToTile(xCoordinate:int, zCoordinate:int):
        startValueX = move.tiles_x_direction()
        startValueZ = move.tiles_z_direction()
        
        differenceX = abs(xCoordinate - startValueX)
        differenceZ = abs(zCoordinate - startValueZ)
            
        # while no wall, obstacle or hole in front:
        #   if xCoordinate > startvalueX:
        #       move.driveToCoordinate_xDirection_right()
        #       
        #   if image on the wall:
        #       start image recognition
        #   


         
        


class bypass: 
    def hole(): 
        image = colorSensor.getImage()
        if (usfront.getValue() > 0.5348 and usfront.getValue() < 0.8)  or recognize.floorloch()==1:
            #print("hole")
            while usfront.getValue() > 0.5315 and robot.step(timeStep) != -1 and recognize.floorloch() != 1:
                    move.drive_forward()
                    #print("hole.delay")
            move.stop()

            if recognize.out_biggest_direction() == 3:
                #print("hole-SACKGASSE: Umdrehen (doppelrechts)")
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
        bypass.hole()
        bypass.halfwall()
        move.wall()
        #print("abfrage abgeschlossen")


class identify: 
    
    def __init__(self):
        pass

    def picture(): 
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
    
    def distance_c(self, img_c): 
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
    
    def distance_l(self, img_l): 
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
    
    def distance_r(self, img_r): 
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
        picture:list = []
        img_l:np.ndarray = np.frombuffer(cam_l.getImage(), np.uint8).reshape((cam_l.getHeight(), cam_l.getWidth(), 4))
        img_c:np.ndarray = np.frombuffer(cam_c.getImage(), np.uint8).reshape((cam_c.getHeight(), cam_c.getWidth(), 4))
        img_r:np.ndarray = np.frombuffer(cam_r.getImage(), np.uint8).reshape((cam_r.getHeight(), cam_r.getWidth(), 4))

        pictureL:list[int] = []
        pictureC:list[int] = []        
        pictureR:list[int] = []

        #print( "left:" + str(recognize.corner()[1]))
        #print("right:" + str(recognize.corner()[0]))
        # zonen.corner kleiner halb Feld (2) oder kleiner ein Feld (1,2)
        if recognize.corner()[2] == 2 :             #usFrontRechts_0.getValue() < 0.2: # or True:
            if debug: #print("Überprüfe Front")
                pass
            pictureR:list[int] == self.checkImg(img_c)
        if recognize.corner()[1] == 2:             #usHalbFrontLinks_6.getValue() < 0.7:
            if debug: #print("Überprüfe left")
                pass
            pictureL:list[int] = self.checkImg(img_l)
        if recognize.corner()[0] == 2 :             #usHalbfrontRechts_1.getValue() < 0.7 and usfrontRechts_0.getValue() < 0.2:
            if debug: #print("Überprüfe right")
                pass
            pictureR:list[int] = self.checkImg(img_r)
        
        walls:list = recognize.corner()  # [right, left, front]
        
        if len(pictureC) > 5 and walls[2] == 2 :       # != 9
            picture = ["c", str(pictureC[0]), str(pictureC[1]), str(pictureC[2]), str(pictureC[3]), str(pictureC[4]), str(pictureC[5])]
        if len(pictureL) > 5 and walls[1] == 2 :
            picture = ["l", str(pictureL[0]), str(pictureL[1]), str(pictureL[2]), str(pictureL[3]), str(pictureL[4]), str(pictureL[5])]
        if len(pictureR) > 5 and walls[0] == 2 :
            picture = ["r", str(pictureR[0]), str(pictureR[1]), str(pictureR[2]), str(pictureR[3]), str(pictureR[4]), str(pictureR[5])]
        
        if len(picture) > 0:
            print("picture on camera " + str(picture[0]) + ": " + str(picture))
            
            self.scanImageOld(picture[0])  # ,picture
            return True
        return ""
    
    def checkImg(self, img:np.ndarray) -> list:
        "@return Liste mit den valueen [x, y, w, h, area, ratio] des gefundenen Zeichens"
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
            #print(len(contours)) #gibt wieder wie oft wir auf ein picture prüfen  
        #if saveImages:
         #   cam_r.saveImage(imagePath + ".png", 100)
          #  cv2.drawContours(or_img, contours, -1, (0, 255, 0), 3)  # Erst einzeichnen und dann als picture speichern (Vergleichsbild zu Image.png)
            #cv2.imwrite(imagePath + "_contours.png", or_img)
            
        for cnt in contours:
            x, y, w, h = cv2.boundingRect(cnt)   # Find width and height of contour
            contArea = cv2.contourArea(cnt)   # Area covered by the shape
            ratio = w / h    # Calculate width to height ratio of contour
            
            # Wenn Kamera auf picture zeigt: contArea > 400 and contArea < 900 and ratio > 0.5 and ratio < 1.5
            #if contArea > 200 and contArea < 900 and ratio > 0.5 and ratio < 1.5 and (x != 0 and y != 0 and x+w != 64 and y+h != 40):
            if ((contArea > 90 and contArea < 900 and ratio > 0.5 and ratio < 1.5) or ( contArea > 35 and ratio > 0.95 and ratio < 1.05)) : #sand (x != 0 and y != 0 and x+w != 64):  # y+h != 40)
                if debug:
                    print("picture x;y: " + str(x) + ";" + str(y) + "  w;h: " + str(w) + ";" + str(h))
                    print("contArea: " + str(contArea))
                    print("w/h ratio: " + str(ratio))
                    pass
                    
                colours:list = self.countColour(o2_img)
                print("colours on carmera: " + str(colours))
                if colours == [0,0,0,0]: return ""
                
                timeNew = com.timeLeft
                return [x, y, w, h, contArea, ratio]
            else:
                if debug:
                    pass
                    print("Nothing")
                    print("picture x;y: " + str(x) + ";" + str(y) + "  w;h: " + str(w) + ";" + str(h))
                    print("contArea: " + str(contArea))
                    print("w/h ratio: " + str(ratio))
                    print("Nothing2")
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
        
        tile_a:(tile | None) = map.getTile(int(move.tiles_x_direction()), int(move.tiles_z_direction()))
        if (tile_a == None): 
            print("coordinate unknown!!!")
        else:
            if tile_a.victims != "":     
                return ""

        #rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image
        if cam_c: #and round(rangeImage[1152] ,3) < 0.5: 
            img_c = self.getImage(cam_c)
            abst = self.distance_c(img_c) 
        if cam_l : #and round(rangeImage[1024] ,3) < 0.5: 
            img_l = self.getImage(cam_l)
            abst = self.distance_l(img_l)
        if cam_r: # and round(rangeImage[1280] ,3) < 0.5:
            img_r = self.getImage(cam_r)
            abst = self.distance_r(img_r)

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
            return ""   # Keine Pixel erkannt. Wahrscheinlich von wall weggedreht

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
            print("not visible ")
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

            # Schwarz und Weiß vergleichen. Vorsicht: Blau/Grau (wall/Himmer) nicht mit zählen

            # Mittleres Drittel in 3 tilee tileen (besser: 3 4x4 Bereiche)

            # H Nur Mitte 
            # S Mitte, Oben und Unten
            # U Nur Unten


            if debug: print (count)
        except:
            return ""

        return "U"
        
    def scanImageOld(self, img_side:str):
        print("picture on page: " + str(img_side))
        move.stop()
        move.delay(30)
        
        if img_side == "c": 
            colours:list = self.countColour(self.getImage(cam_c))
            img_c = self.getImage(cam_c)
            #print("Farben auf Kamera 'C': " + str(colours))
        
            robot.step(timeStep)
            move.delay(1000)
            if(not self.scanSide(img_c, "c")):         # Wenn nicht 1px weiß in der Mitte
                #das move raus und schauen,dass das mithilfe der Lidarvalueen vergleichen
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
                # das move raus und schauen, dass das mithilfe der Lidarvaluee vergleicht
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
                # das move raus und schauen, dass das mithilfe der Lidarvaluee vergleicht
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
        


class tile: 
    x:int = 0
    z:int = 0
    besuche:int = 0
    start:bool = False
    hole = False
    wallRight = False
    wallLeft = False 
    wallFront = False
    wallbehind = False 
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
            #__o:tile = __o
            ##print("Vergleiche: " + str(self.x) + ":" + str(self.y) + " - " + str(__o.x) + ":" + str(__o.y))
            return (self.x, self.z) == (__o.x, __o.z)
        except AttributeError:
            return NotImplemented
    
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
        a:(tile | None) = map.getTile(int(move.tiles_x_direction()), int(move.tiles_z_direction()))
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
        map.translate()
        #if saveMap: map.speichern(map.map)
        self.sendMap(map.map)
        self.mapSend = True
        self.sendEnd()
        robot.step(timeStep)
        pass

class map:
    # Y ist eigentlich Z
    
    tiles: list = []
    startingTile:tile
    map: np.ndarray = []
    biggestX:int
    biggestY:int
    kleinstesX:int
    smallestY:int
    lastX:int         # speichert die Koordinaten vom letzten Feld zwischen
    lastY:int
    
    def __init__(self) -> None:
        self.lastX = move.tiles_x_direction()  
        self.lastY = move.tiles_z_direction()
        self.kleinstesX = move.tiles_x_direction()    
        self.smallestY = move.tiles_z_direction()
        self.biggestX = move.tiles_x_direction()    
        self.biggestY = move.tiles_z_direction()
        self.startingTile = self.newtile(True)
        

    def getTile(self, x:int, y:int) -> (tile | None):
        t = tile(x, y)
        for a in self.tiles:
            if a == t:
                return a
        return None

    def direction(self, x: int, y: int) -> int:
        #print(str(x) + " " + str(y) + " " + str(self.lastX) + " " + str(self.lastY))

        if(y < self.lastY and x == self.lastX):

            #print("wir sind nach oben gefahren")
            return 10
            # das, was der Roboter front sieht, muss nicht verschoben werden

        elif(y > self.lastY and x == self.lastX):

            #print("wir sind nach unten gefahren")
            return -10
            # das, was der Roboter front sieht, muss um zwei nach right oder left verschoben werden
    
        elif(x < self.lastX and y == self.lastY):  
        
           #print("wir sind nach left gefahren")
           return 20
            # das, was der Roboter jetzt front sieht, muss um einen nach left geschoben werden
            
        elif(x > self.lastX and y == self.lastY):

            #print("wir sind nach right gefahren")
            return -20
            # das, was der Roboter front sieht, muss um einen nach right verschoben werden
        return 0
    
    def checkfield(self, x:int, y:int):
        #print("Checking Position: " + str(x) + " - " + str(y))
        # startDrehung = rotationsSensorRight.getValue()
        if(x == self.lastX and y == self.lastY):
            #direction:int = self.direction(move.tiles_ x_direction(),  move.tiles_ z_direction())
            #nav.numberoftiles(1, direction)
            return

        if(tile(x, y) in self.tiles):
            ##print("Schon in der Tiles-Liste")
            return 
        self.newtile(False)

        # Damit auch bei bekannten tilesn die Variablen noch stimmen?
        self.lastX:int = move.tiles_x_direction()  
        self.lastY:int = move.tiles_z_direction()
        
        
        # drehe einmal im Kreis (in der Mitte des Feldes)
    
    def holeadding(self):
        #direction usw. hole ist immer ein Feld vor dem Roboter
        # Vielleicht etwas schwer zu bestimmen
        pass

    def newtile(self, startingTile: bool):   
        #move.drive_forward()
        #if move.delay(500):
        #    return

        #print(str(move.tiles_ x_direction()) + " - " + str(move.tiles_ z_direction()) + " wurde erkannt")
        direction:int = self.direction(move.tiles_x_direction(),  move.tiles_z_direction())
        self.lastX:int = move.tiles_x_direction()    
        self.lastY:int = move.tiles_z_direction()
        tile = tile(self.lastX, self.lastY)
        if tile in self.tiles:  
            #print("In Listes")
            return None
        self.tiles.append(tile)
        #if ((direction == 10 or direction == -10) and self.lastX == nav.beginX) or ((direction == 20 or direction == -20) and self.lastY == nav.beginZ):
         #   nav.numberoftiles(0, direction)
        #else:
         #   nav.numberoftiles(1, direction)

        """
        for i in [-2,-1,0]:   # ,1    # hintere Sensoren ignorieren
            if(zonen.corner()[i+2] == 2):
                #print("direction: " + str(direction) + " value i: " + str(i))
                stelle:int = direction + i #self.moveCalculate(direction, i)
                if (stelle == 8) or (stelle == -11) or (stelle == 21) or (stelle == -20):
                    #print("wall right")
                    tile.wallRight = True
                elif (stelle == 9) or (stelle == -12) or (stelle == 20) or (stelle == -19):
                    #print("wall left")
                    tile.wallLeft = True
                elif (stelle == 10) or (stelle == -9) or (stelle == 18) or (stelle == -21):
                    #print("wall Oben")
                    tile.wallFront = True
                elif (stelle == 11) or (stelle == -10) or (stelle == 19) or (stelle == -22):
                    #print("wall Unten")
                    tile.wallbehind = True
        """            
            # Bilder sind auch directionsabhängig
        """
        if zonen.recognize(r, g,b ) == 1:
            tile.hole = True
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
        if tile.x > self.biggestX:
            self.biggestX = tile.x
        if tile.x < self.smallestX:
            self.smallestX = tile.x
        if tile.z < self.smallestY:
            self.smallestY = tile.z
        if tile.z > self.biggestY:
            self.biggestY = tile.z
        
        """
        for i in range(3):
            move.ninetydegrees_right()
        
        """
        #move.drive_back()
        #move.delay(500)
        #print("Verlasse newtile")
        return tile
        pass 
    

    def moveCalculate(self, direction: int, seite: int) ->int:
        value = direction + seite
        if value == -3:
            return 1
        if value == 2:
            return -2
        if value == -4:
            return 0
        return value

    def pointinArraycalculate(self, cord:int, kleinste:int)->int:
        return ((cord- kleinste)*4) 

    #def speichern(self, map:np.ndarray):
     #   np.savetxt(imagePath + "map.txt", map, fmt="%s") # sep=";")

    def translate(self):
        move.stop()
        robot.step(timeStep)
        #self.map:list = []    

        arrayX:int = self.pointinArraycalculate(self.biggestX +1, self.smallestX) +1
        arrayY:int = self.pointinArraycalculate(self.biggestY +1, self.smallestY) +1
        self.map:np.ndarray = np.zeros((arrayY,arrayX), int)     # Besser so?
        #print("X: " + str(arrayX) + " - Y: " + str(arrayY))
        #for i in range(self.pointinArraycalculate(self.biggestX +1, self.smallestX) -1):
        #    y:list = []
        #    for j in range(self.pointinArraycalculate(self.biggestY +1, self.smallestY) -1):
        #        y.append(0)
        #    self.map.append(y)
        

        # Stört bei Tests erst
        #for i in range(len(self.map)):  #Vorher außen 1 schreiben. Wenn Fehlerhaft wird es wahrscheinlich überschrieben
        #    i -= 1
        #    self.map[i][0] = 1
        #    self.map[i][len(self.map)-1]


        #print(self.map[0][0])

        t:tile
        for t in self.tiles:
            xPosition = self.pointinArraycalculate((t.x), self.smallestX)
            yPosition = self.pointinArraycalculate((t.y), self.smallestY) 
            ##print(str(t.x) + ":" + str(t.y) + " - " + str(xPosition) + ":" + str(yPosition))
            #robot.step(timeStep)
            if t.start:
                self.map[yPosition + 1][xPosition + 1] = 5
                self.map[yPosition + 1][xPosition + 2] = 0
                self.map[yPosition + 1][xPosition + 3] = 5
                self.map[yPosition + 2][xPosition + 1] = 0
                self.map[yPosition + 2][xPosition + 2] = 0
                self.map[yPosition + 2][xPosition + 3] = 0
                self.map[yPosition + 3][xPosition + 1] = 5
                self.map[yPosition + 3][xPosition + 2] = 0
                self.map[yPosition + 3][xPosition + 3] = 5
            if t.wallFront or t.wallLeft:
                self.map[yPosition][xPosition] = 1
                if t.wallLeft:
                    self.map[yPosition + 1] [xPosition] = 1
                    self.map[yPosition + 2] [xPosition] = 1
                    self.map[yPosition + 3] [xPosition] = 1
                if t.wallFront:
                    self.map[yPosition] [xPosition + 1] = 1
                    self.map[yPosition] [xPosition + 2] = 1
                    self.map[yPosition] [xPosition + 3] = 1
            if t.wallRight or t.wallbehind:
                self.map[yPosition + 4][xPosition + 4] = 1
                if t.wallbehind:
                        self.map[yPosition + 4][xPosition + 1] = 1
                        self.map[yPosition + 4][xPosition + 2] = 1
                        self.map[yPosition + 4][xPosition + 3] = 1
                if t.wallRight:
                        self.map[yPosition + 1][xPosition + 4] = 1
                        self.map[yPosition + 2][xPosition + 4] = 1
                        self.map[yPosition + 3][xPosition + 4] = 1                       
            if t.hole:
                self.map[yPosition + 1][xPosition + 1] = 2
                self.map[yPosition + 1][xPosition + 2] = 0
                self.map[yPosition + 1][xPosition + 3] = 2
                self.map[yPosition + 2][xPosition + 1] = 0
                self.map[yPosition + 2][xPosition + 2] = 0
                self.map[yPosition + 2][xPosition + 3] = 0
                self.map[yPosition + 3][xPosition + 1] = 2
                self.map[yPosition + 3][xPosition + 2] = 0
                self.map[yPosition + 3][xPosition + 3] = 2
            if t.swamp:
                self.map[yPosition + 1][xPosition + 1] = 3
                self.map[yPosition + 1][xPosition + 2] = 0
                self.map[yPosition + 1][xPosition + 3] = 3
                self.map[yPosition + 2][xPosition + 1] = 0
                self.map[yPosition + 2][xPosition + 2] = 0
                self.map[yPosition + 2][xPosition + 3] = 0
                self.map[yPosition + 3][xPosition + 1] = 3
                self.map[yPosition + 3][xPosition + 2] = 0
                self.map[yPosition + 3][xPosition + 3] = 3
            if t.connectionTile == 7:
                self.map[yPosition + 1][xPosition + 1] = 6
                self.map[yPosition + 1][xPosition + 2] = 0
                self.map[yPosition + 1][xPosition + 3] = 6
                self.map[yPosition + 2][xPosition + 1] = 0
                self.map[yPosition + 2][xPosition + 2] = 0
                self.map[yPosition + 2][xPosition + 3] = 0
                self.map[yPosition + 3][xPosition + 1] = 6
                self.map[yPosition + 3][xPosition + 2] = 0
                self.map[yPosition + 3][xPosition + 3] = 6
            if t.connectionTile == 8:
                self.map[yPosition + 1][xPosition + 1] = 7
                self.map[yPosition + 1][xPosition + 2] = 0
                self.map[yPosition + 1][xPosition + 3] = 7
                self.map[yPosition + 2][xPosition + 1] = 0
                self.map[yPosition + 2][xPosition + 2] = 0
                self.map[yPosition + 2][xPosition + 3] = 0
                self.map[yPosition + 3][xPosition + 1] = 7
                self.map[yPosition + 3][xPosition + 2] = 0
                self.map[yPosition + 3][xPosition + 3] = 7
            if t.connectionTile == 9:
                self.map[yPosition + 1][xPosition + 1] = 8
                self.map[yPosition + 1][xPosition + 2] = 0
                self.map[yPosition + 1][xPosition + 3] = 8
                self.map[yPosition + 2][xPosition + 1] = 0
                self.map[yPosition + 2][xPosition + 2] = 0
                self.map[yPosition + 2][xPosition + 3] = 0
                self.map[yPosition + 3][xPosition + 1] = 8
                self.map[yPosition + 3][xPosition + 2] = 0
                self.map[yPosition + 3][xPosition + 3] = 8
            
            if t.connectionTile == 10:
                self.map[yPosition + 1][xPosition + 1] = 9
                self.map[yPosition + 1][xPosition + 2] = 0
                self.map[yPosition + 1][xPosition + 3] = 9
                self.map[yPosition + 2][xPosition + 1] = 0
                self.map[yPosition + 2][xPosition + 2] = 0
                self.map[yPosition + 2][xPosition + 3] = 0
                self.map[yPosition + 3][xPosition + 1] = 9
                self.map[yPosition + 3][xPosition + 2] = 0
                self.map[yPosition + 3][xPosition + 3] = 9
                

        #print(self.map)
        #com.sendMap(self.map)
        #for x in self.map:
        #    #print(str(self.map[x]))
    '''
    
class navigation:
    tileX = 0
    tileZ = 0
    sizeroomcurrent = 1
    antileGesehen = 0
    seetiles:list = []
    visitTiles:list = []
    unknownTiles:list = []
    tilesRaum1: list = []
    tilesRaum2: list = []
    tilesRaum3: list = []
    letzterRaum = 0
    beginX = 0
    beginZ = 0

    def __init__(self, x:int, z:int) -> None:
        #self.tileX = 0
        #self.tileZ = 0
        self.beginX = x
        self.beginZ = z
        
        #print("beginX: " + str(self.anfangsX) + " beginZ: " + str(self.beginZ))
        # self.sizeroomcurrent = [self.tileX,self.tileZ]
        # self.sizeroomcurrent = self.sizeroomcurrent[0] * self.sizeroomcurrent[1]
    
    def numberoftiles(self, case:int, direction:int):   
        nowX = move.tiles_ x_direction()
        nowZ = move.tiles_ z_direction()
        #print("case: " + str(case) + " direction: " + str(direction))
        if case == 0:
            if recognize.corner()[0] != 9 and recognize.corner()[1] == 9:
                #print("right wall, left nicht")
                if rangeImage[1024] != float('inf'):
                    self.sizeroomcurrent = self.sizeroomcurrent + int((round(rangeImage[1024], 3) / lidartilelength))
                else: 
                    #print("Unendlich viel Abstand zur naechsten wall")
                    #self.sizeroomcurrent = self.sizeroomcurrent + int(round(maxdistanceLidar), 3 / lidartilelength)
                    self.sizeroomcurrent = self.sizeroomcurrent + 7
                #print("neu dazu gekommene tiles: " + str(int((round(rangeImage[1024], 3) / lidartilelength))))
                if direction == 10 or direction == -10: 
                    if rangeImage[1024] != float('inf'):
                        c = int((round(rangeImage[1024], 3) / lidartilelength))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = tile((nowX - i), nowZ)
                            self.seetiles.append(t)
                    #print("Moving onn")
                
                elif direction == 20 or direction == -20:
                    if rangeImage[1024] != float('inf'):
                        c = int((round(rangeImage[1024], 3) / lidartilelength))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = tile(nowX, nowZ + i)
                            self.seetiles.append(t)
            
            elif recognize.corner()[1] != 9 and recognize.corner()[0] == 9:
                self.sizeroomcurrent = self.sizeroomcurrent + int((round(rangeImage[1280], 3) / lidartilelength))
                #print("neu dazu gekommene tiles: " + str(int((round(rangeImage[1280], 3) / lidartilelength))))
                if direction == 10 or direction == -10: 
                    if rangeImage[1280] != float ('inf'):
                        c = int((round(rangeImage[1280], 3) / lidartilelength))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = tile(nowX + i, nowZ)
                            self.seetiles.append(t)
                
                elif direction == 20 or direction == -20:
                    if rangeImage[1280] !=  float('inf'):
                        c = int((round(rangeImage[1280], 3) / lidartilelength))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = tile(nowX, nowZ + i)
                            self.seetiles.append(t)
            
            elif recognize.corner()[0] == 9 and recognize.corner()[1] == 9:
                self.sizeroomcurrent = self.sizeroomcurrent + int(((round(rangeImage[1024], 3) / lidartilelength)) + int((round(rangeImage[1280], 3) / lidartilelength)))
                #print("neu dazu gekommene tiles: " + str(int((round(rangeImage[1024], 3) / lidartilelength))))
                if direction == 10 or direction == -10:
                    if rangeImage[1024] != float('inf'):
                        c = int((round(rangeImage[1024], 3) / lidartilelength))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = tile(nowX - i, nowZ)
                            self.seetiles.append(t)
                    if rangeImage[1280] != float ('inf'):
                        d = int((round(rangeImage[1280], 3) / lidartilelength))
                    else:
                        d = 7
                    for i in range(d):
                        if i != 0:
                            t = tile(nowX + i, nowZ)
                            self.seetiles.append(t)
        
        elif case == 1:
            
            t = tile(nowX, nowZ)
            if t not in self.seetiles:
                self.sizeroomcurrent  += 1
                #print("Wir haben dieses Feld noch nicht gesehen")
            if recognize.corner()[0] != 9 and recognize.corner()[1] == 9:
                if direction == 10:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    for i in range(d):
                        hilfstile = tile((nowX - i + 1), nowZ)
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
                if direction == - 10:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    for i in range(d):
                        hilfstile = tile((nowX + i + 1), nowZ)
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
               
                if direction == 20:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    for i in range(d):
                        hilfstile = tile(nowX, nowZ - (i + 1))
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
                if direction == - 20:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    for i in range(d):
                        hilfstile = tile(nowX, nowZ + (i + 1))
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
           
            if recognize.corner()[1] != 9 and recognize.corner()[0] == 9:
                if direction == 10:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    for i in range(d):
                        hilfstile = tile((nowX + i + 1), nowZ)
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
    
                if direction == - 10:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    for i in range(d):
                        hilfstile = tile((nowX - i + 1), nowZ)
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
               
                if direction == 20:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    for i in range(d):
                        hilfstile = tile(nowX, nowZ + (i + 1))
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
                if direction == - 20:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    for i in range(d):
                        hilfstile = tile(nowX, nowZ - (i + 1))
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
            
            if recognize.corner()[1] == 9 and recognize.corner()[0] == 9:
                if direction == 10:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    if rangeImage[1280] != float('inf'):
                        e = int(round(rangeImage[1280], 3) / lidartilelength)
                    else:
                        e = 7
                    for i in range(d):
                        hilfstile = tile((nowX - (i + 1)), nowZ)
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
                    for i in range(e):
                        hilfstile = tile((nowX + (i + 1)), nowZ)
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
    
                if direction == - 10:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    if rangeImage[1280] != float('inf'):
                        e = int(round(rangeImage[1280], 3) / lidartilelength)
                    else:
                        e = 7
                    d = int(round(rangeImage[1024], 3) / lidartilelength)
                    e = int(round(rangeImage[1280], 3) / lidartilelength)
                    for i in range(d):
                        hilfstile = tile((nowX + (i + 1)), nowZ)
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
                    for i in range(e):
                        hilfstile = tile((nowX - (i + 1)), nowZ)
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
               
                if direction == 20:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    if rangeImage[1280] != float('inf'):
                        e = int(round(rangeImage[1280], 3) / lidartilelength)
                    else:
                        e = 7
                    for i in range(d):
                        hilfstile = tile(nowX, nowZ - (i + 1))
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
                    for i in range(e):
                        hilfstile = tile((nowX + (i + 1)), nowZ)
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
                if direction == - 20:
                    c = length_hint(self.seetiles)
                    if rangeImage[1024] != float('inf'):
                        d = int(round(rangeImage[1024], 3) / lidartilelength)
                    else:
                        d = 7
                    if rangeImage[1280] != float('inf'):
                        e = int(round(rangeImage[1280], 3) / lidartilelength)
                    else:
                        e = 7
                    for i in range(d):
                        hilfstile = tile(nowX, nowZ + (i + 1))
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
                    for i in range(e):
                        hilfstile = tile(nowX, nowZ - (i + 1))
                        if hilfstile not in self.seetiles:
                            self.sizeroomcurrent += 1
                            self.seetiles.append(hilfstile)
                            #print("Dieses Feld wurde zu gesehen tiles hinzugefuegt: " + str(hilfstile.x) + " " + str(hilfstile.z))
    
            
            #print("sizeroomcurrent: " + str(self.sizeroomcurrent))
           

    
    def currenttileintheroom(self, tilesInMap:list):
        # hier soll die tiles Liste der Map in die Liste der besuchtenTiles reinkommen, die der Methode gesehenAntileRaum uebergeben werden soll
        c = length_hint(tilesInMap)
        for i in range(c):
            self.visitTiles.append(tilesInMap[i])
            #print("Besuchtes Feld: x: " + str(self.visitTiles[i].x) + " z: " + str(self.visitTiles[i].z) )
        #if self.letzterRaum == 3:
        #    d = length_hint(self.visitTiles)
            #for i in range(d):
               # if self.visitTiles[i] == :
                     # Stellen aendern sch ja, also beim ersten Raum nicht, aber nach dem zweiten Raum sind ja die tiles in der besuchtenTiles Liste verrutscht? Auf jeden Fall die gleichen tiles aus der besuchtenTiles lIste
    def currentportionroom(self, x:int, z:int, listetiles:list) -> float:
        self.sizeroomcurrent += numberofstartingtile
        #print("number tiles im Raum: " + str(self.sizeroomcurrent))
        self.currenttileintheroom(listetiles)
        c = length_hint(self.visitTiles)
        self.antileGesehen = c / self.sizeroomcurrent
        return round(self.antileGesehen, 2)
       
    def unknowntilesinroomvisit(self, tilesInMaps:list):
        
        c = length_hint(self.seetiles)
        for i in range(c):
            if self.seetiles[i] not in self.visitTiles:
                self.unknownTiles.append(self.seetiles[i])
        
        d = length_hint(self.unknownTiles)
        for i in range(d):
            #print("Fahre zu unbekanntem Feld Nr. " + str(i))
            move.fahreZuFeld(self.unknownTiles[i].x, self.unknownTiles[i].z)
        """
        xAnzahl = self.sizeroomcurrent[0] + 1
        zAnzahl = self.sizeroomcurrent[1] + 1
        #print("xAnzahl: " + str(xAnzahl) + " zAnzahl: " + str(zAnzahl))
        d = length_hint(tilesInMaps)
        #print("Besuchte tiles:")
        for i in range(d):
            #print(str(tilesInMaps[i].x) + " " + str(tilesInMaps[i].z))
        for i in range(xAnzahl):
            for g in range(zAnzahl):
                if tile(i, g) not in tilesInMaps:
                    if (i==0 and g ==0) or (i == self.beginX and i == self.beginZ):
                        pass
                    else:
                        #print("wir kennen das Feld mit x " + str(i) + " und z " + str(g) + " nicht")
                        self.unknownTiles.append(tile(i, g))
        c = length_hint(self.unknownTiles)
        for i in range(c):
            #print("Auf zu neuen Ufern!")
            move.fahreZuFeld(self.unknownTiles[i].x, self.unknownTiles[i].z)
        """
        

    def visitofnewroom(self, connectiontile: int):
        c = length_hint(nav.visitTiles)
        if connectiontile == 3:
            for i in range(c):
                self.tilesRaum1.append(self.visitTiles[i])
        elif connectiontile == 4:
            for i in range(c):
                self.tilesRaum2.append(self.visitTiles[i])
        elif connectiontile == 6:
            for i in range(c):
                self.tilesRaum3.append(self.visitTiles[i])
        self.tileX = 0
        self.tileZ = 0
        self.visitTiles = []
        self.sizeroomcurrent = 0
        self.groeßeRaumAktuell = []
        letzterRaum = connectiontile


    def driveofdirection(direction:int, wohin:int) -> list:

        # 40: wir muessen nach left fahren
        # 50: wir muesse nach unten fahren
        # 60: wir muessen nach oben fahren 
        # 70: wir muesssen nach right fahren

        #print("Roboter ist nach " + str(direction) + "gefahren. Er soll nach: " + str(wohin))
        if direction == 10 and wohin == 1:
            return 40   
        elif direction == 20 and wohin == 1:
            return 50
        elif direction == -20 and wohin == 1:
            return 60
        elif direction == - 10 and wohin == 1:
            return 70   
        if direction == 10 and wohin == 2:
            return 70
        elif direction == -10 and wohin == 2:
            return 40
        elif direction == 20 and wohin == 2:
            return 60
        elif direction == -20 and wohin == 2:
            return 50
        if direction == 10 and wohin == 0:
            return 60
        elif direction == -10 and wohin == 0:
            return 50  
        elif direction == 20 and wohin == 0:
            return 40    
        if direction == -20 and wohin == 0:
            return 70      
        else:
            return 0      

    def directionmostunknowntiles(self, xj:int, zj:int)    -> list:
        
        # c = length_hint(tilesMap)
        ungesehenetileeRechts = 0
        ungesehenetileeLinks = 0
        ungesehenetileefront = 0

        direction = map.direction(map, xj, zj)

        if rangeImage[1280] == float('inf'):
            #d = int(round(lidar.getMaxRange(), 3) / lidartilelength)
            d = 7
        else:
            d = int(round(rangeImage[1280], 3) / lidartilelength)

        if rangeImage[1024] == float('inf'):
            #e = int(round(lidar.getMaxRange(), 3) / lidartilelength)
            e = 7
        else:
            e = int(round(rangeImage[1024], 3) / lidartilelength)
        #print(str(float(rangeImage[1152])))
        if str(float(rangeImage[1152])) == str(float('inf')) and str(float(rangeImage[1153] ))== str(float('inf')):
            #f = int(round(lidar.getMaxRange(), 3) / lidartilelength)
            f = 7
        else:
            f = int(round(rangeImage[1152], 3) / lidartilelength)

        
        
        
        if direction == 10:  # nach oben gefahren
            for i in range(d):
                hilfstile = tile((xj+ i + 1), zj)
                if hilfstile not in self.seetiles:
                    ungesehenetileeRechts += 1
        
            for i in range(e):
                    hilfstile = tile(((xj - (i + 1))), zj)
                    if hilfstile not in self.seetiles:
                        ungesehenetileeLinks += 1
                        
            for i in range(f):
                    hilfstile = tile(xj, (zj + (i + 1)))
                    if hilfstile not in self.seetiles:
                        ungesehenetileefront += 1
            #print("nach oben, ungesehenetilee right: " + str(ungesehenetileeRechts) + " left: " + str(ungesehenetileeLinks) + " front: " + str(ungesehenetileefront))
                        
            
        elif direction == -10:    # nach unten gefahren
            for i in range(d):
                hilfstile = tile((xj-( i + 1)), zj)
                if hilfstile not in self.seetiles:
                    ungesehenetileeRechts += 1
                    
            for i in range(e):
                hilfstile = tile((xj + ( i + 1)), zj)
                if hilfstile not in self.seetiles:
                    ungesehenetileeLinks += 1
            for i in range(f):
                hilfstile = tile(xj, (zj - (i + 1)))
                if hilfstile not in self.seetiles:
                    ungesehenetileefront += 1
            #print("nach unten, ungesehenetilee right: " + str(ungesehenetileeRechts) + " left: " + str(ungesehenetileeLinks) + " front: " + str(ungesehenetileefront))
            
        elif direction == 20:    # nach left gefahren, also right ist oben aus map
            for i in range(d):
                hilfstile = tile(xj, (zj + (i + 1)))
                if hilfstile not in self.seetiles:
                    ungesehenetileeRechts += 1
                        
            for i in range(e):
                hilfstile = tile(xj, (zj - (i + 1)))
                if hilfstile not in self.seetiles:
                    ungesehenetileeLinks += 1
                        
            for i in range(f):
                hilfstile = tile((xj - (i + 1)), zj)
                if hilfstile not in self.seetiles:
                    ungesehenetileefront += 1
            #print("nach left, ungesehenetilee right: " + str(ungesehenetileeRechts) + " left: " + str(ungesehenetileeLinks) + " front: " + str(ungesehenetileefront))
            
        elif direction == -20:    # nach right gefahren, also right ist unten aus map
            for i in range(d):
                hilfstile = tile(xj, (zj - (i + 1)))
                if hilfstile not in self.seetiles:
                    ungesehenetileeRechts += 1
                        
            for i in range(e):
                hilfstile = tile(xj, (zj + (i + 1)))
                if hilfstile not in self.seetiles:
                    ungesehenetileeLinks += 1
            for i in range(f):
                hilfstile = tile((xj + (i +1)), zj)
                if hilfstile not in self.seetiles:
                    ungesehenetileefront += 1
            #print("nach right, ungesehenetilee right: " + str(ungesehenetileeRechts) + " left: " + str(ungesehenetileeLinks) + " front: " + str(ungesehenetileefront))
            
    
        if ungesehenetileeLinks > ungesehenetileeRechts and ungesehenetileeLinks > ungesehenetileefront:
            #print("groeßte direction left")
            return [2, ungesehenetileeLinks]
        elif ungesehenetileeRechts > ungesehenetileeLinks and ungesehenetileeRechts > ungesehenetileefront:
            #print("groeßte direction right")
            return [1, ungesehenetileeRechts]
        else:
            #print("groeßte direction front")
            return [3, ungesehenetileefront]
'''
        

       



counter:int = 0
map:map = map()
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
#print("jetzt werden die starttiles gemessen: ")
if recognize.corner()[0] != 9 and recognize.corner()[1] == 9:
    if rangeImage[1024] != float('inf') and rangeImage[1025] != float('inf'):
        numberofstartingtile = int(round(rangeImage[1024], 3) / lidartilelength)
    else:
        numberofstartingtile = 7
elif recognize.corner()[1] != 9 and recognize.corner()[0] == 9:
    if rangeImage[1280] != float('inf') and rangeImage[1281] != float('inf'):
        numberofstartingtile = int(round(rangeImage[1280], 3) / lidartilelength)
    else:
        numberofstartingtile = 7
elif recognize.corner()[0] == 9 and recognize.corner()[1] == 9:
    if rangeImage[1024] != float('inf') and rangeImage[1025] != float('inf') and rangeImage[1280] != float('inf') and rangeImage[1281] != float('inf'):
        numberofstartingtile = int((round(rangeImage[1024], 3) / lidartilelength)) + int((round(rangeImage[1280], 3) / lidartilelength))
#print("numberofstartingtile: " + str(numberofstartingtile))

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
    #currentX = move.tiles_ x_direction()
    #currentZ = move.tiles_ z_direction()
    tile_a:(tile | None) = map.getTile(int(move.tiles_x_direction()), int(move.tiles_z_direction()))
    timeLeft = com.timeLeft
    #map:map = map()
    #print( "left:" + str(recognize.corner()[1]))
    #print("right:" + str(recognize.corner()[0]))
    #print("corner front: " + str(recognize.corner()[2]))
    # #print("int inf: " + int(rangeImage[1152]))
    #print("float inf: "+ str(float(rangeImage[1152])))

    ##print("direction gefahren: " + str(map.direction(currentX, currentZ)))
    ##print(" jetzt nach neuer Funktion fahren")
    #print("der Spaß beginnt")
    
    #map.checkfield(currentX, currentX)

    #move.fahr_max(currentX, currentZ, map.direction(currentX, currentZ), nav.directionmostunknowntiles(currentX, currentZ))    # in fahr max soll die direction der meisten unbekannten tilesn und die direction, in die wir gefahren sind, verwendet erden. Dazu werden diese beiden Funktionen als Parameter uebergeben. 

    ##print("fertisch")
    

    """

    #print(recognize.floor(r, g, b))
    #if zonen.lochVorUns:
    #    nav.lochUmfahren()
    #    #print("Hier koennte Ihre Werbung stehen")
    if recognize.floor(r, g, b ) != 0 and recognize.floor(r,g, b) != 1 and recognize.floor (r, g, b) != 2:
        if round(nav.currentportionroom(currentX, currentZ, map.tiles), 2) < 0.8:
            allowEnter = False
            move.stop()
            #print("Stoppppppp")
            nav.unknowntilesinroomvisit(map.tiles)
            # mit der Map arbeiten und zu ungesehenen tilesn fahren
        else:
            allowEnter = True
            raum = recognize.floor(r, g, b)
            nav.visitofnewroom(raum)
    """

    
    if (timeNew - timeLeft >= 10) and robot.step(timeStep) != 1 and ((tile_a != None and tile_a.number < 3) or tile_a == None):
        if tile_a != None:
            tile_a.number += 1
            #print("number exceeded")
    
    if recognize.floor(r, g, b) == 3 or recognize.floor(r,g, b) == 4:
        move.stop()
        rangeImage = lidar.getRangeImage(); 
        while robot.step(timeStep) != -1 and recognize.corner()[2] != 9:
            move.turn_left()
            rangeImage = lidar.getRangeImage(); 
        move.drive_forward()
        move.delay(50)
        ht = tile(move.tiles_x_direction(), move.tiles_z_direction())
        if ht in map.tiles:
            move.stop()
            move.ninetydegrees_right()
            move.ninetydegrees_right()
            move.drive_forward()
            move.delay(60)

    
    
    '''
    #com.receive()
    #com.sendGameInfo()

    lastX = move.tiles_ x_direction()
    lastY = move.tiles_ z_direction()
   # recognize.printUmgebung(recognize.corner())
    map.checkfield(lastX, lastY)   # Weder runden noch verschieben an dieser Stelle
    
    com.receive()
    com.sendGameInfo()
    #if debug:
     #   if recognize.floor(r,g,b) == None:   
      #      #print(str(r) + str(g) + str(b))
        ##print("Position X: " + str(int(move.tiles_ x_direction())) + "; Position Z: " + str(int(move.tiles_ z_direction())))
        ##print("Umgebung: " + str(zonen.corner()))
        ##print("lastY: " + str(lastY) + "lastX: " + str(lastX) + str(gpsX) + str(gpsY))
        ##print(round(usfrontRechts_0.getValue(), 2),round(usHalbfrontRechts_1.getValue(), 2),round(usRechts_2.getValue(), 2),round(usHintenRechts_3.getValue(), 2), round(usHintenLinks_4.getValue(), 2),  round(usLinks_5.getValue(), 2),round(usHalbfrontLinks_6.getValue(), 2),round(usfrontLinks_7.getValue(), 2))
    '''
    if collectImages:   
        if (tile_a == None): # or tile_b == None):
            pass
            print("coordinate unknown!!!")
        else:
            if tile_a.victims == "" and tile_a.besuche <= 3: # and tile_b.victims == "":    
                img_side = cam.check()
                if img_side != "":  # and debug:
                    tile_a.besuche += 1
                    print("picture on site: " +str(img_side))
                    timeNew = com.timeLeft
            elif debug: 
                print("Already found a picture on the site: " + str(tile_a.victims) + ":" + str(tile_a.besuche)) 

    
    com.receive()
    com.sendGameInfo
    identify.picture()
    move.fahr_max()

