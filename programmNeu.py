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

# Var:
timeStep:int = 32       # Zeit für einen Simulationsschritt 
max_velocity:float = 3  #6.27 # Maximale Geschwindigkeit des Roboters. s.Dokumentation (eig. 6,28...) 
image, r, g, b, gpsX, gpsY, gpsZ, img_l, img_c, img_r, cam_img_l, cam_img_c, cam_img_r = (None,)*13
imagePath:str = "/home/webots/Image"

allowEnter = False
lidarFeldlaenge = 0.12
anzahlStartFelder = 1   # weil das Startfeld ja auch ein Feld ist un der Raum nie nll sein kann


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

maxAbstandLidar = lidar.getMaxRange()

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
    # rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image

    # print(str(len(rangeImage)) + " ", end='')
    
    def groeßte_richtung() -> int: 
        rangeImage = lidar.getRangeImage();
        print("LIDAR: links:" + str(round(rangeImage[1024],3)) + " vornelinks:" + str(round(rangeImage[1088] , 3)) + " vorne:" + str(round(rangeImage[1152],3)) + " vornerechts:" + str(round(rangeImage[1216] ,3)) + " rechts:" + str(round(rangeImage[1280],3)) + "hintenrechts:" + str(round(rangeImage[1344],3)) + " hinten: " + str(round(rangeImage[1408],3)) + "hintenlinks" + str(round(rangeImage[1472],3)))
        print("Lidar: lv" + str(round(rangeImage[1184] ,3)) + " rv " + str(round(rangeImage[1120] ,3)))
        groeßterabstand = 0
        if (round(rangeImage[1152], 3)) > 0.065 : # Wert vorher: 0.06 für vorne 
            print("vorne groeßte Richtung, if")
            groeßterabstand = 1
        elif  (round(rangeImage[1024],3) > round(rangeImage[1280],3) and round(rangeImage[1024],3) > round(rangeImage[1152],3)):
            print("links groeßte Richtung")
            groeßterabstand =  4
        elif(round(rangeImage[1280],3) > round(rangeImage[1152],3)):
            print("Rechts groeßte Richtung")
            groeßterabstand = 2
        else:
            print("vorne groeßte Richtung")
            groeßterabstand = 1 
        # nav.richtungMeisteUnbekannteFelder(xjetzt, zjetzt, felder, groeßterabstand)
        return groeßterabstand
        # mithilfe des Lidars am Hindernis  / Halbwand vorbei fahren und Kurs halten, Nutzung von vorne lidar Werten (d.h.: zusätzliche werte für lidar)
    
    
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
    
    # 9: Abstand mindestens eine Feldlaenge
    # 1: Abstand zwischen einm halben Feld und einem Feld
    # 2: Abstand unter einem halben Feld
    
    # return: rechts, links, vorne, 
    def ecke() -> 'list[int]':
        vorne, hinten, rechts, links = (0,) *4
        rangeImage = lidar.getRangeImage(); 
        #Ausgabe von Werten rechts
        if ((round(rangeImage[1280] ,3)) <= 0.098):
            rechts = 2
        elif ((round(rangeImage[1280] ,3)) >= 0.0981  and  (round(rangeImage[1280] ,3)) <= 0.153):
            rechts = 1 
        elif ((round(rangeImage[1280] ,3)) >= 0.154):
            rechts = 9 
        else: 
            rechts = 5 
        
        #Ausgabe von Werten links
        if ((round(rangeImage[1024] ,3)) <= 0.098):
            links = 2
        elif ((round(rangeImage[1024] ,3)) >= 0.0981 and  (round(rangeImage[1024] ,3)) <= 0.153):
            links = 1 
        elif ((round(rangeImage[1024] ,3)) >=  0.154):
            links = 9 
        else: 
            links = 5 
        
        #Ausgabe von Werten vorne 
        if ((round(rangeImage[1152] ,3)) <= 0.098):
            vorne = 2
        elif ((round(rangeImage[1152] ,3)) >= 0.0981 and  (round(rangeImage[1152] ,3)) <= 0.153):
            vorne = 1 
        elif ((round(rangeImage[1152] ,3)) >= 0.154):
            vorne = 9 
        else: 
            vorne = 5 
        
        #Ausgabe von Werten hinten
        if ((round(rangeImage[1408] ,3)) <= 0.098):
            hinten = 2
        elif ((round(rangeImage[1408] ,3)) >= 0.0981 and  (round(rangeImage[1408] ,3)) <= 0.153):
            hinten = 1 
        elif ((round(rangeImage[1408] ,3)) >=  0.154):
            hinten = 9 
        else: 
            hinten = 5 
        return [rechts, links, vorne, hinten] 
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
    anzahl = 0  # Anzahl an befreien auf diesem Feld

    def __init__(self, x:int, z:int) -> None:
        self.x = x
        self.z = z

    def __eq__(self, __o: object) -> bool:
        try:
            #__o:teil = __o
            #print("Vergleiche: " + str(self.x) + ":" + str(self.y) + " - " + str(__o.x) + ":" + str(__o.y))
            return (self.x, self.z) == (__o.x, __o.z)
        except AttributeError:
            return NotImplemented

class bewegen(): 

    anzahlDrehungRechts = 0  

    def drehe_rechts():
        print("RECHTS")
        wheel2.setVelocity(6.0)
        wheel1.setVelocity(-6.0)
        print("angepasst")
    def drehe_links():
        print("LINKS")
        wheel2.setVelocity(-6.0)
        wheel1.setVelocity(6.0)
        print("angepasst")
    def fahre_vorwaerts():
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(6.0)
    def fahre_zurueck():
        wheel1.setVelocity(-6.0)
        wheel2.setVelocity(-6.0)
    def stoppen():
        wheel1.setVelocity(0.0)
        wheel2.setVelocity(0.0)
    def fahre_rechts():
        wheel1.setVelocity(3.0)
        wheel2.setVelocity(6.0)
    def fahre_links():
        wheel1.setVelocity(6.0)    
        wheel2.setVelocity(3.0)
    def klein_rechts():
        wheel1.setVelocity(5.5)
        wheel2.setVelocity(6.0)
    def klein_links():
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(5.5)
    
    def neunzigGradDrehung_rechts(): 
        startwert = rotationsSensorRechts.getValue() 
        bewegen.drehe_rechts()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorRechts.getValue() < (startwert + math.pi/2 + math.pi/6):
            bewegen.drehe_rechts()
            print("Drehe rechts")
            bewegen.delay(20)
            i+= 1
            pass
        robot.step(timeStep)
        bewegen.stoppen()
    
    def neunzigGradDrehung_links():
        startwert = rotationsSensorLinks.getValue() 
        bewegen.drehe_links()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorLinks.getValue() < (startwert + math.pi/2 + math.pi/6):
            bewegen.drehe_links()
            print("Drehe links")
            bewegen.delay(20)
            i+= 1
            pass
        robot.step(timeStep)
        bewegen.stoppen()
    def delay(time:int):
        initTime = robot.getTime()
        while robot.step(timeStep) != -1:
            image = colorSensor.getImage()            
            r = colorSensor.imageGetRed(image, 1, 0, 0)
            g = colorSensor.imageGetGreen(image, 1, 0, 0)
            b = colorSensor.imageGetBlue(image, 1, 0, 0)  
            #if zonen.erkennen(r,g,b) == 1:
            #    print("Loch während der Fahrt gefunden!")
            #     zonen.lochUmfahren()
            #    return True # Wenn Loch dann True, sonst None (False kann noch für andere Situation benutzt werden)
            if (robot.getTime() - initTime) * 1000.0 > time:
                return None
        
    def kästchen_x_Richtung() -> int:
        kästchen = 0.11
        robot.step(timeStep)
        hilf = (gps.getValues()[0]) / (kästchen)   # vorher: ((gps.getValues()[0]) -(startwertgpsx)) / (kästchen)
        return int(hilf)
    def kästchen_z_Richtung() -> int:
        kästchen = 0.11 
        robot.step(timeStep)
        hilf = (gps.getValues()[2]) / (kästchen) # vorher: ((gps.getValues()[2]) - (startwertgpsz)) / (kästchen)
        print(str(hilf))
        return int(hilf)
    def fahreZuFeld(xKoordinate:int, zKoordinate:int):
        startwertX = bewegen.kästchen_x_Richtung()
        startwertZ = bewegen.kästchen_z_Richtung()
        # mithilfe des Lidars zum Feld navigierenS
    def neunzigGradDrehung_rechts_norm():
        startwert = rotationsSensorRechts.getValue() 
        bewegen.drehe_rechts()
        i:int = 0
        while i < 30 and robot.step(timeStep) == 0 and rotationsSensorRechts.getValue() < (startwert + math.pi/2 + math.pi/6):
            bewegen.drehe_rechts()
            print("Drehe rechts")
            bewegen.delay(20)
            i+= 1
            pass
        robot.step(timeStep)
        bewegen.stoppen()
    """
    def neunzigGradDrehung_links():
        startwertrechts = rotationsSensorRechts.getValue() 
        print("Start: " + str(startwertrechts))
        print("Stop: " + str(startwertrechts + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi))
        while rotationsSensorRechts.getValue() < (startwertrechts + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi) and robot.step(timeStep) != -1:
            robot.step(timeStep)
            print ("rotation:"  + str(rotationsSensorRechts.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            bewegen.drehe_links()
    """
    def neunzigGradDrehung_links_norm():
        aZ = bewegen.kästchen_z_Richtung()
        aX = bewegen.kästchen_x_Richtung()
        startwert = rotationsSensorLinks.getValue() 
        anzahl = 0
        while rotationsSensorLinks.getValue() < (startwert + math.pi/2 + math.pi/6) and robot.step(timeStep) != -1:
            #print ("rotation:"  + str(rotationsSensorLinks.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            bewegen.drehe_links()
            #print("Links drehen" + str(rotationsSensorRechts.getValue()))
            anzahl = anzahl + 1
            #print("Anzahl Links Drehungen: " + str(anzahl))
            """
            if anzahl > 12 and letztesX == aX and letztesY == aZ:
                print(" aufhängen") 
                x = 0
                while x < 11:
                    x += 1
                    image = colorSensor.getImage()  
                    rot = colorSensor.imageGetRed(image, 1, 0, 0)
                    gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                    blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                    print(str(rot) + str(gr) + str(blau))
                    if zonen.erkennen(rot, gr, blau):
                        print(" we found a hole")
                        break
                    bewegen.fahre_vorwaerts()
                    bewegen.delay(50)
            """
        bewegen.stoppen()

    
    def fahr_max(xK:int, zK:int, richtung:int, wohin:list):    #-> int:
        print(" bin in fahre max")
        print("Loch? " + str(umfahren.loch()))
    
        # groeßterAbstand = erkennen.groeßte_richtung() 
        if  navigation.richtungMeisteUnbekannteFelder(nav, xK, zK) == 2:    # wenn links die meisten unbekannte Felder sind
            bewegen.neunzigGradDrehung_links()
            wohin = 1
            bewegen.felderInXRichtung(xK, zK, richtung, wohin)  # es wird die Richtung verwendet, in die wir gerade gefahren sind, z.B. sind wirgerade nach rechts gefahren und er sieht, dass er links die meisten Felder hat, die er noch nicht kennt dann faehrt er eine bestimte anzahl an Feldern nach oben. 
            #return 1                                               keine Ahnung, ob wir diereturn Statements noch brauchen. Ich glaube, die hatten wir da vorher drin, weil wir vorher noch in fahr max die großete Richtung ermittelt haben, aber das ist ja jetzt ausgelagert. 
            #bewegen.correctrechts()
        elif navigation.richtungMeisteUnbekannteFelder(nav, xK, zK) == 1: 
            bewegen.neunzigGradDrehung_rechts()
            wohin = 2
            bewegen.felderInXRichtung(xK, zK, richtung, wohin)
            #return 2
            #bewegen.correctlinks()
        else:
            print("Vorne groeßte Richtung vorne")
            wohin = 0
            bewegen.felderInXRichtung(xK, zK, richtung, wohin)
            #return 0
    
    def correctrechts(): 
        if abs((round(rangeImage[1216],3)) - (round(rangeImage[1344],3)))  > 0.1:
                print("correctrechts: " + str(round(rangeImage[1216] ,3))+ " " + str(round(rangeImage[1344] ,3)))
                if (round(rangeImage[1216],3)) < (round(rangeImage[1344],3)):
                    print("correct rechts links")
                    bewegen.fahre_links()
                else:
                    bewegen.fahre_rechts()
                    print("correct rechts rechts ")


    def correctlinks():
        if abs((round(rangeImage[1088],3)) - (round(rangeImage[1472],3))) > 0.1 :
                print("correctlinks: " + str(round(rangeImage[1088] ,3)) + " " + str(round(rangeImage[1472] ,3)))
                if (round(rangeImage[1088],3)) < (round(rangeImage[1472],3)):
                    print("correct links rechts")
                    bewegen.fahre_rechts()
                else:
                    bewegen.drehe_links()
                    print("correct links links ")

    """        
    def wand()  -> bool: 
        if (round(rangeImage[1280] ,3)) < 0.045: 
            print("rechts wand und correct")
            bewegen.klein_links()
        if (round(rangeImage[1024] ,3)) < 0.045: 
            print ("links wand und correct")
            bewegen.klein_rechts()
    """
    def felderInXRichtung(xK:int, zK:int, richtung:int, wohin:list):
        
        # hier findet das tatsaechloche fahren statt, nach Anzahl von Feldern, die mit dem lidar gemessen werden. 
        startwertX = gps.getValues()[0]
        startwertZ = gps.getValues()[1]
        print("StartwertX: " + str(startwertX))
        print("StartwertZ: " + str(startwertZ))
        
        # 40: wir muessen nach links fahren
        # 50: wir muesse nach unten fahren
        # 60: wir muessen nach oben fahren 
        # 70: wir muesssen nach rechts fahren

        dahin = navigation.inWelcheRichtungFahren(richtung, wohin[0])
        anzahlFelder = navigation.inWelcheRichtungFahren(richtung, wohin[1])

        print("Dahin: " + str(dahin) + " und wie viele Felder?: " + str(anzahlFelder))
        
        if dahin == 40:
            while (gps.getValues()[0] > startwertX - anzahlFelder) and robot.step(timeStep) != -1 and umfahren.loch() ==False:  # un keine Bilder gesehen werden. an braucht hier nicht mehr auf Waende vorne ueberprufen, weil man ja vorher mt den Lidar die Entfernung bis zur naechsten Wand misst und nur so lange faehrt. 
                if gps.getValues()[1] == startwertZ:
                    bewegen.fahre_vorwaerts()
                    karte.ueberpruefeFeld(xK, zK)
                    print("Sie haben Ihr Ziel bald erreicht. Folgen Sie dem Straßenverlauf.")
                elif round(gps.getValues()[1], 3) > round(startwertZ, 3):
                        bewegen.fahre_links()
                        print("Btte faren Sie links")
                elif round(gps.getValues()[1], 3) < round(startwertZ, 3):
                        bewegen.fahre_rechts()
                        print("Bitte fahren Sie rechts")
        elif dahin == 70:
            while gps.getValues()[0] < startwertX + anzahlFelder and robot.step(timeStep) != -1 and umfahren.loch() ==False:
                if gps.getValues()[1] == startwertZ:
                    karte.ueberpruefeFeld(xK, zK)
                    bewegen.fahre_vorwaerts()
                elif gps.getValues()[1] > startwertZ:
                        bewegen.fahre_rechts()
                        print("ZWert zu groß, wir korrigieren nach rechts")
                elif gps.getValues()[1] < startwertZ:
                        bewegen.fahre_links()
                        print("ZWert zu klein, wir korrigieren nach links")
        elif dahin == 60:
            while gps.getValues()[1] < startwertZ + anzahlFelder and robot.step(timeStep) != -1 and umfahren.loch() ==False:    
                if gps.getValues()[0] == startwertX:
                    karte.ueberpruefeFeld(xK, zK)
                    bewegen.fahre_vorwaerts()
                elif gps.getValues()[0] > startwertX:
                    bewegen.fahre_links()
                    print("ZWert zu groß, wir korrigieren nach links")
                elif gps.getValues()[0] < startwertX:
                    bewegen.fahre_rechts()
                    print("ZWert zu klein, wir korrigieren nach rechts")
        elif dahin == 50:
            while gps.getValues()[1] > startwertZ - anzahlFelder and robot.step(timeStep) != -1 and umfahren.loch() ==False:  
                if gps.getValues()[0] == startwertX:
                    karte.ueberpruefeFeld(xK, zK)
                    bewegen.fahre_vorwaerts()
                    print("XWert passt, fahre vorwaerts")
                elif gps.getValues()[0] > startwertX:
                        bewegen.fahre_rechts()
                        print("ZWert zu groß, wir korrigieren nach links")
                elif gps.getValues()[0] < startwertX:
                        bewegen.fahre_links()
                        print("ZWert zu klein, wir korrigieren nach rechts")        
        """
        if dahin == 40:
            if gps.getValues()[1] == startwertZ:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (umfahren.loch() == False) and (erkennen.ecke()[2] != 2): 
                    #print("in der while schleife, Wand vorne: " + str(erkennen.ecke()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    print("startwertz : " + str(startwertX) + " aktuellesz: " + str(gps.getValues()[1]))
                    karte.ueberpruefeFeld(xK, zK)
                    bewegen.fahre_vorwaerts()
                    print("ZWert gerundet passt, fahre vorwaerts")
            elif round(gps.getValues()[1], 3) > round(startwertZ, 3):
                while gps.getValues()[0] != startwertX:
                    bewegen.fahre_links()
                    print("ZWert zu groß, wir korrigieren nach links")
            elif round(gps.getValues()[1], 3) < round(startwertZ, 3):
                while gps.getValues()[1] != startwertZ:
                    bewegen.fahre_rechts()
                    print("ZWert zu klein, wir korrigieren nach rechts")
        elif dahin == 70:
            if gps.getValues()[1] == startwertZ:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (umfahren.loch() == False) and (erkennen.ecke()[2] != 2) and gps.getValues()[1] == startwertZ: 
                    #print("in der while schleife, Wand vorne: " + str(erkennen.ecke()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    print("startwertZ : " + str(startwertZ) + " aktuellesZ: " + str(gps.getValues()[1]))
                    karte.ueberpruefeFeld(xK, zK)
                    bewegen.fahre_vorwaerts()
                    print("ZWert passt, fahre vorwaerts")
            elif gps.getValues()[1] > startwertZ:
                while gps.getValues()[1] != startwertZ:
                    bewegen.fahre_rechts()
                    print("ZWert zu groß, wir korrigieren nach links")
            elif gps.getValues()[1] < startwertZ:
                while gps.getValues()[1] != startwertZ:
                    bewegen.fahre_links()
                    print("ZWert zu klein, wir korrigieren nach rechts")
        elif dahin ==60:
            if gps.getValues()[0] == startwertX:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (umfahren.loch() == False) and (erkennen.ecke()[2] != 2) and round(gps.getValues()[0], 3) == round(startwertX, 3): 
                    #print("in der while schleife, Wand vorne: " + str(erkennen.ecke()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    print("startwertX : " + str(startwertZ) + " aktuellesX: " + str(gps.getValues()[1]))
                    karte.ueberpruefeFeld(xK, zK)
                    bewegen.fahre_vorwaerts()
                    print("XWert passt, fahre vorwaerts")
            if gps.getValues()[0] > startwertX:
                while gps.getValues()[0] != startwertX:
                    bewegen.fahre_links()
                    print("ZWert zu groß, wir korrigieren nach links")
            elif gps.getValues()[0] < startwertX:
                while gps.getValues()[0] != startwertX:
                    bewegen.fahre_rechts()
                    print("ZWert zu klein, wir korrigieren nach rechts")
        elif dahin == 50:
            if gps.getValues()[0] == startwertX:
                rangeImage = lidar.getRangeImage(); 
                while (robot.step(timeStep) != -1) and (umfahren.loch() == False) and (erkennen.ecke()[2] != 2) and gps.getValues()[0] == startwertX: 
                    #print("in der while schleife, Wand vorne: " + str(erkennen.ecke()[2]))
                    rangeImage = lidar.getRangeImage(); 
                    print("startwertZ : " + str(startwertZ) + " aktuellesZ: " + str(gps.getValues()[1]))
                    karte.ueberpruefeFeld(xK, zK)
                    bewegen.fahre_vorwaerts()
                    print("XWert passt, fahre vorwaerts")
            elif gps.getValues()[0] > startwertX:
                while gps.getValues()[1] != startwertZ:
                    bewegen.fahre_rechts()
                    print("ZWert zu groß, wir korrigieren nach links")
            elif gps.getValues()[0] < startwertX:
                while gps.getValues()[1] != startwertX:
                    bewegen.fahre_links()
                    print("ZWert zu klein, wir korrigieren nach rechts")
    """
    
    def fahreZuFeld(xKoordinate:int, zKoordinate:int):
        startwertX = bewegen.kästchen_x_Richtung()
        startwertZ = bewegen.kästchen_z_Richtung()
        
        differenzX = abs(xKoordinate - startwertX)
        differenzZ = abs(zKoordinate - startwertZ)
            
        # while keine Wand vorne und kein Loch vorne und kein Hindernis vorne:
        #   if xKoordinate > startwertX:
        #       bewegen.fahreZuKoordinate_xrichtung_rechts()
        #       
        #   if Bild an der Seite:
        #       Bilderkennung starten
        #   


         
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
    """
    def sendPos(self, victimType:str):
        a:(teil | None) = karte.getTeil(int(bewegen.kästchen_x_Richtung()), int(bewegen.kästchen_z_Richtung()))
        if (a == None):
            print("Koordinate unbekannt!!!")
        else:
            a.victims = victimType
        if victimType.isspace():
            print("Fehler: Kein VictimType angegeben, abbrechen")
            return
        print("Position für " + victimType + " wird gesendet")
        bewegen.delay(1500)
        self.send(struct.pack("i i c", int(gps.getValues()[0] * 100), int(gps.getValues()[2] * 100), bytes(victimType, "utf-8")))
        bewegen.delay(1500)
"""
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
                #print(self.timeLeft)
                #print(self.timeLeft <= endGameTime)
                #if(self.timeLeft <= endGameTime):
                #    self.onGameEnd()
                #if(self.timeLeft <= (self.maxTime / 3) *2 and not allowZone2):
                #    allowZone2 = True
                #if(self.timeLeft <= (self.maxTime / 3) and allowZone2 and not allowZone3):
                #    allowZone3 = True
            else:
                print(tup)
            self.rec.nextPacket()
        return 0
    
    def onLOP(self):
        print("LOP")
        pass

    def onChangePoints(self, vorher:int, nachher:int):
        print("Von " + str(vorher) + " zu " + str(nachher))
        pass

    def onGameEnd(self):
        if self.mapSend: 
            self.sendEnd()
            return 
        print("Beende die Runde")
        """
        karte.uebersetzung()
        if saveMap: karte.speichern(karte.map)
        self.sendMap(karte.map)
        self.mapSend = True
        self.sendEnd()
        robot.step(timeStep)
        pass
        """
        


class umfahren: 
    def loch()  -> bool: 
        if usVorne.getValue() > 0.5 and usVorne.getValue() < 0.6:   
            print("Loch")
            bewegen.stoppen() 
            return True 
        else:
            return False

class abfrage: 
    def allgemein() -> bool:
        if umfahren.loch() or erkennen.ecke()[2] != 9:
            return True
            # kamera überprüfen
        else:
            return False

        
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
        self.letztesX = bewegen.kästchen_x_Richtung()  
        self.letztesY = bewegen.kästchen_z_Richtung()
        self.kleinstesX = bewegen.kästchen_x_Richtung()    
        self.kleinstesY = bewegen.kästchen_z_Richtung()
        self.groeßtesX = bewegen.kästchen_x_Richtung()    
        self.groeßtesY = bewegen.kästchen_z_Richtung()
        self.startingTile = self.neuesTeil(True)
        

    def getTeil(self, x:int, y:int) -> (teil | None):
        t = teil(x, y)
        for a in self.tiles:
            if a == t:
                return a
        return None

    def richtung(self, x: int, y: int) -> int:
        print(str(x) + " " + str(y) + " " + str(self.letztesX) + " " + str(self.letztesY))

        if(y < self.letztesY and x == self.letztesX):

            print("wir sind nach oben gefahren")
            return 10
            # das, was der Roboter vorne sieht, muss nicht verschoben werden

        elif(y > self.letztesY and x == self.letztesX):

            print("wir sind nach unten gefahren")
            return -10
            # das, was der Roboter vorne sieht, muss um zwei nach rechts oder links verschoben werden
    
        elif(x < self.letztesX and y == self.letztesY):  
        
           print("wir sind nach links gefahren")
           return 20
            # das, was der Roboter jetzt vorne sieht, muss um einen nach links geschoben werden
            
        elif(x > self.letztesX and y == self.letztesY):

            print("wir sind nach rechts gefahren")
            return -20
            # das, was der Roboter vorne sieht, muss um einen nach rechts verschoben werden
        return 0
    
    def ueberpruefeFeld(self, x:int, y:int):
        print("Checking Position: " + str(x) + " - " + str(y))
        # startDrehung = rotationsSensorRechts.getValue()
        if(x == self.letztesX and y == self.letztesY):
            #richtung:int = self.richtung(bewegen.kästchen_x_Richtung(),  bewegen.kästchen_z_Richtung())
            #nav.anzahlFelderVonHier(1, richtung)
            return

        if(teil(x, y) in self.tiles):
            #print("Schon in der Tiles-Liste")
            return 
        self.neuesTeil(False)

        # Damit auch bei bekannten Feldern die Variablen noch stimmen?
        self.letztesX:int = bewegen.kästchen_x_Richtung()  
        self.letztesY:int = bewegen.kästchen_z_Richtung()
        
        
        # drehe einmal im Kreis (in der Mitte des Feldes)
    
    def lochHinzufügen(self):
        #Richtung usw. Loch ist immer ein Feld vor dem Roboter
        # Vielleicht etwas schwer zu bestimmen
        pass

    def neuesTeil(self, startingTile: bool):   
        #bewegen.fahre_vorwaerts()
        #if bewegen.delay(500):
        #    return

        print(str(bewegen.kästchen_x_Richtung()) + " - " + str(bewegen.kästchen_z_Richtung()) + " wurde erkannt")
        richtung:int = self.richtung(bewegen.kästchen_x_Richtung(),  bewegen.kästchen_z_Richtung())
        self.letztesX:int = bewegen.kästchen_x_Richtung()    
        self.letztesY:int = bewegen.kästchen_z_Richtung()
        tile = teil(self.letztesX, self.letztesY)
        if tile in self.tiles:  
            print("In Listes")
            return None
        self.tiles.append(tile)
        if ((richtung == 10 or richtung == -10) and self.letztesX == nav.anfangsX) or ((richtung == 20 or richtung == -20) and self.letztesY == nav.anfangsZ):
            nav.anzahlFelderVonHier(0, richtung)
        else:
            nav.anzahlFelderVonHier(1, richtung)

        """
        for i in [-2,-1,0]:   # ,1    # hintere Sensoren ignorieren
            if(zonen.ecke()[i+2] == 2):
                print("Richtung: " + str(richtung) + " Wert i: " + str(i))
                stelle:int = richtung + i #self.verschiebenBerechnen(richtung, i)
                if (stelle == 8) or (stelle == -11) or (stelle == 21) or (stelle == -20):
                    print("Wand Rechts")
                    tile.wandRechts = True
                elif (stelle == 9) or (stelle == -12) or (stelle == 20) or (stelle == -19):
                    print("Wand Links")
                    tile.wandLinks = True
                elif (stelle == 10) or (stelle == -9) or (stelle == 18) or (stelle == -21):
                    print("Wand Oben")
                    tile.wandOben = True
                elif (stelle == 11) or (stelle == -10) or (stelle == 19) or (stelle == -22):
                    print("Wand Unten")
                    tile.wandUnten = True
        """            
            # Bilder sind auch richtungsabhängig
        """
        if zonen.erkennen(r, g,b ) == 1:
            tile.loch = True
        if zonen.erkennen(r, g, b) == 2:
            tile.swamp = True
        if zonen.erkennen(r, g, b) == 3:
            tile.connectionTile = 7
        if zonen.erkennen(r, g, b) == 4:
            tile.connectionTile = 8
        if zonen.erkennen(r, g, b) == 6:
            tile.connectionTile = 9
        if(startingTile): tile.start = True
        #if zonen.erkennen(r, g, b) == 7:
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
            bewegen.neunzigGradDrehung_rechts()
        
        """
        #bewegen.fahre_zurueck()
        #bewegen.delay(500)
        print("Verlasse neuesTeil")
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

    def speichern(self, karte:np.ndarray):
        np.savetxt(imagePath + "karte.txt", karte, fmt="%s") # sep=";")

    def uebersetzung(self):
        bewegen.stoppen()
        robot.step(timeStep)
        #self.map:list = []    

        arrayX:int = self.stelleImArrayBerechnen(self.groeßtesX +1, self.kleinstesX) +1
        arrayY:int = self.stelleImArrayBerechnen(self.groeßtesY +1, self.kleinstesY) +1
        self.map:np.ndarray = np.zeros((arrayY,arrayX), int)     # Besser so?
        print("X: " + str(arrayX) + " - Y: " + str(arrayY))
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


        print(self.map[0][0])

        t:teil
        for t in self.tiles:
            xStelle = self.stelleImArrayBerechnen((t.x), self.kleinstesX)
            yStelle = self.stelleImArrayBerechnen((t.y), self.kleinstesY) 
            #print(str(t.x) + ":" + str(t.y) + " - " + str(xStelle) + ":" + str(yStelle))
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
                

        print(self.map)
        #com.sendMap(self.map)
        #for x in self.map:
        #    print(str(self.map[x]))

    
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
        
        print("AnfangsX: " + str(self.anfangsX) + " anfangsZ: " + str(self.anfangsZ))
        # self.groeßeRaumAktuell = [self.teilX,self.teilZ]
        # self.flaecheraumAktuell = self.groeßeRaumAktuell[0] * self.groeßeRaumAktuell[1]
    
    def anzahlFelderVonHier(self, case:int, richtung:int):   
        jetztX = bewegen.kästchen_x_Richtung()
        jetztZ = bewegen.kästchen_z_Richtung()
        print("case: " + str(case) + " richtung: " + str(richtung))
        if case == 0:
            if erkennen.ecke()[0] != 9 and erkennen.ecke()[1] == 9:
                print("Rechts Wand, links nicht")
                if rangeImage[1024] != float('inf'):
                    self.groeßeRaumAktuell = self.groeßeRaumAktuell + int((round(rangeImage[1024], 3) / lidarFeldlaenge))
                else: 
                    print("Unendlich viel Abstand zur naechsten Wand")
                    #self.groeßeRaumAktuell = self.groeßeRaumAktuell + int(round(maxAbstandLidar), 3 / lidarFeldlaenge)
                    self.groeßeRaumAktuell = self.groeßeRaumAktuell + 7
                print("neu dazu gekommene Felder: " + str(int((round(rangeImage[1024], 3) / lidarFeldlaenge))))
                if richtung == 10 or richtung == -10: 
                    if rangeImage[1024] != float('inf'):
                        c = int((round(rangeImage[1024], 3) / lidarFeldlaenge))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = teil((jetztX - i), jetztZ)
                            self.geseheneTiles.append(t)
                    print("Moving onn")
                
                elif richtung == 20 or richtung == -20:
                    if rangeImage[1024] != float('inf'):
                        c = int((round(rangeImage[1024], 3) / lidarFeldlaenge))
                    else:
                        c = 7
                    for i in range(c):
                        if i != 0:
                            t = teil(jetztX, jetztZ + i)
                            self.geseheneTiles.append(t)
            
            elif erkennen.ecke()[1] != 9 and erkennen.ecke()[0] == 9:
                self.groeßeRaumAktuell = self.groeßeRaumAktuell + int((round(rangeImage[1280], 3) / lidarFeldlaenge))
                print("neu dazu gekommene Felder: " + str(int((round(rangeImage[1280], 3) / lidarFeldlaenge))))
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
            
            elif erkennen.ecke()[0] == 9 and erkennen.ecke()[1] == 9:
                self.groeßeRaumAktuell = self.groeßeRaumAktuell + int(((round(rangeImage[1024], 3) / lidarFeldlaenge)) + int((round(rangeImage[1280], 3) / lidarFeldlaenge)))
                print("neu dazu gekommene Felder: " + str(int((round(rangeImage[1024], 3) / lidarFeldlaenge))))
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
                print("Wir haben dieses Feld noch nicht gesehen")
            if erkennen.ecke()[0] != 9 and erkennen.ecke()[1] == 9:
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
               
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
           
            if erkennen.ecke()[1] != 9 and erkennen.ecke()[0] == 9:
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
    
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
               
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
            
            if erkennen.ecke()[1] == 9 and erkennen.ecke()[0] == 9:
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                    for i in range(e):
                        hilfsteil = teil((jetztX + (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
    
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                    for i in range(e):
                        hilfsteil = teil((jetztX - (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
               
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                    for i in range(e):
                        hilfsteil = teil((jetztX + (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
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
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
                    for i in range(e):
                        hilfsteil = teil(jetztX, jetztZ - (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                            print("Dieses Feld wurde zu gesehen Felder hinzugefuegt: " + str(hilfsteil.x) + " " + str(hilfsteil.z))
    
            
            print("GroeßeRaumaktuell: " + str(self.groeßeRaumAktuell))
           

    
    def aktuelleFelderInRaumFuellen(self, tilesInMap:list):
        # hier soll die tiles Liste der Map in die Liste der besuchtenTiles reinkommen, die der Methode gesehenAnteilRaum uebergeben werden soll
        c = length_hint(tilesInMap)
        for i in range(c):
            self.besuchteTiles.append(tilesInMap[i])
            print("Besuchtes Feld: x: " + str(self.besuchteTiles[i].x) + " z: " + str(self.besuchteTiles[i].z) )
        #if self.letzterRaum == 3:
        #    d = length_hint(self.besuchteTiles)
            #for i in range(d):
               # if self.besuchteTiles[i] == :
                     # Stellen aendern sch ja, also beim ersten Raum nicht, aber nach dem zweiten Raum sind ja die Felder in der besuchtenTiles Liste verrutscht? Auf jeden Fall die gleichen Felder aus der besuchtenTiles lIste
    def gesehenenAnteilRaum(self, x:int, z:int, listeFelder:list) -> float:
        self.groeßeRaumAktuell += anzahlStartFelder
        print("Anzahl Felder im Raum: " + str(self.groeßeRaumAktuell))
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
            print("Fahre zu unbekanntem Feld Nr. " + str(i))
            bewegen.fahreZuFeld(self.unbekannteTiles[i].x, self.unbekannteTiles[i].z)
        """
        xAnzahl = self.groeßeRaumAktuell[0] + 1
        zAnzahl = self.groeßeRaumAktuell[1] + 1
        print("xAnzahl: " + str(xAnzahl) + " zAnzahl: " + str(zAnzahl))
        d = length_hint(tilesInMaps)
        print("Besuchte Felder:")
        for i in range(d):
            print(str(tilesInMaps[i].x) + " " + str(tilesInMaps[i].z))
        for i in range(xAnzahl):
            for g in range(zAnzahl):
                if teil(i, g) not in tilesInMaps:
                    if (i==0 and g ==0) or (i == self.anfangsX and i == self.anfangsZ):
                        pass
                    else:
                        print("wir kennen das Feld mit x " + str(i) + " und z " + str(g) + " nicht")
                        self.unbekannteTiles.append(teil(i, g))
        c = length_hint(self.unbekannteTiles)
        for i in range(c):
            print("Auf zu neuen Ufern!")
            bewegen.fahreZuFeld(self.unbekannteTiles[i].x, self.unbekannteTiles[i].z)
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

        # 40: wir muessen nach links fahren
        # 50: wir muesse nach unten fahren
        # 60: wir muessen nach oben fahren 
        # 70: wir muesssen nach rechts fahren

        print("Roboter ist nach " + str(richtung) + "gefahren. Er soll nach: " + str(wohin))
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
        ungeseheneTeileVorne = 0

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
        print(str(float(rangeImage[1152])))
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
                        ungeseheneTeileVorne += 1
            print("nach oben, ungeseheneTeile rechts: " + str(ungeseheneTeileRechts) + " links: " + str(ungeseheneTeileLinks) + " vorne: " + str(ungeseheneTeileVorne))
                        
            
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
                    ungeseheneTeileVorne += 1
            print("nach unten, ungeseheneTeile rechts: " + str(ungeseheneTeileRechts) + " links: " + str(ungeseheneTeileLinks) + " vorne: " + str(ungeseheneTeileVorne))
            
        elif richtung == 20:    # nach links gefahren, also rechts ist oben aus Karte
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
                    ungeseheneTeileVorne += 1
            print("nach links, ungeseheneTeile rechts: " + str(ungeseheneTeileRechts) + " links: " + str(ungeseheneTeileLinks) + " vorne: " + str(ungeseheneTeileVorne))
            
        elif richtung == -20:    # nach rechts gefahren, also rechts ist unten aus Karte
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
                    ungeseheneTeileVorne += 1
            print("nach rechts, ungeseheneTeile rechts: " + str(ungeseheneTeileRechts) + " links: " + str(ungeseheneTeileLinks) + " vorne: " + str(ungeseheneTeileVorne))
            
    
        if ungeseheneTeileLinks > ungeseheneTeileRechts and ungeseheneTeileLinks > ungeseheneTeileVorne:
            print("groeßte Richtung links")
            return [2, ungeseheneTeileLinks]
        elif ungeseheneTeileRechts > ungeseheneTeileLinks and ungeseheneTeileRechts > ungeseheneTeileVorne:
            print("groeßte Richtung rechts")
            return [1, ungeseheneTeileRechts]
        else:
            print("groeßte Richtung vorne")
            return [3, ungeseheneTeileVorne]
        


counter:int = 0
robot.step(timeStep)
letztesX = bewegen.kästchen_x_Richtung()
letztesY = bewegen.kästchen_z_Richtung()              
image = colorSensor.getImage()     
r = colorSensor.imageGetRed(image, 1, 0, 0)
g = colorSensor.imageGetGreen(image, 1, 0, 0)
b = colorSensor.imageGetBlue(image, 1, 0, 0)
img_l = cam_l.getImage()
img_c = cam_c.getImage()
img_r = cam_r.getImage()
cam_img_l = np.frombuffer( img_l , np.uint8).reshape(cam_l.getHeight(), cam_l.getWidth(), 4)
cam_img_c = np.frombuffer( img_c , np.uint8).reshape(cam_c.getHeight(), cam_c.getWidth(), 4)
cam_img_r = np.frombuffer( img_r , np.uint8).reshape(cam_r.getHeight(), cam_r.getWidth(), 4)
rangeImage = lidar.getRangeImage();  
cam = erkennen()
nav:navigation = navigation(bewegen.kästchen_x_Richtung(), bewegen.kästchen_z_Richtung())
print("Navigatoins-Objekt erstellt")

com = comunication()

print("jetzt werden die startfelder gemessen: ")
if erkennen.ecke()[0] != 9 and erkennen.ecke()[1] == 9:
    if rangeImage[1024] != float('inf') and rangeImage[1025] != float('inf'):
        anzahlStartFelder = int(round(rangeImage[1024], 3) / lidarFeldlaenge)
    else:
        anzahlStartFelder = 7
elif erkennen.ecke()[1] != 9 and erkennen.ecke()[0] == 9:
    if rangeImage[1280] != float('inf') and rangeImage[1281] != float('inf'):
        anzahlStartFelder = int(round(rangeImage[1280], 3) / lidarFeldlaenge)
    else:
        anzahlStartFelder = 7
elif erkennen.ecke()[0] == 9 and erkennen.ecke()[1] == 9:
    if rangeImage[1024] != float('inf') and rangeImage[1025] != float('inf') and rangeImage[1280] != float('inf') and rangeImage[1281] != float('inf'):
        anzahlStartFelder = int((round(rangeImage[1024], 3) / lidarFeldlaenge)) + int((round(rangeImage[1280], 3) / lidarFeldlaenge))
print("AnzahlStartfelder: " + str(anzahlStartFelder))

karte:map = map()

while robot.step(timeStep) != -1:

    image = colorSensor.getImage()     
    r = colorSensor.imageGetRed(image, 1, 0, 0)
    g = colorSensor.imageGetGreen(image, 1, 0, 0)
    b = colorSensor.imageGetBlue(image, 1, 0, 0)
    img_l = cam_l.getImage()
    img_c = cam_c.getImage()
    img_r = cam_r.getImage()
    cam_img_l = np.frombuffer( img_l , np.uint8).reshape(cam_l.getHeight(), cam_l.getWidth(), 4)
    cam_img_c = np.frombuffer( img_c , np.uint8).reshape(cam_c.getHeight(), cam_c.getWidth(), 4)
    cam_img_r = np.frombuffer( img_r , np.uint8).reshape(cam_r.getHeight(), cam_r.getWidth(), 4)
    teil_a:(teil | None) = karte.getTeil(int(bewegen.kästchen_x_Richtung()), int(bewegen.kästchen_z_Richtung()))
    timeLeft = com.timeLeft

    com.receive()
    com.sendGameInfo()


    #print (str(r)+ str(g)+ str(b))
    rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image
    #print(" LIDAR: " + str(len(rangeImage)) + " ", end='')
    #print("LIDAR: links:" + str(round(rangeImage[1024],3)) + "vorne " + str(round(rangeImage[1152],3)) + " rechts:" + str(round(rangeImage[1280],3)) + "hinten" + str(round(rangeImage[1408],3)) )
    #print("start:" +str(start))
    #print("Distance:" + str(usVorne.getValue()))
    aktuellesX = bewegen.kästchen_x_Richtung()
    aktuellesZ = bewegen.kästchen_z_Richtung()
    print("ecke vorne: " + str(erkennen.ecke()[2]))
    # print("int inf: " + int(rangeImage[1152]))
    print("float inf: "+ str(float(rangeImage[1152])))

    rangeImage = lidar.getRangeImage();     


    while robot.step(timeStep) != 1 and aktuellesX != letztesX and aktuellesZ != letztesY:

        print("not back on the startingTileYet")

        if (timeNew - timeLeft >= 10) and robot.step(timeStep) != 1:
            print("Zu lange auf einem Kaestchen aufgehalten, Befreien")
            bewegen.stoppen()
            bewegen.fahre_zurueck()
            bewegen.delay(50)   # TODO 50 oder 900 (TESTEN!!!)
            bewegen.neunzigGradDrehung_links_norm()
            bewegen.neunzigGradDrehung_links_norm()
            #bewegen.fahre_zurueck()
            #bewegen.delay(900)
            #print("zurueck gefahren")
            #bewegen.stoppen()
            #bewegen.neunzigGradDrehung_links_norm()
            #while robot.step(timeStep) != -1 and zonen.ecke()[0] != 2 and zonen.ecke()[2] != 2:
            #    bewegen.fahre_vorwaerts()
            #    print("geradeaus, bis Wand rechts oder vorne " + str(zonen.ecke()[0]) + str(zonen.ecke()[2]))
            #if zonen.ecke()[2] == 2:
            #    bewegen.drehe_links()
            #    bewegen.delay(40)
            timeNew = com.timeLeft
            print("befreit")

        if (int(bewegen.kästchen_x_Richtung()) != int(letztesX) or int(bewegen.kästchen_z_Richtung()) != int((letztesY))):
            # print ("neue Zeit")
            timeNew = com.timeLeft

        if(int(bewegen.kästchen_x_Richtung()) != int(letztesX) or int(bewegen.kästchen_z_Richtung()) != int(letztesY)):
            if teil_a != None:
                teil_a.besuche += 1
                #print("Feld: " + str(teil_a.besuche))

        if teil_a != None:
            if teil_a.besuche > 6 and erkennen.ecke()[0] == 2 and erkennen.ecke()[1] == 2:
                bewegen.neunzigGradDrehung_rechts_norm()
                #bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.stoppen()
                teil_a.besuche = 3
            elif teil_a.besuche > 7 and erkennen.ecke()[0] == 2 and erkennen.ecke()[1] == 2:
                bewegen.neunzigGradDrehung_links_norm()
                bewegen.stoppen()
                i:int = 0
                while(usVorneLinks_7 > 0.08 and i < 20):
                    bewegen.fahre_vorwaerts()
                    bewegen.delay(100)
                    i += 1
                teil_a.besuche = 3
        
        if umfahren.loch():
            # loch umfahren
            pass
        elif usRechts_2.getValue() > 0.1: 
            bewegen.drehe_rechts()          # TODO: Not more dann 2 rotations
        elif usRechts_2.getValue() < 0.07 and usVorneLinks_7.getValue() > 0.1 :
            bewegen.fahre_links()
        elif usVorneLinks_7.getValue() < 0.1 and usVorneRechts_0.getValue() < 0.1: 
            bewegen.drehe_rechts()
        #elif usVorneRechts_0.getValue()< 0.1 and usHalbVorneRechts_1.getValue()<0.1:
        #    bewegen.fahre_zurueck()
        #    bewegen.neunzigGradDrehung_links_norm()
        elif usVorneRechts_0.getValue()< 0.2 and usHalbVorneRechts_1.getValue()>0.1:
            bewegen.drehe_rechts()
        elif usHalbVorneRechts_1.getValue() < 0.1 and usRechts_2.getValue() < 0.05 and usHalbVorneLinks_6.getValue() < 0.02 and usVorneLinks_7.getValue() < 0.1:
            print("wir bleiben stecken")
            bewegen.stoppen()
            bewegen.neunzigGradDrehung_links_norm()
        else:
            bewegen.fahre_vorwaerts()
    #print("richtung gefahren: " + str(karte.richtung(aktuellesX, aktuellesZ)))
    #print(" jetzt nach neuer Funktion fahren")
    print("der Spaß beginnt")
    
    karte.ueberpruefeFeld(aktuellesX, aktuellesX)

    bewegen.fahr_max(aktuellesX, aktuellesZ, karte.richtung(aktuellesX, aktuellesZ), nav.richtungMeisteUnbekannteFelder(aktuellesX, aktuellesZ))    # in fahr max soll die Richtung der meisten unbekannten Feldern und die Richtung, in die wir gefahren sind, verwendet erden. Dazu werden diese beiden Funktionen als Parameter uebergeben. 

    print("fertisch")
    

"""

    print(erkennen.floor(r, g, b))
    #if zonen.lochVorUns:
    #    nav.lochUmfahren()
    #    print("Hier koennte Ihre Werbung stehen")
    if erkennen.floor(r, g, b ) != 0 and erkennen.floor(r,g, b) != 1 and erkennen.floor (r, g, b) != 2:
        if round(nav.gesehenenAnteilRaum(aktuellesX, aktuellesZ, karte.tiles), 2) < 0.8:
            allowEnter = False
            bewegen.stoppen()
            print("Stoppppppp")
            nav.ungeseheneFelderInRaumBesuchen(karte.tiles)
            # mit der Map arbeiten und zu ungesehenen Feldern fahren
        else:
            allowEnter = True
            raum = erkennen.floor(r, g, b)
            nav.neuerRaumBetreten(raum)
"""


