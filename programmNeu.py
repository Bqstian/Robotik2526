# Imports:
from controller import Robot, GPS, Camera, Emitter, Receiver, Gyro, DistanceSensor, PositionSensor
# from skimage.metrics import structural_similarity as ssim
import numpy as np
#import pytesseract             #### TODO: 3 4x4 Bereiche nach schwarzen Pixeln durchsuchen: Oben, Mitte und Unten
import cv2                      #### TODO: Daraus folgt: S, H und U (s. Funktion getSign)
import math
import struct

# Settings
collectImages:bool = True
debug:bool = False
fahren:bool = True
saveImages:bool = False
saveMap:bool = False
endGameTime:int = 20         # 5 Sekunden vor Ende wird die Funktion communication.onGameEnd aufgerufen
allowZone2, allowZone3 = False, False

# Var:
timeStep:int = 32       # Zeit für einen Simulationsschritt 
max_velocity:float = 3  #6.27 # Maximale Geschwindigkeit des Roboters. s.Dokumentation (eig. 6,28...)
drehrichtung:int = 1 
image, r, g, b, gpsX, gpsY, gpsZ, img_l, img_c, img_r, cam_img_l, cam_img_c, cam_img_r = (None,)*13
imagePath:str = "/home/webots/Image"

# Objekte:
robot:Robot = Robot()
#cam = erkennen (s. unten)
wheel1 = robot.getDevice("wheel1 motor")   # Motor  linkes Rad
wheel2 = robot.getDevice("wheel2 motor")   # Motor rechtes Rad
rotationsSensorLinks:PositionSensor = wheel1.getPositionSensor()    # Rotationssensoren
rotationsSensorRechts:PositionSensor = wheel2.getPositionSensor()
usVorneRechts_0:DistanceSensor = robot.getDevice("distance sensor1")        # US-Sensoren (0-8)
usHalbVorneRechts_1:DistanceSensor = robot.getDevice("distance sensor2")
usRechts_2:DistanceSensor = robot.getDevice("distance sensor3")
usHintenRechts_3:DistanceSensor = robot.getDevice("distance sensor4")
usHintenLinks_4:DistanceSensor = robot.getDevice("distance sensor5")
usLinks_5:DistanceSensor = robot.getDevice("distance sensor6")
usHalbVorneLinks_6:DistanceSensor = robot.getDevice("distance sensor7")
usVorneLinks_7:DistanceSensor = robot.getDevice("distance sensor8")
gps:GPS = robot.getDevice("gps")                    # GPS-Sensor
colorSensor = robot.getDevice("colour_sensor")  # Farb-Sensor
cam_c:Camera = robot.getDevice("camera2")
cam_r:Camera = robot.getDevice("camera3")
cam_l:Camera = robot.getDevice("camera1")
gyro:Gyro = robot.getDevice("gyro")

# Setup:
wheel1.setPosition(float("inf"))       # Unendliche Rotation
wheel2.setPosition(float("inf"))
rotationsSensorLinks.enable(timeStep)
rotationsSensorRechts.enable(timeStep)
usVorneRechts_0.enable(timeStep)        # US-Sensor
usHalbVorneRechts_1.enable(timeStep)
usRechts_2.enable(timeStep)
usHintenRechts_3.enable(timeStep)
usHintenLinks_4.enable(timeStep)
usLinks_5.enable(timeStep)
usHalbVorneLinks_6.enable(timeStep)
usVorneLinks_7.enable(timeStep)
gps.enable(timeStep)                    # GPS-Sensor
colorSensor.enable(timeStep)            # Farb-Sensor
startZeit = robot.getTime()             # Startzeit für spätere Berechnungen
cam_c.enable(timeStep)
cam_r.enable(timeStep)
cam_l.enable(timeStep)

class bewegen: 

    anzahlDrehungenRechts = 0

    def drehe_rechts():
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(-6.0) 
        if letztesX == bewegen.kästchen_x_Richtung() and letztesY == bewegen.kästchen_z_Richtung(): # and robot.step(timeStep) != -1:
             bewegen.anzahlDrehungenRechts += 1
             #print("Anzahl Drehungen rechts: " + str(bewegen.anzahlDrehungenRechts))
             if bewegen.anzahlDrehungenRechts > 95:
                bewegen.stoppen()
                x = 0
                while x <22:
                    x += 1
                    image = colorSensor.getImage()  
                    rot = colorSensor.imageGetRed(image, 1, 0, 0)
                    gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                    blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                    print(str(rot) + str(gr) + str(blau))
                    if zonen.erkennen(rot, gr, blau) == 1:
                        print("wir haben ein loch gefunden")
                        break
                    print("kein loch, wir fahren jetzt")
                    bewegen.fahre_vorwaerts()
                    bewegen.delay(40)
                bewegen.stoppen()
                bewegen.drehe_links()
                bewegen.anzahlDrehungenRechts = 0
        if usVorneRechts_0.getValue() <= 0.1 and usHalbVorneRechts_1.getValue() >= 0.3 and usRechts_2.getValue() <= 0.1:
            print(" Ecke mit Frei erkannt")
            bewegen.fahre_zurueck()
            bewegen.delay(10)
            bewegen.drehe_links()
            bewegen.delay(200) 
            bewegen.fahre_vorwaerts()
            bewegen.delay(200)
        if usVorneRechts_0.getValue() <= 0.2 and usHalbVorneRechts_1.getValue() >= 0.3 and usRechts_2.getValue() <= 0.1:
            print(" Ecke mit Frei erkannt")
            bewegen.fahre_vorwaerts()
            bewegen.delay(300)
            bewegen.drehe_links()
            bewegen.delay(40)


    def drehe_links():
        bewegen.anzahlDrehungenRechts = 0 
        wheel1.setVelocity(-6.0)
        wheel2.setVelocity(6.0)
    def fahre_vorwaerts():
        bewegen.anzahlDrehungenRechts = 0 
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(6.0)
    def fahre_zurueck():
        wheel1.setVelocity(-6.0)
        wheel2.setVelocity(-6.0)
    def stoppen():
        wheel1.setVelocity(0.0)
        wheel2.setVelocity(0.0)
    def fahre_links():
        wheel1.setVelocity(3.0)
        wheel2.setVelocity(6.0)
    def fahre_rechts():
        wheel1.setVelocity(6.0)    
        wheel2.setVelocity(3.0)

    def neunzigGradDrehung_rechts():
        startwertlinks = rotationsSensorRechts.getValue() 
        print("Start: " + str(startwertlinks))
        print("Stop: " + str(startwertlinks + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi))
        while rotationsSensorRechts.getValue() < (startwertlinks + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi) and robot.step(timeStep) != -1:
            robot.step(timeStep)
            print ("rotation:"  + str(rotationsSensorRechts.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            bewegen.drehe_rechts()
            
    def neunzigGradDrehung_rechts_norm():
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
        startwertrechts = rotationsSensorRechts.getValue() 
        print("Start: " + str(startwertrechts))
        print("Stop: " + str(startwertrechts + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi))
        while rotationsSensorRechts.getValue() < (startwertrechts + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi) and robot.step(timeStep) != -1:
            robot.step(timeStep)
            print ("rotation:"  + str(rotationsSensorRechts.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            bewegen.drehe_links()

    def neunzigGradDrehung_links_norm():
        aZ = bewegen.kästchen_z_Richtung()
        aX = bewegen.kästchen_x_Richtung()
        startwert = rotationsSensorRechts.getValue() 
        anzahl = 0
        while rotationsSensorRechts.getValue() < (startwert + math.pi/2 + math.pi/6) and robot.step(timeStep) != -1:
            #print ("rotation:"  + str(rotationsSensorLinks.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            bewegen.drehe_links()
            #print("Links drehen" + str(rotationsSensorRechts.getValue()))
            anzahl = anzahl + 1
            #print("Anzahl Links Drehungen: " + str(anzahl))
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
        bewegen.stoppen()
            
    def kleineDrehung_rechts():
        startwert2 = rotationsSensorRechts.getValue()
        while rotationsSensorRechts.getValue() > (startwert2 - ((math.pi*71)/12)/(math.pi*(20.5)*2)*2*math.pi) and robot.step(timeStep) != -1:
            #print ("rotation:"  + str(rotationsSensorLinks.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            bewegen.drehe_rechts()
           
    def kleineDrehung_links():
        startwert2 = rotationsSensorRechts.getValue()
        while rotationsSensorRechts.getValue()  (startwert2 - ((3.1416*71)/12)/(3.1416*(20.5)*2)*2*3.1416) and robot.step(timeStep) != -1:
            #print ("rotation:"  + str(rotationsSensorLinks.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            bewegen.drehe_links()
    def fahre_zuKoordinate_xRichtung_links():
        startwertgpsx4 = bewegen.kästchen_x_Richtung()
        startwertgpsz4 = bewegen.kästchen_z_Richtung()  
        abstand = -0.09
        while bewegen.kästchen_x_Richtung() > (startwertgpsx4 + (abstand)) and robot.step(timeStep) != -1 : 
            if bewegen.kästchen_z_Richtung() > startwertgpsz4:
               bewegen.fahre_rechts()
            elif bewegen.kästchen_z_Richtung() < startwertgpsz4:
               bewegen.fahre_links()
            elif bewegen.kästchen_z_Richtung() == startwertgpsz4:
               bewegen.fahre_vorwaerts()
            elif usVorneRechts_0.getValue() < 0.1:
                break
    def fahre_zuKoordinate_zRichtung():
       startwertgpsx2 = bewegen.kästchen_x_Richtung()
       startwertgpsz2 = bewegen.kästchen_z_Richtung()
       while bewegen.kästchen_z_Richtung() < (startwertgpsz2 - (0.09)) and robot.step(timeStep) != -1:
            if bewegen.kästchen_x_Richtung() > startwertgpsx2:
               bewegen.fahre_rechts()
            elif bewegen.kästchen_x_Richtung() < startwertgpsx2:
               bewegen.fahre_links()
            elif bewegen.kästchen_x_Richtung() == startwertgpsx2:
               bewegen.fahre_vorwaerts()
              
    def fahre_zuKoordinate_xRichtung_rechts():
        startwertgpsx3 = bewegen.kästchen_x_Richtung()
        startwertgpsz3 = bewegen.kästchen_z_Richtung()
        abstand = -0.09
        while bewegen.kästchen_x_Richtung() > (startwertgpsx3 + (abstand)) and robot.step(timeStep) != -1 : 
            if usVorneRechts_0.getValue() < 0.1 or usVorneLinks_7.getValue() < 0.1:
               break
            elif bewegen.kästchen_z_Richtung() > startwertgpsz3:
               bewegen.fahre_rechts()
            elif bewegen.kästchen_z_Richtung() < startwertgpsz3:
               bewegen.fahre_links()
            elif bewegen.kästchen_z_Richtung() == startwertgpsz3:
               bewegen.fahre_vorwaerts()
    def fahreStrecke_vorwaerts(strecke:float, pruefeZonen:bool, pruefeWand:bool, pruefeBilder:bool, nichtGegenWandFahren:float = 0.0):
        durchmesser:float = 0.0205 /2
        startwert = rotationsSensorLinks.getValue()
        bewegen.fahre_vorwaerts()
        print("Startwert: " + str(startwert))  
        print("Zielwert: " + str( startwert +  ((strecke / ( durchmesser * math.pi ) ) *2 )))
        
        while robot.step(timeStep) == 0 and rotationsSensorLinks.getValue() < ( startwert +  ((strecke / ( durchmesser * math.pi ) ) *2 )):     
            print ("rotation:"  + str(round(rotationsSensorLinks.getValue(), 2)))
            print("6: " + str(usHalbVorneLinks_6.getValue()) + "1 :" + str(usHalbVorneRechts_1.getValue()))
            if nichtGegenWandFahren == 0.0:
                pass
            elif usVorneRechts_0.getValue() <= nichtGegenWandFahren:
                break
            elif usHalbVorneRechts_1.getValue() <= nichtGegenWandFahren:
                break
            elif usRechts_2.getValue() <= nichtGegenWandFahren:
                break
            elif usHintenRechts_3.getValue() <= nichtGegenWandFahren:
                break
            elif usHintenLinks_4.getValue() <= nichtGegenWandFahren:
                break
            elif usLinks_5.getValue() <= nichtGegenWandFahren:
                break
            elif usHalbVorneLinks_6.getValue() <= nichtGegenWandFahren:
                break
            elif usVorneLinks_7.getValue() <= nichtGegenWandFahren:
                break
            elif pruefeZonen == True: 
                if zonen.erkennen == 0:
                    print("Noch ein Loch")
                    break
            elif pruefeWand == True:
                if zonen.ecke()[2] != 9:
                    print("Hinderniss vorne")
                    break
            elif pruefeBilder == True and collectImages:
                if cam.scanSide(cam_img_r, "r"):
                    print("Sign")
                    bewegen.stoppen()
                    cam.scanImage()

            if nichtGegenWandFahren == 0:
                pass
            elif usVorneRechts_0.getValue() <= nichtGegenWandFahren:
                break
            elif usHalbVorneRechts_1.getValue() <= nichtGegenWandFahren:
                break
            elif usRechts_2.getValue() <= nichtGegenWandFahren:
                break
            elif usHintenRechts_3.getValue() <= nichtGegenWandFahren:
                break
            elif usHintenLinks_4.getValue() <= nichtGegenWandFahren:
                break
            elif usLinks_5.getValue() <= nichtGegenWandFahren:
                break
            elif usHalbVorneLinks_6.getValue() <= nichtGegenWandFahren:
                break
            elif usVorneLinks_7.getValue() <= nichtGegenWandFahren:
                break
            
    def zurueckAusrichten(radGedreht:float, radVorher:float, bild:int):
        # Wenn Bild rechts ist
        if bild==8:
            while robot.step(timeStep) == 0 and rotationsSensorRechts.getValue() < (radVorher +  (radVorher - radGedreht)):
                bewegen.drehe_rechts()
        # Wenn Bild links ist
        if bild==7:
            while robot.step(timeStep) == 0 and rotationsSensorRechts.getValue() > (radGedreht - (radGedreht - radVorher)):
                bewegen.drehe_links()
        robot.step(timeStep)
    def delay(time:int):
        initTime = robot.getTime()
        while robot.step(timeStep) != -1:
            image = colorSensor.getImage()            
            r = colorSensor.imageGetRed(image, 1, 0, 0)
            g = colorSensor.imageGetGreen(image, 1, 0, 0)
            b = colorSensor.imageGetBlue(image, 1, 0, 0)  
            if zonen.erkennen(r,g,b) == 1:
                print("Loch während der Fahrt gefunden!")
                zonen.lochUmfahren()
                return True # Wenn Loch dann True, sonst None (False kann noch für andere Situation benutzt werden)
            if (robot.getTime() - initTime) * 1000.0 > time:
                return None
    def delayLoch(time:int):
        initTime = robot.getTime()
        while robot.step(timeStep) != -1:
            if (robot.getTime() - initTime) * 1000.0 > time:
                break
    def kästchen_x_Richtung() -> float:
        kästchen = 0.11
        return ((gps.getValues()[0]) / (kästchen))   # vorher: ((gps.getValues()[0]) -(startwertgpsx)) / (kästchen)

    def kästchen_z_Richtung() -> float:
        kästchen = 0.11 
        return ((gps.getValues()[2]) / (kästchen)) # vorher: ((gps.getValues()[2]) - (startwertgpsz)) / (kästchen)

class bewegen_ge:   # Class with Speed (0-100) from max-speed
    def drehe_rechts(v:int):
        wheel1.setVelocity((max_velocity/100) * v)
        wheel2.setVelocity((-max_velocity/100) * v)
    def drehe_links(v:int):
        wheel1.setVelocity((-max_velocity/100) * v)
        wheel2.setVelocity((max_velocity/100) * v)
    def fahre_vorwaerts(v:int):
        wheel1.setVelocity((max_velocity/100) * v)
        wheel2.setVelocity((max_velocity/100) * v)
    def fahre_zurueck(v:int):
        wheel1.setVelocity((-max_velocity/100) * v)
        wheel2.setVelocity((-max_velocity/100) * v)
    def fahre_links(v:int):
        wheel1.setVelocity((max_velocity/200) * v)
        wheel2.setVelocity((max_velocity/100) * v)
    def fahre_rechts(v:int):
        wheel1.setVelocity((max_velocity/100) * v)    
        wheel2.setVelocity((max_velocity/200) * v)
    def custom(v_rechts:int, v_links:int):  # -100 to 100
        wheel1.setVelocity((max_velocity/100) * v_links)    
        wheel2.setVelocity((max_velocity/100) * v_rechts)

class umfahren:
    def lochUmfahren():     #wird durch umfahren(r, g, b) ersetzt
       if usRechts_2.getValue() < usLinks_5.getValue():
          bewegen.stoppen()
          bewegen.fahre_zurueck()
          bewegen.neunzigGradDrehung_links_norm()
          bewegen.fahre_zuKoordinate_xRichtung_links()
          bewegen.neunzigGradDrehung_rechts_norm()
          print("fertig")
          bewegen.stoppen() 
          bewegen.fahre_zuKoordinate_zRichtung()
          print("fertig")
       elif usRechts_2.getValue() > usLinks_5.getValue():
          bewegen.stoppen()
          bewegen.fahre_zurueck()
          bewegen.neunzigGradDrehung_rechts_norm()
          bewegen.fahre_zuKoordinate_xRichtung_rechts()
          bewegen.neunzigGradDrehung_links_norm()
          print("fertig")
          bewegen.stoppen() 
          bewegen.fahre_zuKoordinate_zRichtung()
          print("fertig")
    def swamplandUmfahren():    #wird durch umfahren(r, g, b) ersetzt
        if  usRechts_2.getValue() < usLinks_5.getValue():
             bewegen.stoppen()
             bewegen.fahre_zurueck()
             bewegen.neunzigGradDrehung_links()
             if usVorneLinks_7.getValue() < 0.1:
                 while zonen.erkennen(r, g, b)==0:
                     bewegen.drehe_rechts()
                 while zonen.erkennen(r, g, b)==2:
                     bewegen.fahre_vorwaerts()
             else:
               bewegen.fahre_zuKoordinate_xRichtung_links()
               bewegen.kleineDrehung_rechts()
               bewegen.stoppen()
               bewegen.fahre_zuKoordinate_zRichtung()
        elif usRechts_2.getValue() > usLinks_5.getValue():
               bewegen.stoppen()
               bewegen.fahre_zurueck()
               bewegen.neunzigGradDrehung_rechts()
               if usVorneRechts_0.getValue() < 0.1:
                  while zonen.erkennen(r, g, b)==0:
                     bewegen.drehe_rechts()
                  while zonen.erkennen(r, g, b)==2:
                     bewegen.fahre_vorwaerts()
        else:
              bewegen.fahre_zuKoordinate_xRichtung_rechts()
              bewegen.kleineDrehung_links()
              bewegen.stoppen()
              bewegen.fahre_zuKoordinate_zRichtung()
        
class zonen:
    #0: keine zone, die man erkennen soll
    #1: Loch
    #2: Swampland
    #3: Blaue Flaeche, Verbindung Flaeche 1 und 2
    #4: Lilafarbene Flaeche, Verbindung Flaeche 2 und 3 
    #6: Rot Flaeche, Verbindung Flaeche 3 und 4 
    #7: Gruene Flaeche, Verbindung Flaeche 4 und 1 
    
              
    def erkennen(r, g, b) -> int:
        if (r >= 240 and r <= 255) and (g >= 240 and g <= 255) and (b >= 240 and b <= 255):
            return 0
        elif ((r < 50) and (g < 50) and (b < 50)):    # or ((r >= 90 and r <= 115) and (g >= 90 and g<= 115) and (b >= 90 and b <= 115))
            return 1
        elif (r >= 240 and r <= 248) and (g >= 220 and g <= 230) and (b >= 135 and b <= 145):
            return 2
        elif (r >= 70 and r <= 110) and (g >= 70 and g <= 110) and b >= 250:
            return 3
        elif (r >= 160 and r <= 195) and (g >= 30 and g <= 95) and (b >= 235 and b <= 255):
            return 4
        elif r >= 250 and (g >= 75 and g <= 225) and (b >= 75 and b <= 225):      #118=90
            return 6
        elif (r >= 35 and r <= 55) and ( g >= 250) and ( b >= 35 and b <= 55):
            return 7
        
   # 9: Abstand mindestens eine Feldlaenge
   # 1: Abstand zwischen einm halben Feld und einem Feld
   # 2: Abstand unter einem halben Feld
   #
   # return: rechts, links, vorne, 
    def ecke() -> 'list[int]':
        vorne, hinten, rechts, links = (0,) *4
        #Ausgabe von Werten rechts
        if (usRechts_2.getValue() >= 0.33 and usRechts_2.getValue() <= 0.82):
             rechts = 9
        elif (usRechts_2.getValue() >= 0.172 and usRechts_2.getValue() <= 0.32):
             rechts = 1
        elif (usRechts_2.getValue() >= 0.018 and usRechts_2.getValue() <= 0.171):
            rechts = 2
        else:
            rechts = 5
            #print("2:" + str(round(usRechts_2.getValue(), 2)))
        
        #Ausgabe von Werten links 
        if  (usLinks_5.getValue() >= 0.33 and usLinks_5.getValue() <= 0.85):
            links = 9
        elif (usLinks_5.getValue() >= 0.172 and usLinks_5.getValue() <= 0.32):
            links = 1
        elif (usLinks_5.getValue() >= 0.009 and usLinks_5.getValue() <= 0.171):
            links = 2
        else:
            links = 5
            #print("5:" + str(round(usLinks_5.getValue(), 2)))
 
         # Ausgabe von Werten hinten
        if (usHintenLinks_4.getValue() >= 0.418  and usHintenLinks_4.getValue() <= 0.8 or usHintenRechts_3.getValue() >= 0.412 and usHintenRechts_3.getValue() <= 0.8 ): 
               hinten = 9 
        elif (usHintenLinks_4.getValue() >= 0.21   and usHintenLinks_4.getValue() <= 0.417 or usHintenRechts_3.getValue() >= 0.205 and usHintenRechts_3.getValue() <= 0.411 ): 
                 hinten = 1 
        elif (usHintenLinks_4.getValue() >= 0.02  and usHintenLinks_4.getValue() <= 0.13 or usHintenRechts_3.getValue() >= 0.002 and usHintenRechts_3.getValue() <= 0.13 ):
                 hinten = 2
        else: 
               hinten = 5 
          #Ausgabe von Werten vorne 
        
        if (usVorneRechts_0.getValue() >= 0.174 and usVorneRechts_0.getValue() <= 0.31507 ) or ( usVorneLinks_7.getValue() >= 0.175 and usVorneLinks_7.getValue() <= 0.31507):
            vorne = 1 
        elif (usVorneRechts_0.getValue() >= 0.011 and usVorneRechts_0.getValue() <= 0.13 )  or ( usVorneLinks_7.getValue() >= 0.011 and usVorneLinks_7.getValue() <= 0.13):
            vorne = 2
        elif (usVorneRechts_0.getValue() >= 0.31508 and usVorneRechts_0.getValue() <= 0.85 ) or ( usVorneLinks_7.getValue() >= 0.31508 and usVorneLinks_7.getValue() <= 0.61536):
            vorne = 9
        else:
             vorne = 5
             print("0:" + str(round(usVorneRechts_0.getValue(), 2))) 
        return [rechts, links, vorne, hinten] #int( str(rechts) + str(links) + str(vorne))
 
    def printUmgebung(werte:list):
        umgebung: str = ""
        if werte[1] == 2 : umgebung += "|"
        if werte[2] == 2 : umgebung += "-"
        if werte[3] == 2 : umgebung += "_"
        if werte[0] == 2 : umgebung += "|"
        print ( umgebung)

    def schraegeEcke(s1: DistanceSensor, s2: DistanceSensor) -> bool:   # s1 = eigtl. näher; s2 = eigtl. weiter weg
        return s1.getValue() > s2.getValue() - 0.005 

    def umfahren(r, g, b)->int:
        if zonen.erkennen(r, g, b)==2:
            if zonen.ecke()==911 or zonen.ecke()==921:
                print("Linke Ecke")
                bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
                bewegen.neunzigGradDrehung_links_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
            elif zonen.ecke()==191 or zonen.ecke()==291:
                print("Rechte Ecke")
                bewegen.neunzigGradDrehung_links_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
                bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
            elif zonen.ecke()==111 or zonen.ecke()==211 or zonen.ecke()==121 or zonen.ecke()==191:
                print("Welt 2")
                bewegen.fahre_zurueck()
                bewegen.neunzigGradDrehung_links_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
            elif ((usVorneRechts_0.getValue() >= 0.0 and usVorneRechts_0.getValue() <= 0.35) and (usRechts_2.getValue() >= 0.35 and usRechts_2.getValue() <= 0.40) and (usHintenLinks_4.getValue() >= 0.5 and usHintenLinks_4.getValue() <= 0.6) and (usLinks_5.getValue() >= 0.05 and usLinks_5.getValue() <= 0.1)):
                print("swamp3")
                bewegen.fahre_vorwaerts()
                bewegen.delay(20)
                bewegen.neunzigGradDrehung_links_norm()
                bewegen.fahre_vorwaerts
                bewegen.delay(20)
            elif zonen.ecke()==999:
                print("Nirgendwo Ecke")
                bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
                bewegen.neunzigGradDrehung_links_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
        elif zonen.erkennen(r, g, b)==1:
            print("Immer noch Loch")
            if zonen.ecke()==911 or zonen.ecke()==921:
                print("Linke Ecke")
                bewegen.fahre_zurueck()
                bewegen.delay(100)
                bewegen.neunzigGradDrehung_rechts_norm()
                print("Drehung beendet")
                bewegen.fahreStrecke_vorwaerts(0.07)
                print("Vorwaerts gefahren")
                bewegen.neunzigGradDrehung_links_norm()
                print("Drehung bendet")
                bewegen.fahreStrecke_vorwaerts(0.07)
            elif zonen.ecke()==191 or zonen.ecke()==291:
                print("Rechte Ecke")
                bewegen.fahre_zurueck()
                bewegen.delay(100)
                bewegen.neunzigGradDrehung_links_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
                bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
            elif zonen.ecke()==111 or zonen.ecke()==211 or zonen.ecke()==121 or zonen.ecke()==191:
                print("Welt 2")
                bewegen.fahre_zurueck()
                bewegen.delay(100)
                bewegen.neunzigGradDrehung_links_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
                bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
            elif zonen.ecke()==999:
                print("Keine Ecke")
                bewegen.fahre_zurueck()
                bewegen.fahre_zurueck()
                bewegen.neunzigGradDrehung_links_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
                bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.fahreStrecke_vorwaerts(0.07)
            else:
                print("Keine Ecke wird erkannt")
        else:
            print("Keine Zone zu umfahren")
    def lochUmfahren():
        bewegen.stoppen()
        richtung = 0
        # 1: Drehung nach rechts
        # 2: Drehung nach links
        # 3: Drehung nach hinten

        # 8: Bild ist rechts
        # 7: Bild ist links

        maximumAnWandFahren:float = 0.025

        radUmdrehungen = 0
        radUmdrehungenNachDrehung = 0
        bildRechts = 0

        i = 0


        erstesDrehen = 0
        

        bewegen.fahre_zurueck()
        bewegen.delayLoch(20)
        print("zurueck gefahren")

        while robot.step(timeStep) != -1 and i < 3 and (zonen.ecke()!=222 or zonen.ecke()!=111):
            bewegen.stoppen()
            if zonen.ecke()[0] == 2 and zonen.ecke()[1] == 2 and i == 0:
                print("tunnel")
                bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.neunzigGradDrehung_rechts_norm()
                # bewegen.fahre_vorwaerts()
                # bewegen.delay(800)
                i = 500
            elif zonen.ecke()[0] == 2 and zonen.ecke()[1] == 2:
                print("ciao")
                break
            elif zonen.ecke()[0] == 2:   
                if erstesDrehen == 0:
                    erstesDrehen = 2
                elif zonen.ecke()[2] == 9:
                    print("rechts wand, aber vorne frei")
                    if i == 2:
                        break
                    bewegen.fahre_vorwaerts()
                    bewegen.delayLoch(20)
                    bewegen.neunzigGradDrehung_links_norm()
                    bewegen.fahre_vorwaerts()
                    bewegen.delayLoch(90)
                    break
                print("Wand rechts")
                radUmdrehungen = rotationsSensorRechts.getValue()
                # Noch nicht wieder eingebaut:
                # if collectImages:       # TODO: Wrong Movement in front of Sign 
                #     if cam.scanSide(cam_img_l, "l"):
                #         print("Sign")
                #         bewegen.stoppen()
                #         radUmdrehungenNachDrehung = rotationsSensorRechts.getValue()
                #         cam.scanImage()
                #         bewegen.zurueckAusrichten(radUmdrehungenNachDrehung, radUmdrehungen, 8)
                bewegen.fahre_zurueck()
                print("kein bild")
                bewegen.neunzigGradDrehung_links_norm()
                print("gedreht")
                #if zone.ecke()[3] != 2:
                 #   bewegen.fahre_vorwaerts()
                  #  bewegen.delay(500)
                   # print ("fertig ")
                    #break 

                richtung=2
                if usVorneRechts_0.getValue() < 1 and usHalbVorneRechts_1.getValue() < 0.3 and usRechts_2.getValue() < 0.35 and usLinks_5.getValue() > 0.45 and usVorneLinks_7.getValue() > 0.6:
                    print("haessliche Halbecke")
                    bewegen.drehe_links()
                    bewegen.delayLoch(10)
                    print("fertig gedreht")
                    if zonen.ecke()[2] != 9:
                        i = i + 1
                    else:
                        bewegen.fahre_vorwaerts()
                        bewegen.delayLoch(20)
                        i = 500
                        print("weg vom loch")
                else:
                        print("Ueberpruefung auf Swamp")
                        image = colorSensor.getImage()  
                        rot = colorSensor.imageGetRed(image, 1, 0, 0)
                        gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                        blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                        print ("rot: " + str(rot) + "gruen: " + str(gr) + "blau: " + str(blau))
                        if zonen.erkennen(rot, gr, blau) == 2:
                            print("Wir befinden uns in der Swamp")
                            j = 0
                            while j < 13:
                                j = j +1
                                print ("in der swamp, versuchen, vorwaerts fahren")
                                image = colorSensor.getImage()  
                                rot = colorSensor.imageGetRed(image, 1, 0, 0)
                                gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                                blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                                if zonen.erkennen(rot, gr, blau) == 1:
                                    print (" zone 1 "+ str(rot) + str(gr) + str(blau))
                                    break
                                elif  usLinks_5.getValue() < 0.1:
                                    print("zu nah an linker wand")
                                    print(str(zonen.ecke()[2]))
                                    while zonen.ecke()[2] == 2:
                                        bewegen.drehe_rechts()
                                        bewegen.delayLoch(5)
                                    print("zurueck gedreht, weier vorwaerts")
                           #elif zonen.ecke()[0] == 2:
                                print (" fahren vorwaerts ")
                                bewegen.fahre_vorwaerts()
                                bewegen.delayLoch(130)
                        else:
                            x = 0
                            while x < 13:
                                x = x +1
                            
                                image = colorSensor.getImage()  
                                rot = colorSensor.imageGetRed(image, 1, 0, 0)
                                gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                                blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                                print ("1101")
                                if zonen.erkennen(rot, gr, blau) == 1:
                                    print (" zone 1 "+ str(rot) + str(gr) + str(blau))
                                    break
                                elif zonen.ecke()[2] == 2:
                                    print("zu nah an vorne")
                                    while zonen.ecke()[2]== 2:
                                        bewegen.drehe_rechts()
                                        bewegen.delayLoch(5)
                                elif usLinks_5.getValue() < 0.1:
                                    print("zu nah an linker Wand")
                                    print(str(zonen.ecke()[2]))
                                    while zonen.ecke()[2] == 2:
                                        bewegen.drehe_rechts()
                                        bewegen.delayLoch(5)
                                    print("zurueck gedreht, weier vorwaerts")
                           #elif zonen.ecke()[0] == 2:
                                print (" zone 1 and 2 ")
                                bewegen.fahre_vorwaerts()
                                bewegen.delayLoch(50)
                            
                      
                        print("Gefahren")
                        i = i+1
                        print("i" + str(i))
                    

            elif zonen.ecke()[1] == 2:
                if erstesDrehen == 0:
                    erstesDrehen == 1
                elif zonen.ecke()[2] == 9 and i == 2:
                    print("wand links, aber vorne frei")
                    bewegen.fahre_vorwaerts()
                    bewegen.delayLoch(20)
                    bewegen.neunzigGradDrehung_rechts_norm()
                    bewegen.fahre_vorwaerts()
                    bewegen.delayLoch(90)
                    break
                radUmdrehungen = rotationsSensorRechts.getValue()
                print("Wand links")
                # if collectImages:       # TODO: Wrong Movement in front of Sign 
                #    if cam.scanSide(cam_img_r, "r"):
                #        print("Sign")
                #        bewegen.stoppen()
                #        radUmdrehungenNachDrehung = rotationsSensorRechts.getValue()
                #        cam.scanImage()
                #        bewegen.zurueckAusrichten(radUmdrehungenNachDrehung, radUmdrehungen, 7)
                bewegen.fahre_zurueck()
                print("kein bild")
                bewegen.neunzigGradDrehung_rechts_norm()
                print("Gedreht")
                richtung=1
                print("Ueberpruefung auf Swamp")
                image = colorSensor.getImage()  
                red = colorSensor.imageGetRed(image, 1, 0, 0)
                green = colorSensor.imageGetGreen(image, 1, 0, 0)
                blue = colorSensor.imageGetBlue(image, 1, 0, 0)
                if zonen.erkennen(red, green, blue) == 2:
                    print("Wir befinden uns in der Swamp")
                    j = 0
                    while j < 13:
                        j = j +1
                            
                        image = colorSensor.getImage()  
                        rot = colorSensor.imageGetRed(image, 1, 0, 0)
                        gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                        blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                        print ("in der swamp, versuchen, vorwaerts fahren")
                        if zonen.erkennen(rot, gr, blau) == 1:
                            print (" zone 1 "+ str(rot) + str(gr) + str(blau))
                            break
                        bewegen.fahre_vorwaerts()
                        bewegen.delayLoch(130)
                k = 0
                while k < 13:
                    k = k +1
                    image = colorSensor.getImage()  
                    rot = colorSensor.imageGetRed(image, 1, 0, 0)
                    gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                    blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                    if zonen.erkennen(rot, gr, blau) == 1:
                        print (" zone 1 and 1")
                        break
                    elif usRechts_2.getValue() < 0.1 and i == 2:
                        print("zu nah an rechter Wand")
                        print(str(zonen.ecke()[2]))
                        while zonen.ecke()[2] == 2:
                            bewegen.drehe_links()
                            bewegen.delayLoch(5)
                            print("zurueck gedreht, weier vorwaerts")
                    #elif zonen.ecke()[0] != 2:
                    #    print (" zone 1 and 2")
                    else:
                        print(" zone 1 and not 1 ")
                        bewegen.fahre_vorwaerts()
                        bewegen.delayLoch(102)
                print("Gefahren")
                i = i+1
                print("i" + str(i))
                """
                if zonen.schraegeEcke(usRechts_2, usHalbVorneRechts_1): # and zonen.ecke()[2] == 9:
                    bewegen.drehe_links()
                    while zonen.schraegeEcke(usRechts_2, usHalbVorneRechts_1):
                        robot.step(timeStep)
                    bewegen.delay(45)
                    """
            elif zonen.ecke()[2] == 2:
                    radUmdrehungen = rotationsSensorRechts.getValue()
                    print("Vorne Wand")
                    #  Noch nicht wieder eingbaut:
                    # if collectImages:       # TODO: Wrong Movement in front of Sign 
                    #    if cam.scanSide(cam_img_c, "c"):
                    #        print("Sign")
                    #        bewegen.stoppen()
                    #        radUmdrehungenNachDrehung = rotationsSensorRechts.getValue()
                    #        cam.scanImage()
                    #        bewegen.zurueckAusrichten(radUmdrehungenNachDrehung, radUmdrehungen, 7)
                    bewegen.fahre_vorwaerts()
                    bewegen.delayLoch(50)
                    break
            
            elif erstesDrehen == 1 and zonen.ecke()[0] == 2 and zonen.ecke()[2] == 2:
                print("ja, mal ausprobieren, ob das klappt")
                bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.neunzigGradDrehung_rechts_norm()
                i = 500
            elif erstesDrehen == 2 and zonen.ecke()[1] == 1 and zonen.ecke()[2] ==2:
                print("keine Ahnung, ob wir das jemals brauchen werden")
                bewegen.neunzigGradDrehung_rechts_norm()
                bewegen.neunzigGradDrehung_rechts_norm()
                i = 500
            else:
                if richtung==1 and i != 2:
                    bewegen.neunzigGradDrehung_links_norm()
                    print("vorher rechts, jz links")
                    richtung=2
                    l = 0
                    while l < 13:
                        l = l +1
                        image = colorSensor.getImage()  
                        rot = colorSensor.imageGetRed(image, 1, 0, 0)
                        gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                        blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                        if zonen.erkennen(rot, gr, blau) == 1:
                            print (" zone 1 and r1 ")
                            break
                        elif usLinks_5.getValue() < 0.1:
                            print("zu nah an linker Wand")
                            print(str(zonen.ecke()[2]))
                            while zonen.ecke()[2] == 2:
                                bewegen.drehe_rechts()
                                bewegen.delayLoch(5)
                                print("zurueck gedreht, weier vorwaerts")
                        else:
                            print (" zone 1 and not r1")
                            bewegen.fahre_vorwaerts()
                            bewegen.delayLoch(100)
                elif richtung == 1:
                    bewegen.neunzigGradDrehung_rechts_norm()
                    while zonen.ecke()[2] != 2:
                        bewegen.fahre_vorwaerts()
                        bewegen.delayLoch(5)
                    break
                if richtung==2 and i !=2:
                    bewegen.neunzigGradDrehung_rechts_norm()
                    print("vorher links, jz rehcts")
                    richtung=1
                    o = 0
                    while o < 13:
                        o = o +1
                        image = colorSensor.getImage()  
                        rot = colorSensor.imageGetRed(image, 1, 0, 0)
                        gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                        blau = colorSensor.imageGetBlue(image, 1, 0, 0)

                        if zonen.erkennen(rot, gr, blau) == 1:
                            print ("zone 1 and r2 ")
                            break
                        elif usRechts_2.getValue() < 0.1:
                            print("zu nah an rechter Wand")
                            print(str(zonen.ecke()[2]))
                            while zonen.ecke()[2] == 2:
                                bewegen.drehe_links()
                                bewegen.delayLoch(5)
                                print("zurueck gedreht, weier vorwaerts")
                        else:
                            print (" not zone 1 , r2")
                            bewegen.fahre_vorwaerts()
                            bewegen.delayLoch(100)
                if richtung==0:
                    bewegen.neunzigGradDrehung_links_norm()
                    if erstesDrehen == 0:
                        erstesDrehen= 2
                    print("vorher nichts, jz links")
                    richtung=2
                    image = colorSensor.getImage()  
                    rot = colorSensor.imageGetRed(image, 1, 0, 0)
                    gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                    blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                    if zonen.erkennen(rot, gr, blau) == 2:
                            j = 0
                            while j < 13:
                                j = j +1
                            
                                image = colorSensor.getImage()  
                                rot = colorSensor.imageGetRed(image, 1, 0, 0)
                                gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                                blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                                print ("in der swamp, versuchen, vorwaerts fahren")
                                if zonen.erkennen(rot, gr, blau) == 1:
                                    print (" zone 1 "+ str(rot) + str(gr) + str(blau))
                                    break
                                elif usLinks_5.getValue() < 0.1:
                                    print("zu nah an linker Wand")
                                    print(str(zonen.ecke()[2]))
                                    while zonen.ecke()[2] == 2:
                                        bewegen.drehe_rechts()
                                        bewegen.delayLoch(5)
                                    print("zurueck gedreht, weier vorwaerts")
                           #elif zonen.ecke()[0] == 2:
                                print (" fahren vorwaerts ")
                                bewegen.fahre_vorwaerts()
                                bewegen.delayLoch(130)
                    p = 0
                    while p < 13:
                        p = p +1
                        image = colorSensor.getImage()  
                        rot = colorSensor.imageGetRed(image, 1, 0, 0)
                        gr = colorSensor.imageGetGreen(image, 1, 0, 0)
                        blau = colorSensor.imageGetBlue(image, 1, 0, 0)
                        if zonen.erkennen(rot, gr, blau) == 1:
                            print("zone 1 anf r0 " )
                            break
                        elif usLinks_5.getValue() < 0.1:
                                    print("zu nah an linker Wand")
                                    print(str(zonen.ecke()[2]))
                                    while zonen.ecke()[2] == 2:
                                        bewegen.drehe_rechts()
                                        bewegen.delayLoch(5)
                                    print("zurueck gedreht, weier vorwaerts")
                        else:
                            print("not zone 1 and r0 ")
                            bewegen.fahre_vorwaerts()
                            bewegen.delayLoch(130)
                i = i + 1
                print("i" +str(i))
           
        print("raus aus lochumfahren")



class erkennen:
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
            print("Dimensions!!!")
            robot.step(timeStep)
            return None     # Error - Dimensions wrong
    
    def crop_center(img:np.ndarray) -> np.ndarray:
        return erkennen().crop_pos(img, 32, 20)
    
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
            img_new:np.ndarray = erkennen.crop_center(img)
        elif side == "c":
            img_new:np.ndarray = erkennen.crop_center(img)
        elif side == "l":
            img_new:np.ndarray = erkennen.crop_center(img)
        else:
            print("Missing or wrong parameter for scanWhite(); side:str")
        return self.scanWhite(img_new)
    
    def scanWhite(self, img_new:np.ndarray) -> bool:
        #print(img_new [0, 0])         ## Debugging / testing
        b, g, r, a = img_new[0, 0]
        if (b > 200) and (g > 200) and (r > 200):
            return True
        return False
    
    def scanColor(self, img_new:np.ndarray) -> str:    #(schwarz) / rot / gelb / white
        print(img_new [0, 0])         ## Debugging / testing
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

        print( "Links:" + str(zonen.ecke()[1]))
        print("Rechts:" + str(zonen.ecke()[0]))
        # zonen.ecke kleiner halb Feld (2) oder kleiner ein Feld (1,2)
        if zonen.ecke()[2] == 2:             #usVorneRechts_0.getValue() < 0.2: # or True:
            if debug: print("Überprüfe Vorne")
            bildR:list[int] == self.checkImg(img_c)
        if zonen.ecke()[1] == 2:             #usHalbVorneLinks_6.getValue() < 0.7:
            if debug: print("Überprüfe Links")
            bildL:list[int] = self.checkImg(img_l)
        if zonen.ecke()[0] == 2:             #usHalbVorneRechts_1.getValue() < 0.7 and usVorneRechts_0.getValue() < 0.2:
            if debug: print("Überprüfe Rechts")
            bildR:list[int] = self.checkImg(img_r)
        
        waende:list = zonen.ecke()  # [rechts, links, vorne]
        
        if len(bildC) > 5 and waende[2] == 2:       # != 9
            bild = ["c", str(bildC[0]), str(bildC[1]), str(bildC[2]), str(bildC[3]), str(bildC[4]), str(bildC[5])]
        if len(bildL) > 5 and waende[1] == 2:
            bild = ["l", str(bildL[0]), str(bildL[1]), str(bildL[2]), str(bildL[3]), str(bildL[4]), str(bildL[5])]
        if len(bildR) > 5 and waende[0] == 2:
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
        if saveImages:
            cv2.imwrite(imagePath + "grayscale.png", img)
        img, thresh = cv2.threshold(img, 120, 255, cv2.THRESH_BINARY_INV) # Inverse threshold image (0-80 -> white; 80-255 -> black)
        contours, hierarchy = cv2.findContours(thresh, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE) # Find all shapes within thresholded image
        if debug:                     #120 -255                      #cv2.CHAIN_APPROX_NONE  #SIMPLE
            print(len(contours)) #gibt wieder wie oft wir auf ein Bild prüfen  
        if saveImages:
            cam_r.saveImage(imagePath + ".png", 100)
            cv2.drawContours(or_img, contours, -1, (0, 255, 0), 3)  # Erst einzeichnen und dann als Bild speichern (Vergleichsbild zu Image.png)
            cv2.imwrite(imagePath + "_contours.png", or_img)
            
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
                    
                colours:list = self.countColour(o2_img)
                print("Farben auf Kamera: " + str(colours))
                if colours == [0,0,0,0]: return ""
                
                timeNew = com.timeLeft
                return [x, y, w, h, contArea, ratio]
            else:
                if debug:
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
        '''
        teil_a:(teil | None) = karte.getTeil(int(bewegen.kästchen_x_Richtung()), int(bewegen.kästchen_z_Richtung()))
        if (teil_a == None): 
            print("Koordinate unbekannt!!!")
        else:
            if teil_a.victims != "":     
                return ""
        '''
        if cam_c: 
            img_c = self.getImage(cam_c)
            abst = self.abstand_c(img_c) 
        if cam_l: 
            img_l = self.getImage(cam_l)
            abst = self.abstand_l(img_l)
        if cam_r:
            img_r = self.getImage(cam_r)
            abst = self.abstand_r(img_r)

        if debug: print(abst)
        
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
        
        if (count_black == 0 and count_white == 0 and count_red == 0 and count_orange == 0):
            return ""   # Keine Pixel erkannt. Wahrscheinlich von Wand weggedreht

            ## TODO TODO TODO
            ##      Hier noch die anderen Kameras auf Farbe testen
            ## TODO TODO TODO
        
        # Wenn nicht Rechteck an Farbe erkennen
        if debug: print("F, P, C, O")
        if saveImages: cam_c.saveImage(imagePath + "_red.png", 1)
    
        
        if (int(count_orange) > 5):
            com.sendPos("O")
        elif (int(count_red) > 5):
            com.sendPos("F")
        elif (800 < int(count_white) < 980) and (300 < int(count_black) < 450):
            com.sendPos("H")
        elif ( 900 < int(count_white) < 1000) and (450 < int(count_black) < 550):
            com.sendPos("U") 
        elif (900 < int(count_white)) and (370 < int(count_black) < 480):
            com.sendPos("S")
        elif (int(count_black) >= int(count_white)) and count_white > 10 and count_black > 20:
            com.sendPos("C")
        elif (int(count_black) < 100) and (int(count_white < 350)) :
            com.sendPos("P") 
        elif (int(count_orange == 0)) and (int(count_red == 0)) and (int(count_black < 100)) and (int(count_white < 400)) : 
            com.sendPos("P")
        else: 
            print("Nicht erkennbar")

        if count_white > 0 and count_black > 0:
            print("Verhältnis: " + str(int(count_white) / int(count_black) ))
        
        try:
            img_c:np.ndarray = np.frombuffer(cam_c.getImage(), np.uint8).reshape((cam_c.getHeight(), cam_c.getWidth(), 4))
            data:list = self.checkImg(img_c)

            if len(data) < 3:
                return ""
                                   #     y   :   y    +    h    /2     x   :   x    +    w    /2        -> Obere linke Ecke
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
        bewegen.stoppen()
        bewegen.delay(30)
        
        if img_side == "c": 
            colours:list = self.countColour(self.getImage(cam_c))
            img_c = self.getImage(cam_c)
            print("Farben auf Kamera 'C': " + str(colours))
        
            robot.step(timeStep)
            bewegen.delay(1000)
            if(not self.scanSide(img_c, "c")):         # Wenn nicht 1px weiß in der Mitte
                #das Bewegen raus und schauen,dass das mithilfe der Lidarwerten vergleichen
                if self.scanWhite(self.crop_pos(img_c, 6, 20)):      # Weiß links mitte
                    #bewegen.drehe_links()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_c, "c") and j < 41:
                        img_c = self.getImage(cam_c)
                        j += 1
                elif self.scanWhite(self.crop_pos(img_c, 60, 20)):    # Weiß rechts mitte
                    #bewegen.drehe_rechts()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_c, "c") and j < 41:
                        img_c = self.getImage(cam_c)
                        j += 1

            bewegen.stoppen()
            robot.step(timeStep)
            bewegen.delay(2000)
        
            sign:str = self.getsign(colours)
            if (sign != ""):
              com.send(sign)

            bewegen.fahre_vorwaerts()
            bewegen.delay(500)

        if img_side == "r": 
            colours:list = self.countColour(self.getImage(cam_r))
            img_r = self.getImage(cam_r)
            print("Farben auf Kamera 'R': " + str(colours))
        
            robot.step(timeStep)
            bewegen.delay(1000)
            if(not self.scanSide(img_r, "r")):         # Wenn nicht 1px weiß in der Mitte
                # das Bewegen raus und schauen, dass das mithilfe der Lidarwerte vergleicht
                if self.scanWhite(self.crop_pos(img_r, 6, 20)):      # Weiß links mitte
                    #bewegen.drehe_links()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_r, "r") and j < 41:
                        img_c = self.getImage(cam_r)
                        j += 1
                elif self.scanWhite(self.crop_pos(img_r, 60, 20)):    # Weiß rechts mitte
                    #bewegen.drehe_rechts()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_r, "r") and j < 41:
                        img_r = self.getImage(cam_r)
                        j += 1

            bewegen.stoppen()
            robot.step(timeStep)
            bewegen.delay(2000)
        
            sign:str = self.getsign(colours)
            if (sign != ""):
              com.send(sign)

            bewegen.fahre_vorwaerts()
            bewegen.delay(500)

        if img_side == "l": 
            colours:list = self.countColour(self.getImage(cam_l))
            img_l = self.getImage(cam_l)
            print("Farben auf Kamera 'C': " + str(colours))
        
            robot.step(timeStep)
            bewegen.delay(1000)
            if(not self.scanSide(img_l, "l")):         # Wenn nicht 1px weiß in der Mitte
                # das Bewegen raus und schauen, dass das mithilfe der Lidarwerte vergleicht
                if self.scanWhite(self.crop_pos(img_l, 6, 20)):      # Weiß links mitte
                    #bewegen.drehe_links()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_l, "l") and j < 41:
                        img_c = self.getImage(cam_l)
                        j += 1
                elif self.scanWhite(self.crop_pos(img_l, 60, 20)):    # Weiß rechts mitte
                    #bewegen.drehe_rechts()
                    j = 0
                    while robot.step(timeStep) == 0 and not self.scanSide(img_l, "l") and j < 41:
                        img_l = self.getImage(cam_l)
                        j += 1

            bewegen.stoppen()
            robot.step(timeStep)
            bewegen.delay(2000)
        
            sign:str = self.getsign(colours)
            if (sign != ""):
              com.send(sign)
            
            bewegen.fahre_vorwaerts()
            bewegen.delay(500)
        

        timeNew = com.timeLeft

class teil: 
    x:int = 0
    y:int = 0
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

    def __init__(self, x:int, y:int) -> None:
        self.x = x
        self.y = y

    def __eq__(self, __o: object) -> bool:
        try:
            #__o:teil = __o
            #print("Vergleiche: " + str(self.x) + ":" + str(self.y) + " - " + str(__o.x) + ":" + str(__o.y))
            return (self.x, self.y) == (__o.x, __o.y)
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
        self.letztesX = int(bewegen.kästchen_x_Richtung())
        print(self.letztesX)    
        self.letztesY = int(bewegen.kästchen_z_Richtung())
        print(self.letztesY)
        self.kleinstesX = int(bewegen.kästchen_x_Richtung())    
        self.kleinstesY = int(bewegen.kästchen_z_Richtung())
        self.groeßtesX = int(bewegen.kästchen_x_Richtung())    
        self.groeßtesY = int(bewegen.kästchen_z_Richtung())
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
    
    def ueberpruefeFeld(self, x:float, y:float):
        print("Checking Position: " + str(int(x)) + " - " + str(int(y)))
        # startDrehung = rotationsSensorRechts.getValue()
        if(int(x) == self.letztesX and int(y) == self.letztesY):
            return

        if(teil(int(x), int(y)) in self.tiles):
            #print("Schon in der Tiles-Liste")
            return 
        self.neuesTeil(False)

        # Damit auch bei bekannten Feldern die Variablen noch stimmen?
        self.letztesX:int = int(bewegen.kästchen_x_Richtung())    
        self.letztesY:int = int(bewegen.kästchen_z_Richtung())
        
        
        # drehe einmal im Kreis (in der Mitte des Feldes)
    
    def lochHinzufügen(self):
        #Richtung usw. Loch ist immer ein Feld vor dem Roboter
        # Vielleicht etwas schwer zu bestimmen
        pass

    def neuesTeil(self, startingTile: bool):   
        #bewegen.fahre_vorwaerts()
        #if bewegen.delay(500):
        #    return

        print(str(int(bewegen.kästchen_x_Richtung())) + " - " + str(int(bewegen.kästchen_z_Richtung())) + " wurde erkannt")
        richtung:int = self.richtung(int(bewegen.kästchen_x_Richtung()),  int(bewegen.kästchen_z_Richtung()))
        self.letztesX:int = int(bewegen.kästchen_x_Richtung())    
        self.letztesY:int = int(bewegen.kästchen_z_Richtung())
        tile = teil(self.letztesX, self.letztesY)
        if tile in self.tiles:  
            return None
        self.tiles.append(tile)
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
                    
            # Bilder sind auch richtungsabhängig
        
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
        
        if tile.x > self.groeßtesX:
            self.groeßtesX = tile.x
        if tile.x < self.kleinstesX:
            self.kleinstesX = tile.x
        if tile.y < self.kleinstesY:
            self.kleinstesY = tile.y
        if tile.y > self.groeßtesY:
            self.groeßtesY = tile.y
        
        """
        for i in range(3):
            bewegen.neunzigGradDrehung_rechts()
        
        """
        #bewegen.fahre_zurueck()
        #bewegen.delay(500)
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
                if(self.timeLeft <= endGameTime):
                    self.onGameEnd()
                if(self.timeLeft <= (self.maxTime / 3) *2 and not allowZone2):
                    allowZone2 = True
                if(self.timeLeft <= (self.maxTime / 3) and allowZone2 and not allowZone3):
                    allowZone3 = True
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
        karte.uebersetzung()
        if saveMap: karte.speichern(karte.map)
        self.sendMap(karte.map)
        self.mapSend = True
        self.sendEnd()
        robot.step(timeStep)
        pass
        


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
cam = erkennen()
com = comunication()
karte:map = map()


#bewegen.delay(1000)
#bewegen.neunzigGradDrehung_rechts()
#bewegen.delay(10000)
timeNew = com.timeLeft
counter:int = 0
while robot.step(timeStep) != -1:
    # Main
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

    if debug: print("Farbwerte: " + str(r) + str(g) + str(b) + "ZONE:  " + str(zonen.erkennen(r, g, b)))
    print("timeLeft: " + str(timeLeft) + " timeNew: " + str(timeNew))
    print("Ergebnis: " + str(timeNew- timeLeft))
    print("Kaestchen X: " + str(int(bewegen.kästchen_x_Richtung())) + " Kaestchen Y: " + str(int(bewegen.kästchen_z_Richtung())))
    print(round(usVorneRechts_0.getValue(), 2),round(usHalbVorneRechts_1.getValue(), 2),round(usRechts_2.getValue(), 2),round(usHintenRechts_3.getValue(), 2), round(usHintenLinks_4.getValue(), 2),  round(usLinks_5.getValue(), 2),round(usHalbVorneLinks_6.getValue(), 2),round(usVorneLinks_7.getValue(), 2))

   # print("vr:" + (usVorneRechts_0) + " hvr:" + (usHalbVorneRechts_1) + " r:" + str(usRechts_2) + " hr:" + (usHintenRechts_3) + "hl"+ (usHintenLinks_4) + "l" + str(usLinks_5) + "hvl" + str(usHalbVorneLinks_6) + "vl" + str(usVorneLinks_7)  )

    com.receive()
    com.sendGameInfo()

    if (timeNew - timeLeft >= 10) and robot.step(timeStep) != 1 and ((teil_a != None and teil_a.anzahl < 3) or teil_a == None):
        if teil_a != None:
            teil_a.anzahl += 1
            print("anzahl ueberschritten")
        bewegen.stoppen()
        bewegen.fahre_zurueck()
        bewegen.delay(50)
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
    '''
    if teil_a != None:
        if teil_a.besuche > 6 and zonen.ecke()[0] == 2 and zonen.ecke()[1] == 2:
            bewegen.neunzigGradDrehung_rechts_norm()
            #bewegen.neunzigGradDrehung_rechts_norm()
            bewegen.stoppen()
            teil_a.besuche = 3
        elif teil_a.besuche > 7 and zonen.ecke()[0] == 2 and zonen.ecke()[1] == 2:
            bewegen.neunzigGradDrehung_links_norm()
            bewegen.stoppen()
            i:int = 0
            while(usVorneLinks_7 > 0.08 and i < 20):
                bewegen.fahre_vorwaerts()
                bewegen.delay(100)
                i += 1
            teil_a.besuche = 3
    '''
    letztesX = bewegen.kästchen_x_Richtung()
    letztesY = bewegen.kästchen_z_Richtung()
    zonen.printUmgebung(zonen.ecke())
    karte.ueberpruefeFeld(letztesX, letztesY)   # Weder runden noch verschieben an dieser Stelle


    # if timeLeft < 320 and connectTileFound()[1] == False and connectTileFound()[5] == False:


    if debug:
        if zonen.erkennen(r,g,b) == None:   
            print(str(r) + str(g) + str(b))
        #print("Position X: " + str(int(bewegen.kästchen_x_Richtung())) + "; Position Z: " + str(int(bewegen.kästchen_z_Richtung())))
        #print("Umgebung: " + str(zonen.ecke()))
        #print("letztesY: " + str(letztesY) + "letztesX: " + str(letztesX) + str(gpsX) + str(gpsY))
        print(round(usVorneRechts_0.getValue(), 2),round(usHalbVorneRechts_1.getValue(), 2),round(usRechts_2.getValue(), 2),round(usHintenRechts_3.getValue(), 2), round(usHintenLinks_4.getValue(), 2),  round(usLinks_5.getValue(), 2),round(usHalbVorneLinks_6.getValue(), 2),round(usVorneLinks_7.getValue(), 2))
    '''
    if collectImages:   
        if (teil_a == None): # or teil_b == None):
            print("Koordinate unbekannt!!!")
        else:
            if teil_a.victims == "" and teil_a.besuche <= 3: # and teil_b.victims == "":    
                img_side = cam.check()
                if img_side != "":  # and debug:
                    teil_a.besuche += 1
                    print("Bild gefunden auf Seite: " +str(img_side))
                    timeNew = com.timeLeft
            elif debug: print("Bereits Bild an dieser Stelle gefunden: " + str(teil_a.victims) + ":" + str(teil_a.besuche)) # Doch mit Punkten arbeiten?
    '''
    if collectImages:
        img_side = cam.check()
    
    if fahren:
        zone = zonen.erkennen(r,g,b)

        if zone == 1:
            print("Loch")
            karte.lochHinzufügen()
            zonen.lochUmfahren()
        elif zone == 6:
            print("Raum 4")
            zonen.lochUmfahren()
        elif zone == 7: 
            print ("Raum 4")
            zonen.lochUmfahren()
        elif zone == 3 and not allowZone2: 
            print ("Raum 2")
            allowZone2 = True
            zonen.lochUmfahren()
        elif zone == 4 and not allowZone3:
            allowZone3 = True
            allowZone2 = False 
            print ("Raum 3")
            zonen.lochUmfahren()
        elif zone == 4 and allowZone3 and not allowZone2:
            allowZone2 = True

        #elif zone == 2:
         #   print("Swamp")
          #  zonen.umfahren(r, g, b)
        elif usRechts_2.getValue() > 0.1: 
            bewegen.drehe_rechts()          # TODO: Not more dann 2 rotations
        elif usRechts_2.getValue() < 0.08 and usVorneLinks_7.getValue() > 0.9 :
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
            #letztesX = bewegen.kästchen_x_Richtung()
            #letztesY = bewegen.kästchen_z_Richtung()
            #print("letzte Werte " + str(letztesX) + str(letztesY))
    else:       # Testing:
        bewegen.stoppen()
