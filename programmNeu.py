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
lidarFeldlaenge = 0.153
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
#gyro:Gyro = robot.getDevice("gyro")

# inertial_unit = robot.getDevice("inertial_unit")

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

# inertial_unit.enable(timeStep)
class erkennen:
    rangeImage = lidar.getRangeImage();
    # 9: Abstand mindestens eine Feldlaenge
    # 1: Abstand zwischen einm halben Feld und einem Feld
    # 2: Abstand unter einem halben Feld
    
    # return: rechts, links, vorne, 
    def ecke() -> 'list[int]':

        vorne, hinten, rechts, links = (0,) *4
        #Ausgabe von Werten rechts
        if ((round(rangeImage[1280] ,3)) >= 0.154):
            rechts = 9 
        elif ((round(rangeImage[1280] ,3)) >= 0.0981  and  (round(rangeImage[1280] ,3)) <= 0.153):
            rechts = 1 
        elif ((round(rangeImage[1280] ,3)) <= 0.098):
            rechts = 2
        else: 
            rechts = 5 
        
        #Ausgabe von Werten links
        if ((round(rangeImage[1024] ,3)) >=  0.154):
            links = 9 
        elif ((round(rangeImage[1024] ,3)) >= 0.0981 and  (round(rangeImage[1024] ,3)) <= 0.153):
            links = 1 
        elif ((round(rangeImage[1024] ,3)) <= 0.098):
            links = 2
        else: 
            links = 5 
        
        #Ausgabe von Werten vorne 
        if ((round(rangeImage[1152] ,3)) >= 0.154):
            vorne = 9 
        elif ((round(rangeImage[1152] ,3)) >= 0.0981 and  (round(rangeImage[1152] ,3)) <= 0.153):
            vorne = 1 
        elif ((round(rangeImage[1152] ,3)) <= 0.098):
            vorne = 2
        else: 
            vorne = 5 
        
        #Ausgabe von Werten hinten
        if ((round(rangeImage[1408] ,3)) >=  0.154):
            hinten = 9 
        elif ((round(rangeImage[1408] ,3)) >= 0.0981 and  (round(rangeImage[1408] ,3)) <= 0.153):
            hinten = 1 
        elif ((round(rangeImage[1408] ,3)) <= 0.098):
            hinten = 2
        else: 
            hinten = 5 
        return [rechts, links, vorne, hinten]
class zonen:
    #0: keine zone, die man erkennen soll
    #1: Loch
    #2: Swampland
    #3: Blaue Flaeche, Verbindung Flaeche 1 und 2
    #4: Lilafarbene Flaeche, Verbindung Flaeche 2 und 3 
    #6: Rot Flaeche, Verbindung Flaeche 3 und 4 
    #7: Gruene Flaeche, Verbindung Flaeche 4 und 1 
    
              
    def erkennen(r, g, b) -> int:
        if (r >= 180 and r <= 255) and (g >= 180 and g <= 255) and (b >= 180 and b <= 255):
            return 0
        elif ((r < 50) and (g < 50) and (b < 50)):    # or ((r >= 90 and r <= 115) and (g >= 90 and g<= 115) and (b >= 90 and b <= 115))
            return 1
        elif (r >= 190 and r <= 225) and (g >= 160 and g <= 190) and (b >= 90 and b <= 115):
            return 2
        elif (r >= 50 and r <= 80) and (g >= 50 and g <= 80) and (b >= 245 and b <= 255):
            return 3
        elif (r >= 130 and r <= 160) and (g >= 50 and g <= 90) and (b >= 210 and b <= 255):
            return 4
        elif r >= 245 and (g >= 50 and g <= 100) and (b >= 50 and b <= 100):      #118=90
            return 6
        elif (r >= 30 and r <= 55) and ( g >= 240) and ( b >= 30 and b <= 55):
            return 7
                  
    def lochVorUns() -> bool:
        return (round(usVorne.getValue().equals(1)))
    
class bewegen: 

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
    def fahre_links():
        wheel1.setVelocity(3.0)
        wheel2.setVelocity(6.0)
    def fahre_rechts():
        wheel1.setVelocity(6.0)    
        wheel2.setVelocity(3.0)

    """
    def neunzigGradDrehung_rechts():
        startwertlinks = rotationsSensorRechts.getValue() 
        print("Start: " + str(startwertlinks))
        print("Stop: " + str(startwertlinks + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi))
        while rotationsSensorRechts.getValue() < (startwertlinks + ((math.pi*71)/4)/(math.pi*(20.5)*2)*2*math.pi) and robot.step(timeStep) != -1:
            robot.step(timeStep)
            print ("rotation:"  + str(rotationsSensorRechts.getValue()) + "\tts:" + str(robot.step(timeStep))) 
            bewegen.drehe_rechts()
    """            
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
        startwert = rotationsSensorRechts.getValue() 
        anzahl = 0
        while rotationsSensorRechts.getValue() < (startwert + math.pi/2 + math.pi/6) and robot.step(timeStep) != -1:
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
        abstand = -1
        while bewegen.kästchen_x_Richtung() > (startwertgpsx4 + (abstand)) and robot.step(timeStep) != -1 : 
            if bewegen.kästchen_z_Richtung() > startwertgpsz4:
               bewegen.fahre_rechts()
            elif bewegen.kästchen_z_Richtung() < startwertgpsz4:
               bewegen.fahre_links()
            elif bewegen.kästchen_z_Richtung() == startwertgpsz4:
               bewegen.fahre_vorwaerts()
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
              
    def fahre_zuKoordinate_xRichtung_rechts():      # faehrt ein Feld nach rechts auf x Achse
        startwertgpsx3 = bewegen.kästchen_x_Richtung()
        startwertgpsz3 = bewegen.kästchen_z_Richtung()
        abstand = 1
        print("Dear darling")
        print("startwertX: " + str(startwertgpsx3) + " ich wil dahin: " + str(startwertgpsx3 + (abstand)))
        while bewegen.kästchen_x_Richtung() < (startwertgpsx3 + (abstand)) and robot.step(timeStep) != -1 : 
            if bewegen.kästchen_z_Richtung() > startwertgpsz3:
               bewegen.fahre_rechts()
               print("please excuse my writing")
            elif bewegen.kästchen_z_Richtung() < startwertgpsz3:
               bewegen.fahre_links()
               print("i cant stop my hands from shaking")
            elif bewegen.kästchen_z_Richtung() == startwertgpsz3:
               bewegen.fahre_vorwaerts()
               print("i miss you")
    def fahreStrecke_vorwaerts(strecke:float, pruefeZonen:bool, pruefeBilder:bool):
        durchmesser:float = 0.0205 /2
        startwert = rotationsSensorLinks.getValue()
        bewegen.fahre_vorwaerts()
        print("Startwert: " + str(startwert))  
        print("Zielwert: " + str( startwert +  ((strecke / ( durchmesser * math.pi ) ) *2 )))
        
        while robot.step(timeStep) == 0 and rotationsSensorLinks.getValue() < ( startwert +  ((strecke / ( durchmesser * math.pi ) ) *2 )):     
            print ("rotation:"  + str(round(rotationsSensorLinks.getValue(), 2)))
            if pruefeZonen == True: 
                if zonen.lochVorUns:
                    print("Noch ein Loch")
                    break
            #elif pruefeBilder == True and collectImages:
            #    if cam.scanSide(cam_img_r, "r"):
            #        print("Sign")
            #        bewegen.stoppen()
            #        cam.scanImage()

            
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
            #if zonen.erkennen(r,g,b) == 1:
            #    print("Loch während der Fahrt gefunden!")
            #    zonen.lochUmfahren()
            #    return True # Wenn Loch dann True, sonst None (False kann noch für andere Situation benutzt werden)
            if (robot.getTime() - initTime) * 1000.0 > time:
                return None
    def delayLoch(time:int):
        initTime = robot.getTime()
        while robot.step(timeStep) != -1:
            if (robot.getTime() - initTime) * 1000.0 > time:
                break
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
        if case == 0:   
            if erkennen.ecke()[0] != 9 and erkennen.ecke()[1] == 9:
               self.groeßeRaumAktuell = self.groeßeRaumAktuell + (round(rangeImage[1024], 3) / lidarFeldlaenge) 
               if richtung == 10 or richtung == -10:  # -> z gleich, x hat sich geaendert?
                   c = (round(rangeImage[1024], 3) / lidarFeldlaenge)
                   for i in c:   
                       if i != 0:                              
                           teil = teil(jetztX - i, jetztZ)
                           self.geseheneTiles.append(teil)
            
               elif richtung == 20 or richtung == -20:    #-> x gleich, z hat sich geaendert?
                   c = (round(rangeImage[1024], 3) / lidarFeldlaenge)
                   for i in c:
                       if i != 0:
                           teil = teil(jetztX, jetztZ + i)
                           self.geseheneTiles.append(teil)
            
            elif erkennen.ecke()[1] != 9 and erkennen.ecke()[0] == 9:
               self.groeßeRaumAktuell = self.groeßeRaumAktuell + (round(rangeImage[1280], 3) / lidarFeldlaenge) 
               if richtung == 10 or richtung == -10:   
                   c = (round(rangeImage[1280], 3) / lidarFeldlaenge)
                   for i in c:
                       if i != 0:
                           teil = teil(jetztX + i, jetztZ)
                           self.geseheneTiles.append(teil)
            
               elif richtung == 20 or richtung == -20:    
                   c = (round(rangeImage[1280], 3) / lidarFeldlaenge)
                   for i in c:
                       if i != 0:
                        teil = teil(jetztX, jetztZ + i)
                        self.geseheneTiles.append(teil)
            
            elif erkennen.ecke()[0] == 9 and erkennen.ecke()[1] == 9:
               self.groeßeRaumAktuell = self.groeßeRaumAktuell + ((round(rangeImage[1024], 3) / lidarFeldlaenge) + (round(rangeImage[1280], 3) / lidarFeldlaenge)) 
               if richtung == 10 or richtung == -10:
                    c = (round(rangeImage[1024], 3) / lidarFeldlaenge) 
                    for i in c:
                        if i != 0:
                            teil = teil(jetztX - i, jetztZ)
                            self.geseheneTiles.append(teil)
                    d = (round(rangeImage[1280], 3) / lidarFeldlaenge)
                    for i in d:
                        if i != 0:
                            teil = teil(jetztX + i, jetztZ)
                            self.geseheneTiles.append(teil)
        
        elif case == 1:
            
            teil = teil(jetztX, jetztZ)
            if teil not in self.geseheneTiles:
                self.groeßeRaumAktuell  += 1
            if erkennen.ecke()[0] != 9 and erkennen.ecke()[1] == 9:
                if richtung == 10:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil((jetztX - i + 1), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
    
                if richtung == - 10:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil((jetztX + i + 1), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
               
                if richtung == 20:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil(jetztX, jetztZ - (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                if richtung == - 20:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil(jetztX, jetztZ + (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
           
            if erkennen.ecke()[1] != 9 and erkennen.ecke()[0] == 9:
                if richtung == 10:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil((jetztX + i + 1), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
    
                if richtung == - 10:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil((jetztX - i + 1), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
               
                if richtung == 20:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil(jetztX, jetztZ + (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                if richtung == - 20:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil(jetztX, jetztZ - (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
            
            if erkennen.ecke()[1] == 9 and erkennen.ecke()[0] == 9:
                if richtung == 10:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    e = round(rangeImage[1280], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil((jetztX - (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                    for i in e:
                        hilfsteil = teil((jetztX + (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
    
                if richtung == - 10:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    e = round(rangeImage[1280], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil((jetztX + (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                    for i in e:
                        hilfsteil = teil((jetztX - (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
               
                if richtung == 20:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    e = round(rangeImage[1280], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil(jetztX, jetztZ - (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                    for i in e:
                        hilfsteil = teil((jetztX + (i + 1)), jetztZ)
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                if richtung == - 20:
                    c = length_hint(self.geseheneTiles)
                    d = round(rangeImage[1024], 3) / lidarFeldlaenge
                    e = round(rangeImage[1280], 3) / lidarFeldlaenge
                    for i in d:
                        hilfsteil = teil(jetztX, jetztZ + (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
                    for i in e:
                        hilfsteil = teil(jetztX, jetztZ - (i + 1))
                        if hilfsteil not in self.geseheneTiles:
                            self.groeßeRaumAktuell += 1
                            self.geseheneTiles.append(hilfsteil)
            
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
        for i in c:
            if self.geseheneTiles[i] not in self.besuchteTiles:
                self.unbekannteTiles.append(self.geseheneTiles[i])
        
        d = length_hint(self.unbekannteTiles)
        for i in d:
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

    
    def lochUmfahren():
        # nutzt Map zum Umfahren
        print("An dieser Stelle sollte ein Loch umfahren werden")
        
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
        print("Objekt der Klasse map erstellt")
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
        if ((richtung == 10 or richtung == -10) and self.letztesX == nav.anfangsX) or ((richtung == 20 or richtung == -20) and self.letztesZ == nav.anfangsZ):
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

print("Programm startet")
rangeImage = lidar.getRangeImage();   
print("rangeImage geholt")
letztesX = int (bewegen.kästchen_x_Richtung())
letztesY = int (bewegen.kästchen_z_Richtung())
nav:navigation = navigation(bewegen.kästchen_x_Richtung(), bewegen.kästchen_z_Richtung())
counter:int = 0
karte:map = map()

if erkennen.ecke()[0] != 9 and erkennen.ecke()[1] == 9:
    anzahlStartFelder = round(rangeImage[1024], 3) / lidarFeldlaenge
elif erkennen.ecke()[1] != 9 and erkennen.ecke()[0] == 9:
    anzahlStartFelder = round(rangeImage[1280], 3) / lidarFeldlaenge
elif erkennen.ecke()[0] == 9 and erkennen.ecke()[1] == 9:
    anzahlStartFelder = (round(rangeImage[1024], 3) / lidarFeldlaenge) + (round(rangeImage[1280], 3) / lidarFeldlaenge)
print("AnzahlStartfelder: " + str(anzahlStartFelder))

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
    rangeImage = lidar.getRangeImage();

    aktuellesX = bewegen.kästchen_x_Richtung()
    aktuellesZ = bewegen.kästchen_z_Richtung()
    print("aktuellesX: " + str(aktuellesX) + "aktullesZ: " + str(aktuellesZ))
    
    karte.ueberpruefeFeld(aktuellesX, aktuellesZ)   

    print(zonen.erkennen(r, g, b))
    #if zonen.lochVorUns:
    #    nav.lochUmfahren()
    #    print("Hier koennte Ihre Werbung stehen")
    if zonen.erkennen(r, g, b ) != 0 and zonen.erkennen(r,g, b) != 1 and zonen.erkennen (r, g, b) != 2:
        if round(nav.gesehenenAnteilRaum(aktuellesX, aktuellesZ, karte.tiles), 2) < 0.8:
            allowEnter = False
            bewegen.stoppen()
            print("Stoppppppp")
            nav.ungeseheneFelderInRaumBesuchen(karte.tiles)
            # mit der Map arbeiten und zu ungesehenen Feldern fahren
        else:
            allowEnter = True
            raum = zonen.erkennen(r, g, b)
            nav.neuerRaumBetreten(raum)
        
    # print(allowEnter)

