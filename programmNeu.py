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
        elif ((r >= 50 and r <= 80) and (g >= 50 and g <= 80) and (b >= 50 and b <= 80)):    # or ((r >= 90 and r <= 115) and (g >= 90 and g<= 115) and (b >= 90 and b <= 115))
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
    groeßeRaumAktuell = []
    flaecheraumAktuell= 0

    def __init__(self, x:int, z:int) -> None:
        self.teilX = x
        self.teilZ = z
        self.groeßeRaumAktuell = [self.teilX,self.teilZ]
        self.flaecheraumAktuell = self.groeßeRaumAktuell[0] * self.groeßeRaumAktuell[1]
    def groeßeRaum(self, aktuellesX:int, aktuellesZ:int) -> int:
        if aktuellesX > self.teilX:
            self.teilX = aktuellesX
        if aktuellesZ > self.teilZ:
            self.teilZ = aktuellesZ
        self.groeßeRaumAktuell = [self.teilX, self.teilZ]
        return self.groeßeRaumAktuell
    def gesehenenAnteilRaum(self, besuchteTiles:[]) -> float:
        self.flaecheraumAktuell = self.groeßeRaumAktuell[0] * self.groeßeRaumAktuell[1]
        # Uebergebene Liste soll Tiles beinhalten, auf denen der Roboter schon war, also er soll dort ihre Feldanzahl in X und Z speichern und dann schauen, wenn er z.B. schon die Felder mit X = 1 Z =1 und X=1 Z = 2
        # und X = 2 Z = 2 gesehen hat und die Fläche des Raumes 2*2 ist, soll er halt ausrechnen, wie viele felder er daon prozentual gesehen hat

nav:navigation()
counter:int = 0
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
    
    aktuellesX = round(gps.getValues()[0] / 0.11)
    aktuellesZ = round(gps.getValues()[2] / 0.11)

    print(usVorne.getValue())       # wenn mehr als 0.5, erkennt er ein Loch

    if zonen.erkennen != 0 and zonen.erkennen != 1 and zonen.erkennen != 2:
        nav.groeßeRaumBerechnen(aktuellesX, aktuellesZ)
