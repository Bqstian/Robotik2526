from controller import Robot, lidar 

#Objekte: 
robot = Robot()
wheel1 = robot.getDevice("wheel1 motor")   # Motor  linkes Rad
wheel2 = robot.getDevice("wheel2 motor")   # Motor rechtes Rad
Lidar = robot.getDevice("lidar")

timestep = int(robot.getBasicTimeStep())

# Setup:
wheel1.setPosition(float("inf"))       # Unendliche Rotation
wheel2.setPosition(float("inf"))
Lidar.enable(timestep)

#Definiere die Rotationssensoren
rotationsSensorLinks = wheel1.getPositionSensor()    # Encoder initialization
rotationsSensorRechts = wheel2.getPositionSensor()

#Aktiviere die Rotationssensoren (ACHTUNG: Alle Sensoren müssen aktiviert werden, damit man sie nutzen kann).
rotationsSensorLinks.enable(timestep)   
rotationsSensorRechts.enable(timestep)

#Setzte die Motoren der Räder auf unendliche Roration, d. h. die Räder hören nicht auf zu drehen, fallls mit einer bestimmten Geschwindigkeit angestellt wurden 
wheel1.setPosition(float("inf"))       
wheel2.setPosition(float("inf"))

class bewegen(): 

    anzahlDrehungRechts = 0  

    def drehe_rechts():
        #print("RECHTS")
        wheel2.setVelocity(6.0)
        wheel1.setVelocity(-6.0)
        #print("angepasst")
    def drehe_links():
        #print("LINKS")
        wheel2.setVelocity(-6.0)
        wheel1.setVelocity(6.0)
        #print("angepasst")
    def fahre_vorwaerts():
        wheel1.setVelocity(6.0)
        wheel2.setVelocity(6.0)
    def fahre_zurueck():
        wheel1.setVelocity(-6.0)
        wheel2.setVelocity(-6.0)
    def stoppen():
        wheel1.setVelocity(0.0)
        wheel2.setVelocity(0.0)
    
    
        

while robot.step(timestep) != -1:
    rangeImage = Lidar.getRangeImage(); 
    print("vorne" + str(round(rangeImage[1152] ,3)))
    if (round(rangeImage[1152], 3)) > 0.065 : 
        bewegen.fahre_vorwaerts