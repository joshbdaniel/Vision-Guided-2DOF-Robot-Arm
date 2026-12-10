import math
import time
import cv2
import serial

# --------------- CONSTANTS --------------
SERIAL_PORT = "COM5"
BAUD_RATE = 115200
SCREEN_SIZE = [640, 480]

TRANSMISSION_INTERVAL = 0.05
MAX_STEP_DELTA = 100.0  # Max allowed jump in centered pixel units before rejecting spike

SHOULDER_ATTACH_LENGTH = 6.0
ELBOW_ATTACH_LENGTH = 9.0
MINIMUM_REACH = math.hypot(SHOULDER_ATTACH_LENGTH, ELBOW_ATTACH_LENGTH)
MAXIMUM_REACH = SHOULDER_ATTACH_LENGTH + ELBOW_ATTACH_LENGTH

ORIGIN = [ (SCREEN_SIZE[0] / 2) , 0]
SCALE_FACTOR = 21


# ------ INITIALISE SERIAL COMMS -------
serial = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
time.sleep(2.0)


# ------------- FUNCTIONS DECLARATIONS ---------------
def clampValue(value, minClamp, maxClamp):
    return max(minClamp, min(value, maxClamp))


def CosineRule(a, b, opp):
    numerator = (a**2) + (b**2) - (opp**2)
    denominator = 2.0 * a * b

    clampedRatio = clampValue( (numerator / denominator), -1.00, 1.00)
    return math.acos(clampedRatio)


def RadialCoordinateClamp(x, y, minimumReach=MINIMUM_REACH, maximumReach=MAXIMUM_REACH):
    distance = math.hypot(x, y)

    if distance == 0.0:
        return minimumReach, 0.0

    if distance > maximumReach:
        scaleFactor = maximumReach / distance
        return (x * scaleFactor), (y * scaleFactor)

    if distance < minimumReach:
        scaleFactor = minimumReach / distance
        return (x * scaleFactor), (y * scaleFactor)

    return x, y


def ComputeAngle(x, y, shoulderLength, elbowLength):
    clampedX, clampedY = RadialCoordinateClamp(x, y)

    distance = math.hypot(clampedX, clampedY)

    if x < 0:
        angleToOrigin = math.atan2(clampedY, clampedX)
        baseAngle = CosineRule(shoulderLength, distance, elbowLength)
        shoulderAngle = math.degrees(angleToOrigin - baseAngle)

        topAngle = CosineRule(shoulderLength, elbowLength, distance)
        elbowAngle = 90.0 - (180.0 - math.degrees(topAngle))
    
    else:
        angleToOrigin = -1 * math.atan2(clampedY, clampedX)
        baseAngle = CosineRule(shoulderLength, distance, elbowLength)
        shoulderAngle = 180.0 - math.degrees(angleToOrigin - baseAngle)

        topAngle = CosineRule(shoulderLength, elbowLength, distance)
        elbowAngle = 90.0 + (180.0 - math.degrees(topAngle))

    return shoulderAngle, elbowAngle


lastTransmitTime = 0.0
def TransmitAngle(serialObj, shoulderAngle, elbowAngle):
    global lastTransmitTime

    now = time.monotonic()
    if (now - lastTransmitTime) < TRANSMISSION_INTERVAL:
        return

    payload = f"{shoulderAngle:.2f},{elbowAngle:.2f}\n".encode("utf-8")
    serialObj.write(payload)
    lastTransmitTime = now


# ------ OPENCV IMAGE PROCESSING -----------
LOWER_FLUOR = (28, 75, 70)
UPPER_FLUOR = (85, 255, 255)

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

previousX, previousY = None, None

while True:
    ok, frame = cap.read()
    if not ok:
        break

    frame = cv2.flip(frame, 1)
    h, w = frame.shape[:2]

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, LOWER_FLUOR, UPPER_FLUOR)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    if contours:
        biggest = max(contours, key=cv2.contourArea)
        if cv2.contourArea(biggest) > 800:
            box_x, box_y, box_w, box_h = cv2.boundingRect(biggest)
            x = box_x + box_w / 2.0
            y = box_y + box_h / 2.0

            centeredX = x - ORIGIN[0]
            centeredY = ORIGIN[1] - y

            if previousX is None or previousY is None:
                previousX, previousY = centeredX, centeredY
            else:
                dx = abs(centeredX - previousX)
                dy = abs(centeredY - previousY)
                if dx > MAX_STEP_DELTA or dy > MAX_STEP_DELTA:
                    # Reject sudden detection jump; keep previous valid coordinate
                    centeredX, centeredY = previousX, previousY
                else:
                    previousX, previousY = centeredX, centeredY

            # Map centered pixels into the arm's reach workspace
            scale = MAXIMUM_REACH / (min(w, h) / 2.0)
            targetX = centeredX / SCALE_FACTOR
            targetY = centeredY / SCALE_FACTOR

            shoulderAngle, elbowAngle = ComputeAngle(
                targetX, targetY, SHOULDER_ATTACH_LENGTH, ELBOW_ATTACH_LENGTH
            )
            TransmitAngle(serial, shoulderAngle, elbowAngle)

            cv2.circle(frame, (int(x), int(y)), 10, (0, 0, 255), -1)

    cv2.imshow("Tracker", frame)
    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

cap.release()
serial.close()
cv2.destroyAllWindows()