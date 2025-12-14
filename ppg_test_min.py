import time
import serial

PORT = "COM4"
BAUD = 115200

print("Opening port...")
ser = serial.Serial(PORT, BAUD, timeout=1)

ser.setDTR(True)
ser.setRTS(True)
time.sleep(1.0)

print("Sending START (0x01)")
ser.write(b"\x01")
ser.flush()

print("Waiting 10 seconds...")
time.sleep(10)

print("Closing")
ser.close()
