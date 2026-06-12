import serial, struct, cv2, numpy as np

PORT = "/dev/cu.usbserial-0001"
BAUD = 115200

def find_frame(buf):
    start = buf.find(b'\xff\xaa')
    if start == -1 or len(buf) < start + 6:
        return None, buf
    length = struct.unpack('>I', buf[start+2:start+6])[0]
    if length > 100000:
        return None, buf[start+1:]
    end_pos = start + 6 + length
    if len(buf) < end_pos + 2:
        return None, buf
    if buf[end_pos:end_pos+2] != b'\xff\xbb':
        return None, buf[start+1:]
    jpeg = buf[start+6:end_pos]
    return jpeg, buf[end_pos+2:]

ser = serial.Serial(PORT, BAUD, timeout=1)
print(f"Connected! Waiting for frames...")
cv2.namedWindow("HaLow Camera", cv2.WINDOW_NORMAL)
cv2.resizeWindow("HaLow Camera", 800, 600)

buf = b''
frame_count = 0
while True:
    data = ser.read(4096)
    if data:
        buf += data
        while True:
            jpeg, buf = find_frame(buf)
            if jpeg is None:
                break
            arr = np.frombuffer(jpeg, dtype=np.uint8)
            img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if img is not None:
                frame_count += 1
                cv2.setWindowTitle("HaLow Camera", f"HaLow Camera — frame {frame_count}")
                cv2.imshow("HaLow Camera", img)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

ser.close()
cv2.destroyAllWindows()
