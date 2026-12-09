# coding=utf-8
from pyproj import CRS, Transformer
import threading
import serial
import time
import math



def crc_table():
    table = []
    for i in range(256):
        crc = i
        for j in range(8, 0, -1):
            if crc & 1:
                crc = (crc >> 1) ^ 0xEDB88320
            else:
                crc >>= 1
        table.append(crc)
    return table

NMEA_EXPEND_CRC_TABLE = crc_table()

def open_serial_with_retry(port, baudrate, retry=5, delay=1):
    for i in range(retry):
        try:
            ser = serial.Serial(port, baudrate, timeout=1)
            # Inactive diagnostic: serial port opened successfully.
            return ser
        except serial.SerialException as e:
            # Inactive diagnostic: serial-port opening attempt failed; report attempt and error.
            time.sleep(delay)
    raise serial.SerialException(f"串口 {port} 在 {retry} 次尝试后仍无法打开")

def nmea_expend_crc(nmea_expend_sentence):
    def calculate_crc32(data):
        crc = 0
        for byte in data:
            crc = NMEA_EXPEND_CRC_TABLE[(crc ^ byte) & 0xFF] ^ (crc >> 8)
        return crc & 0xFFFFFFFF

    try:
        sentence, crc = nmea_expend_sentence[1:].split("*")
        crc = crc[:8]
    except:
        return False
    calculated_crc = calculate_crc32(sentence.encode())
    return crc.lower() == format(calculated_crc, '08x')

def nmea_crc(nmea_sentence):
    # Remove the leading '$' and the '*' checksum suffix.
    try:
        sentence, crc = nmea_sentence[1:].split("*")
        crc = crc[:2]
    except:
        return False
    calculated_checksum = 0
    # XOR every character in the string.
    for char in sentence:
        calculated_checksum ^= ord(char)
    # Convert the calculated checksum to uppercase hexadecimal.
    calculated_checksum_hex = format(calculated_checksum, 'X')
    # Compare checksums.
    return calculated_checksum_hex.zfill(2) == crc.upper()

def msg_seperate(msg:str):
    return msg[1:msg.find('*')].split(',')

def PVTSLN_solver(msg:str):
    parts = msg_seperate(msg)
    bestpos_hgt    = float(parts[3+7])          # Altitude, in meters.
    bestpos_lat    = float(parts[4+7])          # Latitude, in degrees, output with eleven decimal places.
    bestpos_lon    = float(parts[5+7])          # Longitude, in degrees, output with eleven decimal places.
    bestpos_hgtstd = float(parts[6+7])          # Altitude standard deviation, in meters.
    bestpos_latstd = float(parts[7+7])          # Latitude-position standard deviation, in meters.
    bestpos_lonstd = float(parts[8+7])          # Longitude-position standard deviation, in meters.
    fix = (bestpos_hgt, bestpos_lat, bestpos_lon, bestpos_hgtstd, bestpos_latstd, bestpos_lonstd)
    return fix


def GNHPR_solver(msg:str):
    parts = msg_seperate(msg)
    heading = float(parts[3-1])
    pitch   = float(parts[4-1])
    roll    = float(parts[5-1])
    orientation = (heading, pitch, roll)
    return orientation


def BESTNAV_solver(msg:str):
    parts = msg_seperate(msg)
    vel_hor_std = float(parts[-1])  # Horizontal-speed standard deviation, m/s.
    vel_ver_std = float(parts[-2])  # Vertical-speed standard deviation, m/s.
    vel_ver     = float(parts[-3])  # Vertical velocity, m/s; positive upward and negative downward.
    vel_heading = float(parts[-4])  # Actual ground-track direction relative to true north, in degrees.
    vel_hor     = float(parts[-5])  # Horizontal ground speed, m/s.
    vel_north   = vel_hor * math.cos(math.radians(vel_heading))     # Resolve northward velocity.
    vel_east    = vel_hor * math.sin(math.radians(vel_heading))     # Resolve eastward velocity.
    return (vel_east, vel_north, vel_ver, vel_hor_std, vel_hor_std, vel_ver_std)



def create_utm_trans(lat, lon):
    'Build a WGS84-to-UTM transformer. lon and lat are longitude/latitude in degrees. Return the coordinate transformer.'
    # UTM zones follow longitude in six-degree intervals starting at -180 degrees.
    zone_number            = int((lon + 180) / 6) + 1
    # The northern hemisphere is above latitude zero.
    isnorth                = lat >= 0
    # Define WGS84 coordinates.
    wgs84_crs              = CRS("epsg:4326")
    # Select the UTM EPSG code according to hemisphere.
    utm_crs_str            = f"epsg:326{zone_number}" if isnorth else f"epsg:327{zone_number}"
    utm_crs                = CRS(utm_crs_str)
    # Create the WGS84-to-UTM transformer.
    transformer            = Transformer.from_crs(wgs84_crs, utm_crs, always_xy=True)
    return transformer


def utm_trans(transformer, lon, lat):
    'Transform WGS84 longitude/latitude using the supplied transformer. Return a tuple of UTM easting X and northing Y.'
    # Transform coordinates.
    utm_x, utm_y           = transformer.transform(lon, lat)
    return (utm_x, utm_y)


class UM982Serial(threading.Thread):
    def __init__(self, port, band):
        super().__init__()
        # Open the serial port.
        #self.ser            = serial.Serial(port, band)
        self.ser = open_serial_with_retry(port, band)

        # Set the running flag.
        self.isRUN          = True
        # Data.
        self.fix            = None   # Data required by sensor_msgs/NavSatFix.
        self.orientation    = None   # Heading.
        self.vel            = None   # Velocity.
        self.utmpos         = None
        # Read initial data.
        for i in range(30):
            self.read_frame()
        print(self.fix)
        #if self.fix is None:
        # Inactive error: no valid PVTSLN positioning data received; serial initialization failed.

        # Convert WGS84 to UTM.
        bestpos_hgt, bestpos_lat, bestpos_lon, bestpos_hgtstd, bestpos_latstd, bestpos_lonstd = self.fix
        self.transformer = create_utm_trans(bestpos_lat, bestpos_lon)
        self.utmpos      = utm_trans(self.transformer, bestpos_lon, bestpos_lat)


    def stop(self):
        'Stop execution.'
        self.isRUN = False
        time.sleep(0.1)
        self.ser.close()


#    def read_frame(self):
#        frame = self.ser.readline().decode('utf-8')
#        if frame.startswith("#PVTSLNA") and nmea_expend_crc(frame):
#            self.fix = PVTSLN_solver(frame)
#        elif frame.startswith("$GNHPR") and nmea_crc(frame):
#            self.orientation = GNHPR_solver(frame)
#        elif frame.startswith("#BESTNAVA") and nmea_expend_crc(frame):
#            self.vel = BESTNAV_solver(frame)

    def read_frame(self):
        try:
            raw = self.ser.readline()
            frame = raw.decode('utf-8', errors='ignore').strip()
            if frame.startswith("#PVTSLNA") and nmea_expend_crc(frame):
                self.fix = PVTSLN_solver(frame)
            elif frame.startswith("$GNHPR") and nmea_crc(frame):
                self.orientation = GNHPR_solver(frame)
            elif frame.startswith("#BESTNAVA") and nmea_expend_crc(frame):
                self.vel = BESTNAV_solver(frame)
        except Exception as e:
            print(f"Error: {e}")


    def run(self):
        while self.isRUN:
            self.read_frame()
            bestpos_hgt, bestpos_lat, bestpos_lon, bestpos_hgtstd, bestpos_latstd, bestpos_lonstd = self.fix
            self.utmpos = utm_trans(self.transformer, bestpos_lon, bestpos_lat)




if __name__ == "__main__":
    um982 = UM982Serial("/dev/wheeltec_gnss", 115200)
    um982.start()
